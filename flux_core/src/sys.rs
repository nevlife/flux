//! Thin Linux wrappers: OFD locks, shm, mmap, futex, clock, and the fork rule for lock fds.

#![allow(
    clippy::disallowed_types,
    reason = "the PI mutex word; orderings tagged `order:`"
)]

use std::cell::UnsafeCell;
use std::ffi::CString;
use std::fs::OpenOptions;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::ptr::{self, NonNull};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::error::{Error, Result};

fn flock_at(kind: libc::c_int, byte: i64) -> libc::flock {
    // SAFETY: flock is plain integers; all-zero is a valid value.
    let mut fl: libc::flock = unsafe { std::mem::zeroed() };
    #[allow(clippy::cast_possible_truncation)]
    {
        fl.l_type = kind as libc::c_short;
        fl.l_whence = libc::SEEK_SET as libc::c_short;
    }
    fl.l_start = byte;
    fl.l_len = 1;
    fl
}

fn ofd_setlk(fd: RawFd, kind: libc::c_int, byte: i64) -> bool {
    let fl = flock_at(kind, byte);
    // SAFETY: fl is a valid flock that outlives the call.
    unsafe { libc::fcntl(fd, libc::F_OFD_SETLK, &raw const fl) == 0 }
}

/// Non-blocking. False on conflict.
pub(crate) fn lock_read(fd: RawFd, byte: i64) -> bool {
    ofd_setlk(fd, libc::F_RDLCK, byte)
}

pub(crate) fn lock_write(fd: RawFd, byte: i64) -> bool {
    ofd_setlk(fd, libc::F_WRLCK, byte)
}

pub(crate) fn unlock(fd: RawFd, byte: i64) {
    ofd_setlk(fd, libc::F_UNLCK, byte);
}

/// Every lock of the file description, whatever other descriptors still refer to it.
fn unlock_all(fd: RawFd) {
    let mut fl = flock_at(libc::F_UNLCK, 0);
    fl.l_len = 0;
    // SAFETY: fl is a valid flock that outlives the call.
    unsafe { libc::fcntl(fd, libc::F_OFD_SETLK, &raw const fl) };
}

/// The lock type another description holds on `byte` (`F_UNLCK`: none), None when the kernel
/// would not say. Takes nothing.
pub(crate) fn lock_state(fd: RawFd, byte: i64) -> Option<libc::c_int> {
    let mut fl = flock_at(libc::F_WRLCK, byte);
    // SAFETY: fl is a valid flock the kernel fills in.
    let r = unsafe { libc::fcntl(fd, libc::F_OFD_GETLK, &raw mut fl) };
    (r == 0).then(|| libc::c_int::from(fl.l_type))
}

/// Whether another description holds a lock on any byte of the file; an unanswered question is
/// read as one.
pub(crate) fn locked_anywhere(fd: RawFd) -> bool {
    let mut fl = flock_at(libc::F_WRLCK, 0);
    fl.l_len = 0;
    // SAFETY: fl is a valid flock the kernel fills in.
    let r = unsafe { libc::fcntl(fd, libc::F_OFD_GETLK, &raw mut fl) };
    r != 0 || libc::c_int::from(fl.l_type) != libc::F_UNLCK
}

/// `lock_state`, with an unanswered question read as no lock.
pub(crate) fn lock_held(fd: RawFd, byte: i64) -> libc::c_int {
    lock_state(fd, byte).unwrap_or(libc::F_UNLCK)
}

fn cname(name: &str) -> Result<CString> {
    CString::new(name).map_err(|_| Error::InvalidArgument(format!("name has a NUL byte: {name}")))
}

pub(crate) fn shm_open(name: &str, flags: libc::c_int) -> io::Result<OwnedFd> {
    let c = cname(name).map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e.to_string()))?;
    // SAFETY: c is a valid C string.
    let fd = unsafe { libc::shm_open(c.as_ptr(), flags | libc::O_CLOEXEC, 0o600) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: shm_open returned a fresh descriptor this process owns.
    Ok(unsafe { OwnedFd::from_raw_fd(fd) })
}

pub(crate) fn shm_unlink(name: &str) {
    if let Ok(c) = CString::new(name) {
        // SAFETY: c is a valid C string.
        unsafe { libc::shm_unlink(c.as_ptr()) };
    }
}

pub(crate) struct Stat {
    pub size: usize,
    pub dev: u64,
    pub ino: u64,
    pub uid: u32,
}

impl Stat {
    /// Another user's object may change size or contents under a mapping of it.
    pub(crate) fn ours(&self) -> bool {
        self.uid == euid()
    }
}

#[cfg(not(test))]
pub(crate) fn euid() -> u32 {
    // SAFETY: no preconditions.
    unsafe { libc::geteuid() }
}

#[cfg(test)]
thread_local! {
    /// Makes this thread's objects another user's, which a test cannot otherwise create.
    pub(crate) static AS_ANOTHER_USER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
pub(crate) fn euid() -> u32 {
    // SAFETY: no preconditions.
    unsafe { libc::geteuid() }.wrapping_add(u32::from(AS_ANOTHER_USER.get()))
}

pub(crate) fn fstat(fd: RawFd) -> io::Result<Stat> {
    // SAFETY: stat is plain integers; all-zero is a valid value.
    let mut st: libc::stat = unsafe { std::mem::zeroed() };
    // SAFETY: st is a valid out-parameter.
    if unsafe { libc::fstat(fd, &raw mut st) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(Stat {
        size: usize::try_from(st.st_size).unwrap_or(0),
        dev: st.st_dev,
        ino: st.st_ino,
        uid: st.st_uid,
    })
}

/// Sizes the file without reserving its pages: the ones past what `allocate_range` reserved are
/// holes until then.
pub(crate) fn truncate(fd: RawFd, bytes: usize) -> io::Result<()> {
    let len =
        libc::off_t::try_from(bytes).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    // SAFETY: plain syscall on a descriptor we hold.
    if unsafe { libc::ftruncate(fd, len) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Sizes the file and reserves its pages, so a full `/dev/shm` fails here with ENOSPC instead of
/// raising SIGBUS on the first store into a page that cannot be backed.
pub(crate) fn allocate(fd: RawFd, bytes: usize) -> io::Result<()> {
    allocate_range(fd, 0, bytes)
}

/// `allocate` for `bytes` from `from`.
pub(crate) fn allocate_range(fd: RawFd, from: usize, bytes: usize) -> io::Result<()> {
    // tmpfs gives up on any pending signal, a stop and continue included, and frees what that call
    // reserved. In steps, a signal costs one step; over the whole range, steady signals (a profiler,
    // a timer) would restart it forever.
    const STEP: usize = 1 << 20;
    let off = |n: usize| {
        libc::off_t::try_from(n).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))
    };
    #[cfg(test)]
    let fail_after = ALLOCATE_STEPS.take();
    let mut done = 0;
    while done < bytes {
        #[cfg(test)]
        if fail_after.is_some_and(|n| done / STEP >= n) {
            return Err(io::Error::from_raw_os_error(libc::ENOSPC));
        }
        let n = (bytes - done).min(STEP);
        // SAFETY: plain syscall on a descriptor we hold.
        if unsafe { libc::fallocate(fd, 0, off(from + done)?, off(n)?) } == 0 {
            done += n;
            continue;
        }
        let e = io::Error::last_os_error();
        if e.raw_os_error() != Some(libc::EINTR) {
            return Err(e);
        }
    }
    Ok(())
}

/// Gives back the pages of `[from, from + bytes)`, for a reservation that failed partway: nothing
/// was told of its pages, and they would hold the space from every other file. The file keeps
/// its size.
pub(crate) fn release_range(fd: RawFd, from: usize, bytes: usize) {
    let (Ok(from), Ok(bytes)) = (libc::off_t::try_from(from), libc::off_t::try_from(bytes)) else {
        return;
    };
    let mode = libc::FALLOC_FL_PUNCH_HOLE | libc::FALLOC_FL_KEEP_SIZE;
    // SAFETY: plain syscall on a descriptor we hold.
    unsafe { libc::fallocate(fd, mode, from, bytes) };
}

fn mmap(fd: RawFd, bytes: usize, prot: libc::c_int) -> io::Result<NonNull<u8>> {
    // SAFETY: a fresh shared mapping; no existing memory is affected.
    let p = unsafe { libc::mmap(ptr::null_mut(), bytes, prot, libc::MAP_SHARED, fd, 0) };
    if p == libc::MAP_FAILED {
        return Err(io::Error::last_os_error());
    }
    NonNull::new(p.cast()).ok_or_else(|| io::Error::from(io::ErrorKind::Other))
}

/// Maps through a description of its own. A mapping keeps its file open, so mapping the lock fd
/// would let a forked child's copy of the mapping hold the lock after the parent dies.
pub(crate) fn map_shared(fd: RawFd, bytes: usize) -> io::Result<NonNull<u8>> {
    let own = OpenOptions::new()
        .read(true)
        .write(true)
        .open(format!("/proc/self/fd/{fd}"))?;
    mmap(own.as_raw_fd(), bytes, libc::PROT_READ | libc::PROT_WRITE)
}

/// Debug builds only: `panic = "abort"` leaves a core as the one record of a crash, and the default
/// `coredump_filter` (0x33) leaves out shared file mappings, the segment headers among them. Bit 3
/// puts them in; the payloads opt out with `MADV_DONTDUMP`.
#[cfg(debug_assertions)]
pub(crate) fn dump_shared_mappings() {
    // Not a once, which takes the fork lock: a subscriber maps its segment under it. Two threads
    // may both set the bit, and a child forked meanwhile sets it in its own filter.
    static DONE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    const FILE_SHARED: u32 = 1 << 3;
    if DONE.load(Ordering::Relaxed) {
        return;
    }
    let path = "/proc/self/coredump_filter";
    if let Some(now) = std::fs::read_to_string(path)
        .ok()
        .and_then(|s| u32::from_str_radix(s.trim(), 16).ok())
        && now & FILE_SHARED == 0
    {
        // The kernel parses with base 0, so hex needs its 0x.
        let _ = std::fs::write(path, format!("{:#x}", now | FILE_SHARED));
    }
    DONE.store(true, Ordering::Relaxed);
}

pub(crate) fn map_readonly(fd: RawFd, bytes: usize) -> io::Result<NonNull<u8>> {
    mmap(fd, bytes, libc::PROT_READ)
}

/// A second description of the same file, for a lock that must not share the first one's.
pub(crate) fn reopen(fd: RawFd) -> io::Result<OwnedFd> {
    let f = OpenOptions::new()
        .read(true)
        .write(true)
        .open(format!("/proc/self/fd/{fd}"))?;
    Ok(OwnedFd::from(f))
}

/// # Safety
/// `base..base+bytes` must be a mapping this process made and no reference into it may outlive
/// the call.
pub(crate) unsafe fn munmap(base: NonNull<u8>, bytes: usize) {
    // SAFETY: guaranteed by the caller.
    unsafe { libc::munmap(base.as_ptr().cast(), bytes) };
}

pub(crate) fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is a valid out-parameter.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &raw mut ts) };
    u64::try_from(ts.tv_sec).unwrap_or(0) * 1_000_000_000 + u64::try_from(ts.tv_nsec).unwrap_or(0)
}

/// How a futex wait ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Woke {
    /// By a wake on the word at this index of the set (0 for a single word).
    Word(usize),
    Timeout,
    /// A word was not its expected value on entry (`EAGAIN`).
    Already,
}

/// Plain (not private) futex ops: the word is in shared memory. `timeout_ns` < 0 waits forever.
/// False only on a timeout. A signal does not end a wait.
pub(crate) fn futex_wait(word: &AtomicU32, expected: u32, timeout_ns: i64) -> bool {
    futex_wait_op(word, libc::FUTEX_WAIT, expected, timeout_ns) != Woke::Timeout
}

/// A word only this process wakes, with `futex_wake_private`.
pub(crate) fn futex_wait_private(word: &AtomicU32, expected: u32, timeout_ns: i64) -> Woke {
    futex_wait_op(
        word,
        libc::FUTEX_WAIT | libc::FUTEX_PRIVATE_FLAG,
        expected,
        timeout_ns,
    )
}

fn futex_wait_op(word: &AtomicU32, op: libc::c_int, expected: u32, timeout_ns: i64) -> Woke {
    // A signal handler installed without SA_RESTART ends a FUTEX_WAIT with EINTR, and SA_RESTART
    // does not restart one with a timeout: the wait goes on for what is left.
    let start = (timeout_ns > 0).then(monotonic_ns);
    let mut left = timeout_ns;
    loop {
        let ts = libc::timespec {
            tv_sec: left / 1_000_000_000,
            tv_nsec: left % 1_000_000_000,
        };
        let pts: *const libc::timespec = if left < 0 { ptr::null() } else { &raw const ts };
        // SAFETY: word is a live u32-sized atomic; pts is null or points at ts.
        let r = unsafe {
            libc::syscall(
                libc::SYS_futex,
                word.as_ptr(),
                op,
                expected,
                pts,
                ptr::null::<u32>(),
                0,
            )
        };
        if r == 0 {
            return Woke::Word(0);
        }
        match io::Error::last_os_error().raw_os_error() {
            Some(libc::ETIMEDOUT) => return Woke::Timeout,
            Some(libc::EAGAIN) => return Woke::Already,
            Some(libc::EINTR) => {
                if let Some(start) = start {
                    let spent = i64::try_from(monotonic_ns() - start).unwrap_or(i64::MAX);
                    left = timeout_ns.saturating_sub(spent);
                    if left <= 0 {
                        return Woke::Timeout;
                    }
                }
            }
            e => panic!("futex wait: errno {e:?}"),
        }
    }
}

pub(crate) fn futex_wake(word: &AtomicU32) {
    // SAFETY: word is a live u32-sized atomic.
    unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAKE,
            i32::MAX,
            ptr::null::<libc::timespec>(),
            ptr::null::<u32>(),
            0,
        )
    };
}

/// One word of a `futex_waitv` set, as the kernel's `struct futex_waitv` lays it out.
#[repr(C)]
pub(crate) struct Waitv {
    val: u64,
    uaddr: u64,
    flags: u32,
    reserved: u32,
}

const FUTEX2_SIZE_U32: u32 = 0x02;
const FUTEX2_PRIVATE: u32 = 128;
/// The kernel's limit on one set.
pub(crate) const WAITV_MAX: usize = 128;

impl Waitv {
    /// A word in shared memory, woken from another process.
    pub(crate) fn shared(word: &AtomicU32, expected: u32) -> Waitv {
        Waitv {
            val: u64::from(expected),
            uaddr: word.as_ptr() as u64,
            flags: FUTEX2_SIZE_U32,
            reserved: 0,
        }
    }

    /// A word only this process wakes.
    pub(crate) fn private(word: &AtomicU32, expected: u32) -> Waitv {
        Waitv {
            flags: FUTEX2_SIZE_U32 | FUTEX2_PRIVATE,
            ..Waitv::shared(word, expected)
        }
    }
}

/// Sleeps until a word is woken or is no longer its expected value. `timeout_ns` < 0 waits
/// forever.
pub(crate) fn futex_waitv(set: &[Waitv], timeout_ns: i64) -> io::Result<Woke> {
    let deadline = u64::try_from(timeout_ns)
        .ok()
        .map(|t| monotonic_ns().saturating_add(t));
    let ts = deadline.map(|d| libc::timespec {
        tv_sec: libc::time_t::try_from(d / 1_000_000_000).unwrap_or(libc::time_t::MAX),
        tv_nsec: libc::c_long::try_from(d % 1_000_000_000).unwrap_or(0),
    });
    let pts = ts.as_ref().map_or(ptr::null(), ptr::from_ref);
    loop {
        // SAFETY: set is a live slice of kernel-layout entries; pts is null or points at ts.
        let r = unsafe {
            libc::syscall(
                libc::SYS_futex_waitv,
                set.as_ptr(),
                set.len(),
                0,
                pts,
                libc::CLOCK_MONOTONIC,
            )
        };
        if let Ok(i) = usize::try_from(r) {
            return Ok(Woke::Word(i));
        }
        let e = io::Error::last_os_error();
        // The deadline is absolute, so a retry after EINTR waits only for what is left.
        match e.raw_os_error() {
            Some(libc::EINTR) => {}
            Some(libc::EAGAIN) => return Ok(Woke::Already),
            Some(libc::ETIMEDOUT) => return Ok(Woke::Timeout),
            _ => return Err(e),
        }
    }
}

pub(crate) fn futex_wake_private(word: &AtomicU32) {
    // SAFETY: word is a live u32-sized atomic.
    unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAKE | libc::FUTEX_PRIVATE_FLAG,
            i32::MAX,
            ptr::null::<libc::timespec>(),
            ptr::null::<u32>(),
            0,
        )
    };
}

/// Spawns a helper thread with every signal blocked from its first instruction: a signal sent to
/// the process then goes to one of the caller's threads, never to a helper waiting in a syscall.
pub(crate) fn spawn_helper<T: Send + 'static>(
    builder: std::thread::Builder,
    f: impl FnOnce() -> T + Send + 'static,
) -> io::Result<std::thread::JoinHandle<T>> {
    // SAFETY: sigset_t is plain data, filled by sigfillset before use.
    let mut all: libc::sigset_t = unsafe { std::mem::zeroed() };
    // SAFETY: as above; written by pthread_sigmask.
    let mut old: libc::sigset_t = unsafe { std::mem::zeroed() };
    // SAFETY: a valid sigset_t.
    unsafe { libc::sigfillset(&raw mut all) };
    // SAFETY: valid sets; only this thread's mask changes, and it is restored below.
    unsafe { libc::pthread_sigmask(libc::SIG_SETMASK, &raw const all, &raw mut old) };
    let spawned = builder.spawn(f);
    // SAFETY: the mask saved above.
    unsafe { libc::pthread_sigmask(libc::SIG_SETMASK, &raw const old, ptr::null_mut()) };
    spawned
}

type Retired = Box<dyn Send>;

/// The thread `retire` hands things to, and the fork generation it runs in.
static REAPER: ForkOnce<Option<(std::sync::mpsc::Sender<Retired>, u32)>> = ForkOnce::new();

/// On a cold path, before an executor thread may `retire` anything. A housekeeping thread nobody
/// waits for, so it drops to `SCHED_OTHER` at nice 0 whatever its creator ran at: an inherited RT
/// policy would let page freeing preempt the RT threads it exists to spare. None in a child forked
/// once its parent began one.
pub(crate) fn start_reaper() {
    REAPER.get_or_init(|| {
        #[cfg(test)]
        in_start();
        let (tx, rx) = std::sync::mpsc::channel::<Retired>();
        let builder = std::thread::Builder::new().name("flux-reaper".into());
        let reap = move || {
            normal_priority();
            rx.into_iter().for_each(drop);
        };
        spawn_helper(builder, reap).ok()?;
        Some((tx, fork_gen()))
    });
}

/// Leaving an RT policy is always allowed. Raising a nice above 0 back to 0 needs `RLIMIT_NICE`,
/// and without it the thread keeps the nicer value.
pub(crate) fn normal_priority() {
    let param = libc::sched_param { sched_priority: 0 };
    // SAFETY: no preconditions.
    let me = unsafe { libc::pthread_self() };
    // SAFETY: a valid param for the calling thread.
    unsafe { libc::pthread_setschedparam(me, libc::SCHED_OTHER, &raw const param) };
    // SAFETY: who 0 is the calling thread on Linux.
    unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, 0) };
}

/// Drops `x` on the reaper thread, or here if none runs in this process. The last mapping of a
/// segment whose publisher is gone frees all its pages on the thread that lets it go: 7 ms for
/// 128 MiB, which an executor thread must not pay on a re-attach.
pub(crate) fn retire<T: Send + 'static>(x: T) {
    if let Some(Some((tx, born))) = REAPER.get()
        && *born == fork_gen()
    {
        let _ = tx.send(Box::new(x));
        return;
    }
    drop(x);
}

/// A counter descriptor a poll reads as readable while it is not 0: non-blocking, closed on exec.
pub(crate) fn eventfd() -> io::Result<OwnedFd> {
    // SAFETY: no pointers.
    let fd = unsafe { libc::eventfd(0, libc::EFD_CLOEXEC | libc::EFD_NONBLOCK) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: just made, owned by no one else.
    Ok(unsafe { OwnedFd::from_raw_fd(fd) })
}

/// Makes an eventfd readable. A counter at its limit is readable already.
pub(crate) fn eventfd_signal(fd: &OwnedFd) {
    let one = 1u64;
    // SAFETY: an eventfd takes an 8-byte count.
    unsafe { libc::write(fd.as_raw_fd(), (&raw const one).cast(), 8) };
}

/// Makes an eventfd not readable.
pub(crate) fn eventfd_drain(fd: &OwnedFd) {
    let mut count = 0u64;
    // SAFETY: an eventfd gives an 8-byte count; empty, it fails with EAGAIN.
    unsafe { libc::read(fd.as_raw_fd(), (&raw mut count).cast(), 8) };
}

pub(crate) fn getpid() -> libc::pid_t {
    // SAFETY: no preconditions.
    unsafe { libc::getpid() }
}

thread_local! {
    /// This thread's id, the owner a PI futex word records. 0 until asked.
    static TID: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

fn tid() -> u32 {
    TID.with(|t| {
        if t.get() == 0 {
            // SAFETY: no preconditions.
            t.set(u32::try_from(unsafe { libc::gettid() }).unwrap_or(0));
        }
        t.get()
    })
}

/// A mutex with priority inheritance: a thread that waits for it lends its priority to the holder,
/// which `std::sync::Mutex` and a default pthread mutex never do. The word is a PI futex: 0, or the
/// holder's thread id, plus `FUTEX_WAITERS` once someone sleeps in the kernel. Uncontended, lock
/// and unlock are one compare-exchange each.
pub struct PiMutex<T> {
    word: AtomicU32,
    data: UnsafeCell<T>,
}

// SAFETY: data is reached only through a guard, which holds the lock.
unsafe impl<T: Send> Sync for PiMutex<T> {}

/// Not `Send`: the unlock must come from the thread the kernel recorded as the owner.
pub struct PiGuard<'a, T>(&'a PiMutex<T>, std::marker::PhantomData<*const ()>);

impl<T> PiMutex<T> {
    pub const fn new(data: T) -> PiMutex<T> {
        PiMutex {
            word: AtomicU32::new(0),
            data: UnsafeCell::new(data),
        }
    }

    pub fn lock(&self) -> PiGuard<'_, T> {
        self.lock_raw();
        PiGuard(self, std::marker::PhantomData)
    }

    /// The data, without locking: `&mut self` means no one else holds it.
    pub(crate) fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    fn lock_raw(&self) {
        if self
            .word
            .compare_exchange(0, tid(), Ordering::Acquire, Ordering::Relaxed) // order: pimutex
            .is_err()
        {
            self.futex_op(libc::FUTEX_LOCK_PI);
            // The kernel handed the lock over. Its ordering is the futex's; this acquire, paired
            // with the release before FUTEX_UNLOCK_PI, is the edge ThreadSanitizer can see.
            self.word.load(Ordering::Acquire); // order: pimutex
        }
    }

    /// Miri has no PI futex. Contended, it retries the same CAS, so the waiters bit is never set
    /// and the uncontended unlock always applies.
    #[cfg(miri)]
    fn futex_op(&self, op: libc::c_int) {
        if op == libc::FUTEX_LOCK_PI {
            while self
                .word
                .compare_exchange(0, tid(), Ordering::Acquire, Ordering::Relaxed) // order: pimutex
                .is_err()
            {
                std::thread::yield_now();
            }
        }
    }

    fn unlock_raw(&self) {
        if self
            .word
            .compare_exchange(tid(), 0, Ordering::Release, Ordering::Relaxed) // order: pimutex
            .is_err()
        {
            self.word.fetch_or(0, Ordering::Release); // order: pimutex
            self.futex_op(libc::FUTEX_UNLOCK_PI);
        }
    }

    /// The kernel queues the caller by priority and boosts the holder, or hands the lock to the
    /// highest waiter.
    #[cfg(not(miri))]
    fn futex_op(&self, op: libc::c_int) {
        loop {
            // SAFETY: word is a live u32-sized atomic; the PI ops take no timeout here.
            let r = unsafe {
                libc::syscall(
                    libc::SYS_futex,
                    self.word.as_ptr(),
                    op | libc::FUTEX_PRIVATE_FLAG,
                    0,
                    ptr::null::<libc::timespec>(),
                    ptr::null::<u32>(),
                    0,
                )
            };
            match (r, io::Error::last_os_error().raw_os_error()) {
                (0, _) => return,
                // The holder is exiting: ask again.
                (_, Some(libc::EAGAIN | libc::EINTR)) => {}
                (_, e) => panic!("PI futex op {op}: errno {e:?}"),
            }
        }
    }

    /// In a forked child, for a lock `fork_prepare` took: the child's one thread has another id,
    /// and no other thread came along to wait for it.
    fn reset_in_child(&self) {
        self.word.store(0, Ordering::Relaxed);
    }

    #[cfg(test)]
    pub(crate) fn word(&self) -> u32 {
        self.word.load(Ordering::Relaxed)
    }
}

impl<T> std::ops::Deref for PiGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        // SAFETY: the guard holds the lock.
        unsafe { &*self.0.data.get() }
    }
}

impl<T> std::ops::DerefMut for PiGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        // SAFETY: the guard holds the lock.
        unsafe { &mut *self.0.data.get() }
    }
}

impl<T> Drop for PiGuard<'_, T> {
    fn drop(&mut self) {
        self.0.unlock_raw();
    }
}

// Every fd holding a liveness lock. A forked child shares each one's description and with it the
// lock, so it would keep a dead parent looking alive; the child closes them at fork.
static LIVE: PiMutex<Vec<RawFd>> = PiMutex::new(Vec::new());

// Guards process-wide registries (the subscriber leases). fork() takes it first, so a child never
// starts with it held by a thread that did not come along. Taken before LIVE, never after: what
// runs under LIVE, the heap hook's allocations among it, takes no other lock but the arena's. A
// once (`ForkOnce`, `once_unforked`) may take it while its caller holds another lock, and takes
// nothing under it. A re-attach takes it on an executor thread.
static REGISTRY: PiMutex<()> = PiMutex::new(());
static FORK_GEN: AtomicU32 = AtomicU32::new(0);
/// 0 before the fork handlers are registered, `REGISTERED` after, and between, the pid of the
/// process a thread of which registers them. A child forked meanwhile finds its parent's pid there,
/// unless `fork_child` ran in it, and registers them itself.
static ATFORK: AtomicU32 = AtomicU32::new(0);
const REGISTERED: u32 = u32::MAX;

/// Bumped in every forked child, so state made before a fork knows it is the parent's copy.
pub(crate) fn fork_gen() -> u32 {
    FORK_GEN.load(Ordering::Relaxed)
}

/// Not a `Once`, which a child forked during the registration would find running for good.
pub(crate) fn watch_fork() {
    if ATFORK.load(Ordering::Relaxed) != REGISTERED {
        register_fork_handlers();
    }
}

#[cold]
fn register_fork_handlers() {
    let me = getpid().cast_unsigned();
    loop {
        let seen = ATFORK.load(Ordering::Relaxed);
        if seen == REGISTERED {
            return;
        }
        if seen == me {
            // Another thread of this process registers them. A sleep, unlike a yield, lets it run
            // whatever the two threads' priorities.
            std::thread::sleep(std::time::Duration::from_micros(50));
            continue;
        }
        // None yet, or a parent forked this process while it registered them. Twice is harmless:
        // the handlers do their work once a fork.
        if ATFORK
            .compare_exchange(seen, me, Ordering::Relaxed, Ordering::Relaxed)
            .is_ok()
        {
            #[cfg(test)]
            in_start();
            // SAFETY: the handlers are extern "C" fns that live for the program.
            unsafe {
                libc::pthread_atfork(Some(fork_prepare), Some(fork_parent), Some(fork_child))
            };
            ATFORK.store(REGISTERED, Ordering::Relaxed);
            return;
        }
    }
}

/// A value made once, which a forked child never waits for. A `OnceLock` would leave a child forked
/// while another thread makes the value waiting for good: that thread did not come along. Here the
/// child sees that another fork generation began the value and goes without it, as a child forked
/// after the value was made goes without one of its parent's generation. A child forked before any
/// thread began makes its own.
pub(crate) struct ForkOnce<T> {
    value: OnceLock<T>,
    /// The fork generation that began making the value, `u32::MAX` before one did. Written under
    /// the fork lock, so a child that inherits a value being made inherits this too.
    began: AtomicU32,
}

impl<T> ForkOnce<T> {
    pub(crate) const fn new() -> ForkOnce<T> {
        ForkOnce {
            value: OnceLock::new(),
            began: AtomicU32::new(u32::MAX),
        }
    }

    pub(crate) fn get(&self) -> Option<&T> {
        self.value.get()
    }

    /// The value, made on first use. None in a child forked while its parent made it.
    pub(crate) fn get_or_init(&self, make: impl FnOnce() -> T) -> Option<&T> {
        if let Some(v) = self.value.get() {
            return Some(v);
        }
        // Read without the lock: a child forked mid-start asks on every call. A process's threads
        // store only its own generation, and only after reading none or that one, so another
        // generation here was inherited at the fork from an ancestor (whose generation is lower)
        // and stays for the process's life: the answer cannot change.
        let began = self.began.load(Ordering::Relaxed);
        if began != u32::MAX && began != fork_gen() {
            return None;
        }
        // Asked again under the lock: a fork made on this thread since the read above (from a
        // signal handler) leaves its child here with an ancestor's generation in `began`.
        let ours = fork_safe(|| {
            let (began, now) = (self.began.load(Ordering::Relaxed), fork_gen());
            let ours = began == u32::MAX || began == now;
            if ours {
                self.began.store(now, Ordering::Relaxed);
            }
            ours
        });
        ours.then(|| self.value.get_or_init(make))
    }
}

/// `cell`'s value, made on first use and stored under the fork lock, so a child finds the cell
/// empty or set, never being set: for a value every process needs. `make` runs outside the lock
/// and may run on two threads at once, so it must be the same value whoever makes it.
pub(crate) fn once_unforked<T>(cell: &OnceLock<T>, make: impl FnOnce() -> T) -> &T {
    if let Some(v) = cell.get() {
        return v;
    }
    // A value another thread stored first is dropped here, after the lock.
    let mut v = Some(make());
    fork_safe(|| cell.get_or_init(|| v.take().expect("made above")))
}

fn with_live_fds(f: impl FnOnce(&mut Vec<RawFd>)) {
    f(&mut LIVE.lock());
}

/// Taken by a test that forks, around the fork, and by one whose own descriptors a child must not
/// inherit: a forked child keeps an inherited listening socket accepting.
#[cfg(test)]
pub(crate) static TEST_FORKS: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// `fork()` outside a test holding `TEST_FORKS`.
///
/// # Safety
/// As `libc::fork`.
#[cfg(test)]
pub(crate) unsafe fn test_fork() -> libc::pid_t {
    let held = TEST_FORKS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    // SAFETY: the caller's.
    let pid = unsafe { libc::fork() };
    if pid == 0 {
        // The child's copy of the lock is never let go: it does not take it again.
        std::mem::forget(held);
    }
    pid
}

/// Runs `cmd` to its end, spawned outside a test holding `TEST_FORKS`: until its exec the child
/// holds a copy of every descriptor, close-on-exec ones too.
#[cfg(test)]
pub(crate) fn test_output(cmd: &mut std::process::Command) -> std::process::Output {
    let child = {
        let _held = TEST_FORKS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        cmd.stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .unwrap()
    };
    child.wait_with_output().unwrap()
}

#[cfg(test)]
thread_local! {
    /// The steps the next `allocate_range` on this thread makes before it fails as a full
    /// /dev/shm does; a range of fewer steps is reserved whole.
    pub(crate) static ALLOCATE_STEPS: std::cell::Cell<Option<usize>> =
        const { std::cell::Cell::new(None) };
}

/// Lowers `RLIMIT_MEMLOCK` to what this process has locked, so its next `mlock` fails. False where
/// the limit does not bind.
#[cfg(test)]
pub(crate) fn lock_no_more() -> bool {
    let status = std::fs::read_to_string("/proc/self/status").unwrap();
    let kib: libc::rlim_t = status
        .lines()
        .find_map(|l| l.strip_prefix("VmLck:"))
        .and_then(|v| v.trim().trim_end_matches("kB").trim().parse().ok())
        .unwrap();
    let lim = libc::rlimit {
        rlim_cur: kib * 1024,
        rlim_max: kib * 1024,
    };
    // SAFETY: a valid rlimit, lowering this process's own.
    let set = unsafe { libc::setrlimit(libc::RLIMIT_MEMLOCK, &raw const lim) };
    assert_eq!(set, 0);
    // A page past the limit locks anyway as root, and under a sanitizer, whose mlock does nothing.
    let probe = 0u8;
    // SAFETY: locks the page holding a local, which outlives the call.
    unsafe { libc::mlock((&raw const probe).cast(), 1) != 0 }
}

#[cfg(test)]
thread_local! {
    /// Runs once on this thread inside the next process-wide start it makes (the reaper, the
    /// filler, the fork handlers, the arena, the driver, the domain, the GPU ledger), to fork
    /// while it runs.
    pub(crate) static IN_START: std::cell::Cell<Option<Box<dyn FnOnce()>>> =
        const { std::cell::Cell::new(None) };
}

#[cfg(test)]
pub(crate) fn in_start() {
    if let Some(f) = IN_START.take() {
        f();
    }
}

/// Whether this process runs `test` alone; if not, runs it again in a process of its own, with
/// `env`, and checks it passed there. For a start that must be its process's first.
#[cfg(test)]
pub(crate) fn alone(test: &str, env: &[(&str, &str)]) -> bool {
    const ENV: &str = "FLUX_TEST_ALONE";
    if std::env::var_os(ENV).is_some() {
        return true;
    }
    let mut cmd = std::process::Command::new(std::env::current_exe().unwrap());
    cmd.args([test, "--exact", "--test-threads=1", "--nocapture"])
        .env(ENV, "1");
    for (k, v) in env {
        cmd.env(k, v);
    }
    let out = test_output(&mut cmd);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success() && stdout.contains("1 passed"),
        "{stdout}{}",
        String::from_utf8_lossy(&out.stderr)
    );
    false
}

/// Holds a thread inside `start` at its `in_start`, forks another thread meanwhile, and runs
/// `child` in the child. The child's exit code, or what it did not do within 30 s, after which it
/// is killed. A child whose pid never came back dies of SIGALRM.
#[cfg(test)]
pub(crate) fn fork_during(
    start: impl FnOnce() + Send + 'static,
    child: impl FnOnce() -> i32 + Send + 'static,
) -> std::result::Result<i32, String> {
    use std::time::{Duration, Instant};
    let limit = Duration::from_secs(30);
    let (held_tx, held) = std::sync::mpsc::channel();
    let (go, go_rx) = std::sync::mpsc::channel::<()>();
    let starter = std::thread::spawn(move || {
        IN_START.set(Some(Box::new(move || {
            let _ = held_tx.send(());
            let _ = go_rx.recv();
        })));
        start();
    });
    if held.recv_timeout(limit).is_err() {
        return Err("the start did not reach its hook: it was not the process's first".into());
    }
    let (pid_tx, pid_rx) = std::sync::mpsc::channel();
    let forker = std::thread::spawn(move || {
        // SAFETY: the child runs `child` and ends with _exit.
        let pid = unsafe { test_fork() };
        if pid == 0 {
            // SAFETY: plain syscall.
            unsafe { libc::alarm(60) };
            let code = std::panic::catch_unwind(std::panic::AssertUnwindSafe(child)).unwrap_or(101);
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(code) };
        }
        let _ = pid_tx.send(pid);
    });
    let until = Instant::now() + limit;
    let Ok(pid) = pid_rx.recv_timeout(limit) else {
        return Err("the fork did not return".into());
    };
    forker.join().unwrap();
    let mut status = 0;
    let ended = loop {
        // SAFETY: reaps our own child.
        if unsafe { libc::waitpid(pid, &raw mut status, libc::WNOHANG) } == pid {
            break true;
        }
        if Instant::now() > until {
            // SAFETY: our own child.
            unsafe { libc::kill(pid, libc::SIGKILL) };
            // SAFETY: as above.
            unsafe { libc::waitpid(pid, &raw mut status, 0) };
            break false;
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    let _ = go.send(());
    starter.join().unwrap();
    if !ended {
        return Err(
            "the child did not end within 30 s and was killed: it waited for a start that a \
             thread of its parent was making at the fork"
                .into(),
        );
    }
    if !libc::WIFEXITED(status) {
        return Err(format!("the child did not exit: status {status:#x}"));
    }
    Ok(libc::WEXITSTATUS(status))
}

/// Runs `f` with no `fork()` in between. `f` may open and close `LiveFd`s. Not reentrant: `f`
/// must not reach `fork_safe` again.
pub(crate) fn fork_safe<R>(f: impl FnOnce() -> R) -> R {
    watch_fork();
    let _held = REGISTRY.lock();
    f()
}

thread_local! {
    /// This thread's fork ran `fork_prepare`: a process that registered the handlers again over
    /// its parent's copy runs each of them twice a fork.
    static FORKING: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

extern "C" fn fork_prepare() {
    if FORKING.replace(true) {
        return;
    }
    REGISTRY.lock_raw();
    LIVE.lock_raw();
}

extern "C" fn fork_parent() {
    if !FORKING.replace(false) {
        return;
    }
    LIVE.unlock_raw();
    REGISTRY.unlock_raw();
}

extern "C" fn fork_child() {
    if !FORKING.replace(false) {
        return;
    }
    TID.with(|t| t.set(0));
    FORK_GEN.fetch_add(1, Ordering::Relaxed);
    ATFORK.store(REGISTERED, Ordering::Relaxed);
    // SAFETY: fork_prepare took LIVE, and the child is the only thread.
    let fds = unsafe { &mut *LIVE.data.get() };
    for &fd in fds.iter() {
        // SAFETY: the child's copy of a descriptor the parent registered.
        unsafe { libc::close(fd) };
    }
    fds.clear();
    LIVE.reset_in_child();
    REGISTRY.reset_in_child();
}

/// An fd whose OFD locks mean "this process is alive". Closed only by the process that took it.
pub(crate) struct LiveFd {
    fd: RawFd,
    pid: libc::pid_t,
}

impl LiveFd {
    /// Opens under the fork lock. A lock belongs to the description, so a child forked between
    /// open and registration would share every lock taken on it later.
    pub(crate) fn open(open: impl FnOnce() -> io::Result<OwnedFd>) -> io::Result<LiveFd> {
        watch_fork();
        let mut opened = Err(io::Error::from(io::ErrorKind::Other));
        with_live_fds(|v| {
            opened = open().map(|fd| {
                let fd = std::os::fd::IntoRawFd::into_raw_fd(fd);
                v.push(fd);
                fd
            });
        });
        Ok(LiveFd {
            fd: opened?,
            pid: getpid(),
        })
    }

    pub(crate) fn raw(&self) -> RawFd {
        self.fd
    }

    pub(crate) fn owned_here(&self) -> bool {
        self.pid == getpid()
    }
}

impl Drop for LiveFd {
    fn drop(&mut self) {
        if !self.owned_here() {
            return;
        }
        // Closed under the lock, so a fork cannot slip between the two and leave the child a copy.
        // A child that runs no fork handler (`posix_spawn` before its exec) has a copy anyway:
        // the locks belong to the description it shares, so they are let go first.
        with_live_fds(|v| {
            v.retain(|&f| f != self.fd);
            unlock_all(self.fd);
            // SAFETY: this process opened fd and nothing else closes it.
            unsafe { libc::close(self.fd) };
        });
    }
}

#[cfg(test)]
mod tests {
    fn blocked(signal: libc::c_int) -> bool {
        // SAFETY: sigset_t is plain data, written by pthread_sigmask.
        let mut now: libc::sigset_t = unsafe { std::mem::zeroed() };
        // SAFETY: a null set only reads the mask.
        unsafe { libc::pthread_sigmask(libc::SIG_BLOCK, std::ptr::null(), &raw mut now) };
        // SAFETY: a valid set.
        unsafe { libc::sigismember(&raw const now, signal) == 1 }
    }

    #[test]
    fn a_lock_the_kernel_will_not_tell_of_is_unknown_and_reads_as_none_only_by_choice() {
        // No such descriptor: the question fails.
        assert_eq!(super::lock_state(-1, 0), None);
        assert_eq!(super::lock_held(-1, 0), libc::F_UNLCK);
    }

    /// Handlers registered a second time, as by a process that registered them again over its
    /// parent's copy, do their work once a fork: twice would take the fork lock twice.
    #[test]
    fn fork_handlers_registered_twice_run_once_a_fork() {
        if !super::alone(
            "sys::tests::fork_handlers_registered_twice_run_once_a_fork",
            &[],
        ) {
            return;
        }
        super::watch_fork();
        // SAFETY: the three handlers are functions of this program.
        let rc = unsafe {
            libc::pthread_atfork(
                Some(super::fork_prepare),
                Some(super::fork_parent),
                Some(super::fork_child),
            )
        };
        assert_eq!(rc, 0);
        let before = super::fork_gen();
        // SAFETY: plain syscall; a fork stuck on its own lock dies of SIGALRM.
        unsafe { libc::alarm(30) };
        // SAFETY: the child reads one word and ends with _exit.
        let pid = unsafe { super::test_fork() };
        if pid == 0 {
            let once = super::fork_gen() == before.wrapping_add(1);
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(i32::from(!once)) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
        assert!(libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0);
        assert_eq!(super::fork_gen(), before);
    }

    /// A child forked after its parent started the reaper has none: what it retires is dropped
    /// where it is, not sent to a thread that did not come along.
    #[test]
    fn a_forked_child_drops_what_it_retires_itself() {
        use std::sync::atomic::{AtomicBool, Ordering};
        static DROPPED: AtomicBool = AtomicBool::new(false);
        struct Marks;
        impl Drop for Marks {
            fn drop(&mut self) {
                DROPPED.store(true, Ordering::Relaxed);
            }
        }
        super::start_reaper();
        // SAFETY: the child retires one value and ends with _exit.
        let pid = unsafe { super::test_fork() };
        if pid == 0 {
            super::retire(Marks);
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(i32::from(!DROPPED.load(Ordering::Relaxed))) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "the child sent what it retired to its parent's reaper"
        );
    }

    /// A fork waits for a live descriptor another thread is opening to be listed: forked between
    /// the open and the listing, the child would keep a copy `fork_child` does not close.
    #[test]
    fn a_child_forked_while_a_live_descriptor_opens_has_no_copy_of_it() {
        use std::os::fd::{AsRawFd, OwnedFd};
        use std::sync::atomic::{AtomicI32, Ordering};
        static OPENED: AtomicI32 = AtomicI32::new(-1);
        let (opened, opening) = std::sync::mpsc::channel();
        let opener = std::thread::spawn(move || {
            super::LiveFd::open(|| {
                let fd = OwnedFd::from(std::fs::File::open("/dev/null")?);
                OPENED.store(fd.as_raw_fd(), Ordering::Relaxed);
                opened.send(()).unwrap();
                // Time for the fork below to go ahead, if nothing holds it.
                std::thread::sleep(std::time::Duration::from_millis(200));
                Ok(fd)
            })
        });
        opening.recv().unwrap();
        // SAFETY: the child asks about one descriptor and ends with _exit.
        let pid = unsafe { super::test_fork() };
        if pid == 0 {
            let fd = OPENED.load(Ordering::Relaxed);
            // SAFETY: plain syscall on a descriptor number.
            let open = unsafe { libc::fcntl(fd, libc::F_GETFD) } != -1;
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(i32::from(open)) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
        drop(opener.join().unwrap());
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "the child holds a copy of the live descriptor ({status:#x})"
        );
    }

    #[test]
    fn a_helper_thread_takes_no_signal_and_its_spawner_keeps_its_own() {
        let before = blocked(libc::SIGINT);
        let helper = super::spawn_helper(std::thread::Builder::new(), || {
            [libc::SIGINT, libc::SIGTERM, libc::SIGCHLD, libc::SIGUSR1].map(blocked)
        })
        .unwrap();
        assert_eq!(helper.join().unwrap(), [true; 4]);
        assert_eq!(blocked(libc::SIGINT), before);
    }

    fn fifo(priority: libc::c_int) -> bool {
        let param = libc::sched_param {
            sched_priority: priority,
        };
        // SAFETY: no preconditions.
        let me = unsafe { libc::pthread_self() };
        // SAFETY: a valid param for the calling thread.
        unsafe { libc::pthread_setschedparam(me, libc::SCHED_FIFO, &raw const param) == 0 }
    }

    /// The `priority` field of a thread's stat: -1 - its effective real-time priority.
    fn effective_priority(tid: u32) -> i64 {
        let stat = std::fs::read_to_string(format!("/proc/self/task/{tid}/stat")).unwrap();
        let after_comm = &stat[stat.rfind(')').unwrap() + 2..];
        after_comm.split(' ').nth(15).unwrap().parse().unwrap()
    }

    /// Two threads on one lock. The holder's id and the kernel's waiters bit in the word show
    /// the lock is the PI protocol, so the kernel boosts the holder. None if `fifo` is refused.
    fn contend(fifo_at: Option<(i32, i32)>) -> Option<(u32, u32, i64)> {
        use std::sync::{Arc, Barrier, mpsc};
        let m = Arc::new(super::PiMutex::new(()));
        let release = Arc::new(Barrier::new(2));
        let (held, holding) = mpsc::channel();
        let holder = {
            let (m, release) = (Arc::clone(&m), Arc::clone(&release));
            std::thread::spawn(move || {
                if fifo_at.is_some_and(|(low, _)| !fifo(low)) {
                    held.send(false).unwrap();
                    return 0;
                }
                let g = m.lock();
                held.send(true).unwrap();
                release.wait();
                drop(g);
                super::tid()
            })
        };
        if !holding.recv().unwrap() {
            holder.join().unwrap();
            return None;
        }
        let waiter = {
            let m = Arc::clone(&m);
            std::thread::spawn(move || {
                if let Some((_, high)) = fifo_at {
                    assert!(fifo(high));
                }
                drop(m.lock());
            })
        };
        let start = std::time::Instant::now();
        while m.word() & libc::FUTEX_WAITERS == 0 {
            assert!(
                start.elapsed().as_secs() < 5,
                "the waiter never slept in the kernel"
            );
            std::thread::yield_now();
        }
        let word = m.word();
        let priority = effective_priority(word & libc::FUTEX_TID_MASK);
        release.wait();
        let tid = holder.join().unwrap();
        waiter.join().unwrap();
        assert_eq!(m.word(), 0);
        Some((word & libc::FUTEX_TID_MASK, tid, priority))
    }

    #[test]
    fn a_contended_lock_is_a_kernel_pi_futex_owned_by_its_holder() {
        let (owner, holder, _) = contend(None).unwrap();
        assert_eq!(owner, holder);
    }

    /// Needs `SCHED_FIFO`, which `RLIMIT_RTPRIO` or `CAP_SYS_NICE` grants.
    #[test]
    fn a_waiting_fifo_thread_lends_its_priority_to_the_holder() {
        let Some((_, _, priority)) = contend(Some((1, 3))) else {
            eprintln!("skipped: SCHED_FIFO is not permitted here");
            return;
        };
        assert_eq!(priority, -4, "the FIFO 1 holder was not boosted to FIFO 3");
    }

    /// The reaper's policy, started from a `SCHED_FIFO` thread where that is permitted and from a
    /// `SCHED_BATCH` one otherwise. Runs alone in a child: the reaper is one per process.
    #[test]
    fn the_reaper_runs_at_normal_priority_whatever_starts_it() {
        const ENV: &str = "FLUX_TEST_REAPER";
        let name = "sys::tests::the_reaper_runs_at_normal_priority_whatever_starts_it";
        if std::env::var_os(ENV).is_none() {
            let out = super::test_output(
                std::process::Command::new(std::env::current_exe().unwrap())
                    .args([name, "--exact", "--test-threads=1", "--nocapture"])
                    .env(ENV, "1"),
            );
            let stdout = String::from_utf8_lossy(&out.stdout);
            assert!(
                out.status.success() && stdout.contains("1 passed"),
                "{stdout}{}",
                String::from_utf8_lossy(&out.stderr)
            );
            return;
        }
        let started_from = std::thread::spawn(|| {
            let policy = if fifo(1) {
                libc::SCHED_FIFO
            } else {
                println!("SCHED_FIFO is not permitted here; starting from SCHED_BATCH");
                let param = libc::sched_param { sched_priority: 0 };
                // SAFETY: no preconditions.
                let me = unsafe { libc::pthread_self() };
                // SAFETY: a valid param; SCHED_BATCH needs no privilege.
                let r =
                    unsafe { libc::pthread_setschedparam(me, libc::SCHED_BATCH, &raw const param) };
                assert_eq!(r, 0);
                libc::SCHED_BATCH
            };
            super::start_reaper();
            policy
        })
        .join()
        .unwrap();
        let start = std::time::Instant::now();
        let reaper = loop {
            let found = std::fs::read_dir("/proc/self/task").unwrap().find_map(|t| {
                let t = t.unwrap().path();
                let comm = std::fs::read_to_string(t.join("comm")).ok()?;
                (comm.trim_end() == "flux-reaper").then(|| t.file_name().unwrap().to_owned())
            });
            if let Some(tid) = found {
                break tid.to_string_lossy().parse::<libc::pid_t>().unwrap();
            }
            assert!(start.elapsed().as_secs() < 5, "no reaper thread");
            std::thread::yield_now();
        };
        // The reaper sets its policy as its first act.
        let start = std::time::Instant::now();
        loop {
            // SAFETY: plain syscall on a thread of this process.
            let policy = unsafe { libc::sched_getscheduler(reaper) };
            if policy == libc::SCHED_OTHER {
                break;
            }
            assert!(
                start.elapsed().as_secs() < 5,
                "started from policy {started_from}, the reaper runs at {policy}"
            );
            std::thread::yield_now();
        }
    }
}

/// The first uses of a once under Miri: two at once both see one value, and in a child forked
/// while its parent made it neither waits.
#[cfg(test)]
mod race {
    use std::sync::OnceLock;
    use std::sync::atomic::{AtomicU32, Ordering};
    use std::time::{Duration, Instant};

    use super::{ForkOnce, REGISTRY, fork_gen, once_unforked};

    #[test]
    fn two_first_uses_at_once_make_one_value() {
        static MADE: AtomicU32 = AtomicU32::new(0);
        static FORK_ONCE: ForkOnce<u32> = ForkOnce::new();
        static UNFORKED: OnceLock<u32> = OnceLock::new();
        static UNFORKED_MADE: AtomicU32 = AtomicU32::new(0);
        let get = || {
            let a = *FORK_ONCE
                .get_or_init(|| MADE.fetch_add(1, Ordering::Relaxed) + 10)
                .unwrap();
            // Made outside the lock, so perhaps on both threads: the same value either way.
            let b = *once_unforked(&UNFORKED, || {
                UNFORKED_MADE.fetch_add(1, Ordering::Relaxed);
                20
            });
            (a, b)
        };
        let (one, two) = std::thread::scope(|s| {
            let one = s.spawn(get);
            let two = s.spawn(get);
            (one.join().unwrap(), two.join().unwrap())
        });
        assert_eq!(one, (10, 20));
        assert_eq!(two, (10, 20));
        assert_eq!(MADE.load(Ordering::Relaxed), 1);
        assert!((1..=2).contains(&UNFORKED_MADE.load(Ordering::Relaxed)));
    }

    /// As in a child forked while its parent made the value: another generation began it. Every
    /// use goes without it and makes nothing, and none waits for the fork lock, held here
    /// meanwhile.
    #[test]
    fn a_once_another_generation_began_is_refused_without_the_lock() {
        static INHERITED: ForkOnce<u32> = ForkOnce::new();
        INHERITED
            .began
            .store(fork_gen().wrapping_add(1), Ordering::Relaxed);
        let held = REGISTRY.lock();
        let done = AtomicU32::new(0);
        std::thread::scope(|s| {
            for _ in 0..2 {
                s.spawn(|| {
                    assert!(INHERITED.get_or_init(|| unreachable!()).is_none());
                    done.fetch_add(1, Ordering::Relaxed);
                });
            }
            let until = Instant::now() + Duration::from_secs(10);
            while done.load(Ordering::Relaxed) < 2 && Instant::now() < until {
                std::thread::yield_now();
            }
            let under_the_lock = done.load(Ordering::Relaxed);
            drop(held);
            assert_eq!(under_the_lock, 2, "a use waited for the fork lock");
        });
        assert!(INHERITED.get().is_none());
    }
}
