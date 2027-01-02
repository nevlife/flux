//! The process's arena: one shm file a frame's fields can live in past its slot.
//!
//! A frame names arena bytes by position, never by pointer, so a subscriber maps the file wherever
//! it lands and a Python reader reads it as it reads a slot. A position's top byte says where its
//! low 56 bits count from: 0 the frame's first byte, `HEAP_POS` this arena, `GPU_POS` the GPU
//! arena (`gpu::arena`). The slot header lists the blocks a frame owns (`FrameBlocks`), and the
//! control header names the arenas.
//! The publisher frees what a frame owns when it claims that frame's slot again, so the slot's
//! reader counts guard the arena bytes too.
//!
//! On unless `FLUX_ARENA_BYTES` is 0, and made by the first frame that needs it or the first
//! publisher that asks for a memory policy. The file is sized at once but its pages are reserved
//! as the blocks reach them. Allocation takes no heap memory of its own, so a malloc hook
//! (`flux_heaphook`) can route a thread's allocations here.

#![allow(
    clippy::disallowed_types,
    reason = "the memory policy bits, Relaxed only"
)]

use std::ffi::{CStr, c_void};
use std::io;
use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, Weak};

use crate::discovery::name_still_bound;
use crate::error::{Error, Result};
use crate::gpu::MappingRegistration;
use crate::layout::{ARENA_NAME_BYTES as NAME_BYTES, BlockRef, FrameBlocks, LAYOUT_VERSION};
use crate::qos::MemoryPolicy;
use crate::sys::{self, LiveFd, PiMutex};

mod heap;

pub(crate) use heap::Heap;

pub const HEAP_POS: u64 = 1 << 56;
pub const GPU_POS: u64 = 2 << 56;
pub const MAX_ARENA_BYTES: usize = 16 << 30;
/// The GPU arena reserves this much address space; chunks are mapped into it as blocks need them.
pub const MAX_GPU_ARENA_BYTES: usize = MAX_ARENA_BYTES;
/// One entry of a block list: a `BlockRef`.
pub const BLOCK_BYTES: usize = size_of::<BlockRef>();
/// The creator holds a read lock on it while it lives; the sweep unlinks a file nobody holds.
pub(crate) const LOCK_BYTE: i64 = 0;
/// Pages are reserved this far at a time, ahead of the highest block, so a full `/dev/shm` fails
/// an allocation instead of raising SIGBUS on the first store into a page it cannot back.
const COMMIT_STEP: u64 = 4 << 20;

/// `flux.v<layout>.arena-<16 hex>`: a key cannot hold '-', so no channel name is one.
fn prefix() -> &'static str {
    static PREFIX: OnceLock<String> = OnceLock::new();
    sys::once_unforked(&PREFIX, || format!("flux.v{LAYOUT_VERSION}.arena-"))
}

pub(crate) fn is_arena_entry(entry: &str) -> bool {
    entry
        .strip_prefix(prefix())
        .is_some_and(|id| id.len() == 16 && id.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// Reserves the file's pages for `[from, to)` and applies the publishers' policy to them.
fn commit_file(fd: RawFd, base: NonNull<u8>, from: u64, to: u64) -> io::Result<()> {
    #[allow(clippy::cast_possible_truncation)]
    let (from, len) = (from as usize, (to - from) as usize);
    sys::allocate_range(fd, from, len)?;
    // SAFETY: from < to <= the mapping's size.
    policy_apply(unsafe { base.add(from) }, len, policy())
}

// The union of what publishers asked for and were granted, never undone once granted, as a
// segment mapping's is.
const PRECOMMIT: u8 = 1;
const LOCK: u8 = 2;
static POLICY: AtomicU8 = AtomicU8::new(0);

fn policy() -> u8 {
    POLICY.load(Ordering::Relaxed)
}

const MADV_POPULATE_WRITE: libc::c_int = 23;

#[cfg(test)]
thread_local! {
    /// Runs once on this thread after its next reservation ahead failed, before the pages are
    /// given back.
    static AHEAD_FAILED: std::cell::Cell<Option<Box<dyn FnOnce()>>> =
        const { std::cell::Cell::new(None) };
}

fn policy_apply(p: NonNull<u8>, len: usize, policy: u8) -> io::Result<()> {
    let failed = if policy & LOCK != 0 {
        // SAFETY: the caller passes a range inside the mapping.
        unsafe { libc::mlock(p.as_ptr().cast(), len) != 0 }
    } else if policy & PRECOMMIT != 0 {
        // SAFETY: as above.
        unsafe { libc::madvise(p.as_ptr().cast(), len, MADV_POPULATE_WRITE) != 0 }
    } else {
        false
    };
    if failed {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// A publisher's `MemoryPolicy`, for the arena pages its frames may use: the ones reserved so far
/// now, later ones as they come. It makes the arena, without the policy, so the first pages are
/// asked for here: a refusal is this publisher's error and leaves the others an arena.
pub(crate) fn request(mem: MemoryPolicy) -> Result<()> {
    let bits = if mem.lock { LOCK } else { 0 } | if mem.precommit { PRECOMMIT } else { 0 };
    if bits == 0 {
        return Ok(());
    }
    let Some(a) = arena() else {
        return Ok(());
    };
    // Under the heap's lock from here: no other request, and no block reaching for new pages,
    // sees a bit that is not granted yet.
    let h = a.heap.lock();
    let old = POLICY.fetch_or(bits, Ordering::Relaxed);
    if old | bits == old {
        return Ok(());
    }
    #[allow(clippy::cast_possible_truncation)]
    let committed = h.committed as usize;
    let Err(e) = policy_apply(a.base, committed, old | bits) else {
        return Ok(());
    };
    // Not granted: the next request asks again, and new pages are not held to it.
    POLICY.fetch_and(!(bits & !old), Ordering::Relaxed);
    if old & LOCK == 0 {
        // SAFETY: the committed pages are inside the mapping. What a refused mlock left locked is
        // let go; none was locked before.
        unsafe { libc::munlock(a.base.as_ptr().cast(), committed) };
    }
    // The error's text is allocated, which under the malloc hook may take this lock again.
    drop(h);
    let what = if mem.lock {
        "mlock of the arena (RLIMIT_MEMLOCK; a publisher with alloc slot needs no arena)"
    } else {
        "madvise of the arena"
    };
    Err(Error::io(what, &a.name, e))
}

/// Why `Arena::alloc` gave no block.
#[derive(Debug)]
pub enum Refusal {
    /// The alignment is not a power of two.
    Align(usize),
    /// No free range that large is left in the arena's `size` bytes (`FLUX_ARENA_BYTES`).
    Full { size: usize },
    /// The pages of `[from, to)` could not be reserved; ENOSPC when `/dev/shm` is full. `free`
    /// is what `/dev/shm` had then, free and total bytes.
    Reserve {
        from: u64,
        to: u64,
        error: io::Error,
        free: Option<(u64, u64)>,
    },
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Refusal::Align(align) => write!(f, "the alignment {align} is not a power of two"),
            Refusal::Full { size } => write!(
                f,
                "no free range that large is left in its {size} bytes (FLUX_ARENA_BYTES)"
            ),
            Refusal::Reserve {
                from,
                to,
                error,
                free,
            } => {
                write!(
                    f,
                    "reserving {} more bytes of /dev/shm (arena offset {from}) failed: {error}",
                    to - from
                )?;
                match free {
                    Some((free, total)) => {
                        write!(f, "; /dev/shm has {free} of {total} bytes free")
                    }
                    None => Ok(()),
                }
            }
        }
    }
}

/// Free and total bytes of the file system `fd` is on.
fn shm_free(fd: RawFd) -> Option<(u64, u64)> {
    // SAFETY: statvfs is plain data; all zeros is a valid value.
    let mut st: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: plain syscall into a local.
    if unsafe { libc::fstatvfs(fd, &raw mut st) } != 0 {
        return None;
    }
    let unit = st.f_frsize;
    Some((st.f_bavail * unit, st.f_blocks * unit))
}

/// The publisher side: this process's arena, read-write.
pub struct Arena {
    name: String,
    base: NonNull<u8>,
    size: usize,
    heap: PiMutex<Heap>,
    live: LiveFd,
    born: u32,
    /// How far `flux-filler` is asked to make pages usable ahead of the blocks (`ahead`).
    ahead: AtomicU64,
}

// SAFETY: the mapping is fixed for the process's life and the heap is behind its lock.
unsafe impl Sync for Arena {}
// SAFETY: as above.
unsafe impl Send for Arena {}

static ARENA: sys::ForkOnce<Option<Arena>> = sys::ForkOnce::new();

/// The arena size `FLUX_ARENA_BYTES` asks for in bytes, `MAX_ARENA_BYTES` when unset; None for
/// 0. A value that is not a number is refused with a message, as unset; one past the maximum is
/// cut to it.
pub fn configured() -> Option<usize> {
    static SIZE: OnceLock<Option<usize>> = OnceLock::new();
    *sys::once_unforked(&SIZE, || {
        sized(std::env::var("FLUX_ARENA_BYTES").ok().as_deref())
    })
}

fn sized(var: Option<&str>) -> Option<usize> {
    let bytes = match var.map(|v| (v, v.trim().parse::<usize>())) {
        None => MAX_ARENA_BYTES,
        Some((_, Ok(n))) => {
            if n > MAX_ARENA_BYTES {
                eprintln!(
                    "flux: FLUX_ARENA_BYTES={n} is past the most, {MAX_ARENA_BYTES}; using that"
                );
            }
            n
        }
        Some((v, Err(_))) => {
            eprintln!(
                "flux: FLUX_ARENA_BYTES={v:?} is not a number of bytes; the arena keeps its \
                 default, {MAX_ARENA_BYTES}"
            );
            MAX_ARENA_BYTES
        }
    };
    Some(bytes.min(MAX_ARENA_BYTES) & !4095).filter(|&n| n > 0)
}

/// The process's arena, made on first use. None when it is off or could not be made, and in a
/// forked child, whose copy of the allocator state would race its parent's: also one forked while
/// its parent made it.
pub fn arena() -> Option<&'static Arena> {
    configured()?;
    let a = ARENA.get_or_init(Arena::create)?.as_ref()?;
    attach_hook();
    (a.born == sys::fork_gen()).then_some(a)
}

/// The arena if one was made, without making it.
pub fn existing() -> Option<&'static Arena> {
    ARENA.get()?.as_ref().filter(|a| a.born == sys::fork_gen())
}

impl Arena {
    fn create() -> Option<Arena> {
        #[cfg(test)]
        sys::in_start();
        let size = configured()?;
        let a = Arena::open(size)
            .inspect_err(|e| {
                eprintln!("flux: no arena, so frames larger than their slot are refused: {e}");
            })
            .ok()?;
        // Before the first block: `alloc` asks only a filler that runs, as it may run inside the
        // allocator or under its caller's locks.
        crate::channel::start_filler();
        Some(a)
    }

    fn open(size: usize) -> io::Result<Arena> {
        sys::watch_fork();
        for _ in 0..8 {
            let name = format!("/{}{:016x}", prefix(), random());
            let live = match LiveFd::open(|| {
                sys::shm_open(&name, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR)
            }) {
                Ok(live) => live,
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(e),
            };
            let raw = live.raw();
            // A sweeper may unlink a fresh file before it is locked.
            if !sys::lock_read(raw, LOCK_BYTE) || !name_still_bound(&name, raw) {
                continue;
            }
            let fail = |e: io::Error| {
                sys::shm_unlink(&name);
                e
            };
            let len = libc::off_t::try_from(size).map_err(|_| io::ErrorKind::InvalidInput)?;
            // SAFETY: plain syscall on a descriptor we hold.
            if unsafe { libc::ftruncate(raw, len) } != 0 {
                return Err(fail(io::Error::last_os_error()));
            }
            let base = sys::map_shared(raw, size).map_err(&fail)?;
            let heap = match Heap::new(
                base,
                size as u64,
                COMMIT_STEP,
                Some(&mut |from, to| commit_file(raw, base, from, to)),
            ) {
                Ok(h) => h,
                Err(e) => {
                    // SAFETY: mapped above with size; nothing points into it yet.
                    unsafe { sys::munmap(base, size) };
                    return Err(fail(e));
                }
            };
            // SAFETY: registers a plain function.
            let registered = unsafe { libc::atexit(unlink_at_exit) } == 0;
            // It fails only for want of memory, and then the sweep unlinks the file after exit.
            let _ = registered;
            return Ok(Arena {
                name,
                base,
                size,
                heap: PiMutex::new(heap),
                live,
                born: sys::fork_gen(),
                ahead: AtomicU64::new(0),
            });
        }
        Err(io::Error::other("no free arena name"))
    }

    pub fn alloc(&self, bytes: usize, align: usize) -> std::result::Result<u64, Refusal> {
        if !align.is_power_of_two() {
            return Err(Refusal::Align(align));
        }
        let (fd, base) = (self.live.raw(), self.base);
        let mut failed = None;
        let mut h = self.heap.lock();
        let Some(off) = h.alloc(bytes as u64, align as u64, &mut |from, to| {
            commit_file(fd, base, from, to).map_err(|e| {
                let kind = e.kind();
                failed = Some((from, to, e));
                io::Error::from(kind)
            })
        }) else {
            drop(h);
            return Err(match failed {
                Some((from, to, error)) => Refusal::Reserve {
                    from,
                    to,
                    error,
                    free: shm_free(fd),
                },
                None => Refusal::Full { size: self.size },
            });
        };
        // Another block of this size past this one would make pages usable on the caller's
        // thread: fallocate, then a fault per page on the first store. Ask the filler to make
        // them usable now, off this thread.
        let want = (off + 2 * bytes as u64).min(self.size as u64);
        let short = want > h.committed;
        drop(h);
        if short && self.ahead.fetch_max(want, Ordering::Relaxed) < want {
            crate::channel::arena_ahead();
        }
        Ok(off)
    }

    /// Makes the pages up to what `alloc` asked for usable and maps them into this process, so
    /// the blocks that reach them neither fallocate nor fault. Run by `flux-filler`. The file
    /// calls run outside the heap's lock: they touch only pages no block has reached, and an
    /// allocation that reaches them meanwhile makes the same pages usable itself. A reservation
    /// that fails is given back, under the lock a step at a time.
    pub(crate) fn make_ahead(&self) {
        let want = self.ahead.load(Ordering::Relaxed);
        let (from, step) = {
            let h = self.heap.lock();
            (h.committed, h.step())
        };
        if want <= from {
            return;
        }
        let to = (want.div_ceil(step) * step).min(self.size as u64);
        let (fd, base) = (self.live.raw(), self.base);
        if commit_file(fd, base, from, to).is_err() {
            self.give_back(from, to);
            return;
        }
        #[allow(clippy::cast_possible_truncation)]
        let (at, len) = (from as usize, (to - from) as usize);
        // SAFETY: from is inside the mapping.
        let p = unsafe { base.add(at) };
        // SAFETY: [from, to) is inside the mapping. A kernel without MADV_POPULATE_WRITE (before
        // 5.14) refuses it, and the pages then fault on first store as before.
        unsafe { libc::madvise(p.as_ptr().cast(), len, MADV_POPULATE_WRITE) };
        self.heap.lock().extend(to);
    }

    /// Gives back the pages of `[from, to)` that no allocation was told of, after a reservation
    /// ahead that failed: they would hold /dev/shm from every other channel. From the top, a
    /// step under the lock at a time, as far down as `committed` then is: under the lock no
    /// block is reaching for new pages, and what one reached before lies below it.
    fn give_back(&self, from: u64, to: u64) {
        #[cfg(test)]
        if let Some(f) = AHEAD_FAILED.take() {
            f();
        }
        let (fd, base) = (self.live.raw(), self.base);
        let mut end = to;
        while end > from {
            let h = self.heap.lock();
            let start = end.saturating_sub(h.step()).max(h.committed).max(from);
            if start >= end {
                return;
            }
            #[allow(clippy::cast_possible_truncation)]
            let (at, len) = (start as usize, (end - start) as usize);
            // SAFETY: start is inside the mapping.
            let p = unsafe { base.add(at) };
            // SAFETY: [start, end) is inside the mapping. Pages a lock policy locked before the
            // reservation failed stay counted as locked unless they are unlocked first.
            unsafe { libc::munlock(p.as_ptr().cast(), len) };
            sys::release_range(fd, at, len);
            end = start;
        }
    }

    pub fn free(&self, off: u64) {
        self.heap.lock().free(off);
    }

    pub fn ptr(&self, off: u64) -> *mut u8 {
        #[allow(clippy::cast_possible_truncation)]
        // SAFETY: offsets handed out are inside the mapping.
        unsafe {
            self.base.as_ptr().add(off as usize)
        }
    }

    /// The arena offset of `bytes` at `p`, if they are all inside the arena.
    pub fn offset_of(&self, p: *const u8, bytes: usize) -> Option<u64> {
        let off = (p as usize).checked_sub(self.base.as_ptr() as usize)?;
        (off <= self.size && bytes <= self.size - off).then_some(off as u64)
    }

    pub fn base(&self) -> *mut u8 {
        self.base.as_ptr()
    }

    pub fn size(&self) -> usize {
        self.size
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// The name as a control header carries it.
    pub(crate) fn key(&self) -> [u8; NAME_BYTES] {
        let mut key = [0u8; NAME_BYTES];
        let n = self.name.len().min(NAME_BYTES - 1);
        key[..n].copy_from_slice(&self.name.as_bytes()[..n]);
        key
    }
}

/// A frame's block list as its header gives it: in the header, or in `heap`, the host arena.
pub fn blocks<'a>(b: &'a FrameBlocks, heap: Option<&'a [u8]>) -> Option<&'a [u8]> {
    let len = BLOCK_BYTES.checked_mul(b.count as usize)?;
    if b.list_pos == 0 {
        let list = (&raw const b.list).cast::<u8>();
        // SAFETY: `list` is plain integers without padding, and the slice borrows `b`.
        let list = unsafe { std::slice::from_raw_parts(list, size_of_val(&b.list)) };
        return list.get(..len);
    }
    if b.list_pos >= GPU_POS {
        return None;
    }
    let at = usize::try_from(b.list_pos.checked_sub(HEAP_POS)?).ok()?;
    heap?.get(at..at.checked_add(len)?)
}

/// The entries of a block `list` whose positions are in `from..to`, as (position, length); None in
/// place of one that runs past `size` bytes from `from`. Each is read once and checked as it is
/// read: a list in the arena is memory another process can still write.
pub fn entries_in(
    list: &[u8],
    from: u64,
    to: u64,
    size: usize,
) -> impl Iterator<Item = Option<(u64, u64)>> + '_ {
    let u64_at = |b: &[u8]| u64::from_ne_bytes(b.try_into().unwrap_or_default());
    let size = size as u64;
    list.as_chunks::<BLOCK_BYTES>()
        .0
        .iter()
        .map(move |e| (u64_at(&e[..8]), u64_at(&e[8..])))
        .filter(move |&(off, _)| (from..to).contains(&off))
        .map(move |(off, len)| (len <= size && off - from <= size - len).then_some((off, len)))
}

/// A clean exit leaves no file. Subscribers keep their mappings; a crash leaves it to the sweep.
extern "C" fn unlink_at_exit() {
    if let Some(a) = existing().filter(|a| a.live.owned_here()) {
        sys::shm_unlink(&a.name);
    }
}

pub(crate) fn random() -> u64 {
    let mut b = [0u8; 8];
    // SAFETY: b is a valid buffer of its length.
    let n = unsafe { libc::getrandom(b.as_mut_ptr().cast(), b.len(), 0) };
    if n == 8 {
        u64::from_ne_bytes(b)
    } else {
        sys::monotonic_ns()
    }
}

/// A subscriber's read-only mapping of a publisher's arena. It goes when the last holder does:
/// a channel that read through it, a binding's reader.
pub struct ArenaMap {
    name: [u8; NAME_BYTES],
    base: NonNull<u8>,
    size: usize,
    /// The file, which a registration with a GPU maps again.
    fd: OwnedFd,
    /// Its registration with the device of the first subscriber that reads it in place.
    gpu: OnceLock<MappingRegistration>,
}

// SAFETY: a read-only mapping, fixed while it lives.
unsafe impl Send for ArenaMap {}
// SAFETY: as above.
unsafe impl Sync for ArenaMap {}

impl ArenaMap {
    pub fn bytes(&self) -> &[u8] {
        // SAFETY: mapped with size and unmapped only on drop.
        unsafe { std::slice::from_raw_parts(self.base.as_ptr(), self.size) }
    }

    /// The device address of the mapping's start with its first `bytes` registered with
    /// `device`; 0 when they could not be, and for a device other than the first one asked.
    pub(crate) fn device_reach(&self, bytes: usize, device: i32) -> u64 {
        let r = self
            .gpu
            .get_or_init(|| MappingRegistration::new(self.size, device));
        if r.device() != device {
            return 0;
        }
        r.reach(self.fd.as_raw_fd(), bytes)
    }
}

impl Drop for ArenaMap {
    fn drop(&mut self) {
        // SAFETY: mapped in map_for with size; no slice outlives self.
        unsafe { sys::munmap(self.base, self.size) };
    }
}

/// Shared by every holder in the process, as segment mappings are.
static MAPS: PiMutex<Vec<Weak<ArenaMap>>> = PiMutex::new(Vec::new());

/// The arena a control header names, mapped read-only. None for a name that is not an arena of
/// this layout this user owns.
pub fn map_for(key: &[u8; NAME_BYTES]) -> Option<Arc<ArenaMap>> {
    let key = *key;
    let name = CStr::from_bytes_until_nul(&key).ok()?.to_str().ok()?;
    if !is_arena_entry(name.strip_prefix('/')?) {
        return None;
    }
    let mut maps = MAPS.lock();
    maps.retain(|w| w.strong_count() > 0);
    if let Some(m) = maps
        .iter()
        .filter_map(Weak::upgrade)
        .find(|m| m.name == key)
    {
        return Some(m);
    }
    let fd = sys::shm_open(name, libc::O_RDONLY).ok()?;
    let st = sys::fstat(fd.as_raw_fd()).ok()?;
    if !st.ours() || st.size == 0 || st.size > MAX_ARENA_BYTES {
        return None;
    }
    let base = sys::map_readonly(fd.as_raw_fd(), st.size).ok()?;
    let m = Arc::new(ArenaMap {
        name: key,
        base,
        size: st.size,
        fd,
        gpu: OnceLock::new(),
    });
    maps.push(Arc::downgrade(&m));
    Some(m)
}

// The malloc hook, when `libflux_heaphook.so` is preloaded. It owns the per-thread scope count;
// this side hands it the allocator.
type AttachFn = unsafe extern "C" fn(
    unsafe extern "C" fn(usize, usize) -> *mut c_void,
    unsafe extern "C" fn(*mut c_void),
    unsafe extern "C" fn(*mut c_void) -> usize,
    *mut c_void,
    usize,
);
type ScopeFn = unsafe extern "C" fn();

fn hook_symbol(name: &CStr) -> Option<*mut c_void> {
    // SAFETY: dlsym with a valid C string.
    let p = unsafe { libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr()) };
    (!p.is_null()).then_some(p)
}

fn attach_hook() {
    static ATTACHED: sys::ForkOnce<()> = sys::ForkOnce::new();
    ATTACHED.get_or_init(|| {
        let (Some(a), Some(sym)) = (existing(), hook_symbol(c"flux_heaphook_attach")) else {
            return;
        };
        // SAFETY: the hook exports this symbol with this signature.
        let attach: AttachFn = unsafe { std::mem::transmute(sym) };
        // SAFETY: the functions and range stay valid for the process.
        unsafe {
            attach(
                hook_alloc,
                hook_free,
                hook_usable,
                a.base().cast(),
                a.size(),
            );
        };
    });
}

unsafe extern "C" fn hook_alloc(bytes: usize, align: usize) -> *mut c_void {
    existing()
        .and_then(|a| a.alloc(bytes, align).ok().map(|off| a.ptr(off).cast()))
        .unwrap_or(std::ptr::null_mut())
}

unsafe extern "C" fn hook_free(p: *mut c_void) {
    if let Some(a) = existing()
        && let Some(off) = a.offset_of(p.cast(), 0)
    {
        a.free(off);
    }
}

unsafe extern "C" fn hook_usable(p: *mut c_void) -> usize {
    let Some(a) = existing() else {
        return 0;
    };
    #[allow(clippy::cast_possible_truncation)]
    a.offset_of(p.cast(), 0)
        .map_or(0, |off| a.heap.lock().usable(off) as usize)
}

/// Opens a scope on this thread: its allocations go to the arena until `scope_leave`. False when
/// the hook is not loaded or there is no arena.
pub fn scope_enter() -> bool {
    static ENTER: OnceLock<Option<usize>> = OnceLock::new();
    if arena().is_none() {
        return false;
    }
    let Some(f) = *sys::once_unforked(&ENTER, || {
        hook_symbol(c"flux_heaphook_enter").map(|p| p as usize)
    }) else {
        return false;
    };
    // SAFETY: the hook exports this symbol with this signature.
    let enter = unsafe { std::mem::transmute::<usize, ScopeFn>(f) };
    // SAFETY: no preconditions.
    unsafe { enter() };
    true
}

pub fn scope_leave() {
    static LEAVE: OnceLock<Option<usize>> = OnceLock::new();
    if let Some(f) = *sys::once_unforked(&LEAVE, || {
        hook_symbol(c"flux_heaphook_leave").map(|p| p as usize)
    }) {
        // SAFETY: the hook exports this symbol with this signature.
        let leave = unsafe { std::mem::transmute::<usize, ScopeFn>(f) };
        // SAFETY: no preconditions.
        unsafe { leave() };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A value that is not a number keeps the default instead of turning the arena off.
    #[test]
    fn the_arena_size_refuses_a_value_that_is_not_a_number() {
        assert_eq!(sized(None), Some(MAX_ARENA_BYTES));
        assert_eq!(sized(Some("16G")), Some(MAX_ARENA_BYTES));
        assert_eq!(sized(Some("0")), None);
        assert_eq!(sized(Some("8192")), Some(8192));
        assert_eq!(sized(Some(" 4100 ")), Some(4096));
        assert_eq!(
            sized(Some(&(MAX_ARENA_BYTES * 2).to_string())),
            Some(MAX_ARENA_BYTES)
        );
    }

    /// A block that leaves no room for another of its size has the filler make the pages of one
    /// more usable, so the next frame of that size neither fallocates nor faults.
    #[test]
    fn the_filler_makes_the_pages_of_one_more_block_usable() {
        let a = arena().expect("arena");
        let bytes = 6 << 20;
        let off = a.alloc(bytes, 16).unwrap();
        let want = (off + 2 * bytes as u64).min(a.size as u64);
        assert!(crate::channel::soon(|| a.heap.lock().committed >= want));
        let next = a.alloc(bytes, 16).unwrap();
        assert!(next + bytes as u64 <= a.heap.lock().committed);
        a.free(next);
        a.free(off);
    }

    /// Pages the filler reserved for a block whose pages could not all be had are given back:
    /// no allocation was told of them, and they would hold /dev/shm from every other channel.
    #[test]
    fn the_filler_gives_back_the_pages_of_a_reservation_that_failed() {
        use std::os::unix::fs::MetadataExt;
        let step = usize::try_from(COMMIT_STEP).unwrap();
        let a = Arena::open(16 * step).unwrap();
        let blocks = || {
            std::fs::metadata(format!("/dev/shm{}", a.name))
                .unwrap()
                .blocks()
        };
        let (committed, before) = (a.heap.lock().committed, blocks());
        let want = committed + 3 * COMMIT_STEP;
        a.ahead.store(want, Ordering::Relaxed);
        sys::ALLOCATE_STEPS.set(Some(2));
        a.make_ahead();
        assert_eq!((a.heap.lock().committed, blocks()), (committed, before));
        a.make_ahead();
        let made = a.heap.lock().committed >= want;
        sys::shm_unlink(&a.name);
        assert!(made);
    }

    /// A block that reached into the failed reservation before its pages are given back keeps
    /// them: only what lies past `committed` then goes.
    #[test]
    fn pages_a_block_reached_meanwhile_are_not_given_back() {
        use std::os::unix::fs::MetadataExt;
        let step = usize::try_from(COMMIT_STEP).unwrap();
        let a = std::rc::Rc::new(Arena::open(16 * step).unwrap());
        let committed = a.heap.lock().committed;
        a.ahead
            .store(committed + 3 * COMMIT_STEP, Ordering::Relaxed);
        // 6 MiB of the 12 are reserved when the reservation fails.
        sys::ALLOCATE_STEPS.set(Some(6));
        let block = std::rc::Rc::new(std::cell::Cell::new(0u64));
        let made = std::rc::Rc::clone(&block);
        let reaching = std::rc::Rc::clone(&a);
        AHEAD_FAILED.set(Some(Box::new(move || {
            let off = reaching.alloc(step + step / 2, 16).unwrap();
            // SAFETY: the block is this test's, step + step / 2 bytes inside the arena.
            unsafe { std::ptr::write_bytes(reaching.ptr(off), 0xa5, step + step / 2) };
            made.set(off);
        })));
        a.make_ahead();
        let off = block.get();
        // SAFETY: as above; the block is still allocated.
        let bytes = unsafe { std::slice::from_raw_parts(a.ptr(off), step + step / 2) };
        let whole = bytes.iter().all(|&b| b == 0xa5);
        let reserved = std::fs::metadata(format!("/dev/shm{}", a.name))
            .unwrap()
            .blocks()
            * 512;
        let committed = a.heap.lock().committed;
        a.free(off);
        sys::shm_unlink(&a.name);
        assert!(whole, "the block's pages were given back under it");
        assert_eq!(reserved, committed);
    }

    /// A lock request the kernel refused is not remembered as granted: the next one is refused
    /// too, and a publisher that asked for no lock still gets new pages.
    #[test]
    fn a_lock_request_that_failed_is_not_kept() {
        const TEST: &str = "arena::tests::a_lock_request_that_failed_is_not_kept";
        if !sys::alone(TEST, &[]) {
            return;
        }
        let a = arena().expect("arena");
        if !sys::lock_no_more() {
            eprintln!("skipped: RLIMIT_MEMLOCK does not bind here");
            return;
        }
        let lock = MemoryPolicy {
            lock: true,
            ..MemoryPolicy::default()
        };
        assert!(request(lock).is_err());
        assert!(
            request(lock).is_err(),
            "a refused lock was taken as granted"
        );
        let off = a
            .alloc(2 * usize::try_from(COMMIT_STEP).unwrap(), 16)
            .unwrap();
        a.free(off);
    }

    /// The pages of a block are reserved before it is written; a block whose pages cannot be has
    /// no effect, and the rest of the arena still serves.
    #[test]
    fn a_block_past_the_reserved_pages_is_refused_whole() {
        use std::os::fd::{FromRawFd, OwnedFd};
        let size = usize::try_from(4 * COMMIT_STEP).unwrap();
        // SAFETY: plain syscall.
        let raw = unsafe { libc::memfd_create(c"arena_test".as_ptr(), 0) };
        assert!(raw >= 0);
        // SAFETY: a fresh descriptor, owned here.
        let fd = unsafe { OwnedFd::from_raw_fd(raw) };
        let len = libc::off_t::try_from(size).unwrap();
        // SAFETY: plain syscall on a descriptor we hold.
        assert_eq!(unsafe { libc::ftruncate(fd.as_raw_fd(), len) }, 0);
        let base = sys::map_shared(fd.as_raw_fd(), size).unwrap();
        let raw = fd.as_raw_fd();
        let mut grow = |from, to| commit_file(raw, base, from, to);
        let mut h = Heap::new(base, size as u64, COMMIT_STEP, Some(&mut grow)).unwrap();
        assert_eq!(h.committed, COMMIT_STEP);
        let a = h.alloc(COMMIT_STEP + 1, 16, &mut grow).unwrap();
        assert_eq!(h.committed, 2 * COMMIT_STEP);
        // A descriptor that cannot reserve: every later reservation fails.
        let mut broken = |from, to| commit_file(-1, base, from, to);
        assert!(h.alloc(2 * COMMIT_STEP, 16, &mut broken).is_none());
        assert_eq!(h.committed, 2 * COMMIT_STEP);
        let b = h.alloc(1000, 16, &mut broken).unwrap();
        h.free(a);
        h.free(b);
        assert_eq!(h.lists_in_use(), 1);
        // SAFETY: mapped above; nothing points into it any more.
        unsafe { sys::munmap(base, size) };
    }

    /// A reservation /dev/shm has no room for names the error, the mount, the bytes it wanted
    /// and what was free.
    #[test]
    fn a_refused_reservation_names_the_mount_and_the_bytes() {
        let r = Refusal::Reserve {
            from: 8 * COMMIT_STEP,
            to: 9 * COMMIT_STEP,
            error: io::Error::from_raw_os_error(libc::ENOSPC),
            free: Some((4096, 64 << 20)),
        };
        let s = r.to_string();
        for want in [
            "reserving 4194304 more bytes of /dev/shm (arena offset 33554432)",
            "No space left on device (os error 28)",
            "/dev/shm has 4096 of 67108864 bytes free",
        ] {
            assert!(s.contains(want), "{s}");
        }
    }

    /// An arena past 1 GiB: a block there has a descriptor offset, and a list there is found and
    /// read back as positions. The memory is sparse, so only the touched pages are used.
    #[test]
    fn a_block_and_a_list_past_one_gib_are_named_and_found() {
        use std::os::fd::{FromRawFd, OwnedFd};
        let size = 2usize << 30;
        // SAFETY: plain syscall.
        let raw = unsafe { libc::memfd_create(c"arena_far".as_ptr(), 0) };
        assert!(raw >= 0);
        // SAFETY: a fresh descriptor, owned here.
        let fd = unsafe { OwnedFd::from_raw_fd(raw) };
        let len = libc::off_t::try_from(size).unwrap();
        // SAFETY: plain syscall on a descriptor we hold.
        assert_eq!(unsafe { libc::ftruncate(fd.as_raw_fd(), len) }, 0);
        let base = sys::map_shared(fd.as_raw_fd(), size).unwrap();
        let mut grow = |_, _| Ok(());
        let mut h = Heap::new(base, size as u64, COMMIT_STEP, Some(&mut grow)).unwrap();
        let big = h.alloc(3 << 29, 16, &mut grow).unwrap();
        let far = h.alloc(13 * 16, 16, &mut grow).unwrap();
        assert!(far > 1 << 30, "{far:#x}");
        // A list of 13 entries, more than a header holds, in the arena at `far`.
        let far_at = usize::try_from(far).unwrap();
        // SAFETY: far has room for 13 entries in the mapping, on a 16-byte boundary.
        let entries: *mut BlockRef = unsafe { base.as_ptr().add(far_at) }.cast();
        for i in 0..13 {
            let e = BlockRef {
                pos: HEAP_POS + far,
                len: i as u64,
            };
            // SAFETY: as above; nothing else writes there.
            let to = unsafe { entries.add(i) };
            // SAFETY: as above.
            unsafe { to.write(e) };
        }
        let mut b = FrameBlocks {
            count: 13,
            list_pos: HEAP_POS + far,
            ..FrameBlocks::default()
        };
        // SAFETY: mapped above with size; read only below.
        let heap = unsafe { std::slice::from_raw_parts(base.as_ptr(), size) };
        let list = blocks(&b, Some(heap)).expect("the list past 1 GiB");
        let got: Vec<_> = entries_in(list, HEAP_POS, GPU_POS, size)
            .flatten()
            .collect();
        assert!(got.iter().copied().eq((0..13).map(|n| (HEAP_POS + far, n))));
        let none = entries_in(list, HEAP_POS, GPU_POS, far_at + 11).collect::<Vec<_>>();
        assert_eq!(none[11], Some((HEAP_POS + far, 11)));
        assert_eq!(none[12], None, "one byte past the arena");
        assert!(blocks(&b, None).is_none(), "an arena not mapped");
        b.list_pos = HEAP_POS + size as u64 - 64;
        assert!(blocks(&b, Some(heap)).is_none(), "past the arena");
        b.list_pos = GPU_POS;
        assert!(blocks(&b, Some(heap)).is_none(), "in the GPU arena");
        b.list_pos = 0;
        assert!(blocks(&b, Some(heap)).is_none(), "past the header's list");
        h.free(far);
        h.free(big);
        // SAFETY: mapped above; nothing points into it any more.
        unsafe { sys::munmap(base, size) };
    }

    fn key(name: &str) -> [u8; NAME_BYTES] {
        let mut k = [0u8; NAME_BYTES];
        k[..name.len()].copy_from_slice(name.as_bytes());
        k
    }

    #[test]
    fn only_a_name_with_the_arena_prefix_is_mapped() {
        assert!(map_for(&key("/etc/passwd")).is_none());
        assert!(map_for(&key("")).is_none());
        assert!(map_for(&[b'/'; NAME_BYTES]).is_none(), "no NUL");
    }

    /// Liveness by lock, not by pid: a pid can be another namespace's, or reused.
    #[test]
    fn the_sweep_unlinks_an_arena_nobody_holds_and_keeps_a_held_one() {
        let exists = |n: &str| std::path::Path::new(&format!("/dev/shm{n}")).exists();
        let dead = format!("/{}{:016x}", prefix(), random());
        drop(sys::shm_open(&dead, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR).unwrap());
        let held = format!("/{}{:016x}", prefix(), random());
        let live =
            LiveFd::open(|| sys::shm_open(&held, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR))
                .unwrap();
        assert!(sys::lock_read(live.raw(), LOCK_BYTE));
        crate::discovery::sweep_dead();
        assert!(!exists(&dead));
        assert!(exists(&held));
        sys::shm_unlink(&held);
    }

    #[test]
    fn arena_names_are_not_channel_names() {
        let n = format!("{}{:016x}", prefix(), 0xabc);
        assert!(is_arena_entry(&n));
        assert!(!crate::discovery::is_signpost_entry(&n));
        assert!(crate::manifest::parse_signpost(&n).is_none());
        assert!(!is_arena_entry(&format!("{}{:015x}", prefix(), 0xabc)));
    }

    /// An arena file of `size` bytes starting with `first`, held as a live arena holds its own, and
    /// unlinked on drop.
    struct FakeArena {
        name: String,
        _live: LiveFd,
    }

    impl FakeArena {
        fn new(size: u64, first: u8) -> FakeArena {
            use std::os::unix::fs::FileExt;
            loop {
                let name = format!("/{}{:016x}", prefix(), random());
                let live = LiveFd::open(|| {
                    sys::shm_open(&name, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR)
                })
                .unwrap();
                // A sweep may unlink it before it is locked.
                if !sys::lock_read(live.raw(), LOCK_BYTE) || !name_still_bound(&name, live.raw()) {
                    continue;
                }
                let file = std::fs::File::from(sys::reopen(live.raw()).unwrap());
                file.set_len(size).unwrap();
                if size > 0 {
                    file.write_all_at(&[first], 0).unwrap();
                }
                return FakeArena { name, _live: live };
            }
        }

        fn key(&self) -> [u8; NAME_BYTES] {
            key(&self.name)
        }
    }

    impl Drop for FakeArena {
        fn drop(&mut self) {
            sys::shm_unlink(&self.name);
        }
    }

    /// A header gets the mapping of the arena it names, also while another arena is
    /// mapped, and none for an arena file of no bytes or past the largest arena.
    #[test]
    fn a_header_maps_the_arena_it_names_and_no_other() {
        let a = FakeArena::new(4096, 0xA1);
        let b = FakeArena::new(4096, 0xB2);
        let ma = map_for(&a.key()).expect("arena a");
        let mb = map_for(&b.key()).expect("arena b");
        assert_eq!((ma.bytes()[0], mb.bytes()[0]), (0xA1, 0xB2));
        drop((ma, mb));
        let largest = FakeArena::new(MAX_ARENA_BYTES as u64, 0xC3);
        assert_eq!(map_for(&largest.key()).map(|m| m.bytes()[0]), Some(0xC3));
        for size in [0, MAX_ARENA_BYTES as u64 + 4096] {
            let bad = FakeArena::new(size, 0xD4);
            assert!(map_for(&bad.key()).is_none(), "{size} bytes");
        }
    }
}
