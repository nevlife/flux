//! One thread's dispatch loop: one `futex_waitv` over every channel's wake word and a control
//! word, then a pass that serves ready sources by priority, one frame per visit. Without
//! `futex_waitv` a thread per source sleeps on its word and rings the control word.

#![allow(
    clippy::disallowed_types,
    clippy::disallowed_methods,
    reason = "the executor control and aim words; orderings tagged `order:`"
)]

use std::cmp::Reverse;
use std::ffi::c_void;
use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicPtr, AtomicU32, Ordering, fence};
use std::thread::{self, JoinHandle};
use std::{mem, ptr};

use crate::channel::{Channel, ChannelShared, PublisherWatch, Waiter, hold};
use crate::discovery::SignpostMap;
use crate::error::{Error, Result};
use crate::sys;
use crate::trace::{self, event};

/// Default pass budget. A consumer slower than its publisher finds a frame on every take, so the
/// budget is the only thing that ends its pass.
pub const MAX_DRAIN: u32 = 64;
pub const DEFAULT_TICK_NS: i64 = 100_000_000;
/// How long a wait lasts at most while a source has no word that would end it: an attached one,
/// whose publisher may die and come back on another segment, or one without a watch.
const LOOK_NS: i64 = DEFAULT_TICK_NS;
/// How often a source whose watch has seen no publisher yet is asked to attach. Only another
/// layout's publisher could change the answer, which becomes an error and not a frame.
const UNSEEN_LOOK_NS: u64 = 1_000_000_000;
/// How long a binding's executor runs one side, ROS or flux, before the other gets its turn.
pub const DEFAULT_TURN_NS: i64 = 1_000_000;
/// The parker threads, a thread per source, that served a kernel without `futex_waitv`. Closed
/// since 2026-12-19 (user decision): flux needs Linux 5.16. The `parker-fallback` feature reopens
/// them, and with them `DISABLE_FUTEX_WAITV_ENV`.
pub(crate) const PARKER_FALLBACK: bool = cfg!(feature = "parker-fallback");
/// Set, it makes `Executor::new` choose the parker threads a kernel below 5.16 runs: the tests'
/// way onto the fallback on a newer kernel.
const DISABLE_FUTEX_WAITV_ENV: &str = "FLUX_DISABLE_FUTEX_WAITV";
/// Bounds a parker's sleep: a stop landing between its check and its wait is seen this late.
const PARK_NS: i64 = 50_000_000;

pub trait Source: Send {
    /// False while there is nothing to attach to yet. Asked again every pass, and while its watch
    /// has seen no publisher at all, at most once an `UNSEEN_LOOK_NS` (1 s).
    fn attach(&mut self) -> Result<bool>;
    /// Takes at most one frame and runs its callback. True if it did.
    fn deliver_one(&mut self) -> Result<bool>;
    /// None until `attach` succeeds, and again after the source drops an orphaned channel.
    fn channel(&self) -> Option<&Channel>;
    /// While there is no channel: the watch whose publisher would end the wait, armed by the last
    /// attach attempt. Without one, an unattached source is retried once a `LOOK_NS`.
    fn watch(&self) -> Option<&PublisherWatch> {
        None
    }
    /// `CLOCK_MONOTONIC` ns at which `deliver_one` is called even with no frame ready: the wait
    /// ends then, and a time already past asks for a call now. None for no such time.
    fn due(&self) -> Option<u64> {
        None
    }
    /// The endpoint handle trace events name this source by (`flux_trace_endpoint_init`).
    fn endpoint(&self) -> *const c_void {
        ptr::null()
    }
}

/// "Spinning" and "stop" are two flags: arming one shared flag on loop entry would erase a stop
/// that landed before the loop started.
pub(crate) struct Control {
    /// Bumped and woken by every poke. A wait passes the value it last heard, so a poke landing
    /// before the wait ends it at once.
    bell: AtomicU32,
    heard: AtomicU32,
    /// The entry whose parker rang last, for the wake event; `trace::NONE` once read.
    rang: AtomicU32,
    spinning: AtomicBool,
    stop: AtomicBool,
    interrupted: AtomicBool,
}

impl Control {
    pub(crate) fn new() -> Arc<Control> {
        Arc::new(Control {
            bell: AtomicU32::new(0),
            heard: AtomicU32::new(0),
            rang: AtomicU32::new(trace::NONE),
            spinning: AtomicBool::new(false),
            stop: AtomicBool::new(false),
            interrupted: AtomicBool::new(false),
        })
    }

    pub(crate) fn poke(&self) {
        self.bell.fetch_add(1, Ordering::SeqCst); // order: bell
        sys::futex_wake_private(&self.bell);
    }

    pub(crate) fn drain(&self) {
        self.heard
            .store(self.bell.load(Ordering::Acquire), Ordering::Relaxed); // order: bell
    }

    fn waitv(&self) -> sys::Waitv {
        sys::Waitv::private(&self.bell, self.heard.load(Ordering::Relaxed))
    }

    /// Does not count the poke heard.
    fn sleep(&self, timeout_ns: i64) -> sys::Woke {
        sys::futex_wait_private(&self.bell, self.heard.load(Ordering::Relaxed), timeout_ns)
    }

    /// A poke from the parker of `entry`. The bell's increment publishes the store to the `drain`
    /// that reads it.
    fn ring(&self, entry: u32) {
        self.rang.store(entry, Ordering::Relaxed);
        self.poke();
    }

    /// Waits for a poke up to `timeout_ns`, then counts it heard.
    #[cfg(test)]
    pub(crate) fn wait(&self, timeout_ns: i64) {
        self.sleep(timeout_ns);
        self.drain();
    }

    pub(crate) fn stop_requested(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    pub(crate) fn take_interrupt(&self) -> bool {
        self.interrupted.swap(false, Ordering::AcqRel) // order: interrupted
    }

    pub(crate) fn set_spinning(&self, on: bool) {
        self.spinning.store(on, Ordering::Release); // order: spinning
    }

    /// On leaving a loop, so the next one neither starts stopped nor wakes on this one's interrupt.
    pub(crate) fn reset(&self) {
        self.stop.store(false, Ordering::Relaxed);
        self.interrupted.store(false, Ordering::Relaxed);
        self.drain();
    }
}

/// Reaches a loop from other threads, and stays valid after the loop's owner is gone.
#[derive(Clone)]
pub struct ExecutorHandle(Arc<Control>);

impl ExecutorHandle {
    pub(crate) fn new(ctl: Arc<Control>) -> ExecutorHandle {
        ExecutorHandle(ctl)
    }

    /// Held if no loop is running yet, so a stop racing the start of `spin` is not lost.
    pub fn stop(&self) {
        self.0.stop.store(true, Ordering::Relaxed);
        self.0.interrupted.store(true, Ordering::Release); // order: interrupted
        self.0.poke();
    }

    /// Ends the current wait without ending the loop: `spin` runs `on_pass` and goes on. One
    /// interrupt ends at most one wait.
    pub fn interrupt(&self) {
        self.0.interrupted.store(true, Ordering::Release); // order: interrupted
        self.0.poke();
    }

    /// Breaks the wait so a pass runs. With nothing ready, `spin` waits on.
    pub fn wake(&self) {
        self.0.poke();
    }

    pub fn is_spinning(&self) -> bool {
        self.0.spinning.load(Ordering::Acquire) // order: spinning
    }
}

/// Our +1 on the segment's waiter gate and the armed wait live on the block they were placed on.
/// A source can re-attach on its own; removing on its current block would drive that gate negative.
struct Bound {
    sh: Arc<ChannelShared>,
    generation: u32,
    waiter: Waiter,
}

/// A word a parker sleeps on, kept mapped while the parker may touch it.
trait Parked: Send + Sync {
    fn word(&self) -> &AtomicU32;
}

impl Parked for ChannelShared {
    fn word(&self) -> &AtomicU32 {
        self.wake_word()
    }
}

impl Parked for SignpostMap {
    fn word(&self) -> &AtomicU32 {
        self.epoch_word()
    }
}

/// Where a parker sleeps. Only the executor posts, and `generation` is odd while it writes.
struct Aim {
    generation: AtomicU32,
    word: AtomicPtr<AtomicU32>,
    seen: AtomicU32,
    /// The last post the parker read. It touches no word an earlier post replaced.
    taken: AtomicU32,
    stop: AtomicBool,
}

impl Aim {
    fn post(&self, word: *const AtomicU32, seen: u32) -> u32 {
        let g = self.generation.load(Ordering::Relaxed);
        self.generation.store(g.wrapping_add(1), Ordering::Relaxed);
        fence(Ordering::Release); // order: aim
        self.word.store(word.cast_mut(), Ordering::Relaxed);
        self.seen.store(seen, Ordering::Relaxed);
        self.generation.store(g.wrapping_add(2), Ordering::Release); // order: aim
        g.wrapping_add(2)
    }

    fn read(&self) -> (u32, *const AtomicU32, u32) {
        loop {
            let g = self.generation.load(Ordering::Acquire); // order: aim
            let word = self.word.load(Ordering::Relaxed);
            let seen = self.seen.load(Ordering::Relaxed);
            fence(Ordering::Acquire); // order: aim
            if g & 1 == 0 && self.generation.load(Ordering::Relaxed) == g {
                return (g, word, seen);
            }
            std::hint::spin_loop();
        }
    }

    fn park(&self, entry: u32, ctl: &Control) {
        let (mut generation, mut word, mut seen) = self.read();
        // order: aim_stop
        while !self.stop.load(Ordering::Acquire) {
            // order: aim
            if self.generation.load(Ordering::Acquire) != generation {
                (generation, word, seen) = self.read();
                self.taken.store(generation, Ordering::Release); // order: aim_taken
            }
            // SAFETY: the executor keeps the word's owner until `taken` reaches the post after it.
            match unsafe { word.as_ref() } {
                None => {
                    sys::futex_wait_private(&self.generation, generation, PARK_NS);
                }
                Some(w) => {
                    sys::futex_wait(w, seen, PARK_NS);
                    let now = w.load(Ordering::Acquire); // order: wakeup
                    if now != seen {
                        seen = now;
                        ctl.ring(entry);
                    }
                }
            }
        }
    }
}

/// The fallback for one source: a thread sleeping on the word the merged wait would name, which
/// rings the control word each time it moves. Made when the source is added and only re-aimed
/// after: the executor thread is the real-time one, and a thread's start or exit maps or unmaps
/// its stack.
struct Parker {
    aim: Arc<Aim>,
    owner: Option<Arc<dyn Parked>>,
    /// Replaced owners, each with the post that replaced it.
    retired: Vec<(u32, Arc<dyn Parked>)>,
    thread: Option<JoinHandle<()>>,
    born: u32,
}

impl Parker {
    fn spawn(entry: u32, ctl: &Arc<Control>) -> Result<Parker> {
        sys::watch_fork();
        let aim = Arc::new(Aim {
            generation: AtomicU32::new(0),
            word: AtomicPtr::new(ptr::null_mut()),
            seen: AtomicU32::new(0),
            taken: AtomicU32::new(0),
            stop: AtomicBool::new(false),
        });
        let (a, ctl) = (Arc::clone(&aim), Arc::clone(ctl));
        let thread = sys::spawn_helper(
            thread::Builder::new().name("flux-parker".into()),
            move || a.park(entry, &ctl),
        )
        .map_err(|e| Error::io("spawn", "flux-parker", e))?;
        Ok(Parker {
            aim,
            owner: None,
            retired: Vec::new(),
            thread: Some(thread),
            born: sys::fork_gen(),
        })
    }

    /// `seen` is the value the merged wait would pass, so a move since then rings at once.
    fn retarget(&mut self, target: Option<(Arc<dyn Parked>, u32)>) {
        let (word, seen) = target
            .as_ref()
            .map_or((ptr::null(), 0), |(o, s)| (ptr::from_ref(o.word()), *s));
        let posted = self.aim.post(word, seen);
        match mem::replace(&mut self.owner, target.map(|(o, _)| o)) {
            Some(old) => {
                // Other waiters on the word take this as a stray wake.
                sys::futex_wake(old.word());
                self.retired.push((posted, old));
            }
            None => sys::futex_wake_private(&self.aim.generation),
        }
    }

    fn reclaim(&mut self) {
        let taken = self.aim.taken.load(Ordering::Acquire); // order: aim_taken
        while let Some(i) = self
            .retired
            .iter()
            .position(|&(posted, _)| taken.wrapping_sub(posted).cast_signed() >= 0)
        {
            sys::retire(self.retired.swap_remove(i).1);
        }
    }

    fn parks_on(&self, word: &AtomicU32) -> bool {
        self.owner.as_ref().is_some_and(|o| ptr::eq(o.word(), word))
    }
}

impl Drop for Parker {
    fn drop(&mut self) {
        self.aim.stop.store(true, Ordering::Release); // order: aim_stop
        self.retarget(None);
        // A forked child has no copy of the thread to join.
        if let Some(t) = self.thread.take()
            && sys::fork_gen() == self.born
        {
            let _ = t.join();
        }
    }
}

/// The wait the notifier thread makes next, posted after a pass.
struct Post {
    set: Vec<sys::Waitv>,
    /// Keep the words of `set` mapped.
    owners: Vec<Arc<dyn Parked>>,
    timeout_ns: i64,
    fresh: bool,
}

struct Watched {
    /// Bumped under `post` by every post, and by the pass that outdates the one before.
    turn: AtomicU32,
    post: sys::PiMutex<Post>,
    stop: AtomicBool,
    /// The errno of a wait the kernel refused, for the next pass to report; 0 for none.
    failed: AtomicI32,
    fd: OwnedFd,
}

impl Watched {
    /// Waits where `wait_for_work` would, and makes the descriptor readable where it would return.
    fn watch(&self) {
        let (mut set, mut owners) = (Vec::new(), Vec::new());
        loop {
            let mut post = self.post.lock();
            let turn = self.turn.load(Ordering::Relaxed);
            // Read under the lock: the stop is stored before the bump that would end the sleep.
            // order: notifier_stop
            if self.stop.load(Ordering::Acquire) {
                return;
            }
            if !post.fresh {
                drop(post);
                sys::futex_wait_private(&self.turn, turn, -1);
                continue;
            }
            post.fresh = false;
            mem::swap(&mut set, &mut post.set);
            mem::swap(&mut owners, &mut post.owners);
            let timeout_ns = post.timeout_ns;
            drop(post);
            // An error ends the wait as a wake does, and the pass it asks for reports it.
            if let Err(e) = sys::futex_waitv(&set, timeout_ns) {
                self.failed
                    .store(e.raw_os_error().unwrap_or(libc::EIO), Ordering::Relaxed);
            }
            // order: notifier_turn
            if self.turn.load(Ordering::Acquire) == turn {
                sys::eventfd_signal(&self.fd);
            }
            set.clear();
            owners.clear();
        }
    }

    /// Ends the wait of the last post without a signal from it, and takes back a post the thread
    /// has not read. `spare` comes back empty: what it held is let go outside the lock.
    fn outdate(&self, ctl: &Control, spare: &mut Vec<Arc<dyn Parked>>) {
        let mut post = self.post.lock();
        self.turn.fetch_add(1, Ordering::Release); // order: notifier_turn
        post.fresh = false;
        mem::swap(&mut post.owners, spare);
        drop(post);
        spare.drain(..).for_each(sys::retire);
        sys::futex_wake_private(&self.turn);
        ctl.poke();
    }
}

/// The thread behind `Executor::fd`, made by its first call.
struct Notifier {
    watched: Arc<Watched>,
    ctl: Arc<Control>,
    thread: Option<JoinHandle<()>>,
    born: u32,
}

impl Notifier {
    fn spawn(ctl: &Arc<Control>) -> Result<Notifier> {
        sys::watch_fork();
        let watched = Arc::new(Watched {
            turn: AtomicU32::new(0),
            post: sys::PiMutex::new(Post {
                set: Vec::new(),
                owners: Vec::new(),
                timeout_ns: 0,
                fresh: false,
            }),
            stop: AtomicBool::new(false),
            failed: AtomicI32::new(0),
            fd: sys::eventfd().map_err(|e| Error::io("eventfd", "executor", e))?,
        });
        // The control word is in every set, so the thread keeps it too.
        let (w, c) = (Arc::clone(&watched), Arc::clone(ctl));
        let thread = sys::spawn_helper(
            thread::Builder::new().name("flux-notifier".into()),
            move || {
                w.watch();
                drop(c);
            },
        )
        .map_err(|e| Error::io("spawn", "flux-notifier", e))?;
        // The first pass attaches and samples, which the first wait relies on.
        sys::eventfd_signal(&watched.fd);
        Ok(Notifier {
            watched,
            ctl: Arc::clone(ctl),
            thread: Some(thread),
            born: sys::fork_gen(),
        })
    }
}

impl Drop for Notifier {
    fn drop(&mut self) {
        // A forked child has no copy of the thread, and the lock may be held by it for good. The
        // handle is forgotten: letting it go would detach a thread this process does not have.
        if sys::fork_gen() != self.born {
            mem::forget(self.thread.take());
            return;
        }
        self.watched.stop.store(true, Ordering::Release); // order: notifier_stop
        self.watched.outdate(&self.ctl, &mut Vec::new());
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct Entry<'a> {
    src: Box<dyn Source + 'a>,
    priority: i32,
    bound: Option<Bound>,
    parker: Option<Parker>,
    // Reset at the top of every pass.
    seq: u32,
    probed: bool,
    blocked: bool,
    /// The last visit of this pass delivered nothing: a time still past does not ask again.
    idle: bool,
    /// When `attach` was last asked while no publisher had ever come up.
    asked_ns: Option<u64>,
    retry: Retry,
}

/// What can change the answer of the last attach that failed. A GPU attach, for one, can fail
/// while its publisher is up, at an epoch that then stays.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Retry {
    /// No publisher held the signpost: only a new one, which moves the epoch.
    OnNewEpoch,
    /// A publisher held it: asking again may succeed at the same epoch.
    Again,
}

pub struct Executor<'a> {
    entries: Vec<Entry<'a>>,
    order: Vec<usize>,
    set: Vec<sys::Waitv>,
    ctl: Arc<Control>,
    /// No `futex_waitv`: every entry's word gets a `Parker`.
    parked: bool,
    pass_budget: u32,
    more: bool,
    on_pass: Option<Box<dyn FnMut() -> Result<()> + Send + 'a>>,
    notifier: Option<Notifier>,
    /// Kept for `Watched::outdate`, so a pass allocates nothing for it.
    spare: Vec<Arc<dyn Parked>>,
}

/// False below Linux 5.16, or when forced by `DISABLE_FUTEX_WAITV_ENV`; refused there while the
/// parkers are closed.
fn merged_wait() -> Result<bool> {
    if PARKER_FALLBACK && std::env::var_os(DISABLE_FUTEX_WAITV_ENV).is_some() {
        return Ok(false);
    }
    // A word that is not its expected value returns at once, so this only asks whether the call
    // is allowed.
    let probe = AtomicU32::new(0);
    let Err(e) = sys::futex_waitv(&[sys::Waitv::private(&probe, 1)], 0) else {
        return Ok(true);
    };
    match e.raw_os_error() {
        Some(libc::ENOSYS) if PARKER_FALLBACK => Ok(false),
        Some(libc::ENOSYS) => Err(Error::Unsupported(
            "flux needs futex_waitv, Linux 5.16 or later; this kernel does not have it".into(),
        )),
        Some(libc::EPERM) => Err(Error::Unsupported(
            "futex_waitv is forbidden here (a seccomp profile): flux needs it, allow it".into(),
        )),
        _ => Err(Error::io("futex_waitv", "executor", e)),
    }
}

fn entry_number(i: usize) -> u32 {
    u32::try_from(i).expect("entries are at most WAITV_MAX")
}

fn park_target(e: &Entry<'_>) -> Option<(Arc<dyn Parked>, u32)> {
    match &e.bound {
        Some(b) => Some((Arc::clone(&b.sh) as Arc<dyn Parked>, e.seq)),
        None => {
            unattached_watch(e).map(|w| (Arc::clone(w.signpost()) as Arc<dyn Parked>, w.armed()))
        }
    }
}

fn overdue(e: &Entry<'_>) -> bool {
    e.src.due().is_some_and(|t| t <= sys::monotonic_ns())
}

fn detach(e: &mut Entry<'_>) {
    if let Some(b) = e.bound.take() {
        b.sh.remove_waiter(b.waiter);
        sys::retire(b.sh);
    }
}

fn unattached_watch<'e>(e: &'e Entry<'_>) -> Option<&'e PublisherWatch> {
    if e.src.channel().is_some() {
        return None;
    }
    e.src.watch()
}

/// True if the entry moved to another mapping, which stales its sampled seq.
fn sync(e: &mut Entry<'_>) -> bool {
    let Some(ch) = e.src.channel() else {
        return false;
    };
    let generation = ch.attach_generation();
    if e.bound.as_ref().is_some_and(|b| b.generation == generation) {
        return false;
    }
    let sh = ch.wait_handle();
    detach(e);
    // Held while bound: every wait names this word, and a publisher skips the wake without it.
    let waiter = sh.add_waiter();
    e.bound = Some(Bound {
        sh,
        generation,
        waiter,
    });
    true
}

impl<'a> Executor<'a> {
    pub fn new() -> Result<Executor<'a>> {
        Ok(Executor {
            entries: Vec::new(),
            order: Vec::new(),
            set: Vec::new(),
            ctl: Control::new(),
            parked: !merged_wait()?,
            pass_budget: MAX_DRAIN,
            more: false,
            on_pass: None,
            notifier: None,
            spare: Vec::new(),
        })
    }

    /// Equal priorities start in registration order and then take turns. One wait holds at most
    /// 127 sources beside the control word.
    pub fn add<S: Source + 'a>(&mut self, src: S, priority: i32) -> Result<()> {
        if self.entries.len() + 1 >= sys::WAITV_MAX {
            return Err(Error::InvalidArgument(format!(
                "an executor waits on at most {} sources; spread them over more executors \
                 (in a PartitionedExecutor, more callback groups)",
                sys::WAITV_MAX - 1
            )));
        }
        let parker = if self.parked {
            Some(Parker::spawn(entry_number(self.entries.len()), &self.ctl)?)
        } else {
            None
        };
        self.entries.push(Entry {
            src: Box::new(src),
            priority,
            bound: None,
            parker,
            seq: 0,
            probed: false,
            blocked: false,
            idle: false,
            asked_ns: None,
            retry: Retry::OnNewEpoch,
        });
        self.order = (0..self.entries.len()).collect();
        let entries = &self.entries;
        self.order.sort_by_key(|&i| Reverse(entries[i].priority));
        // The wait posted before knows nothing of this source: a pass attaches it and posts anew.
        if let Some(n) = self.notifier.as_ref().filter(|n| n.born == sys::fork_gen()) {
            sys::eventfd_signal(&n.watched.fd);
        }
        Ok(())
    }

    pub fn size(&self) -> usize {
        self.entries.len()
    }

    /// Bounds a pass, not throughput: the next pass takes the rest.
    pub fn set_pass_budget(&mut self, n: u32) -> Result<()> {
        if n == 0 {
            return Err(Error::InvalidArgument(
                "pass budget must be at least 1".into(),
            ));
        }
        self.pass_budget = n;
        Ok(())
    }

    pub fn pass_budget(&self) -> u32 {
        self.pass_budget
    }

    /// Work a `wait_for_work(0)` would find, read without a syscall: a frame or an attach since the
    /// last pass sampled, a source past its `due`, or a pass that ended with frames left.
    pub fn ready(&self) -> bool {
        self.more
            || self.a_source_moved()
            || self.entries.iter().any(|e| match &e.bound {
                Some(b) => b.sh.wake_word().load(Ordering::Acquire) != e.seq, // order: wakeup
                None => unattached_watch(e).is_some_and(|w| w.epoch() != w.armed()),
            })
            || self.entries.iter().any(overdue)
    }

    /// The last pass ended on its budget, a yield, a stop or a failed callback, not for want of
    /// frames: skip the next wait.
    pub fn has_more(&self) -> bool {
        self.more
    }

    /// Runs after every pass of `spin`. An error ends the spin.
    pub fn on_pass(&mut self, f: impl FnMut() -> Result<()> + Send + 'a) {
        self.on_pass = Some(Box::new(f));
    }

    pub fn handle(&self) -> ExecutorHandle {
        ExecutorHandle::new(Arc::clone(&self.ctl))
    }

    /// For a loop built on `wait_for_work` and `dispatch`, which never reads the interrupt flag.
    pub fn clear_interrupt(&self) {
        self.ctl.interrupted.store(false, Ordering::Release); // order: interrupted
    }

    pub fn dispatch(&mut self) -> Result<usize> {
        self.dispatch_yielding(|| false)
    }

    /// `yield_now` is asked between callbacks, never before the first: the frame that woke the
    /// wait is always delivered.
    pub fn dispatch_yielding(&mut self, yield_now: impl FnMut() -> bool) -> Result<usize> {
        // A forked child shares the parent's descriptor and has no thread: it only passes.
        let Some(watched) = self
            .notifier
            .as_ref()
            .filter(|n| n.born == sys::fork_gen())
            .map(|n| Arc::clone(&n.watched))
        else {
            return self.pass(false, yield_now);
        };
        watched.outdate(&self.ctl, &mut self.spare);
        sys::eventfd_drain(&watched.fd);
        self.ctl.drain();
        let delivered = self.pass(false, yield_now);
        // After an error too: the loop that reads the descriptor goes on.
        self.post_wait(&watched)?;
        let failed = watched.failed.swap(0, Ordering::Relaxed);
        if failed != 0 {
            let e = std::io::Error::from_raw_os_error(failed);
            return delivered.and(Err(Error::io("futex_waitv", "executor", e)));
        }
        delivered
    }

    /// A descriptor that is readable while a `dispatch` has something to do: a frame, a wake, a
    /// source's time, or a look that is due. An event loop polls it and calls `dispatch`, which
    /// ends by handing the next wait to a thread made here; `wait_for_work` and `spin` are then
    /// not needed. Closed with the executor. Refused in a forked child of the process that asked
    /// first.
    pub fn fd(&mut self) -> Result<RawFd> {
        let n = match &self.notifier {
            Some(n) => n,
            None => self.notifier.insert(Notifier::spawn(&self.ctl)?),
        };
        if n.born != sys::fork_gen() {
            return Err(Error::Unsupported(
                "the executor's descriptor was made before a fork; make the executor in the child"
                    .into(),
            ));
        }
        Ok(n.watched.fd.as_raw_fd())
    }

    /// Posts what `wait_for_work(-1)` would wait on.
    fn post_wait(&mut self, watched: &Watched) -> Result<()> {
        let timeout_ns = if self.more || self.a_source_moved() {
            0
        } else {
            self.until_due(-1)
        };
        if self.parked {
            self.park()?;
        }
        // `outdate` left no owners here, and the thread hands its own back cleared.
        let mut post = watched.post.lock();
        post.set.clear();
        post.set.push(self.ctl.waitv());
        if !self.parked {
            for (owner, seen) in self.entries.iter().filter_map(park_target) {
                post.set.push(sys::Waitv::shared(owner.word(), seen));
                post.owners.push(owner);
            }
        }
        post.timeout_ns = timeout_ns;
        post.fresh = true;
        watched.turn.fetch_add(1, Ordering::Release); // order: notifier_turn
        drop(post);
        sys::futex_wake_private(&watched.turn);
        Ok(())
    }

    /// `spinning`: a stop ends the pass between callbacks too, as a yield does.
    fn pass(&mut self, spinning: bool, mut yield_now: impl FnMut() -> bool) -> Result<usize> {
        let mut now = None;
        // Returned once the other sources are served: it may come back at every pass.
        let mut refused = None;
        for e in &mut self.entries {
            e.probed = false;
            e.blocked = false;
            e.idle = false;
            e.retry = Retry::OnNewEpoch;
            if e.src.channel().is_none() {
                detach(e);
                // The epoch a publisher writes wakes the wait and ends this.
                if unattached_watch(e).is_some_and(|w| w.epoch() == 0) {
                    let t = *now.get_or_insert_with(sys::monotonic_ns);
                    if e.asked_ns
                        .is_some_and(|a| t.saturating_sub(a) < UNSEEN_LOOK_NS)
                    {
                        e.blocked = true;
                        continue;
                    }
                    e.asked_ns = Some(t);
                }
                let attached = e.src.attach();
                if !matches!(attached, Ok(true)) {
                    e.blocked = true;
                    if unattached_watch(e)
                        .is_some_and(|w| w.epoch() != 0 && w.signpost().publisher_up())
                    {
                        e.retry = Retry::Again;
                    }
                    if let Err(why) = attached {
                        refused.get_or_insert(why);
                    }
                    continue;
                }
            }
            sync(e);
            // Sampled before anything is taken, so a publish racing the arm fires it at once.
            e.seq = e.bound.as_ref().map_or(0, |b| b.sh.wake_seq());
            if let Some(ch) = e.src.channel() {
                ch.serve_late(&self.ctl);
            }
        }

        let mut dispatched = 0usize;
        // What a callback that fails leaves behind: frames nobody looked at since the samples.
        self.more = true;
        loop {
            if dispatched >= self.pass_budget as usize
                || (dispatched > 0 && (yield_now() || (spinning && self.ctl.stop_requested())))
            {
                self.more = self.ready_entry().is_some();
                break;
            }
            let Some(at) = self.ready_entry() else {
                self.more = false;
                break;
            };
            let pick = self.order[at];
            let e = &mut self.entries[pick];
            e.probed = true;
            let id = Arc::as_ptr(&self.ctl).cast::<c_void>();
            let entry = entry_number(pick);
            event!(flux_trace_callback_start(id, entry, e.src.endpoint()));
            // Commits the callback held are published once it returned, or dropped if it failed.
            let scope = hold::open();
            let delivered = e.src.deliver_one();
            if scope {
                hold::close(delivered.is_ok());
            }
            // A callback that failed ends too, as -1, so every start has its end.
            event!(flux_trace_callback_end(id, entry, how, ch, seg)
            where (how, (ch, seg)) = (
                delivered.as_ref().map_or(-1, |&d| i32::from(d)),
                e.src.channel().map_or((ptr::null(), c"".as_ptr()), |c| {
                    (c.trace_handle(), c.trace_segment())
                }),
            ));
            let delivered = delivered?;
            dispatched += usize::from(delivered);
            e.idle = !delivered;
            // Read after delivery: a re-attach inside deliver_one replaces the channel.
            match e.src.channel() {
                None => {
                    detach(e);
                    e.blocked = true;
                }
                Some(ch) => {
                    // Ready but nothing taken: take refused (max_borrow), and retrying would spin.
                    e.blocked = !delivered && ch.ready();
                    if e.blocked && !ch.can_borrow() {
                        e.blocked = ch.wake_on_release(&self.ctl);
                    }
                    if sync(e) {
                        e.seq = e.bound.as_ref().map_or(0, |b| b.sh.wake_seq());
                        e.probed = false;
                        // Judged before the new word had this gate: a frame committed in between
                        // woke no one, and the sample above already counts it. Take again.
                        e.blocked = false;
                    }
                }
            }
            if delivered {
                let p = self.entries[pick].priority;
                let end = self.order[at..]
                    .iter()
                    .position(|&i| self.entries[i].priority != p)
                    .map_or(self.order.len(), |k| at + k);
                self.order[at..end].rotate_left(1);
            }
        }

        refused.map_or(Ok(dispatched), Err)
    }

    fn ready_entry(&self) -> Option<usize> {
        self.order.iter().position(|&i| {
            let e = &self.entries[i];
            // An unprobed entry goes without asking: only take notices a replaced segment.
            !e.blocked && e.src.channel().is_some_and(|ch| !e.probed || ch.ready())
                || !e.idle && overdue(e)
        })
    }

    fn a_source_moved(&self) -> bool {
        self.entries.iter().any(|e| match e.src.channel() {
            None => e.bound.is_some(),
            Some(ch) => e
                .bound
                .as_ref()
                .is_none_or(|b| b.generation != ch.attach_generation()),
        })
    }

    /// `timeout_ns` (negative: none) cut to the earliest `due` and the next look.
    fn until_due(&self, timeout_ns: i64) -> i64 {
        let cut = |limit: i64, left: i64| if limit < 0 { left } else { limit.min(left) };
        let mut timeout_ns = timeout_ns;
        let mut now = None;
        let mut left_until = |at: u64| {
            let t = *now.get_or_insert_with(sys::monotonic_ns);
            i64::try_from(at.saturating_sub(t)).unwrap_or(i64::MAX)
        };
        if let Some(due) = self.entries.iter().filter_map(|e| e.src.due()).min() {
            timeout_ns = cut(timeout_ns, left_until(due));
        }
        for e in &self.entries {
            let look = if e.bound.is_some() {
                LOOK_NS
            } else {
                match unattached_watch(e) {
                    None => LOOK_NS,
                    Some(w) if w.epoch() == 0 => e
                        .asked_ns
                        .map_or(0, |a| left_until(a.saturating_add(UNSEEN_LOOK_NS))),
                    Some(_) if e.retry == Retry::Again => LOOK_NS,
                    Some(_) => continue,
                }
            };
            timeout_ns = cut(timeout_ns, look);
        }
        timeout_ns
    }

    /// Waits on every bound word at the seq the last pass sampled, so a frame that came after the
    /// sample ends the wait at once. Must never overlap `dispatch`. `timeout_ns` < 0 waits until
    /// work or a look: a source no word speaks for ends the wait by `LOOK_NS`. One waits on its
    /// watch without a limit only while its publisher is gone, when only a new epoch can help.
    pub fn wait_for_work(&mut self, timeout_ns: i64) -> Result<()> {
        let timeout_ns = if self.a_source_moved() {
            0
        } else {
            self.until_due(timeout_ns)
        };
        let id = Arc::as_ptr(&self.ctl).cast::<c_void>();
        let woke = if self.parked {
            let sources = self.park()?;
            event!(flux_trace_wait(id, sources, timeout_ns));
            self.ctl.sleep(timeout_ns)
        } else {
            self.set.clear();
            self.set.push(self.ctl.waitv());
            self.set
                .extend(self.entries.iter().filter_map(|e| match &e.bound {
                    Some(b) => Some(sys::Waitv::shared(b.sh.wake_word(), e.seq)),
                    None => unattached_watch(e).map(|w| sys::Waitv::shared(w.word(), w.armed())),
                }));
            event!(flux_trace_wait(
                id,
                entry_number(self.set.len() - 1),
                timeout_ns
            ));
            sys::futex_waitv(&self.set, timeout_ns)
                .map_err(|e| Error::io("futex_waitv", "executor", e))?
        };
        self.ctl.drain();
        event!(flux_trace_wake(id, result, entry) where (result, entry) = self.woken_by(woke));
        Ok(())
    }

    /// The wake event's `result` and `entry`. A parker names its entry through the control block;
    /// a merged wait's word index counts the entries that had a word in the set.
    fn woken_by(&self, woke: sys::Woke) -> (i32, u32) {
        let rang = if self.parked {
            self.ctl.rang.swap(trace::NONE, Ordering::Relaxed)
        } else {
            trace::NONE
        };
        match woke {
            sys::Woke::Word(_) if self.parked && rang == trace::NONE => {
                (trace::WAKE_CONTROL, trace::NONE)
            }
            sys::Woke::Word(_) if self.parked => (trace::WAKE_SOURCE, rang),
            sys::Woke::Word(0) => (trace::WAKE_CONTROL, trace::NONE),
            sys::Woke::Word(i) => {
                let waited = self
                    .entries
                    .iter()
                    .enumerate()
                    .filter(|(_, e)| e.bound.is_some() || unattached_watch(e).is_some());
                let entry = waited
                    .map(|(n, _)| n)
                    .nth(i - 1)
                    .expect("the kernel indexes the waited set");
                (trace::WAKE_SOURCE, entry_number(entry))
            }
            sys::Woke::Timeout => (trace::WAKE_TIMEOUT, trace::NONE),
            sys::Woke::Already => (trace::WAKE_ALREADY, trace::NONE),
        }
    }

    /// Aims each entry's parker at the word the merged wait would name, with the value it would
    /// pass; this thread then sleeps on the control word alone. A parker that rang since the last
    /// `drain` ends the sleep at once. Returns how many parkers have a word.
    fn park(&mut self) -> Result<u32> {
        let mut parked = 0;
        for (i, e) in self.entries.iter_mut().enumerate() {
            let target = park_target(e);
            let p = e
                .parker
                .as_mut()
                .expect("a parked executor's entries have parkers");
            if p.born != sys::fork_gen() {
                // The parent's thread did not come along.
                *p = Parker::spawn(entry_number(i), &self.ctl)?;
            }
            p.reclaim();
            match target {
                Some((owner, _)) if p.parks_on(owner.word()) => {}
                None if p.owner.is_none() => {}
                target => p.retarget(target),
            }
            parked += u32::from(p.owner.is_some());
        }
        Ok(parked)
    }

    /// One pass of `spin`. Never blocks when work is already ready. Every exit consumes the
    /// interrupt flag, so one interrupt ends at most one call.
    fn spin_once(&mut self, timeout_ns: i64) -> Result<usize> {
        let ready = self.pass(true, || false)?;
        if ready > 0 {
            self.ctl.take_interrupt();
            return Ok(ready);
        }
        if timeout_ns < 0 {
            self.wait_for_work(timeout_ns)?;
            let ready = self.pass(true, || false)?;
            self.ctl.take_interrupt();
            return Ok(ready);
        }
        // A wake can come with nothing ready (a poke, a cancel), so wait out the deadline.
        let deadline = sys::monotonic_ns() + timeout_ns.unsigned_abs();
        loop {
            let left = deadline.saturating_sub(sys::monotonic_ns());
            self.wait_for_work(i64::try_from(left).unwrap_or(i64::MAX))?;
            let ready = self.pass(true, || false)?;
            let interrupted = self.ctl.take_interrupt();
            if ready > 0 || interrupted {
                return Ok(ready);
            }
            if sys::monotonic_ns() >= deadline {
                return Ok(0);
            }
        }
    }

    pub fn spin(&mut self, tick_ns: i64) -> Result<()> {
        self.spin_while(&AtomicBool::new(true), tick_ns)
    }

    /// `tick_ns` (negative: none) bounds each wait, so `run` is read that often; sources bound it
    /// as `wait_for_work` says.
    pub fn spin_while(&mut self, run: &AtomicBool, tick_ns: i64) -> Result<()> {
        self.ctl.set_spinning(true);
        let r = self.spin_loop(run, tick_ns);
        self.ctl.reset();
        self.ctl.set_spinning(false);
        r
    }

    fn spin_loop(&mut self, run: &AtomicBool, tick_ns: i64) -> Result<()> {
        while run.load(Ordering::Relaxed) && !self.ctl.stop_requested() {
            self.spin_once(tick_ns)?;
            if let Some(f) = self.on_pass.as_mut() {
                f()?;
            }
        }
        Ok(())
    }
}

impl Drop for Executor<'_> {
    fn drop(&mut self) {
        for e in &mut self.entries {
            detach(e);
        }
    }
}

#[cfg(test)]
mod trace_events {
    use std::time::Duration;

    use super::{Channel, Executor, Result, Source, merged_wait, thread};
    use crate::discovery::signpost_name;
    use crate::layout::NO_SCHEMA;
    use crate::qos::MemoryPolicy;
    use crate::trace::{self, Word};

    struct Sub(Channel);

    impl Source for Sub {
        fn attach(&mut self) -> Result<bool> {
            Ok(true)
        }
        fn deliver_one(&mut self) -> Result<bool> {
            Ok(self.0.take().is_some())
        }
        fn channel(&self) -> Option<&Channel> {
            Some(&self.0)
        }
    }

    fn wait_and_wake(parked: bool) -> Vec<(&'static str, Vec<u64>)> {
        let key = format!("/t{}_trace_wake_{parked}", std::process::id());
        let name = signpost_name(&key, NO_SCHEMA).unwrap();
        let mem = MemoryPolicy::default();
        let mut publisher = Channel::create(&name, 8, 4, 4, 0, NO_SCHEMA, mem).unwrap();
        let mut ex = Executor::new().unwrap();
        ex.parked = parked;
        ex.add(Sub(Channel::open(&name, NO_SCHEMA, mem).unwrap()), 0)
            .unwrap();
        ex.dispatch().unwrap();
        let late = thread::spawn(move || {
            thread::sleep(Duration::from_millis(50));
            assert_eq!(publisher.publish(b"x"), crate::Published::Ok);
            publisher
        });
        trace::drain();
        ex.wait_for_work(-1).unwrap();
        let events = trace::drain();
        drop(late.join().unwrap());
        events
    }

    #[test]
    fn both_waits_name_the_entry_a_publish_woke() {
        let paths: &[bool] = if merged_wait().unwrap() {
            &[false, true]
        } else {
            &[true]
        };
        for &parked in paths {
            let ev = wait_and_wake(parked);
            let names: Vec<_> = ev.iter().map(|(n, _)| *n).collect();
            assert_eq!(names, ["wait", "wake"], "parked {parked}");
            // The source is attached, so the wait asked to last forever ends by a look.
            assert_eq!(ev[0].1[1..], [1, super::LOOK_NS.word()], "parked {parked}");
            assert_eq!(
                ev[1].1[1..],
                [trace::WAKE_SOURCE.word(), 0],
                "parked {parked}"
            );
        }
    }
}

#[cfg(test)]
mod refused_wait {
    use super::{PARKER_FALLBACK, merged_wait, thread};
    use crate::error::Error;

    /// Filters only the calling thread, which ends with the test.
    fn refuse_futex_waitv(errno: i32) {
        let op = |code: u32, k: u32, jf: u8| libc::sock_filter {
            code: u16::try_from(code).unwrap(),
            jt: 0,
            jf,
            k,
        };
        let filter = [
            op(libc::BPF_LD | libc::BPF_W | libc::BPF_ABS, 0, 0),
            op(
                libc::BPF_JMP | libc::BPF_JEQ | libc::BPF_K,
                u32::try_from(libc::SYS_futex_waitv).unwrap(),
                1,
            ),
            op(
                libc::BPF_RET | libc::BPF_K,
                libc::SECCOMP_RET_ERRNO | errno.cast_unsigned(),
                0,
            ),
            op(libc::BPF_RET | libc::BPF_K, libc::SECCOMP_RET_ALLOW, 0),
        ];
        let prog = libc::sock_fprog {
            len: 4,
            filter: filter.as_ptr().cast_mut(),
        };
        // SAFETY: plain prctl with integer arguments.
        let no_new_privs = unsafe { libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) };
        assert_eq!(no_new_privs, 0);
        // SAFETY: prog and the filter it points at outlive the call, which copies them.
        let set = unsafe {
            libc::prctl(
                libc::PR_SET_SECCOMP,
                libc::SECCOMP_MODE_FILTER,
                &raw const prog,
            )
        };
        assert_eq!(set, 0);
    }

    fn probe_refused_with(errno: i32) -> crate::Result<bool> {
        thread::spawn(move || {
            refuse_futex_waitv(errno);
            merged_wait()
        })
        .join()
        .unwrap()
    }

    #[test]
    fn a_missing_futex_waitv_is_refused_while_the_parkers_are_closed() {
        let r = probe_refused_with(libc::ENOSYS);
        if PARKER_FALLBACK {
            assert!(!r.unwrap());
        } else {
            assert!(matches!(r, Err(Error::Unsupported(m)) if m.contains("Linux 5.16")));
        }
    }

    #[test]
    fn a_forbidden_futex_waitv_is_unsupported() {
        assert!(matches!(
            probe_refused_with(libc::EPERM),
            Err(Error::Unsupported(_))
        ));
    }
}

/// The re-aim protocol under Miri: a replaced word is freed only after the parker has read the
/// post that replaced it, so a parker that touches a freed word is a use after free.
#[cfg(test)]
mod race {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering};
    use std::{ptr, thread};

    use super::{Aim, Control, Parked, Parker};
    use crate::sys;

    struct Word(AtomicU32);

    impl Parked for Word {
        fn word(&self) -> &AtomicU32 {
            &self.0
        }
    }

    #[test]
    fn a_retired_word_outlives_the_parkers_last_touch() {
        let ctl = Control::new();
        let aim = Arc::new(Aim {
            generation: AtomicU32::new(0),
            word: AtomicPtr::new(ptr::null_mut()),
            seen: AtomicU32::new(0),
            taken: AtomicU32::new(0),
            stop: AtomicBool::new(false),
        });
        let (a, c) = (Arc::clone(&aim), Arc::clone(&ctl));
        let mut p = Parker {
            aim,
            owner: None,
            retired: Vec::new(),
            thread: Some(thread::spawn(move || a.park(0, &c))),
            born: sys::fork_gen(),
        };
        // No wait for the rings: the parker falls behind the posts, as behind an executor that
        // other sources keep waking.
        for _ in 0..if cfg!(miri) { 6 } else { 100 } {
            let w: Arc<dyn Parked> = Arc::new(Word(AtomicU32::new(0)));
            p.reclaim();
            p.retarget(Some((w, 0)));
            let w = p.owner.as_ref().unwrap().word();
            w.fetch_add(1, Ordering::SeqCst);
            sys::futex_wake(w);
            thread::yield_now();
        }
    }
}

/// Waits that no look ends: an executor with no source, or one that has its poke before the
/// wait. A wake that is lost, or a poke never counted heard, shows as a wait that does not end or
/// as one that ends at once, where a look would end it either way.
#[cfg(test)]
mod wakes {
    use std::sync::{Arc, Mutex, mpsc};
    use std::time::{Duration, Instant};

    use super::{Channel, Executor, Result, Source, thread};
    use crate::channel::{Frame, Published};
    use crate::discovery::signpost_name;
    use crate::layout::NO_SCHEMA;
    use crate::qos::{MemoryPolicy, QoS};
    use crate::trace::{self, Word};

    /// How long a test waits for what a working wake does at once.
    const BOUND: Duration = Duration::from_secs(30);

    fn this_thread() -> libc::pid_t {
        // SAFETY: plain syscall.
        unsafe { libc::gettid() }
    }

    /// Whether thread `tid` of this process is blocked in system call `nr`.
    fn blocked_in(tid: libc::pid_t, nr: libc::c_long) -> bool {
        std::fs::read_to_string(format!("/proc/self/task/{tid}/syscall"))
            .is_ok_and(|s| s.split_whitespace().next() == Some(nr.to_string().as_str()))
    }

    fn until_blocked(tid: libc::pid_t, nr: libc::c_long) -> bool {
        let until = Instant::now() + BOUND;
        while Instant::now() < until {
            if blocked_in(tid, nr) {
                return true;
            }
            thread::sleep(Duration::from_millis(1));
        }
        false
    }

    /// What ended this thread's last wait, from its wake event.
    fn woke() -> u64 {
        let events = trace::drain();
        let wake = events.iter().rev().find(|(n, _)| *n == "wake");
        wake.expect("a wait emits a wake event").1[1]
    }

    #[test]
    fn a_wake_is_heard_by_one_wait() {
        let mut ex = Executor::new().unwrap();
        let h = ex.handle();
        trace::drain();
        ex.wait_for_work(0).unwrap();
        assert_eq!(woke(), trace::WAKE_TIMEOUT.word(), "nothing ends the first");
        h.wake();
        ex.wait_for_work(0).unwrap();
        assert_eq!(woke(), trace::WAKE_ALREADY.word(), "the wake ends the next");
        ex.wait_for_work(0).unwrap();
        assert_eq!(woke(), trace::WAKE_TIMEOUT.word(), "heard, it ends no more");
    }

    #[test]
    fn a_wake_ends_a_wait_nothing_else_would_end() {
        let mut ex = Executor::new().unwrap();
        let h = ex.handle();
        let nr = if ex.parked {
            libc::SYS_futex
        } else {
            libc::SYS_futex_waitv
        };
        let (tid_tx, tid) = mpsc::channel();
        let (woke_tx, got) = mpsc::channel();
        // Left waiting if the wake is lost: with no source, no look ends the wait.
        thread::spawn(move || {
            tid_tx.send(this_thread()).unwrap();
            trace::drain();
            ex.wait_for_work(-1).unwrap();
            let _ = woke_tx.send(woke());
        });
        let tid = tid.recv().unwrap();
        assert!(until_blocked(tid, nr), "the executor never slept");
        h.wake();
        let how = got
            .recv_timeout(BOUND)
            .expect("the wake did not end the wait");
        assert_eq!(how, trace::WAKE_CONTROL.word());
    }

    fn topic(what: &str) -> (Channel, Channel) {
        let name =
            signpost_name(&format!("/t{}_wakes_{what}", std::process::id()), NO_SCHEMA).unwrap();
        let mem = MemoryPolicy::default();
        let publisher = Channel::create(&name, 8, 4, 4, 0, NO_SCHEMA, mem).unwrap();
        let subscriber = Channel::open(&name, NO_SCHEMA, mem).unwrap();
        (publisher, subscriber)
    }

    /// Keeps the view of every frame it takes.
    struct Keeping {
        ch: Channel,
        held: Arc<Mutex<Vec<Frame>>>,
    }

    impl Source for Keeping {
        fn attach(&mut self) -> Result<bool> {
            Ok(true)
        }
        fn deliver_one(&mut self) -> Result<bool> {
            let v = self.ch.take();
            let took = v.is_some();
            self.held.lock().unwrap().extend(v);
            Ok(took)
        }
        fn channel(&self) -> Option<&Channel> {
            Some(&self.ch)
        }
    }

    /// A source at `max_borrow` with a frame ready ends its pass; the release of a view then
    /// pokes the executor, so its next wait ends at once rather than by a look.
    #[test]
    fn a_release_at_max_borrow_ends_the_next_wait_at_once() {
        let (mut publisher, mut ch) = topic("release");
        ch.set_qos(QoS::new(4).unwrap().max_borrow(1).unwrap())
            .unwrap();
        for b in [b"a", b"b"] {
            assert_eq!(publisher.publish(b), Published::Ok);
        }
        let held = Arc::new(Mutex::new(Vec::new()));
        let mut ex = Executor::new().unwrap();
        let src = Keeping {
            ch,
            held: Arc::clone(&held),
        };
        ex.add(src, 0).unwrap();
        let (passed_tx, passed) = mpsc::channel();
        let (released_tx, released) = mpsc::channel::<()>();
        // Left running if a pass at max_borrow never ends.
        thread::spawn(move || {
            let first = ex.dispatch().unwrap();
            passed_tx.send((first, 0)).unwrap();
            released.recv().unwrap();
            trace::drain();
            ex.wait_for_work(-1).unwrap();
            let how = woke();
            let second = ex.dispatch().unwrap();
            let _ = passed_tx.send((second, how));
        });
        let (first, _) = passed
            .recv_timeout(BOUND)
            .expect("the pass at max_borrow did not end");
        assert_eq!(first, 1, "one frame within max_borrow");
        held.lock().unwrap().clear();
        released_tx.send(()).unwrap();
        let (second, how) = passed.recv_timeout(BOUND).expect("the wait did not end");
        assert_eq!(
            how,
            trace::WAKE_ALREADY.word(),
            "the release did not poke the executor"
        );
        assert_eq!(second, 1, "the other frame after the release");
        drop(publisher);
    }

    /// A frame committed after the pass sampled its channel ends the wait that follows at once:
    /// the wait compares the word with that sample, not with what it reads as it starts.
    #[test]
    fn a_frame_after_the_pass_sampled_ends_the_next_wait_at_once() {
        let (mut publisher, ch) = topic("sampled");
        let mut ex = Executor::new().unwrap();
        let held = Arc::new(Mutex::new(Vec::new()));
        ex.add(Keeping { ch, held }, 0).unwrap();
        assert_eq!(ex.dispatch().unwrap(), 0);
        assert_eq!(publisher.publish(b"a"), Published::Ok);
        trace::drain();
        ex.wait_for_work(-1).unwrap();
        assert_eq!(
            woke(),
            trace::WAKE_ALREADY.word(),
            "slept on a frame that came after the sample"
        );
        assert_eq!(ex.dispatch().unwrap(), 1);
    }

    /// The same on the parked wait: the parker starts from the value the pass sampled, so the
    /// frame rings it at once.
    #[test]
    fn a_frame_after_the_pass_sampled_ends_the_next_parked_wait_at_once() {
        let (mut publisher, ch) = topic("sampled_parked");
        let mut ex = Executor::new().unwrap();
        ex.parked = true;
        let held = Arc::new(Mutex::new(Vec::new()));
        ex.add(Keeping { ch, held }, 0).unwrap();
        assert_eq!(ex.dispatch().unwrap(), 0);
        assert_eq!(publisher.publish(b"a"), Published::Ok);
        trace::drain();
        ex.wait_for_work(-1).unwrap();
        assert_ne!(
            woke(),
            trace::WAKE_TIMEOUT.word(),
            "slept on a frame that came after the sample"
        );
        assert_eq!(ex.dispatch().unwrap(), 1);
    }

    /// Takes nothing, however ready its channel: as a source whose takes its channel refuses.
    struct Declining(Channel);

    impl Source for Declining {
        fn attach(&mut self) -> Result<bool> {
            Ok(true)
        }
        fn deliver_one(&mut self) -> Result<bool> {
            Ok(false)
        }
        fn channel(&self) -> Option<&Channel> {
            Some(&self.0)
        }
    }

    /// A ready source that takes nothing below `max_borrow` is left for the next wait: the pass
    /// does not try it again and again.
    #[test]
    fn a_pass_ends_when_a_ready_source_takes_nothing() {
        let (mut publisher, ch) = topic("declining");
        assert_eq!(publisher.publish(b"a"), Published::Ok);
        let mut ex = Executor::new().unwrap();
        ex.add(Declining(ch), 0).unwrap();
        let (done_tx, done) = mpsc::channel();
        // Left running if the pass never ends.
        thread::spawn(move || {
            let _ = done_tx.send(ex.dispatch().unwrap());
        });
        let n = done.recv_timeout(BOUND).expect("the pass did not end");
        assert_eq!(n, 0);
        drop(publisher);
    }
}
