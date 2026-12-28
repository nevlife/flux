//! The thread that gives a fixed-slot publisher's slots their memory, so its loans never do: the
//! start slots once a subscriber has attached, then one more each time a claim asks for it. It
//! also makes the segment a growable publisher moves to (`resize`), and the process arena's pages
//! ahead of its blocks (`arena::Arena::make_ahead`).

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Weak};
use std::time::Duration;

use super::shared::ChannelShared;
use crate::qos::MemoryPolicy;
use crate::sys::{self, PiMutex};

/// How often a channel without its start slots looks for a subscriber: attaching sends the
/// publisher nothing.
const POLL: Duration = Duration::from_millis(10);

enum Ask {
    Watch(Weak<ChannelShared>, MemoryPolicy, Arc<PiMutex<bool>>),
    Slot,
    Arena,
}

/// An arena ask is on the queue: one is enough.
static ARENA_ASKED: AtomicBool = AtomicBool::new(false);

/// The filler's queue and the fork generation it runs in.
static FILLER: sys::ForkOnce<Option<(Sender<Ask>, u32)>> = sys::ForkOnce::new();

/// A housekeeping thread, at `SCHED_OTHER` whatever its creator ran at, as `flux-reaper`. None in
/// a child forked once its parent began one.
fn sender() -> Option<&'static Sender<Ask>> {
    let started = FILLER.get_or_init(|| {
        #[cfg(test)]
        sys::in_start();
        let (tx, rx) = mpsc::channel();
        let builder = std::thread::Builder::new().name("flux-filler".into());
        let fill = move || {
            sys::normal_priority();
            run(&rx);
        };
        sys::spawn_helper(builder, fill).ok()?;
        Some((tx, sys::fork_gen()))
    });
    match started {
        Some(Some((tx, born))) if *born == sys::fork_gen() => Some(tx),
        _ => None,
    }
}

/// The filler if this process started one, without starting it: it takes no lock.
fn running() -> Option<&'static Sender<Ask>> {
    match FILLER.get() {
        Some(Some((tx, born))) if *born == sys::fork_gen() => Some(tx),
        _ => None,
    }
}

/// On a cold path, before the arena's first block: `arena_ahead` runs inside the allocator and
/// under any lock its caller holds, so it asks only a filler that runs already.
pub(crate) fn start() {
    sender();
}

/// Whether this process has a filler: none in a forked child or where the thread was refused,
/// and the publisher then gives its slots their memory itself.
pub(super) fn available() -> bool {
    sender().is_some()
}

/// Hands `sh` to the filler; false when there is none.
pub(super) fn watch(sh: &Arc<ChannelShared>, mem: MemoryPolicy) -> bool {
    let gate = Arc::clone(sh.watched.get_or_init(|| Arc::new(PiMutex::new(true))));
    sender().is_some_and(|tx| tx.send(Ask::Watch(Arc::downgrade(sh), mem, gate)).is_ok())
}

/// Ends the filler's passes over `sh` and waits out the one it may be in: on return the filler
/// holds `sh` no more and never will, so the caller's drop of it is not left to the filler. A
/// forked child has no filler, and its copy of the lock may be held by the parent's for good.
pub(super) fn unwatch(sh: &ChannelShared) {
    if !sh.inherited()
        && let Some(gate) = sh.watched.get()
    {
        *gate.lock() = false;
    }
}

/// Asks for one more slot of `sh`; again only once the filler took the last ask, and not once the
/// segment can add none: a channel with all its slots would wake the filler on every claim.
pub(super) fn ask(sh: &ChannelShared) {
    if sh.seg.may_add_slot()
        && !sh.want_slot.swap(true, Ordering::Relaxed)
        && let Some(tx) = sender()
    {
        let _ = tx.send(Ask::Slot);
    }
}

/// Has the filler make the arena's pages usable ahead of its blocks; the caller does nothing
/// when there is no filler, and its next blocks make their pages usable themselves.
pub(crate) fn arena_ahead() {
    if let Some(tx) = running()
        && !ARENA_ASKED.swap(true, Ordering::Relaxed)
    {
        let _ = tx.send(Ask::Arena);
    }
}

/// Has the filler look over its channels, for a resize `want_larger` asked for.
pub(super) fn wake() {
    if let Some(tx) = sender() {
        let _ = tx.send(Ask::Slot);
    }
}

fn run(rx: &Receiver<Ask>) {
    let mut watched: Vec<(Weak<ChannelShared>, MemoryPolicy, Arc<PiMutex<bool>>)> = Vec::new();
    let mut waiting = false;
    loop {
        let got = if waiting {
            rx.recv_timeout(POLL)
        } else {
            rx.recv().map_err(|_| RecvTimeoutError::Disconnected)
        };
        match got {
            Ok(Ask::Watch(w, mem, gate)) => watched.push((w, mem, gate)),
            Ok(Ask::Arena) => {
                ARENA_ASKED.store(false, Ordering::Relaxed);
                if let Some(a) = crate::arena::existing() {
                    a.make_ahead();
                }
                continue;
            }
            Ok(Ask::Slot) | Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return,
        }
        waiting = false;
        watched.retain(|(w, mem, gate)| {
            // Held from before the upgrade until what it gave is dropped: `unwatch` waits for both.
            let watching = gate.lock();
            if !*watching {
                return false;
            }
            let Some(sh) = w.upgrade() else {
                return false;
            };
            #[cfg(test)]
            on_pass(&sh);
            waiting |= fill(&sh, *mem);
            // The last hold of a channel its publisher moved off: dropped with the lock released,
            // as a channel's drop may wait for device work.
            if let Some(last) = Arc::into_inner(sh) {
                drop(watching);
                drop(last);
            }
            true
        });
    }
}

/// One pass over `sh`; true while it still waits for its first subscriber.
fn fill(sh: &ChannelShared, mem: MemoryPolicy) -> bool {
    sh.make_resized();
    let seg = &sh.seg;
    let start = sh.fill_start.load(Ordering::Relaxed);
    if start != 0 {
        // order: readers_high
        if seg.readers_in_use(Ordering::Acquire) == 0 {
            return true;
        }
        while seg.slots_ready() < start && add(sh, mem) {}
        // Done, or out of room as a publisher's own claim would be: either way not retried.
        sh.fill_start.store(0, Ordering::Relaxed);
        // A claim before these slots asked for one of them.
        sh.want_slot.store(false, Ordering::Relaxed);
        return false;
    }
    if sh.want_slot.swap(false, Ordering::Relaxed) {
        add(sh, mem);
    }
    false
}

fn add(sh: &ChannelShared, mem: MemoryPolicy) -> bool {
    sh.seg.add_slot(mem).is_some()
}

/// What a test has the filler run once it is on a channel, by the channel's address.
#[cfg(test)]
pub(super) static ON_PASS: std::sync::Mutex<Vec<(usize, PassHook)>> =
    std::sync::Mutex::new(Vec::new());

#[cfg(test)]
pub(super) type PassHook = Box<dyn FnOnce() + Send>;

#[cfg(test)]
fn on_pass(sh: &Arc<ChannelShared>) {
    let at = Arc::as_ptr(sh) as usize;
    let hook = {
        let mut hooks = ON_PASS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        hooks
            .iter()
            .position(|(p, _)| *p == at)
            .map(|i| hooks.remove(i).1)
    };
    if let Some(f) = hook {
        f();
    }
}

/// Polls `done` for up to 2 s: the filler works off the caller's thread.
#[cfg(test)]
pub(crate) fn soon(mut done: impl FnMut() -> bool) -> bool {
    let until = std::time::Instant::now() + Duration::from_secs(2);
    while std::time::Instant::now() < until {
        if done() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    done()
}

/// A loan of `p`, once the filler gave it a slot.
#[cfg(test)]
pub(crate) fn loan_soon(p: &mut super::Channel) -> super::Loan {
    let mut w = None;
    assert!(soon(|| {
        w = p.loan();
        w.is_some()
    }));
    w.unwrap()
}
