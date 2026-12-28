//! Commits held until the executor callback that made them returns: the claimed slot with its
//! frame written, no copy. No subscriber sees it before its ticket, which the release gives.

#![allow(
    clippy::disallowed_types,
    reason = "the process-wide opt-in flag and the held counts; Relaxed only"
)]

use std::cell::{Cell, RefCell};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::layout::FrameMeta;
use crate::sys;
use crate::trace::{self, event};

use super::ChannelShared;

/// Set by the first publisher that holds: until then a callback opens no scope.
static WANTED: AtomicBool = AtomicBool::new(false);

struct Held {
    sh: Arc<ChannelShared>,
    slot: u32,
    meta: FrameMeta,
}

impl Held {
    /// Gives the slot back unpublished. At once, unlike an aborted loan's: the commit waited for
    /// the frame's device work already, and later work on the stream is not the frame's.
    fn drop_frame(&self, reason: i32) {
        event!(flux_trace_held_drop(
            self.sh.trace_handle(),
            self.slot,
            reason
        ));
        self.sh.abort(self.slot);
        self.sh.held.fetch_sub(1, Ordering::Relaxed);
    }
}

thread_local! {
    // The fork generation that opened the scope. In a forked child it is not open: the child may
    // never return through the callback that would close it, so its commits are published at once.
    static OPEN: Cell<Option<u32>> = const { Cell::new(None) };
    // HELD's length, read without touching HELD, whose first use registers a destructor.
    static COUNT: Cell<usize> = const { Cell::new(0) };
    // Kept between scopes, so a callback that holds no more than an earlier one allocates nothing.
    static HELD: RefCell<Vec<Held>> = const { RefCell::new(Vec::new()) };
}

fn opened() -> bool {
    OPEN.get() == Some(sys::fork_gen())
}

pub(super) fn want() {
    WANTED.store(true, Ordering::Relaxed);
}

/// Opens this thread's scope before a callback. False when no publisher holds, or a scope is open
/// already: an executor spun inside a callback adds to its caller's scope. Close only what opened.
pub fn open() -> bool {
    let now = Some(sys::fork_gen());
    if !WANTED.load(Ordering::Relaxed) || OPEN.get() == now {
        return false;
    }
    OPEN.set(now);
    true
}

/// Closes the scope `open` opened, once the callback returned: publishes what it holds in the
/// order held, or, when the callback failed, gives those slots back unpublished.
pub fn close(completed: bool) {
    OPEN.set(None);
    if COUNT.replace(0) == 0 {
        return;
    }
    // Out of the cell: dropping the last hold of a channel may run a binding's release, which may
    // publish, and that publish is not held now.
    let mut held = HELD.take();
    for h in &held {
        if h.sh.inherited() {
            // A forked child's copy of the scope: the frame is its parent's to publish or drop.
            h.sh.held.fetch_sub(1, Ordering::Relaxed);
        } else if completed {
            h.sh.finish_commit(h.slot, &h.meta);
            h.sh.held.fetch_sub(1, Ordering::Relaxed);
        } else {
            h.drop_frame(trace::HELD_DROP_CALLBACK_FAILED);
        }
    }
    held.clear();
    HELD.set(held);
}

/// Gives back unpublished the oldest commit of `sh` this thread holds, for a publish that found no
/// free slot. False when it holds none.
pub(super) fn drop_oldest(sh: &Arc<ChannelShared>) -> bool {
    if COUNT.get() == 0 {
        return false;
    }
    let oldest = HELD.with_borrow_mut(|v| {
        let i = v.iter().position(|h| Arc::ptr_eq(&h.sh, sh))?;
        Some(v.remove(i))
    });
    let Some(h) = oldest else {
        return false;
    };
    COUNT.set(COUNT.get() - 1);
    h.drop_frame(trace::HELD_DROP_NO_SLOT);
    true
}

/// Holds the commit of the claimed `slot` when this thread is in a scope. False: commit it now.
pub(super) fn hold(sh: &Arc<ChannelShared>, slot: u32, meta: &FrameMeta) -> bool {
    if !opened() {
        return false;
    }
    sh.held.fetch_add(1, Ordering::Relaxed);
    COUNT.set(COUNT.get() + 1);
    HELD.with_borrow_mut(|v| {
        v.push(Held {
            sh: Arc::clone(sh),
            slot,
            meta: *meta,
        });
    });
    event!(flux_trace_commit_held(sh.trace_handle(), slot));
    true
}
