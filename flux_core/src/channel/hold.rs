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

use super::ChannelShared;

/// Set by the first publisher that holds: until then a callback opens no scope.
static WANTED: AtomicBool = AtomicBool::new(false);

struct Held {
    sh: Arc<ChannelShared>,
    slot: u32,
    meta: FrameMeta,
}

thread_local! {
    static OPEN: Cell<bool> = const { Cell::new(false) };
    // HELD's length, read without touching HELD, whose first use registers a destructor.
    static COUNT: Cell<usize> = const { Cell::new(0) };
    // Kept between scopes, so a callback that holds no more than an earlier one allocates nothing.
    static HELD: RefCell<Vec<Held>> = const { RefCell::new(Vec::new()) };
}

pub(super) fn want() {
    WANTED.store(true, Ordering::Relaxed);
}

/// Opens this thread's scope before a callback. False when no publisher holds, or a scope is open
/// already: an executor spun inside a callback adds to its caller's scope. Close only what opened.
pub fn open() -> bool {
    if !WANTED.load(Ordering::Relaxed) || OPEN.get() {
        return false;
    }
    OPEN.set(true);
    true
}

/// Closes the scope `open` opened, once the callback returned: publishes what it holds in the
/// order held, or, when the callback failed, gives those slots back unpublished.
pub fn close(completed: bool) {
    OPEN.set(false);
    if COUNT.replace(0) == 0 {
        return;
    }
    // Out of the cell: dropping the last hold of a channel may run a binding's release, which may
    // publish, and that publish is not held now.
    let mut held = HELD.take();
    for h in &held {
        if completed {
            h.sh.finish_commit(h.slot, &h.meta);
        } else if !h.sh.hold_aborted(h.slot) {
            h.sh.abort(h.slot);
        }
        h.sh.held.fetch_sub(1, Ordering::Relaxed);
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
    if !h.sh.hold_aborted(h.slot) {
        h.sh.abort(h.slot);
    }
    h.sh.held.fetch_sub(1, Ordering::Relaxed);
    true
}

/// Holds the commit of the claimed `slot` when this thread is in a scope. False: commit it now.
pub(super) fn hold(sh: &Arc<ChannelShared>, slot: u32, meta: &FrameMeta) -> bool {
    if !OPEN.get() {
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
    true
}
