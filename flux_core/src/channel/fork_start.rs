//! A child forked while another thread of its parent makes one of the process's first starts: the
//! reaper, the filler, the fork handlers, the arena, the driver, the domain, the GPU ledger. The thread that makes
//! it does not come along, so the child must open its channels without waiting for it. Each test
//! runs alone in a process of its own, where its start is the first.

#![allow(clippy::disallowed_types, reason = "a test")]

use super::{Channel, Published};
use crate::discovery::signpost_name;
use crate::layout::NO_SCHEMA;
use crate::qos::{MemoryPolicy, QoS};
use crate::sys;

const SLOT: u32 = 4096;

/// In the child: a publisher, `slot` for one of fixed slots that get their memory once a
/// subscriber attaches, and a subscriber unless `alone`, with one frame through. 0 once it arrived,
/// or was published for none.
fn one_frame(slot: bool, alone: bool) -> i32 {
    let n = signpost_name(&format!("/forkstart{}", std::process::id()), NO_SCHEMA).unwrap();
    let config = super::PublisherConfig {
        alloc: if slot {
            super::Alloc::Slot
        } else {
            super::Alloc::Arena
        },
        slot_size: SLOT,
        alloc_on_subscriber: slot,
        ..super::PublisherConfig::default()
    };
    let none = crate::gpu::Stream::default();
    let Ok(mut p) = Channel::create_config(
        &n,
        &config,
        NO_SCHEMA,
        MemoryPolicy::default(),
        none,
        -1,
        None,
    ) else {
        return 2;
    };
    let mut s = None;
    if !alone {
        let Ok(mut sub) = Channel::open(&n, NO_SCHEMA, MemoryPolicy::default()) else {
            return 3;
        };
        sub.set_qos(QoS::new(1).unwrap()).unwrap();
        s = Some(sub);
    }
    // A slot publisher without the filler gives its slots memory on a loan once one attached.
    let until = std::time::Instant::now() + std::time::Duration::from_secs(30);
    let mut w = p.loan();
    while w.is_none() && std::time::Instant::now() < until {
        std::thread::sleep(std::time::Duration::from_millis(1));
        w = p.loan();
    }
    let Some(mut w) = w else { return 4 };
    w.data_mut()[0] = 7;
    if w.commit_len(1) != Published::Ok {
        return 5;
    }
    s.map_or(0, |mut s| {
        i32::from(s.take().map(|v| v.data()[0]) != Some(7))
    })
}

/// Starts the reaper here, so the child, finding its parent's, starts no thread: the thread
/// sanitizer ends a child of a process with threads that starts one.
fn reaper_before_fork() {
    sys::start_reaper();
}

fn check(code: Result<i32, String>) {
    match code {
        Ok(0) => {}
        Ok(code) => panic!(
            "the child exited {code} (1: no frame, 2: no publisher, 3: no subscriber, 4: no slot \
             memory, 5: no commit, 6: the child has the parent's helper, 101: a panic)"
        ),
        Err(why) => panic!("{why}"),
    }
}

#[test]
fn a_child_forked_while_the_reaper_starts_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_reaper_starts_opens_its_channels",
        &[],
    ) {
        return;
    }
    // Here, so the held start is the reaper's and not the fork handlers'.
    sys::watch_fork();
    check(sys::fork_during(sys::start_reaper, || {
        one_frame(false, false)
    }));
}

#[test]
fn a_child_forked_while_the_filler_starts_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_filler_starts_opens_its_channels",
        &[],
    ) {
        return;
    }
    reaper_before_fork();
    let start = || {
        super::filler::available();
    };
    check(sys::fork_during(start, || {
        if super::filler::available() {
            return 6;
        }
        one_frame(true, false)
    }));
}

#[test]
fn a_child_forked_while_the_fork_handlers_are_set_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_fork_handlers_are_set_opens_its_channels",
        &[],
    ) {
        return;
    }
    // No subscription: the child's own reaper would be a thread (see `reaper_before_fork`).
    check(sys::fork_during(sys::watch_fork, || one_frame(false, true)));
}

#[test]
fn a_child_forked_while_the_arena_is_made_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_arena_is_made_opens_its_channels",
        &[],
    ) {
        return;
    }
    reaper_before_fork();
    let start = || {
        crate::arena::arena();
    };
    check(sys::fork_during(start, || {
        if crate::arena::arena().is_some() {
            return 6;
        }
        one_frame(false, false)
    }));
}

#[test]
fn a_child_forked_while_the_driver_loads_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_driver_loads_opens_its_channels",
        &[(crate::gpu::fake::ENV, "1")],
    ) {
        return;
    }
    reaper_before_fork();
    let start = || {
        crate::gpu::probe(0);
    };
    check(sys::fork_during(start, || {
        if crate::gpu::probe(0).route != crate::gpu::Route::None {
            return 6;
        }
        one_frame(false, false)
    }));
}

#[test]
fn a_child_forked_while_the_domain_is_read_opens_its_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_domain_is_read_opens_its_channels",
        &[],
    ) {
        return;
    }
    reaper_before_fork();
    let start = || {
        crate::discovery::domain();
    };
    check(sys::fork_during(start, || one_frame(false, false)));
}

/// Debug builds only, where the ledger checks GPU registrations. Dropping a GPU channel tells it.
#[cfg(debug_assertions)]
#[test]
fn a_child_forked_while_the_gpu_ledger_starts_drops_its_gpu_channels() {
    if !sys::alone(
        "channel::fork_start::a_child_forked_while_the_gpu_ledger_starts_drops_its_gpu_channels",
        &[],
    ) {
        return;
    }
    reaper_before_fork();
    let gone = || crate::gpu::ledger::channel_gone(std::ptr::null());
    check(sys::fork_during(gone, move || {
        gone();
        one_frame(false, false)
    }));
}
