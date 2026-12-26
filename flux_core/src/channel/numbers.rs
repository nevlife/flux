//! Subscriber numbers past the default 16, each standing for a process with its own
//! `ChannelShared`.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use super::{Channel, ChannelShared, Published};
use crate::discovery::{open_publisher_segment, signpost_name};
use crate::layout::NO_SCHEMA;
use crate::qos::MemoryPolicy;
use crate::reader::ReaderLease;
use crate::segment::Segment;

fn topic(test: &str) -> String {
    signpost_name(&format!("/n{}_{test}", std::process::id()), NO_SCHEMA).unwrap()
}

fn subscriber(seg: &Segment, number: u32) -> Arc<ChannelShared> {
    let sh = ChannelShared::new(Arc::new(seg.alias()), crate::trace::NO_STAMP);
    let _ = sh.lease.set(Arc::new(ReaderLease::unlocked(number)));
    seg.raise_readers(number);
    Arc::new(sh)
}

/// Numbers 16 and 17 park at once while number 18, whose holder died, is reclaimed: each keeps
/// its own count of waits, so the next publish still wakes both.
#[test]
fn two_numbers_parked_at_once_are_both_woken_after_another_is_reclaimed() {
    const BOUND: Duration = Duration::from_secs(20);
    let seg = open_publisher_segment(&topic("parked"), 64, 2, 64, 0, NO_SCHEMA, None, 2).unwrap();
    let subs = [16, 17].map(|n| subscriber(&seg, n));
    seg.raise_readers(18);
    let publisher = Arc::new(ChannelShared::new(Arc::new(seg), crate::trace::NO_STAMP));
    let mut p = Channel::with_shared(Arc::clone(&publisher), MemoryPolicy::default());
    let seq = publisher.wake_seq();
    std::thread::scope(|s| {
        let woken = subs.each_ref().map(|sh| {
            // A bound on a lost wake only: a woken waiter returns at once.
            let ns = i64::try_from(BOUND.as_nanos()).unwrap();
            s.spawn(move || sh.wait(seq, ns))
        });
        let seg = &publisher.seg;
        let start = Instant::now();
        while !(seg.waiter(16).load(Ordering::SeqCst) > 0
            && seg.waiter(17).load(Ordering::SeqCst) > 0)
        {
            assert!(start.elapsed() < BOUND, "numbers 16 and 17 never parked");
            std::thread::sleep(Duration::from_millis(1));
        }
        // What the publisher does for a number whose holder died.
        seg.clear_reader(18);
        assert_eq!(p.publish(b"wake"), Published::Ok);
        for (n, w) in [16, 17].into_iter().zip(woken) {
            assert!(w.join().unwrap(), "number {n} was not woken");
        }
    });
}
