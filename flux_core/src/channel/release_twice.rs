//! A view's storage copied and both copies released, as a C caller can do with `flux_view`.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::sync::Arc;
use std::sync::atomic::Ordering;

use super::{COUNT_CORRUPT, Channel, ChannelShared, Frame, Published};
use crate::qos::{MemoryPolicy, QoS};
use crate::reader::ReaderLease;
use crate::segment::Segment;

fn pair(slots: u32) -> (Channel, Channel) {
    let seg = Segment::create_heap(8, slots, 0, 0).unwrap();
    let sub = ChannelShared::new(Arc::new(seg.alias()), crate::trace::NO_STAMP);
    let _ = sub.lease.set(Arc::new(ReaderLease::unlocked(1)));
    sub.seg.raise_readers(1);
    let p = ChannelShared::new(Arc::new(seg), crate::trace::NO_STAMP);
    let p = Channel::with_shared(Arc::new(p), MemoryPolicy::default());
    let mut s = Channel::with_shared(Arc::new(sub), MemoryPolicy::default());
    s.set_qos(QoS::new(slots).unwrap()).unwrap();
    (p, s)
}

fn copy(v: &Frame) -> Frame {
    Frame {
        sh: Arc::clone(&v.sh),
        slot: v.slot,
        ticket: v.ticket,
        meta: v.meta,
    }
}

#[test]
fn a_count_found_at_zero_is_refused_and_its_slot_held() {
    let (mut p, mut s) = pair(2);
    assert_eq!(p.publish(b"a"), Published::Ok);
    let v = s.take().unwrap();
    let (slot, twin) = (v.slot, copy(&v));
    drop(v);
    drop(twin);
    for _ in 0..4 {
        assert_eq!(p.publish(b"b"), Published::Ok);
        assert_eq!(s.take().map(|v| v.data().to_vec()), Some(b"b".to_vec()));
    }
    assert_eq!(s.sh.reader(slot).load(Ordering::Relaxed), 1);
    assert_eq!(s.sh.seg.slot(slot).commit_ticket.load(Ordering::Relaxed), 1);
    assert_eq!(s.misreleased(), 1);
}

#[test]
fn a_release_of_a_rewritten_slot_leaves_the_new_borrow_standing() {
    let (mut p, mut s) = pair(1);
    assert_eq!(p.publish(b"a"), Published::Ok);
    let v = s.take().unwrap();
    let twin = copy(&v);
    drop(v);
    assert_eq!(p.publish(b"b"), Published::Ok);
    let held = s.take().unwrap();
    drop(twin);
    assert_eq!(p.publish(b"c"), Published::Backpressure);
    assert_eq!(held.data(), b"b");
    assert_eq!(s.misreleased(), 1);
}

/// 2^31 is the first count the protocol does not make. A release that finds it leaves it there.
#[test]
fn a_count_found_at_the_first_corrupt_value_is_refused() {
    let (mut p, mut s) = pair(2);
    assert_eq!(p.publish(b"a"), Published::Ok);
    let v = s.take().unwrap();
    let slot = v.slot;
    s.sh.reader(slot).store(COUNT_CORRUPT, Ordering::Relaxed);
    drop(v);
    assert_eq!(s.sh.reader(slot).load(Ordering::Relaxed), COUNT_CORRUPT);
    assert_eq!(s.sh.outstanding.load(Ordering::Relaxed), 1);
    assert_eq!(s.misreleased(), 1);
}
