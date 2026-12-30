//! The real orderings under Miri (`cargo miri test`). Subscribers stand for processes, each with
//! its own `ChannelShared` and subscriber number. A broken claim, commit or release ordering is a
//! data race on the payload or the meta; a broken wake Dekker leaves a waiter asleep forever, which
//! Miri reports as a deadlock.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::cell::Cell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};

use super::shared::{AFTER_CLAIM_CAS, CLAIM_HELD, RESCAN};
use super::{Channel, ChannelShared, MAX_RECHECKS, Published};
use crate::executor::Control;
use crate::qos::{MemoryPolicy, QoS};
use crate::reader::ReaderLease;
use crate::segment::Segment;

const SLOT: usize = 16;
const SLOTS: u32 = 3;
const FRAMES: u8 = if cfg!(miri) { 12 } else { 200 };

fn channel(sh: &Arc<ChannelShared>) -> Channel {
    let mut ch = Channel::with_shared(Arc::clone(sh), MemoryPolicy::default());
    let q = QoS::new(SLOTS).and_then(|q| q.max_borrow(2)).unwrap();
    ch.set_qos(q).unwrap();
    ch
}

fn subscriber(seg: &Segment, number: u32) -> Arc<ChannelShared> {
    let sh = ChannelShared::new(Arc::new(seg.alias()), crate::trace::NO_STAMP);
    let _ = sh.lease.set(Arc::new(ReaderLease::unlocked(number)));
    Arc::new(sh)
}

#[test]
fn a_held_view_is_never_rewritten() {
    let publisher_side = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), SLOTS, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let subs = [1, 2].map(|n| subscriber(&publisher_side.seg, n));
    let done = AtomicBool::new(false);
    std::thread::scope(|s| {
        let mut publisher = channel(&publisher_side);
        let done = &done;
        s.spawn(move || {
            for id in 1..=FRAMES {
                let r = publisher.publish(&[id; SLOT]);
                assert!(matches!(r, Published::Ok | Published::Backpressure));
            }
            done.store(true, Ordering::Release);
        });
        for (sh, number) in subs.iter().zip([1, 2]) {
            let mut sub = channel(sh);
            s.spawn(move || {
                // While the publisher claims, as a subscriber joining a running channel does.
                sh.seg.raise_readers(number);
                let mut held = VecDeque::new();
                while !done.load(Ordering::Acquire) || sub.ready() {
                    if let Some(v) = sub.take() {
                        let first = v.data()[0];
                        assert!(v.data().iter().all(|&b| b == first), "a torn frame");
                        held.push_back((v, first));
                    }
                    if (held.len() == 2 || done.load(Ordering::Acquire))
                        && let Some((v, first)) = held.pop_front()
                    {
                        assert!(v.data().iter().all(|&b| b == first), "rewritten while held");
                    }
                    std::thread::yield_now();
                }
            });
        }
    });
}

/// One slot, so every publish claims the slot every take borrows: the Dekker pair meets on
/// each frame, and a claim that misses a borrow writes the payload under it. The depth is
/// past the ticket index, so a take that falls behind scans the slot.
#[test]
fn a_claim_and_a_borrow_of_one_slot_exclude_each_other() {
    let publisher_side = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), 1, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let sh = subscriber(&publisher_side.seg, 1);
    let done = AtomicBool::new(false);
    let one = |sh: &Arc<ChannelShared>| {
        let mut ch = Channel::with_shared(Arc::clone(sh), MemoryPolicy::default());
        ch.set_qos(QoS::new(64).unwrap()).unwrap();
        ch
    };
    let mut sub = one(&sh);
    sh.seg.raise_readers(1);
    std::thread::scope(|s| {
        let mut publisher = one(&publisher_side);
        let done = &done;
        s.spawn(move || {
            for id in 1..=FRAMES {
                let r = publisher.publish(&[id; SLOT]);
                assert!(matches!(r, Published::Ok | Published::Backpressure));
            }
            done.store(true, Ordering::Release);
        });
        while !done.load(Ordering::Acquire) {
            if let Some(v) = sub.take() {
                let first = v.data()[0];
                assert!(v.data().iter().all(|&b| b == first), "a torn frame");
            }
        }
    });
}

fn heap() -> Arc<ChannelShared> {
    Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), SLOTS, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ))
}

/// The wake gate: the publisher bumps the word and then reads the waiter counts, the waiter
/// counts itself and then reads the word. One waiter counts under its subscriber number, the
/// other, in the publisher's process, under the header. The waits have no timeout.
#[test]
fn a_waiting_subscriber_sees_the_last_frame() {
    fn wait_for_last(sh: &Arc<ChannelShared>, mut sub: Channel) {
        let mut last = 0;
        while last < FRAMES {
            let seq = sh.wake_seq();
            match sub.take() {
                Some(v) => last = v.data()[0],
                None => {
                    sh.wait(seq, -1);
                }
            }
        }
    }
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let (numbered, numberless) = (channel(&sh), channel(&publisher_side));
    std::thread::scope(|s| {
        let mut publisher = channel(&publisher_side);
        s.spawn(move || {
            for id in 1..=FRAMES {
                // A stale counter can make every slot look held for a moment.
                while publisher.publish(&[id; SLOT]) == Published::Backpressure {
                    std::thread::yield_now();
                }
            }
        });
        s.spawn(|| wait_for_last(&publisher_side, numberless));
        wait_for_last(&sh, numbered);
    });
}

/// A view released on another thread while the executor arms the wake at `max_borrow`.
#[test]
fn a_release_wakes_an_executor_at_max_borrow() {
    let sh = heap();
    let mut publisher = channel(&sh);
    let mut sub = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    sub.set_qos(QoS::new(SLOTS).and_then(|q| q.max_borrow(1)).unwrap())
        .unwrap();
    let ctl = Control::new();
    for id in 1..=16 {
        assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
        let v = sub.take().unwrap();
        std::thread::scope(|s| {
            s.spawn(move || drop(v));
            while sub.wake_on_release(&ctl) {
                ctl.wait(-1);
            }
        });
    }
}

/// The commit writes the ticket index before it moves `latest`, so a take that read `latest`
/// finds every frame through the index. Nothing is overwritten, so nothing may be lost.
#[test]
fn a_take_finds_every_frame_through_the_index() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    let done = AtomicBool::new(false);
    // Reading starts where the subscription joined, so it joins first.
    let mut sub = channel(&sh);
    sh.seg.raise_readers(1);
    std::thread::scope(|s| {
        let mut publisher = channel(&publisher_side);
        let done = &done;
        s.spawn(move || {
            for id in 1..=u8::try_from(SLOTS).unwrap() {
                assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
            }
            done.store(true, Ordering::Release);
        });
        let mut next = 1;
        while !done.load(Ordering::Acquire) || sub.ready() {
            if let Some(v) = sub.take() {
                assert_eq!(v.data()[0], next, "a frame was skipped");
                next += 1;
            }
            std::thread::yield_now();
        }
        assert_eq!(sub.lost(), 0);
    });
}

/// A loan committed off the publisher's thread: once its ticket is out the publisher may claim the
/// slot again, so the commit's trace stamp must come from the bytes it committed. The subscriber
/// holds the other slot, so the claim can only take the slot being committed.
#[test]
fn a_commit_reads_its_stamp_before_the_slot_is_claimed_again() {
    // `header.stamp` at byte 0: sec, then nanosec, each the byte `b` four times.
    let stamp = |b: u8| {
        let half = u64::from(u32::from_le_bytes([b; 4]));
        half * 1_000_000_000 + half
    };
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), 2, 0, 0).unwrap()),
        0,
    ));
    let mut publisher = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut sub = Channel::with_shared(sh, MemoryPolicy::default());
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    let held = sub.take().unwrap();
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(2);
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let committer = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        assert_eq!(loan.commit_len(SLOT), Published::Ok);
        crate::trace::drain()
    });
    at_rx.recv().unwrap(); // the ticket is out
    let mut next = publisher.loan().unwrap();
    // Before the go, so a late read sees 3 in every run; after it, so Miri sees the two overlap.
    next.data_mut().fill(3);
    go_tx.send(()).unwrap();
    next.data_mut().fill(3);
    let commits: Vec<u64> = committer
        .join()
        .unwrap()
        .into_iter()
        .filter(|(n, _)| *n == "commit")
        .map(|(_, a)| *a.last().unwrap())
        .collect();
    assert_eq!(commits, [stamp(2)], "a stamp read after the commit");
    assert_eq!(next.commit_len(SLOT), Published::Ok);
    drop(held);
}

/// As the stamp: once the ticket is out the publisher may commit the next frame into the slot, and
/// a header the first commit wrote after that would stand over the next frame's.
#[test]
fn a_commit_writes_its_header_before_the_slot_is_claimed_again() {
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), 2, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let mut publisher = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut sub = Channel::with_shared(sh, MemoryPolicy::default());
    let q = QoS::new(1).and_then(|q| q.max_borrow(2)).unwrap();
    sub.set_qos(q).unwrap();
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    let held = sub.take().unwrap();
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(2);
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let committer = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        loan.commit_len(SLOT)
    });
    at_rx.recv().unwrap(); // the ticket is out
    assert_eq!(publisher.publish(&[3; 4]), Published::Ok);
    go_tx.send(()).unwrap();
    assert_eq!(committer.join().unwrap(), Published::Ok);
    let next = sub.take().unwrap();
    assert_eq!(next.data(), &[3; 4], "the header of the commit before it");
    drop(held);
}

/// A borrow that lands between a claim's CAS and its re-check comes from a reader that may have let
/// go of an older slot just before, one the claim already passed over as held: the claim takes
/// that slot, not a newer frame's.
#[test]
fn a_claim_that_loses_its_slot_to_a_borrow_takes_the_oldest_free_one() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    let mut sub = channel(&sh);
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    let held = sub.take().unwrap();
    for id in 2..=3 {
        assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
    }
    // A fresh heap claims its slots in order: frame 1 is in slot 0, frame 2 in slot 1.
    let borrower = Arc::clone(&sh);
    AFTER_CLAIM_CAS.set(Some(Box::new(move || {
        drop(held);
        borrower.reader(1).fetch_add(1, Ordering::SeqCst);
    })));
    assert_eq!(publisher.publish(&[4; SLOT]), Published::Ok);
    // The borrow under the claim ends.
    sh.reader(1).fetch_sub(1, Ordering::SeqCst);
    let frames: Vec<u8> = std::iter::from_fn(|| sub.take().map(|v| v.data()[0])).collect();
    assert_eq!(frames, [2, 3, 4], "a newer frame was overwritten");
    assert_eq!(sub.lost(), 0);
}

/// The claim reads `readers_high` again after its CAS. A subscriber whose number the first read
/// did not reach joins and borrows under the claim, and the slot is left to it.
#[test]
fn a_claim_sees_a_subscriber_that_joined_and_borrowed_after_its_cas() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    let mut publisher = channel(&publisher_side);
    for id in 1..=3 {
        assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
    }
    // A fresh heap claims its slots in order: frame 1 is in slot 0, the next claim's.
    let ticket_of = |slot| {
        publisher_side
            .seg
            .slot(slot)
            .commit_ticket
            .load(Ordering::Relaxed)
    };
    let before = ticket_of(0);
    let joiner = Arc::clone(&sh);
    AFTER_CLAIM_CAS.set(Some(Box::new(move || {
        joiner.seg.raise_readers(1);
        joiner.reader(0).fetch_add(1, Ordering::SeqCst);
    })));
    assert_eq!(publisher.publish(&[4; SLOT]), Published::Ok);
    assert_eq!(ticket_of(0), before, "written under the borrow");
    sh.reader(0).fetch_sub(1, Ordering::SeqCst);
}

/// A reader that lets go of an older slot and borrows the next one between the claim's reads of
/// the two: the claim finds both held, and takes the older one, not a newer frame's.
#[test]
fn a_slot_let_go_after_a_claim_went_by_it_is_taken_before_a_newer_frame() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    let mut sub = channel(&sh);
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    let held = sub.take().unwrap();
    for id in 2..=3 {
        assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
    }
    // A fresh heap claims its slots in order: frame 1 is in slot 0, frame 2 in slot 1.
    let borrower = Arc::clone(&sh);
    CLAIM_HELD.set(Some(Box::new(move || {
        drop(held);
        borrower.reader(1).fetch_add(1, Ordering::SeqCst);
    })));
    assert_eq!(publisher.publish(&[4; SLOT]), Published::Ok);
    sh.reader(1).fetch_sub(1, Ordering::SeqCst);
    let frames: Vec<u8> = std::iter::from_fn(|| sub.take().map(|v| v.data()[0])).collect();
    assert_eq!(frames, [2, 3, 4], "a newer frame was overwritten");
    assert_eq!(sub.lost(), 0);
}

/// A subscriber that lets go of the oldest slot each time the claim finds it held, and takes it
/// again each time the claim starts over: the claim starts over `MAX_RECHECKS` times, then takes
/// the next slot.
#[test]
fn a_claim_whose_oldest_slot_keeps_being_let_go_and_taken_again_ends() {
    fn let_go(sh: Arc<ChannelShared>) {
        CLAIM_HELD.set(Some(Box::new(move || {
            sh.reader(0).fetch_sub(1, Ordering::SeqCst);
            let_go(sh);
        })));
    }
    fn take_again(sh: Arc<ChannelShared>, starts: Rc<Cell<u32>>) {
        RESCAN.set(Some(Box::new(move || {
            starts.set(starts.get() + 1);
            assert!(starts.get() <= 1000, "a claim started over 1000 times");
            sh.reader(0).fetch_add(1, Ordering::SeqCst);
            take_again(sh, starts);
        })));
    }
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    for id in 1..=3 {
        assert_eq!(publisher.publish(&[id; SLOT]), Published::Ok);
    }
    // Frame 1, in slot 0.
    sh.reader(0).fetch_add(1, Ordering::SeqCst);
    let starts = Rc::new(Cell::new(0));
    let_go(Arc::clone(&sh));
    take_again(Arc::clone(&sh), Rc::clone(&starts));
    assert_eq!(publisher.publish(&[4; SLOT]), Published::Ok);
    CLAIM_HELD.set(None);
    RESCAN.set(None);
    assert_eq!(starts.get(), MAX_RECHECKS);
    assert_eq!(sh.reader(0).load(Ordering::SeqCst), 0);
    let ticket = |s| {
        publisher_side
            .seg
            .slot(s)
            .commit_ticket
            .load(Ordering::SeqCst)
    };
    assert_eq!(
        [ticket(0), ticket(1), ticket(2)],
        [1, 4, 3],
        "frame 2's slot goes"
    );
}

/// A commit reads the clock, another commit overtakes it with a later reading and moves the sweep
/// gate, and the first then compares its earlier time with the gate: the gate stays.
#[test]
fn a_commit_overtaken_at_the_sweep_gate_leaves_the_gate_where_it_was_put() {
    // The gate opens a second after the last sweep, so the clock must read past that.
    if cfg!(miri) {
        std::thread::sleep(std::time::Duration::from_secs(2));
    }
    let sh = heap();
    let mut publisher = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut other = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let waiter = sh.add_waiter();
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(1);
    let moved = Rc::new(Cell::new(0));
    let (to, gate) = (Rc::clone(&moved), Arc::clone(&sh));
    super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
        // The clock is in ns: the second commit's time is later only once one has passed.
        let t = crate::sys::monotonic_ns();
        while crate::sys::monotonic_ns() == t {
            std::hint::spin_loop();
        }
        assert_eq!(other.publish(&[2; SLOT]), Published::Ok);
        to.set(gate.last_sweep_ns.load(Ordering::Relaxed));
    })));
    assert_eq!(loan.commit_len(SLOT), Published::Ok);
    assert_ne!(
        moved.get(),
        0,
        "the overtaking commit did not move the gate"
    );
    assert_eq!(sh.last_sweep_ns.load(Ordering::Relaxed), moved.get());
    sh.remove_waiter(waiter);
}

/// A commit writes its index entry before `latest` moves, over the entry of the ticket one index
/// length older. A take that far behind does not go by the index: the frame is still in its slot,
/// held by another subscriber, and is found.
#[test]
fn a_take_at_the_edge_of_the_index_finds_a_frame_a_commit_in_flight_wrote_over() {
    let publisher_side = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), 3, 0, 0).unwrap()),
        0,
    ));
    assert_eq!(publisher_side.seg.layout().index_len(), 8);
    let holder_sh = subscriber(&publisher_side.seg, 1);
    let late_sh = subscriber(&publisher_side.seg, 2);
    holder_sh.seg.raise_readers(1);
    late_sh.seg.raise_readers(2);
    let mut publisher = Channel::with_shared(publisher_side, MemoryPolicy::default());
    let mut holder = channel(&holder_sh);
    let mut late = Channel::with_shared(late_sh, MemoryPolicy::default());
    late.set_qos(QoS::new(100).unwrap()).unwrap();
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    let held = holder.take().unwrap();
    for b in 2..=8u8 {
        assert_eq!(publisher.publish(&[b; SLOT]), Published::Ok);
    }
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(9);
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let committer = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        assert_eq!(loan.commit_len(SLOT), Published::Ok);
    });
    // Ticket 9 and its index entry, which was ticket 1's, are written; `latest` is still 8.
    at_rx.recv().unwrap();
    let first = late.take().map(|v| v.data()[0]);
    go_tx.send(()).unwrap();
    committer.join().unwrap();
    assert_eq!((first, late.lost()), (Some(1), 0));
    drop(held);
}

/// A take goes no further than the `latest` it read. A ticket already in its slot ahead of that
/// is a commit in flight: one take can see it and miss the one before it.
#[test]
fn a_take_with_nothing_new_leaves_a_commit_in_flight_alone() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    let mut sub = channel(&sh);
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    assert_eq!(sub.take().map(|v| v.data()[0]), Some(1));
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(2);
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let committer = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        assert_eq!(loan.commit_len(SLOT), Published::Ok);
    });
    at_rx.recv().unwrap();
    let early = sub.take().map(|v| v.data()[0]);
    go_tx.send(()).unwrap();
    committer.join().unwrap();
    assert_eq!(early, None);
    assert_eq!(sub.take().map(|v| v.data()[0]), Some(2));
}

/// The scan stops at `latest` too. Frame 2 is gone, so the take scans, and the only frame in a
/// slot is a commit in flight ahead of `latest`.
#[test]
fn a_scan_for_the_next_frame_leaves_a_commit_in_flight_alone() {
    let publisher_side = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(u32::try_from(SLOT).unwrap(), 2, 0, 0).unwrap()),
        0,
    ));
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = Channel::with_shared(publisher_side, MemoryPolicy::default());
    let mut sub = Channel::with_shared(sh, MemoryPolicy::default());
    sub.set_qos(QoS::new(1).unwrap()).unwrap();
    assert_eq!(publisher.publish(&[1; SLOT]), Published::Ok);
    assert_eq!(sub.take().map(|v| v.data()[0]), Some(1));
    assert_eq!(publisher.publish(&[2; SLOT]), Published::Ok);
    let mut loan = publisher.loan().unwrap();
    loan.data_mut().fill(3);
    let other = publisher.loan().unwrap();
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let committer = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        assert_eq!(loan.commit_len(SLOT), Published::Ok);
    });
    // Ticket 3 is in its slot, the other slot is claimed, and `latest` is still 2.
    at_rx.recv().unwrap();
    let early = sub.take().map(|v| v.data()[0]);
    go_tx.send(()).unwrap();
    committer.join().unwrap();
    drop(other);
    assert_eq!(early, None);
    assert_eq!(sub.take().map(|v| v.data()[0]), Some(3));
}

/// Two loans of a publisher that said its commits may overlap. The second commit sleeps until the
/// first is out, so `latest` never passes the first one's ticket before its frame is in its slot.
#[test]
fn a_commit_waits_for_the_one_before_it_when_the_two_may_overlap() {
    // Miri's stand-in for the PI futex sets no waiters bit to wait for.
    if cfg!(miri) {
        return;
    }
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    publisher.set_concurrent_publish(true).unwrap();
    let mut sub = channel(&sh);
    let mut first = publisher.loan().unwrap();
    first.data_mut().fill(1);
    let mut second = publisher.loan().unwrap();
    second.data_mut().fill(2);
    let (at_tx, at_rx) = mpsc::channel::<()>();
    let (go_tx, go_rx) = mpsc::channel::<()>();
    let a = std::thread::spawn(move || {
        super::shared::AFTER_TICKET.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        assert_eq!(first.commit_len(SLOT), Published::Ok);
    });
    // The first commit has its ticket, and its frame is in no slot yet.
    at_rx.recv().unwrap();
    let b = std::thread::spawn(move || assert_eq!(second.commit_len(SLOT), Published::Ok));
    let limit = std::time::Instant::now() + std::time::Duration::from_secs(20);
    while publisher_side.commit_turn.word() & libc::FUTEX_WAITERS == 0 {
        assert!(
            std::time::Instant::now() < limit,
            "the second commit did not wait for the first"
        );
        std::thread::yield_now();
    }
    let early = sub.take().map(|v| v.data()[0]);
    go_tx.send(()).unwrap();
    a.join().unwrap();
    b.join().unwrap();
    assert_eq!(early, None);
    let got: Vec<u8> = std::iter::from_fn(|| sub.take().map(|v| v.data()[0])).collect();
    assert_eq!((got, sub.lost()), (vec![1, 2], 0));
}

/// As above with nothing held back, and a subscriber that takes while the two commits run:
/// without the turn, a take between them passes over the frame of the smaller ticket.
#[test]
fn a_take_between_two_commits_that_take_turns_passes_over_no_frame() {
    let publisher_side = heap();
    let sh = subscriber(&publisher_side.seg, 1);
    sh.seg.raise_readers(1);
    let mut publisher = channel(&publisher_side);
    publisher.set_concurrent_publish(true).unwrap();
    let mut sub = channel(&sh);
    let rounds: u64 = if cfg!(miri) { 3 } else { 20_000 };
    let seen = std::sync::atomic::AtomicU64::new(0);
    let done = AtomicBool::new(false);
    let limit = std::time::Instant::now() + std::time::Duration::from_secs(120);
    let counted = std::thread::scope(|s| {
        let (seen, done) = (&seen, &done);
        let taker = s.spawn(move || {
            let mut taken = 0u64;
            while !done.load(Ordering::Acquire) {
                taken += u64::from(sub.take().is_some());
                seen.store(taken + sub.lost(), Ordering::Release);
                std::thread::yield_now();
            }
            (taken, sub.lost())
        });
        for round in 0..rounds {
            let loans = [publisher.loan().unwrap(), publisher.loan().unwrap()];
            std::thread::scope(|c| {
                for loan in loans {
                    c.spawn(move || assert_eq!(loan.commit_len(SLOT), Published::Ok));
                }
            });
            // Both frames are taken, or counted lost, before their slots are loaned again.
            while seen.load(Ordering::Acquire) < 2 * (round + 1) {
                if std::time::Instant::now() > limit {
                    done.store(true, Ordering::Release);
                    panic!("round {round}: a frame was neither taken nor counted lost");
                }
                std::thread::yield_now();
            }
        }
        done.store(true, Ordering::Release);
        taker.join().unwrap()
    });
    assert_eq!(counted, (2 * rounds, 0));
}
