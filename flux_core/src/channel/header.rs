#![allow(clippy::disallowed_types, reason = "a test")]

use std::sync::Arc;
use std::sync::atomic::Ordering;

use super::{Channel, ChannelShared, Published};
use crate::layout::{DType, MAX_DIMS};
use crate::qos::{MemoryPolicy, QoS};
use crate::segment::Segment;

fn pair() -> (Arc<ChannelShared>, Channel, Channel) {
    pair_with_aux(0)
}

fn pair_with_aux(aux_size: u32) -> (Arc<ChannelShared>, Channel, Channel) {
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(64, 2, aux_size, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let s = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    (sh, p, s)
}

fn scribble(sh: &ChannelShared, slot: u32) {
    // SAFETY: single-threaded test; stands in for another process writing the header.
    let m = unsafe { &mut *sh.seg.slot(slot).meta.get() };
    m.ndim = 8;
    m.shape = [1 << 20; MAX_DIMS];
    m.nbytes = u64::MAX;
}

/// A device-backed segment maps no payload, so a peer that flips its storage kind afterwards
/// would have a view read past the mapping.
#[test]
fn a_storage_kind_rewritten_after_attach_is_not_believed() {
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};

    use crate::layout::{FrameMeta, SegmentLayout, StorageKind};
    let layout = SegmentLayout {
        slot_size: 64,
        slot_count: 2,
        max_subscribers: 1,
        aux_size: 0,
    };
    // SAFETY: a valid C string and no other arguments.
    let raw = unsafe { libc::memfd_create(c"flux-kind".as_ptr(), libc::MFD_CLOEXEC) };
    // SAFETY: a fresh descriptor this process owns.
    let file = std::fs::File::from(unsafe { OwnedFd::from_raw_fd(raw) });
    file.set_len(layout.payload_offset() as u64).unwrap();
    let mine = crate::sys::map_shared(file.as_raw_fd(), layout.payload_offset()).unwrap();
    // SAFETY: a fresh mapping of payload_offset bytes, as a device-backed header needs.
    unsafe {
        crate::segment::init_header(mine, layout, 7, Some((0, [1; 16])), None, layout.slot_count)
    };
    let (base, len, header) = crate::discovery::map_validate(file.as_raw_fd(), "kind", 7).unwrap();
    let id = crate::segment::SegmentId::default();
    let seg = Segment::adopt_shm(base, len, header, String::new(), id);
    let mut ch = Channel::from_segment(seg, MemoryPolicy::default(), crate::trace::NO_STAMP);
    let seg = &ch.sh.seg;
    let meta = FrameMeta {
        ndim: 1,
        itemsize: 1,
        nbytes: 64,
        shape: [64, 0, 0, 0, 0, 0, 0, 0],
        ..FrameMeta::default()
    };
    // SAFETY: nothing else uses the slot; stands in for the publisher's commit.
    unsafe { seg.slot(0).meta.get().write(meta) };
    seg.slot(0).commit_ticket.store(1, Ordering::Release);
    seg.ctrl().latest.store(1, Ordering::Release);
    let kind = std::mem::offset_of!(crate::layout::ControlHeader, storage_kind);
    let at = mine.as_ptr().wrapping_add(kind);
    // SAFETY: inside the peer's mapping of the header; stands in for its write.
    unsafe { at.write(StorageKind::HostInline as u8) };
    let v = ch.take().unwrap();
    assert!(v.data().is_empty());
    // SAFETY: mapped above with this length; nothing refers to it.
    unsafe { crate::sys::munmap(mine, layout.payload_offset()) };
}

#[test]
fn a_view_keeps_the_header_take_checked() {
    let (sh, mut p, mut s) = pair();
    assert_eq!(
        p.publish_typed(&[0; 24], DType::F32, &[2, 3]),
        Published::Ok
    );
    let v = s.take().unwrap();
    scribble(&sh, v.slot);
    assert_eq!(v.meta().shape(), &[2, 3]);
    assert_eq!(v.data().len(), 24);
}

#[test]
fn a_header_that_disagrees_with_itself_is_refused() {
    let (sh, mut p, mut s) = pair();
    assert_eq!(p.publish(&[0; 8]), Published::Ok);
    for slot in 0..2 {
        // SAFETY: as scribble.
        let m = unsafe { &mut *sh.seg.slot(slot).meta.get() };
        m.shape[0] = 9;
    }
    assert!(s.take().is_none());
    assert_eq!(s.refused().bad_frame, 1);
}

#[test]
fn a_bad_frame_is_passed_over_once() {
    let (sh, mut p, mut s) = pair();
    s.set_qos(QoS::new(2).unwrap()).unwrap();
    assert_eq!(p.publish(&[0; 8]), Published::Ok);
    assert_eq!(p.publish(&[1; 8]), Published::Ok);
    let first = (0..2)
        .find(|&slot| sh.seg.slot(slot).commit_ticket.load(Ordering::Relaxed) == 1)
        .unwrap();
    // SAFETY: as scribble.
    unsafe { &mut *sh.seg.slot(first).meta.get() }.dtype = 0xEE;
    assert_eq!(s.take().unwrap().data(), &[1; 8]);
    assert!(s.take().is_none());
    assert_eq!(s.refused().bad_frame, 1);
    assert_eq!(s.lost(), 0);
    assert_eq!(sh.reader(first).load(Ordering::Relaxed), 0);
}

#[test]
fn a_qos_set_mid_stream_neither_repeats_nor_hides_frames() {
    let (_sh, mut p, mut s) = pair();
    s.set_qos(QoS::new(2).unwrap()).unwrap();
    assert_eq!(p.publish(&[0; 8]), Published::Ok);
    assert_eq!(s.take().unwrap().data(), &[0; 8]);
    s.set_qos(QoS::new(1).unwrap().transient_local(1)).unwrap();
    assert_eq!(p.publish(&[1; 8]), Published::Ok);
    assert_eq!(p.publish(&[2; 8]), Published::Ok);
    assert_eq!(s.take().unwrap().data(), &[2; 8]);
    assert_eq!(s.lost(), 1);
    assert!(s.take().is_none());
}

/// A skipped frame spends a retry as a lost race does, so a run of bad frames as long as
/// the budget ends the take as contended.
#[test]
fn a_take_out_of_retries_counts_contended() {
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(8, 64, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let mut p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut s = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    s.set_qos(QoS::new(64).unwrap()).unwrap();
    for i in 0..64 {
        assert_eq!(p.publish(&[i; 8]), Published::Ok);
    }
    for slot in 0..64 {
        // SAFETY: as scribble.
        unsafe { &mut *sh.seg.slot(slot).meta.get() }.dtype = 0xEE;
    }
    assert!(s.take().is_none());
    assert_eq!((s.refused().bad_frame, s.refused().contended), (64, 1));
}

#[test]
fn a_frame_of_unknown_dtype_is_refused() {
    let (sh, mut p, mut s) = pair();
    assert_eq!(p.publish(&[0; 8]), Published::Ok);
    for slot in 0..2 {
        // SAFETY: as scribble.
        unsafe { &mut *sh.seg.slot(slot).meta.get() }.dtype = 0xEE;
    }
    assert!(s.take().is_none());
    assert_eq!(s.refused().bad_frame, 1);
}

#[test]
fn a_loans_aux_bytes_arrive_with_its_frame() {
    let (_sh, mut p, mut s) = pair_with_aux(100);
    assert_eq!(p.aux_size(), 100);
    let mut w = p.loan().unwrap();
    assert_eq!(w.aux_mut().len(), 100);
    w.aux_mut()[..5].copy_from_slice(b"hdr01");
    w.set_aux_len(5);
    w.data_mut()[..3].copy_from_slice(&[9; 3]);
    assert_eq!(w.commit_len(3), Published::Ok);
    let v = s.take().unwrap();
    assert_eq!(
        (v.data(), v.aux(), v.meta().aux_len),
        (&[9u8; 3][..], &b"hdr01"[..], 5)
    );
    drop(v);
    // A copying publish and a fresh loan carry none.
    assert_eq!(p.publish(&[1; 4]), Published::Ok);
    assert!(s.take().unwrap().aux().is_empty());
    let w = p.loan().unwrap();
    assert_eq!(w.commit_len(1), Published::Ok);
    assert!(s.take().unwrap().aux().is_empty());
}

#[test]
fn an_aux_length_past_the_region_is_refused_at_commit() {
    let (_sh, mut p, mut s) = pair_with_aux(16);
    for n in [17, usize::from(u16::MAX) + 1, usize::MAX] {
        let mut w = p.loan().unwrap();
        w.set_aux_len(n);
        assert_eq!(w.commit_len(1), Published::TooLarge, "{n}");
    }
    let mut w = p.loan().unwrap();
    w.set_aux_len(16);
    assert_eq!(w.commit_len(1), Published::Ok);
    assert_eq!(s.take().unwrap().aux().len(), 16);
    let (_sh, mut p, _s) = pair_with_aux(0);
    let mut w = p.loan().unwrap();
    assert!(w.aux_mut().is_empty());
    w.set_aux_len(1);
    assert_eq!(w.commit(), Published::TooLarge);
}

#[test]
fn an_aux_length_rewritten_past_the_region_is_refused() {
    let (sh, mut p, mut s) = pair_with_aux(16);
    assert_eq!(p.publish(&[0; 8]), Published::Ok);
    for slot in 0..2 {
        // SAFETY: as scribble.
        unsafe { &mut *sh.seg.slot(slot).meta.get() }.aux_len = 17;
    }
    assert!(s.take().is_none());
    assert_eq!(s.refused().bad_frame, 1);
}

#[test]
fn a_loan_commits_on_another_thread() {
    let (_sh, mut p, mut s) = pair();
    let mut w = p.loan().unwrap();
    w.data_mut()[..8].copy_from_slice(&[3; 8]);
    let published = std::thread::spawn(move || w.commit_len(8)).join().unwrap();
    assert_eq!(published, Published::Ok);
    assert_eq!(s.take().unwrap().data(), &[3; 8]);
}

/// Two loans commit on two threads and the older ticket's `latest` lands last: a take reads up to
/// `latest`, so the newer frame must stay the one it reaches.
#[test]
fn an_older_commit_finishing_last_leaves_the_newer_frame_visible() {
    let (sh, mut p, mut s) = pair();
    let mut older = p.loan().unwrap();
    let mut newer = p.loan().unwrap();
    older.data_mut()[..8].copy_from_slice(&[1; 8]);
    newer.data_mut()[..8].copy_from_slice(&[2; 8]);
    let (at_tx, at_rx) = std::sync::mpsc::channel::<()>();
    let (go_tx, go_rx) = std::sync::mpsc::channel::<()>();
    let first = std::thread::spawn(move || {
        super::shared::BEFORE_LATEST.set(Some(Box::new(move || {
            at_tx.send(()).unwrap();
            go_rx.recv().unwrap();
        })));
        older.commit_len(8)
    });
    at_rx.recv().unwrap(); // ticket 1 is in its slot, its `latest` not stored yet
    assert_eq!(newer.commit_len(8), Published::Ok);
    go_tx.send(()).unwrap();
    assert_eq!(first.join().unwrap(), Published::Ok);
    assert_eq!(sh.seg.ctrl().latest.load(Ordering::Acquire), 2);
    let mut last = None;
    while let Some(v) = s.take() {
        last = Some(v.data()[0]);
    }
    assert_eq!(last, Some(2), "the frame of ticket 2 is never taken");
}

#[test]
fn commit_and_take_carry_the_frames_stamp() {
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(64, 2, 0, 0).unwrap()),
        4,
    ));
    let mut p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut s = Channel::with_shared(sh, MemoryPolicy::default());
    // A header stamp at byte 4 of the frame: sec, then nanosec. The trace carries it in ns.
    let (sec, nanosec) = (1_700_000_000i32, 123_456_789u32);
    let stamp = 1_700_000_000_123_456_789u64;
    let mut frame = [0u8; 12];
    frame[4..8].copy_from_slice(&sec.to_le_bytes());
    frame[8..].copy_from_slice(&nanosec.to_le_bytes());
    crate::trace::drain();
    assert_eq!(p.publish(&frame), Published::Ok);
    drop(s.take().unwrap());
    assert_eq!(p.publish(&frame[..11]), Published::Ok);
    drop(s.take().unwrap());
    let stamps: Vec<_> = crate::trace::drain()
        .into_iter()
        .filter(|(n, _)| ["commit", "take"].contains(n))
        .map(|(n, a)| (n, *a.last().unwrap()))
        .collect();
    assert_eq!(
        stamps,
        [
            ("commit", stamp),
            ("take", stamp),
            ("commit", 0),
            ("take", 0)
        ]
    );
}

#[test]
fn a_frame_gives_its_stamp_and_none_without_one() {
    let stamped = |offset| {
        let sh = Arc::new(ChannelShared::new(
            Arc::new(Segment::create_heap(64, 2, 0, 0).unwrap()),
            offset,
        ));
        let p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
        (p, Channel::with_shared(sh, MemoryPolicy::default()))
    };
    let frame = |sec: i32, nanosec: u32| {
        let mut f = [0u8; 12];
        f[4..8].copy_from_slice(&sec.to_le_bytes());
        f[8..].copy_from_slice(&nanosec.to_le_bytes());
        f
    };
    let (mut p, mut s) = stamped(4);
    let mut stamp_of = |bytes: &[u8]| {
        assert_eq!(p.publish(bytes), Published::Ok);
        s.take().unwrap().stamp_ns()
    };
    assert_eq!(stamp_of(&frame(7, 8)), Some(7_000_000_008));
    assert_eq!(stamp_of(&frame(-1, 8)), None, "a negative stamp");
    assert_eq!(stamp_of(&frame(7, 8)[..11]), None, "too short to hold it");
    let (mut p, mut s) = stamped(crate::trace::NO_STAMP);
    assert_eq!(p.publish(&frame(7, 8)), Published::Ok);
    assert_eq!(
        s.take().unwrap().stamp_ns(),
        None,
        "a type without a header"
    );
}

#[test]
fn a_committed_loan_can_keep_its_memory_past_the_channel() {
    let (sh, mut p, s) = pair();
    let mut w = p.loan().unwrap();
    w.data_mut()[0] = 7;
    let at = w.data_mut().as_ptr();
    let keep = w.mapped();
    assert_eq!(w.commit_len(1), Published::Ok);
    drop((sh, p, s));
    // SAFETY: keep holds the memory; Miri reports a use after free otherwise.
    assert_eq!(unsafe { *at }, 7);
    drop(keep);
}

/// How long a test waits for what a working wake does at once.
pub(super) const WAKE_BOUND: std::time::Duration = std::time::Duration::from_secs(30);

/// Whether thread `tid` of this process is blocked in system call `nr`, as a sleeping waiter is.
fn blocked_in(tid: libc::pid_t, nr: libc::c_long) -> bool {
    std::fs::read_to_string(format!("/proc/self/task/{tid}/syscall"))
        .is_ok_and(|s| s.split_whitespace().next() == Some(nr.to_string().as_str()))
}

pub(super) fn this_thread() -> libc::pid_t {
    // SAFETY: plain syscall.
    unsafe { libc::gettid() }
}

pub(super) fn until_blocked(tid: libc::pid_t, nr: libc::c_long) -> bool {
    let until = std::time::Instant::now() + WAKE_BOUND;
    while std::time::Instant::now() < until {
        if blocked_in(tid, nr) {
            return true;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    false
}

/// A waiter without a subscriber number, as one in the publisher's own process is, counts under
/// the header. The commit reads that count too and wakes it; the wait has no limit to end it.
#[test]
fn a_waiter_without_a_number_is_woken_by_a_commit() {
    let (sh, mut p, _s) = pair();
    let (tid_tx, tid) = std::sync::mpsc::channel();
    let (woke_tx, woke) = std::sync::mpsc::channel();
    let waiter = Arc::clone(&sh);
    // Left asleep if the wake is lost.
    std::thread::spawn(move || {
        tid_tx.send(this_thread()).unwrap();
        let seq = waiter.wake_seq();
        let _ = woke_tx.send(waiter.wait(seq, -1));
    });
    let tid = tid.recv().unwrap();
    assert!(
        until_blocked(tid, libc::SYS_futex),
        "the waiter never slept"
    );
    assert_eq!(
        sh.seg.ctrl().waiters.load(Ordering::SeqCst),
        1,
        "counted under the header"
    );
    assert_eq!(p.publish(b"x"), Published::Ok);
    let woken = woke
        .recv_timeout(WAKE_BOUND)
        .expect("the commit did not wake a waiter counted under the header");
    assert!(woken);
}

/// A wait registered before the channel had a subscriber number is counted under the header, and
/// leaves from there once the number is taken: the sum the manifest reads hides a count taken
/// from the wrong cell.
#[test]
fn a_waiter_registered_without_a_number_leaves_the_header_cell_after_one_is_taken() {
    let (sh, _p, mut s) = pair();
    let w = sh.add_waiter();
    assert_eq!(sh.seg.ctrl().waiters.load(Ordering::SeqCst), 1);
    assert!(s.take().is_none());
    let number = sh.lease.get().expect("the take got no number").index;
    sh.remove_waiter(w);
    let cells = (
        sh.seg.ctrl().waiters.load(Ordering::SeqCst),
        sh.seg.waiter(number).load(Ordering::SeqCst),
    );
    assert_eq!(cells, (0, 0), "(header cell, number cell)");
}

fn shm_pair(what: &str) -> (Channel, Channel) {
    let name = crate::discovery::signpost_name(
        &format!("/hdr{}_{what}", std::process::id()),
        crate::layout::NO_SCHEMA,
    )
    .unwrap();
    let mem = MemoryPolicy::default();
    let p = Channel::create(&name, 64, 4, 4, 0, crate::layout::NO_SCHEMA, mem).unwrap();
    let s = Channel::open(&name, crate::layout::NO_SCHEMA, mem).unwrap();
    (p, s)
}

/// A re-attach hands the channel it replaced to the reaper thread. While that thread is held, the
/// old mapping outlives the take that re-attached; it goes once the thread is let on.
#[test]
fn a_reattach_leaves_the_replaced_mapping_to_the_reaper_thread() {
    struct Held(std::sync::mpsc::Receiver<()>);
    impl Drop for Held {
        fn drop(&mut self) {
            let _ = self.0.recv();
        }
    }
    fn mapped(file: &str) -> bool {
        let maps = std::fs::read_to_string("/proc/self/maps").unwrap();
        maps.lines().any(|l| l.contains(file))
    }
    let name = crate::discovery::signpost_name(
        &format!("/hdr{}_reaped", std::process::id()),
        crate::layout::NO_SCHEMA,
    )
    .unwrap();
    let mem = MemoryPolicy::default();
    let create = || Channel::create(&name, 64, 4, 4, 0, crate::layout::NO_SCHEMA, mem).unwrap();
    let p = create();
    let mut s = Channel::open(&name, crate::layout::NO_SCHEMA, mem).unwrap();
    let epoch = crate::manifest::read_channel_stats(&name).epoch;
    let old = format!("{}.e{epoch} (deleted)", &name[1..]);
    drop(p);
    let _p = create();
    assert!(mapped(&old), "the subscriber let go before it re-attached");
    let generation = s.attach_generation();
    // Ends the hold on any way out of the test.
    let (go, held) = std::sync::mpsc::channel();
    crate::sys::retire(Held(held));
    assert!(s.take().is_none());
    assert_ne!(s.attach_generation(), generation, "no re-attach");
    let left_to_the_reaper = mapped(&old);
    drop(go);
    assert!(left_to_the_reaper, "the taking thread dropped the mapping");
    let until = std::time::Instant::now() + WAKE_BOUND;
    while mapped(&old) {
        assert!(std::time::Instant::now() < until, "the old mapping stayed");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

/// Lifts this thread's park limit of `take_blocking`, so a wake that never comes is a take that
/// never ends rather than one the next park ends.
pub(super) fn without_park_limit() {
    super::MAX_PARK_FOR_TEST.with(|p| p.set(3_600_000_000_000));
}

/// A blocking take, with no deadline and with a far one, sleeps in the kernel until the publish
/// wakes it: it neither spins past a wake word that moved before nor waits for a park to end.
#[test]
fn a_blocking_take_sleeps_until_the_publish_wakes_it() {
    for (i, timeout_ns) in [-1, 3_600_000_000_000i64].into_iter().enumerate() {
        let (mut p, mut s) = shm_pair(&format!("sleep{i}"));
        // A frame first, so the wake word is no longer the 0 it starts at.
        assert_eq!(p.publish(b"w"), Published::Ok);
        assert!(s.take().is_some());
        let (tid_tx, tid) = std::sync::mpsc::channel();
        let (got_tx, got) = std::sync::mpsc::channel();
        // Left waiting if the wake is lost.
        std::thread::spawn(move || {
            without_park_limit();
            tid_tx.send(this_thread()).unwrap();
            let v = s.take_blocking(timeout_ns).map(|v| v.data().to_vec());
            let _ = got_tx.send(v);
        });
        let tid = tid.recv().unwrap();
        assert!(
            until_blocked(tid, libc::SYS_futex),
            "timeout {timeout_ns}: the blocking take never slept"
        );
        assert_eq!(p.publish(b"x"), Published::Ok);
        let v = got
            .recv_timeout(WAKE_BOUND)
            .expect("the publish did not wake the blocking take");
        assert_eq!(v.as_deref(), Some(&b"x"[..]), "timeout {timeout_ns}");
    }
}

/// A deadline ends a blocking take that nothing wakes, however long one park may be.
#[test]
fn a_blocking_take_ends_at_its_deadline_without_a_park_limit() {
    let (_p, mut s) = shm_pair("deadline");
    let (got_tx, got) = std::sync::mpsc::channel();
    // On a thread of its own, so a take that waits past its deadline fails the test.
    std::thread::spawn(move || {
        without_park_limit();
        let start = std::time::Instant::now();
        let none = s.take_blocking(50_000_000).is_none();
        let _ = got_tx.send((none, start.elapsed()));
    });
    let (none, waited) = got
        .recv_timeout(WAKE_BOUND)
        .expect("the blocking take did not end at its deadline");
    assert!(none, "no frame was published");
    assert!(
        waited >= std::time::Duration::from_millis(50),
        "{waited:?}: ended before its deadline"
    );
}
