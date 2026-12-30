//! The commit, release, bound, deferral, sticky error, fork and context rules on the stand-in
//! driver (`gpu::fake`), where each test decides when the work on a stream finishes or fails. They
//! need no GPU: each runs in a child process whose driver is the stand-in.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::os::fd::AsRawFd;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use super::channel::{claimable, publisher, subscriber, topic};
use crate::gpu::{HostRegistration, Stream, fake, ledger, wedged};
use crate::layout::{DEFAULT_MAX_SUBSCRIBERS, NO_SCHEMA};
use crate::qos::{MemoryPolicy, QoS};
use crate::{Channel, Error, Published, ReleaseMode, sys, trace};

/// Not one of the sticky errors: one launch failed and the context is fine.
const LAUNCH_OUT_OF_RESOURCES: i32 = 701;
const ILLEGAL_ADDRESS: i32 = 700;

fn stand_in(test: &str) -> bool {
    super::child(&format!("gpu::tests::stand_in::{test}"), fake::ENV)
}

/// Publishes `n` frames on a fresh topic, for a subscriber on `stream`.
fn published(n: usize, stream: &Stream) -> (Channel, Channel) {
    let name = topic("si");
    let mut p = publisher(&name, Stream::create().unwrap());
    for _ in 0..n {
        assert_eq!(p.publish(b"frame"), Published::Ok);
    }
    let s = subscriber(&name, stream.clone()).unwrap();
    (p, s)
}

fn returns_within<T: Send + 'static>(
    f: impl FnOnce() -> T + Send + 'static,
    finish: impl FnOnce(),
) -> T {
    let done = Arc::new(AtomicBool::new(false));
    let d = Arc::clone(&done);
    let t = std::thread::spawn(move || {
        let r = f();
        d.store(true, Ordering::Release);
        r
    });
    std::thread::sleep(Duration::from_millis(50));
    assert!(
        !done.load(Ordering::Acquire),
        "returned before the work was done"
    );
    finish();
    t.join().unwrap()
}

#[test]
fn a_commit_publishes_once_the_work_on_its_stream_is_done() {
    if !stand_in("a_commit_publishes_once_the_work_on_its_stream_is_done") {
        return;
    }
    let stream = Stream::create().unwrap();
    let name = topic("commit");
    let mut p = publisher(&name, stream.clone());
    let mut s = subscriber(&name, Stream::default()).unwrap();
    let w = p.loan().unwrap();
    fake::submit(&stream);
    let r = returns_within(
        move || w.commit_len(1),
        || {
            assert!(s.take().is_none(), "published before the work was done");
            fake::finish(&stream);
        },
    );
    assert_eq!(r, Published::Ok);
}

/// A copying publish reads its source only once the work on its stream is done: that work may be
/// what fills the source. The source is mapped twice, and the second mapping is the work's.
#[test]
fn a_copying_publish_reads_its_source_once_the_work_on_its_stream_is_done() {
    if !stand_in("a_copying_publish_reads_its_source_once_the_work_on_its_stream_is_done") {
        return;
    }
    let stream = Stream::create().unwrap();
    let name = topic("copysrc");
    let mut p = publisher(&name, stream.clone());
    let mut s = subscriber(&name, Stream::default()).unwrap();
    let n = 1 << 12;
    let shm = format!("/flux.gputest.src.{}", std::process::id());
    let fd = sys::shm_open(&shm, libc::O_CREAT | libc::O_RDWR).unwrap();
    sys::shm_unlink(&shm);
    sys::allocate(fd.as_raw_fd(), n).unwrap();
    let read = sys::map_shared(fd.as_raw_fd(), n).unwrap();
    let written = sys::map_shared(fd.as_raw_fd(), n).unwrap();
    // SAFETY: mapped above with n bytes, and unmapped only after the publish returned.
    let source = unsafe { std::slice::from_raw_parts(read.as_ptr().cast_const(), 8) };
    fake::submit(&stream);
    let r = returns_within(
        move || p.publish(source),
        || {
            // SAFETY: the other mapping of the same n bytes.
            unsafe { written.as_ptr().write_bytes(7, 8) };
            fake::finish(&stream);
        },
    );
    assert_eq!(r, Published::Ok);
    assert_eq!(s.take().unwrap().data(), &[7; 8], "read before the work");
    for base in [read, written] {
        // SAFETY: mapped above with n bytes; the publish returned and nothing else refers to it.
        unsafe { sys::munmap(base, n) };
    }
}

#[test]
fn a_release_gives_its_slot_back_once_the_work_on_its_stream_is_done() {
    if !stand_in("a_release_gives_its_slot_back_once_the_work_on_its_stream_is_done") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (mut p, mut s) = published(4, &stream);
    let v = s.take().unwrap();
    fake::submit(&stream);
    let st = stream.clone();
    returns_within(move || drop(v), || fake::finish(&st));
    assert_eq!(claimable(&mut p), 4);
    assert_eq!(s.fence_failed(), 0);
    drop(s);
    assert_eq!(ledger::leaks(), 0);
}

#[test]
fn a_timed_out_commit_holds_its_claim_until_the_work_is_done() {
    if !stand_in("a_timed_out_commit_holds_its_claim_until_the_work_is_done") {
        return;
    }
    let stream = Stream::create().unwrap();
    let name = topic("ctimeout");
    let mut p = publisher(&name, stream.clone());
    p.set_fence_timeout(10_000_000);
    fake::submit(&stream);
    assert_eq!(p.loan().unwrap().commit(), Published::FenceFailed);
    assert_eq!(p.fence_failed(), 1);
    assert_eq!(claimable(&mut p), 3, "claimed while the work runs");
    fake::finish(&stream);
    assert_eq!(claimable(&mut p), 4, "freed once it is done");
    let mut s = subscriber(&name, Stream::default()).unwrap();
    assert!(s.take().is_none(), "nothing was published");
}

/// A failed registration of an added slot queued no copy, so its borrow goes back: at
/// `max_borrow` 1 a kept one would refuse every later take.
#[test]
fn a_failed_registration_of_an_added_slot_gives_its_borrow_back() {
    if !stand_in("a_failed_registration_of_an_added_slot_gives_its_borrow_back") {
        return;
    }
    let name = topic("sireg");
    let mut p = Channel::create_on(
        &name,
        1 << 16,
        0,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
        Stream::create().unwrap(),
        trace::NO_STAMP,
        None,
    )
    .unwrap();
    let mut s = Channel::open_on(
        &name,
        NO_SCHEMA,
        MemoryPolicy::default(),
        Stream::create().unwrap(),
        trace::NO_STAMP,
    )
    .unwrap();
    s.set_qos(QoS::new(20).unwrap().max_borrow(1).unwrap())
        .unwrap();
    fake::fail_next_register();
    // The filler adds slots off this thread: publish until a take has met an added one.
    assert!(
        crate::channel::soon(|| {
            assert_eq!(p.publish(b"frame"), Published::Ok);
            let _ = s.take();
            !fake::register_failure_pending()
        }),
        "no take registered an added slot"
    );
    for _ in 0..4 {
        assert_eq!(p.publish(b"frame"), Published::Ok);
        assert!(
            s.take().is_some(),
            "the failed registration kept its borrow"
        );
    }
    // The slot's own count went back too: with nothing held, every slot can be claimed.
    let mut loans = Vec::new();
    let all = crate::channel::soon(|| {
        loans.extend(p.loan());
        loans.len() == p.slot_count() as usize
    });
    assert!(all, "{} of {} slots", loans.len(), p.slot_count());
}

#[test]
fn a_deferred_release_holds_its_borrow_until_the_work_is_done() {
    if !stand_in("a_deferred_release_holds_its_borrow_until_the_work_is_done") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (mut p, mut s) = published(4, &stream);
    s.set_qos(
        QoS::new(4)
            .unwrap()
            .transient_local(4)
            .max_borrow(2)
            .unwrap(),
    )
    .unwrap();
    s.set_release_mode(ReleaseMode::Deferred);
    let v = s.take().unwrap();
    fake::submit(&stream);
    drop(v);
    assert!(s.can_borrow());
    assert_eq!(claimable(&mut p), 3, "held while the device reads it");
    fake::finish(&stream);
    assert!(s.can_borrow());
    assert_eq!(claimable(&mut p), 4, "given back once the device is done");
    assert_eq!(s.fence_failed(), 0);
}

/// How a release still on the device when its subscription goes is made.
#[derive(Clone, Copy, PartialEq)]
enum LateRelease {
    /// `ReleaseMode::Deferred`, the frame dropped before its subscription.
    Deferred,
    /// `ReleaseMode::Deferred`, the frame dropped after its subscription.
    DeferredAfter,
    /// `ReleaseMode::Wait` whose bound ran out, the frame dropped before its subscription.
    TimedOut,
}

/// Slots the publisher can claim once a release that outlived its subscription is done on the
/// device. With `other`, a second subscription of this process stays on the topic and keeps the
/// process's subscriber number, so only the release itself can give the slot back.
fn claimable_after_an_orphaned_release(how: LateRelease, other: bool) -> usize {
    let name = topic("orph");
    let mut p = publisher(&name, Stream::create().unwrap());
    for _ in 0..4 {
        assert_eq!(p.publish(b"frame"), Published::Ok);
    }
    let stream = Stream::create().unwrap();
    let mut s = subscriber(&name, stream.clone()).unwrap();
    let other = other.then(|| subscriber(&name, Stream::default()).unwrap());
    if how == LateRelease::TimedOut {
        s.set_fence_timeout(10_000_000);
    } else {
        s.set_release_mode(ReleaseMode::Deferred);
    }
    let v = s.take().unwrap();
    fake::submit(&stream);
    if how == LateRelease::DeferredAfter {
        drop(s);
        drop(v);
    } else {
        drop(v);
        drop(s);
    }
    assert_eq!(claimable(&mut p), 3, "given back while the device reads it");
    fake::finish(&stream);
    // The waiter and the reaper let the release go off this thread.
    let until = Instant::now() + Duration::from_secs(10);
    let mut n = claimable(&mut p);
    while n < 4 && Instant::now() < until {
        std::thread::sleep(Duration::from_millis(1));
        n = claimable(&mut p);
    }
    drop(other);
    n
}

/// The control, with no other subscription of the process: the release gives the slot back, and
/// letting go of the process's subscriber number would too.
#[test]
fn a_deferred_release_outliving_the_only_subscription_frees_its_slot() {
    if !stand_in("a_deferred_release_outliving_the_only_subscription_frees_its_slot") {
        return;
    }
    assert_eq!(
        claimable_after_an_orphaned_release(LateRelease::Deferred, false),
        4
    );
}

#[test]
fn a_deferred_release_outliving_its_subscription_gives_its_slot_back() {
    if !stand_in("a_deferred_release_outliving_its_subscription_gives_its_slot_back") {
        return;
    }
    assert_eq!(
        claimable_after_an_orphaned_release(LateRelease::Deferred, true),
        4,
        "the slot stays borrowed while another subscription of the process is on the topic"
    );
}

#[test]
fn a_deferred_release_made_after_its_subscription_went_gives_its_slot_back() {
    if !stand_in("a_deferred_release_made_after_its_subscription_went_gives_its_slot_back") {
        return;
    }
    assert_eq!(
        claimable_after_an_orphaned_release(LateRelease::DeferredAfter, true),
        4,
        "the slot stays borrowed while another subscription of the process is on the topic"
    );
}

#[test]
fn a_timed_out_release_outliving_its_subscription_gives_its_slot_back() {
    if !stand_in("a_timed_out_release_outliving_its_subscription_gives_its_slot_back") {
        return;
    }
    assert_eq!(
        claimable_after_an_orphaned_release(LateRelease::TimedOut, true),
        4,
        "the slot stays borrowed while another subscription of the process is on the topic"
    );
}

fn eventually(mut done: impl FnMut() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs(10);
    while !done() {
        if Instant::now() >= until {
            return false;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    true
}

/// Sets its flag when dropped.
struct Dropped(Arc<AtomicBool>);

impl Drop for Dropped {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}

/// Slots the publisher can claim once a deferred release that outlived its subscription failed on
/// the device, with `other` as above.
fn claimable_after_a_failed_orphaned_release(other: bool) -> usize {
    let name = topic("orphf");
    let mut p = publisher(&name, Stream::create().unwrap());
    let marker = topic("orphf_mark");
    let mut marker_pub = publisher(&marker, Stream::create().unwrap());
    for _ in 0..4 {
        assert_eq!(p.publish(b"frame"), Published::Ok);
        assert_eq!(marker_pub.publish(b"frame"), Published::Ok);
    }
    let stream = Stream::create().unwrap();
    let mut s = subscriber(&name, stream.clone()).unwrap();
    let other = other.then(|| subscriber(&name, Stream::default()).unwrap());
    // On the same stream: the waiter takes its release after the orphan's.
    let mut after = subscriber(&marker, stream.clone()).unwrap();
    s.set_release_mode(ReleaseMode::Deferred);
    after.set_release_mode(ReleaseMode::Deferred);
    let v = s.take().unwrap();
    let behind = after.take().unwrap();
    fake::submit(&stream);
    drop(v);
    drop(s);
    drop(behind);
    assert_eq!(claimable(&mut p), 3, "given back while the device reads it");
    fake::fail(&stream, LAUNCH_OUT_OF_RESOURCES);
    assert!(
        eventually(|| after.can_borrow() && after.fence_failed() == 1),
        "the waiter did not reach the release behind the orphan's"
    );
    // The reaper takes in order: once this is dropped, an orphan it was given is too.
    let reaped = Arc::new(AtomicBool::new(false));
    sys::retire(Dropped(Arc::clone(&reaped)));
    assert!(
        eventually(|| reaped.load(Ordering::Acquire)),
        "the reaper did not run"
    );
    let n = claimable(&mut p);
    drop(other);
    n
}

#[test]
fn a_failed_deferred_release_outliving_its_subscription_keeps_its_slot() {
    if !stand_in("a_failed_deferred_release_outliving_its_subscription_keeps_its_slot") {
        return;
    }
    assert_eq!(claimable_after_a_failed_orphaned_release(true), 3);
}

#[test]
fn a_failed_deferred_release_outliving_the_only_subscription_keeps_its_slot() {
    if !stand_in("a_failed_deferred_release_outliving_the_only_subscription_keeps_its_slot") {
        return;
    }
    assert_eq!(claimable_after_a_failed_orphaned_release(false), 3);
}

/// A release deferred on a segment the subscription left for a new publisher's is given back to
/// the old one once: a second give-back would take the borrow `other` holds on the same slot.
#[test]
fn a_deferred_release_orphaned_by_a_reattach_is_given_back_once() {
    if !stand_in("a_deferred_release_orphaned_by_a_reattach_is_given_back_once") {
        return;
    }
    let name = topic("orphre");
    let mut p = publisher(&name, Stream::create().unwrap());
    assert_eq!(p.publish(b"frame"), Published::Ok);
    let stream = Stream::create().unwrap();
    let mut s = subscriber(&name, stream.clone()).unwrap();
    let mut other = subscriber(&name, Stream::default()).unwrap();
    s.set_release_mode(ReleaseMode::Deferred);
    let held = other.take().unwrap();
    let v = s.take().unwrap();
    fake::submit(&stream);
    drop(v);
    let old = Arc::downgrade(&s.wait_handle());
    let leaks = ledger::leaks();
    drop(p);
    let mut p = publisher(&name, Stream::create().unwrap());
    assert_eq!(p.publish(b"frame"), Published::Ok);
    assert!(eventually(|| s.take().is_some()), "no re-attach");
    fake::finish(&stream);
    assert!(
        eventually(|| old.upgrade().is_none()),
        "the old segment's channel is still held"
    );
    assert_eq!(
        ledger::leaks(),
        leaks,
        "the old slot's borrow was not given back"
    );
    drop(held);
    assert_eq!(other.misreleased(), 0, "the old slot was given back twice");
}

#[test]
fn work_that_never_finishes_keeps_its_slot_and_its_caller_waits_only_the_bound() {
    if !stand_in("work_that_never_finishes_keeps_its_slot_and_its_caller_waits_only_the_bound") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (mut p, mut s) = published(4, &stream);
    s.set_qos(
        QoS::new(4)
            .unwrap()
            .transient_local(4)
            .max_borrow(2)
            .unwrap(),
    )
    .unwrap();
    s.set_fence_timeout(20_000_000);
    let v = s.take().unwrap();
    fake::submit(&stream);
    let t0 = Instant::now();
    drop(v);
    let waited = t0.elapsed();
    assert!(waited >= Duration::from_millis(20) && waited < Duration::from_secs(1));
    assert_eq!(s.fence_failed(), 1);
    assert!(s.can_borrow());
    assert_eq!(claimable(&mut p), 3);
}

/// Deferred work that failed keeps its slot while its channel lives, as a failed fence does.
#[test]
fn a_deferred_release_whose_work_failed_keeps_its_slot_on_a_live_channel() {
    if !stand_in("a_deferred_release_whose_work_failed_keeps_its_slot_on_a_live_channel") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (mut p, mut s) = published(4, &stream);
    s.set_qos(QoS::new(4).unwrap().transient_local(4)).unwrap();
    s.set_release_mode(ReleaseMode::Deferred);
    let v = s.take().unwrap();
    fake::submit(&stream);
    drop(v);
    fake::fail(&stream, LAUNCH_OUT_OF_RESOURCES);
    // `can_borrow` reaps the late work once the waiter saw it fail.
    let reaped = eventually(|| s.can_borrow() && s.late_pending() == 0);
    assert!(reaped, "the failed work was not reaped");
    assert_eq!(s.fence_failed(), 1);
    assert_eq!(
        claimable(&mut p),
        3,
        "the slot of the failed work came back"
    );
}

/// A failed commit fence keeps the channel too: the kernel may still write the slot, so the
/// publisher's mapping of the segment stays after the publisher is dropped.
#[test]
fn a_failed_commit_fence_keeps_the_segment_mapped_after_the_publisher_is_gone() {
    if !stand_in("a_failed_commit_fence_keeps_the_segment_mapped_after_the_publisher_is_gone") {
        return;
    }
    let mapped = |name: &str| {
        let segment = format!("{}.e", &name[1..]);
        let maps = std::fs::read_to_string("/proc/self/maps").unwrap();
        maps.lines().filter(|l| l.contains(&segment)).count()
    };
    let gone = topic("fcgone_ok");
    drop(publisher(&gone, Stream::create().unwrap()));
    assert_eq!(
        mapped(&gone),
        0,
        "a dropped publisher is told by its mapping"
    );
    let stream = Stream::create().unwrap();
    let name = topic("fcgone");
    let mut p = publisher(&name, stream.clone());
    let w = p.loan().unwrap();
    fake::submit(&stream);
    fake::fail(&stream, LAUNCH_OUT_OF_RESOURCES);
    assert_eq!(w.commit_len(1), Published::FenceFailed);
    let before = mapped(&name);
    drop(p);
    assert!(
        before > 0 && mapped(&name) == before,
        "unmapped under the work"
    );
}

#[test]
fn a_failed_launch_fails_its_fence_and_wedges_nothing() {
    if !stand_in("a_failed_launch_fails_its_fence_and_wedges_nothing") {
        return;
    }
    let stream = Stream::create().unwrap();
    let name = topic("launch");
    let mut p = publisher(&name, stream.clone());
    let w = p.loan().unwrap();
    fake::submit(&stream);
    fake::fail(&stream, LAUNCH_OUT_OF_RESOURCES);
    assert_eq!(w.commit_len(1), Published::FenceFailed);
    assert_eq!(wedged(), None);
    let mut other = publisher(&topic("launch2"), Stream::create().unwrap());
    assert_eq!(other.publish(b"x"), Published::Ok);
}

/// A commit whose fence ran out of time was counted then. Its work failing later is the same
/// fence, and is not counted again.
#[test]
fn a_fence_that_ran_out_of_time_and_then_failed_is_counted_once() {
    if !stand_in("a_fence_that_ran_out_of_time_and_then_failed_is_counted_once") {
        return;
    }
    let stream = Stream::create().unwrap();
    let mut p = publisher(&topic("counted_once"), stream.clone());
    p.set_fence_timeout(10_000_000);
    fake::submit(&stream);
    assert_eq!(p.loan().unwrap().commit(), Published::FenceFailed);
    assert_eq!(p.fence_failed(), 1);
    fake::fail(&stream, LAUNCH_OUT_OF_RESOURCES);
    // A claim reaps the late work once the waiter saw it fail.
    assert_eq!(p.late_pending(), 1);
    let limit = Instant::now() + Duration::from_secs(20);
    while p.late_pending() != 0 {
        assert!(Instant::now() < limit, "the failed work was not reaped");
        drop(p.loan());
        std::thread::yield_now();
    }
    assert_eq!(p.fence_failed(), 1, "one commit, one fence");
}

#[test]
fn a_sticky_error_wedges_every_gpu_channel_at_once() {
    if !stand_in("a_sticky_error_wedges_every_gpu_channel_at_once") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (mut p, mut s) = published(4, &stream);
    let q = QoS::new(4)
        .unwrap()
        .transient_local(4)
        .max_borrow(2)
        .unwrap();
    s.set_qos(q).unwrap();
    let held = p.loan().unwrap();
    let mut host = Channel::new(64, 4).unwrap();
    let v = s.take().unwrap();
    fake::submit(&stream);
    trace::drain();
    fake::wedge(ILLEGAL_ADDRESS);
    drop(v);
    assert_eq!(wedged(), Some(ILLEGAL_ADDRESS));
    let ev = trace::drain();
    assert_eq!(
        ev.iter()
            .filter(|(n, a)| *n == "gpu_wedged" && a[..] == [700])
            .count(),
        1,
        "{ev:?}"
    );

    for _ in 0..3 {
        assert!(s.take().is_none());
    }
    assert!(s.take_blocking(-1).is_none());
    assert_eq!((s.refused().fence, s.refused().max_borrow), (4, 0));
    assert_eq!(p.publish(b"x"), Published::GpuWedged);
    assert!(p.loan().is_none());
    assert_eq!(held.commit(), Published::GpuWedged);
    assert!(unsupported(Stream::create()).contains("700"));
    let late = Channel::create_on(
        &topic("late"),
        64,
        4,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
        stream.clone(),
        trace::NO_STAMP,
        None,
    );
    assert!(unsupported(late).contains("700"));
    let ev = trace::drain();
    for (name, reason) in [
        ("refused", trace::REFUSED_GPU_WEDGED),
        ("claim", trace::CLAIM_GPU_WEDGED),
        ("loan_end", trace::LOAN_GPU_WEDGED),
    ] {
        assert!(
            ev.iter()
                .any(|(n, a)| *n == name && a.contains(&trace::Word::word(reason))),
            "no {name} for the wedge: {ev:?}"
        );
    }

    assert_eq!(host.publish(b"host"), Published::Ok);
    assert!(host.take().is_some());
}

fn unsupported<T>(r: crate::Result<T>) -> String {
    match r {
        Err(Error::Unsupported(m)) => m,
        Err(e) => panic!("{e}"),
        Ok(_) => panic!("made after the GPU was wedged"),
    }
}

#[test]
fn a_forked_child_makes_no_driver_call() {
    if !stand_in("a_forked_child_makes_no_driver_call") {
        return;
    }
    let stream = Stream::create().unwrap();
    let (p, mut s) = published(2, &stream);
    let v = s.take().unwrap();
    let before = fake::calls();
    // SAFETY: the child only drops values and exits; no other thread holds the stand-in's lock.
    let pid = unsafe { crate::sys::test_fork() };
    if pid == 0 {
        let refused = matches!(Stream::create(), Err(Error::Unsupported(m)) if m.contains("fork"));
        drop(v);
        // Skipped, not failed: the release asked nothing of a stream the child does not have.
        let skipped = s.fence_failed() == 0;
        drop(s);
        drop(p);
        drop(stream);
        let quiet = fake::calls() == before;
        // SAFETY: ends the child without running the parent's exit handlers.
        unsafe { libc::_exit(i32::from(!(refused && quiet && skipped))) };
    }
    let mut status = 0;
    // SAFETY: waits for the child forked above.
    assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
    assert!(libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0);
}

#[test]
fn a_registration_outlives_the_context_current_at_its_making() {
    if !stand_in("a_registration_outlives_the_context_current_at_its_making") {
        return;
    }
    let n = 1 << 16;
    let name = format!("/flux.gputest.si.{}", std::process::id());
    let fd = sys::shm_open(&name, libc::O_CREAT | libc::O_RDWR).unwrap();
    sys::shm_unlink(&name);
    sys::allocate(fd.as_raw_fd(), n).unwrap();
    let base = sys::map_shared(fd.as_raw_fd(), n).unwrap();
    let ctx = fake::ctx_create();
    let reg = HostRegistration::new(base.as_ptr(), n, false, 0).unwrap();
    fake::ctx_destroy(ctx);
    assert_eq!(fake::live().2, 1, "the registration went with the context");
    drop(reg);
    assert_eq!(fake::misuse(), Vec::<String>::new());
    assert_eq!(fake::live().2, 0);
    // SAFETY: mapped above with n bytes; the registration is gone.
    unsafe { sys::munmap(base, n) };
}

/// After a sticky error a publish and a commit are refused before any call to the driver. Marked
/// here without one: the stand-in would go on answering, as a second context might.
#[test]
fn a_wedged_process_refuses_a_publish_and_a_commit_before_it_calls_the_driver() {
    if !stand_in("a_wedged_process_refuses_a_publish_and_a_commit_before_it_calls_the_driver") {
        return;
    }
    let mut p = publisher(&topic("wedgecalls"), Stream::create().unwrap());
    let held = p.loan().unwrap();
    crate::gpu::failed(ILLEGAL_ADDRESS);
    let before = fake::calls();
    assert_eq!(p.publish(b"x"), Published::GpuWedged);
    assert_eq!(held.commit(), Published::GpuWedged);
    assert_eq!(
        fake::calls(),
        before,
        "the driver was called after the wedge"
    );
}
