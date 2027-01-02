use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::Instant;

use super::*;
use crate::channel::Published;
use crate::discovery::signpost_name;
use crate::layout::{DEFAULT_MAX_SUBSCRIBERS, NO_SCHEMA};
use crate::trace::NO_STAMP;

type Hook = Cell<Option<Box<dyn FnOnce()>>>;

thread_local! {
    /// Runs once on this thread between an attempt the publisher refused and its being noted.
    static BEFORE_REFUSAL: Hook = const { Cell::new(None) };
}

pub(super) fn before_refusal() {
    if let Some(f) = BEFORE_REFUSAL.with(Cell::take) {
        f();
    }
}

fn name(what: &str) -> String {
    signpost_name(&format!("/sub{}_{what}", std::process::id()), NO_SCHEMA).unwrap()
}

/// A publisher of other frames (`fingerprint`) than the subscriptions here read is refused.
const OTHER: u64 = 7;

fn publisher_of(name: &str, slots: u32, fingerprint: u64) -> Channel {
    let mem = MemoryPolicy::default();
    Channel::create(
        name,
        64,
        slots,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        fingerprint,
        mem,
    )
    .unwrap()
}

fn publisher(name: &str, slots: u32) -> Channel {
    publisher_of(name, slots, NO_SCHEMA)
}

fn subscriber(name: &str, qos: QoS) -> (Subscriber, SubscriberShared) {
    let (s, sh, _) = told_subscriber(name, qos);
    (s, sh)
}

/// As `subscriber`, with what its binding was told of refusals.
#[allow(clippy::type_complexity)]
fn told_subscriber(
    name: &str,
    qos: QoS,
) -> (
    Subscriber,
    SubscriberShared,
    Rc<RefCell<Vec<Option<String>>>>,
) {
    let told = Rc::new(RefCell::new(Vec::new()));
    let to = Rc::clone(&told);
    let s = Subscriber::new(
        name,
        NO_SCHEMA,
        qos,
        MemoryPolicy::default(),
        Stream::default(),
        |_| NO_STAMP,
        move |why| to.borrow_mut().push(why.map(str::to_owned)),
    );
    (s.unwrap(), SubscriberShared::default(), told)
}

fn taken(s: &mut Subscriber, sh: &SubscriberShared) -> Option<Vec<u8>> {
    s.take(sh).unwrap().map(|v| v.data().to_vec())
}

#[test]
fn a_refused_attach_is_left_out_until_the_publisher_restarts() {
    let n = name("attach");
    let (mut s, sh, told) = told_subscriber(&n, QoS::default());
    assert!(!s.attach_or_leave_out(&sh));
    assert!(s.watch().is_some() && s.refusal().is_none());
    s.require_slots(&sh, 3).unwrap();

    let p = publisher(&n, 2);
    assert!(!s.attach_or_leave_out(&sh));
    assert!(s.refusal().unwrap().contains("2 slots"));
    // The same publisher is not asked again, though it would be taken now.
    s.require_slots(&sh, 2).unwrap();
    assert!(!s.attach_or_leave_out(&sh));
    assert_eq!(taken(&mut s, &sh), None);
    assert!(s.refusal().is_some() && !sh.stats().attached);

    drop(p);
    let mut p = publisher(&n, 2);
    assert!(s.attach_or_leave_out(&sh));
    assert!(s.refusal().is_none() && s.watch().is_none() && sh.stats().attached);
    assert_eq!((sh.stats().slot_size, sh.stats().slot_count), (64, 2));
    // Told once of the refusal and once of its end.
    let told = told.borrow();
    assert!(told.len() == 2 && told[0].is_some() && told[1].is_none());
    assert_eq!(p.publish(b"a"), Published::Ok);
    assert_eq!(taken(&mut s, &sh).as_deref(), Some(&b"a"[..]));
}

/// `attach` alone returns the refusal, and asks the same publisher again.
#[test]
fn an_attach_of_the_callers_own_fails_with_the_refusal() {
    let n = name("own_attach");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let p = publisher_of(&n, 2, OTHER);
    for _ in 0..2 {
        assert!(matches!(s.attach(&sh), Err(Error::Mismatch(_))));
    }
    assert!(s.refusal().is_none());
    drop(p);
    let _p = publisher(&n, 2);
    assert!(s.attach(&sh).unwrap());
    // Asked of an attached publisher: refused at once, and its channel let go.
    assert!(s.require_slots(&sh, 3).is_err());
    assert!(!sh.stats().attached && s.channel().is_none());
}

#[test]
fn a_refused_re_attach_is_left_out_until_the_publisher_restarts() {
    let n = name("re_attach");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let p = publisher(&n, 2);
    assert!(s.attach_or_leave_out(&sh));
    drop(p);
    let p = publisher_of(&n, 2, OTHER);
    assert_eq!(taken(&mut s, &sh), None);
    assert!(s.refusal().is_some() && !sh.stats().attached);
    assert!(!s.attach_or_leave_out(&sh) && s.refusal().is_some());
    drop(p);
    let _p = publisher(&n, 2);
    assert!(s.attach_or_leave_out(&sh), "{:?}", s.refusal());
}

/// The epoch kept is the refused attempt's: a publisher that restarts before the refusal is noted
/// is tried, not left out until it restarts again.
#[test]
fn a_publisher_restarting_as_it_refuses_is_tried() {
    for by_take in [false, true] {
        let n = name(if by_take {
            "window_take"
        } else {
            "window_open"
        });
        let (mut s, sh) = subscriber(&n, QoS::default());
        if by_take {
            let p = publisher(&n, 2);
            assert!(s.attach_or_leave_out(&sh));
            drop(p);
        }
        let bad = publisher_of(&n, 2, OTHER);
        let good = Rc::new(Cell::new(None));
        let (to, again) = (Rc::clone(&good), n.clone());
        BEFORE_REFUSAL.set(Some(Box::new(move || {
            drop(bad);
            to.set(Some(publisher(&again, 2)));
        })));
        assert_eq!(taken(&mut s, &sh), None);
        assert!(s.refusal().is_some(), "by take: {by_take}");
        let mut p = good.take().expect("no attempt was refused");
        assert!(s.attach_or_leave_out(&sh), "by take: {by_take}");
        assert_eq!(p.publish(b"b"), Published::Ok);
        assert_eq!(taken(&mut s, &sh).as_deref(), Some(&b"b"[..]));
    }
}

/// A signpost that cannot be held leaves no watch to wait on: a blocking take sleeps instead.
#[test]
fn a_signpost_that_cannot_be_held_leaves_it_out() {
    let (mut s, sh) = subscriber(&format!("/{}", "x".repeat(300)), QoS::default());
    assert_eq!(taken(&mut s, &sh), None);
    assert!(s.refusal().is_some() && s.watch().is_none());
    assert_eq!(taken(&mut s, &sh), None);
    assert!(s.refusal().is_some());
    let t0 = Instant::now();
    assert!(
        s.take_blocking(&sh, 20_000_000, || false)
            .unwrap()
            .is_none()
    );
    assert!(t0.elapsed() >= Duration::from_millis(20));
}

#[test]
fn counts_go_on_across_a_channel_let_go() {
    let n = name("counts");
    let (mut s, sh) = subscriber(&n, QoS::new(1).unwrap());
    let mut lost = 0;
    for _ in 0..2 {
        let mut p = publisher(&n, 4);
        assert!(s.attach_or_leave_out(&sh));
        for i in 0..3 {
            assert_eq!(p.publish(&[i]), Published::Ok);
        }
        assert_eq!(taken(&mut s, &sh), Some(vec![2]));
        lost += 2;
        assert_eq!(sh.stats().lost, lost);
        drop(p);
        let p = publisher_of(&n, 2, OTHER);
        assert_eq!(taken(&mut s, &sh), None);
        let after = sh.stats();
        assert_eq!((after.attached, after.attach_generation), (false, 0));
        assert_eq!(after.lost, lost, "once the channel is gone");
        drop(p);
    }
}

#[test]
fn a_blocking_take_waits_for_a_publisher_and_its_frame() {
    let n = name("late");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let got = AtomicBool::new(false);
    std::thread::scope(|t| {
        t.spawn(|| {
            std::thread::sleep(Duration::from_millis(20));
            let mut p = publisher(&n, 2);
            // A first attach starts at the frames after it, so one frame could come too early.
            while !got.load(Relaxed) {
                let _ = p.publish(b"x");
                std::thread::yield_now();
            }
        });
        let v = s.take_blocking(&sh, 60_000_000_000, || false).unwrap();
        got.store(true, Relaxed);
        assert_eq!(v.unwrap().data(), b"x");
    });
}

#[test]
fn a_blocking_take_ends_at_its_timeout_its_stop_and_its_borrow_limit() {
    let n = name("ends");
    let (mut s, sh) = subscriber(&n, QoS::default().max_borrow(1).unwrap());
    let mut asked = 0;
    let stop = || {
        asked += 1;
        asked == 2
    };
    assert!(s.take_blocking(&sh, -1, stop).unwrap().is_none());
    assert_eq!(asked, 2);

    let mut p = publisher(&n, 4);
    assert!(s.attach_or_leave_out(&sh));
    let t0 = Instant::now();
    assert!(s.take_blocking(&sh, 5_000_000, || false).unwrap().is_none());
    assert!(t0.elapsed() >= Duration::from_millis(5));

    assert_eq!(p.publish(b"a"), Published::Ok);
    let held = s.take(&sh).unwrap();
    assert!(held.is_some());
    assert_eq!(p.publish(b"b"), Published::Ok);
    // Only this thread could give the frame back: a take that waited would ask its stop.
    let waited = || panic!("waited for a frame this thread holds");
    assert!(s.take_blocking(&sh, -1, waited).unwrap().is_none());
    assert_eq!(sh.stats().refused.max_borrow, 1);
}

#[test]
fn a_second_thread_and_a_take_beside_an_executor_are_refused() {
    let sh = SubscriberShared::default();
    let turn = sh.enter_take(Taker::Caller).ok().unwrap();
    assert_eq!(sh.enter().err(), Some(Misuse::TwoThreads));
    drop(turn);
    drop(sh.enter_take(Taker::Executor).ok().unwrap());
    assert_eq!(sh.enter_take(Taker::Caller).err(), Some(Misuse::Served));
    assert!(sh.enter().is_ok() && sh.enter_take(Taker::Executor).is_ok());
}

/// Settings given before there is a publisher reach every channel, and one given while attached
/// that one.
#[test]
fn settings_reach_every_channel() {
    let n = name("settings");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let of = |s: &Subscriber| s.channel().map(Channel::release_mode);
    let timeout = |s: &Subscriber| s.channel().map(Channel::fence_timeout);
    sh.set_release_mode(ReleaseMode::Deferred);
    sh.set_fence_timeout(7);
    for _ in 0..2 {
        let p = publisher(&n, 2);
        assert!(s.attach_or_leave_out(&sh));
        assert_eq!(of(&s), Some(ReleaseMode::Deferred));
        assert_eq!(timeout(&s), Some(7));
        drop(p);
        let p = publisher_of(&n, 2, OTHER);
        assert_eq!(taken(&mut s, &sh), None);
        drop(p);
    }
    let _p = publisher(&n, 2);
    assert!(s.attach_or_leave_out(&sh));
    sh.set_release_mode(ReleaseMode::Wait);
    assert!(s.attach_or_leave_out(&sh));
    assert_eq!(of(&s), Some(ReleaseMode::Wait));
}

/// What the channels before counted is added to the attached one's, or is its longest wait.
#[test]
fn every_count_of_a_channel_let_go_is_kept() {
    let n = name("before");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let waits = FenceWait {
        commit_ns: 1,
        commit_waits: 2,
        commit_max_ns: 3,
        release_ns: 4,
        release_waits: 5,
        release_max_ns: 6,
    };
    s.before = Before {
        lost: 7,
        resizes: 8,
        fence_failed: 9,
        waits,
    };
    for _ in 0..2 {
        let p = publisher(&n, 2);
        assert!(s.attach_or_leave_out(&sh));
        s.drop_channel(&sh);
        let c = sh.stats();
        assert_eq!((c.lost, c.resizes, c.fence_failed), (7, 8, 9));
        assert_eq!(c.fence_wait, waits);
        drop(p);
    }
    let twice = sum(waits, waits);
    assert_eq!(
        (twice.commit_ns, twice.commit_waits, twice.commit_max_ns),
        (2, 4, 3)
    );
    assert_eq!(
        (twice.release_ns, twice.release_waits, twice.release_max_ns),
        (8, 10, 6)
    );
}

/// A refused blocking take waits for the publisher to restart; it does not spin on the refusal.
#[test]
fn a_refused_blocking_take_waits() {
    let n = name("refused_wait");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let _p = publisher_of(&n, 2, OTHER);
    let mut asked = 0;
    let stop = || {
        asked += 1;
        false
    };
    assert!(s.take_blocking(&sh, 250_000_000, stop).unwrap().is_none());
    assert!(s.refusal().is_some());
    // 100 ms each, and room for stray wakes.
    assert!((2..50).contains(&asked), "asked {asked} times");
}

/// With its publisher gone and none after it, the mapping goes and the watch is waited on.
#[test]
fn a_dead_publishers_channel_is_let_go() {
    let n = name("orphan");
    let (mut s, sh) = subscriber(&n, QoS::default());
    let p = publisher(&n, 2);
    assert!(s.attach_or_leave_out(&sh));
    assert!(s.publisher_up(true));
    drop(p);
    assert!(s.publisher_up(false) && !s.publisher_up(true));
    let gone = (0..600).any(|_| {
        assert!(
            s.take_blocking(&sh, 100_000_000, || false)
                .unwrap()
                .is_none()
        );
        !sh.stats().attached
    });
    assert!(gone && s.channel().is_none() && s.refusal().is_none());
}
