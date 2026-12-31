#![allow(clippy::disallowed_types, reason = "a test")]

use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use flux_core::{
    Channel, DEFAULT_MAX_SUBSCRIBERS, Error, Executor, MAX_DRAIN, MemoryPolicy, NO_SCHEMA,
    Published, PublisherWatch, QoS, Result, Source, read_channel_stats, signpost_name,
};

const SLOTS: u32 = 8;

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn ms_since(t0: Instant) -> u128 {
    t0.elapsed().as_millis()
}

fn executor<'a>() -> Executor<'a> {
    Executor::new().unwrap()
}

const DISABLE_FUTEX_WAITV_ENV: &str = "FLUX_DISABLE_FUTEX_WAITV";

/// The parker threads are closed unless this feature reopens them (src/executor.rs).
const PARKER_FALLBACK: bool = cfg!(feature = "parker-fallback");

fn forced_fallback() -> bool {
    PARKER_FALLBACK && std::env::var_os(DISABLE_FUTEX_WAITV_ENV).is_some()
}

/// Thread ids, sorted.
fn parker_threads() -> Vec<String> {
    let mut tids: Vec<String> = std::fs::read_dir("/proc/self/task")
        .unwrap()
        .map(|t| t.unwrap().path())
        .filter(|t| {
            std::fs::read_to_string(t.join("comm")).is_ok_and(|c| c.trim_end() == "flux-parker")
        })
        .map(|t| t.file_name().unwrap().to_string_lossy().into_owned())
        .collect();
    tids.sort();
    tids
}

const ALONE_ENV: &str = "FLUX_TEST_ALONE";

/// True in a child running `test` alone on the parker fallback, so every parker in the process is
/// that test's. Elsewhere it starts that child, once, and returns false.
fn alone_on_the_fallback(test: &str) -> bool {
    if std::env::var_os(ALONE_ENV).is_some() {
        return true;
    }
    if PARKER_FALLBACK && !forced_fallback() {
        let out = Command::new(std::env::current_exe().unwrap())
            .args([test, "--exact"])
            .env(DISABLE_FUTEX_WAITV_ENV, "1")
            .env(ALONE_ENV, "1")
            .output()
            .unwrap();
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success() && stdout.contains("1 passed"),
            "{stdout}{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
    false
}

/// Waits up to `timeout_ns` for a pass that delivers, as one turn of `spin` does.
fn spin_once(ex: &mut Executor<'_>, timeout_ns: i64) -> usize {
    let deadline = Instant::now() + Duration::from_nanos(timeout_ns.unsigned_abs());
    loop {
        let n = ex.dispatch().unwrap();
        let left = deadline.saturating_duration_since(Instant::now());
        if n > 0 || left.is_zero() {
            return n;
        }
        ex.wait_for_work(i64::try_from(left.as_nanos()).unwrap())
            .unwrap();
    }
}

/// A shm topic with its publisher.
struct Feed {
    topic: String,
    publisher: Arc<Mutex<Option<Channel>>>,
}

impl Feed {
    fn new(test: &str) -> Feed {
        static N: AtomicU32 = AtomicU32::new(0);
        let key = format!(
            "/x{}_{}_{test}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        );
        let topic = signpost_name(&key, NO_SCHEMA).unwrap();
        let p = Channel::create(
            &topic,
            64,
            SLOTS,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
        )
        .unwrap();
        Feed {
            topic,
            publisher: Arc::new(Mutex::new(Some(p))),
        }
    }

    fn publish(&self, id: u8) {
        let mut p = lock(&self.publisher);
        assert_eq!(p.as_mut().unwrap().publish(&[id]), Published::Ok);
    }

    fn publisher(&self) -> impl Fn(u8) + Send + 'static {
        let p = Arc::clone(&self.publisher);
        move |id| {
            let _ = lock(&p).as_mut().unwrap().publish(&[id]);
        }
    }

    /// The old publisher must be gone before the new one is created: one publisher per topic.
    fn restart(&self) {
        let mut p = lock(&self.publisher);
        *p = None;
        *p = Some(
            Channel::create(
                &self.topic,
                64,
                SLOTS,
                DEFAULT_MAX_SUBSCRIBERS,
                0,
                NO_SCHEMA,
                MemoryPolicy::default(),
            )
            .unwrap(),
        );
    }

    fn gate(&self) -> i32 {
        read_channel_stats(&self.topic).waiters
    }

    fn source(&self, tag: u32) -> (TestSource, Arc<Stats>) {
        let mut s = self.lazy_source(tag);
        s.st.attachable.store(true, Ordering::Relaxed);
        assert!(s.attach().unwrap());
        let st = Arc::clone(&s.st);
        (s, st)
    }

    fn lazy_source(&self, tag: u32) -> TestSource {
        TestSource {
            topic: self.topic.clone(),
            tag,
            ch: None,
            st: Arc::new(Stats::default()),
            on_deliver: None,
            on_empty: None,
        }
    }
}

#[derive(Default)]
struct Stats {
    attach_calls: AtomicU32,
    delivered: AtomicU32,
    last_id: AtomicU8,
    attachable: AtomicBool,
    fail_next: AtomicBool,
    orphan_next: AtomicBool,
    log: Mutex<Vec<u32>>,
}

impl Stats {
    fn delivered(&self) -> u32 {
        self.delivered.load(Ordering::Relaxed)
    }
    fn last_id(&self) -> u8 {
        self.last_id.load(Ordering::Relaxed)
    }
}

struct TestSource {
    topic: String,
    tag: u32,
    ch: Option<Channel>,
    st: Arc<Stats>,
    on_deliver: Option<Box<dyn FnMut() + Send>>,
    on_empty: Option<Box<OnEmpty>>,
}

type OnEmpty = dyn FnMut(&Channel) + Send;

impl TestSource {
    /// Shares the log with other sources, so it shows the order the pass visited them in.
    fn log_into(mut self, log: &Arc<Stats>) -> TestSource {
        let shared = Arc::clone(log);
        let tag = self.tag;
        let mut prev = self.on_deliver.take();
        self.on_deliver = Some(Box::new(move || {
            lock(&shared.log).push(tag);
            if let Some(f) = prev.as_mut() {
                f();
            }
        }));
        self
    }

    fn on_deliver(mut self, f: impl FnMut() + Send + 'static) -> TestSource {
        self.on_deliver = Some(Box::new(f));
        self
    }

    /// Runs after a take that found nothing, before the pass goes on.
    fn on_empty(mut self, f: impl FnMut(&Channel) + Send + 'static) -> TestSource {
        self.on_empty = Some(Box::new(f));
        self
    }
}

impl Source for TestSource {
    fn attach(&mut self) -> Result<bool> {
        self.st.attach_calls.fetch_add(1, Ordering::Relaxed);
        if self.ch.is_some() {
            return Ok(true);
        }
        if !self.st.attachable.load(Ordering::Relaxed) {
            return Ok(false);
        }
        let Ok(mut ch) = Channel::open(&self.topic, NO_SCHEMA, MemoryPolicy::default()) else {
            return Ok(false);
        };
        // Past depth 1, so "one pass drains what arrived" differs from "one frame per pass".
        ch.set_qos(QoS::new(SLOTS).unwrap()).unwrap();
        self.ch = Some(ch);
        Ok(true)
    }

    fn deliver_one(&mut self) -> Result<bool> {
        if self.st.fail_next.swap(false, Ordering::Relaxed) {
            return Err(Error::Callback("test: deliver_one failed".into()));
        }
        if self.st.orphan_next.swap(false, Ordering::Relaxed) {
            self.ch = None;
            return Ok(false);
        }
        let Some(v) = self.ch.as_mut().and_then(Channel::take) else {
            if let (Some(f), Some(ch)) = (self.on_empty.as_mut(), self.ch.as_ref()) {
                f(ch);
            }
            return Ok(false);
        };
        self.st.last_id.store(v.data()[0], Ordering::Relaxed);
        self.st.delivered.fetch_add(1, Ordering::Relaxed);
        drop(v);
        if let Some(f) = self.on_deliver.as_mut() {
            f();
        }
        Ok(true)
    }

    fn channel(&self) -> Option<&Channel> {
        self.ch.as_ref()
    }
}

fn order(log: &Stats) -> Vec<u32> {
    lock(&log.log).clone()
}

#[test]
fn dispatch_drains_every_registered_source() {
    let (fa, fb) = (Feed::new("drain_a"), Feed::new("drain_b"));
    let (a, sa) = fa.source(1);
    let (b, sb) = fb.source(2);
    let mut ex = executor();
    ex.add(a, 0).unwrap();
    ex.add(b, 0).unwrap();
    assert_eq!(ex.size(), 2);
    fa.publish(1);
    fa.publish(2);
    fb.publish(3);
    assert_eq!(ex.dispatch().unwrap(), 3);
    assert_eq!((sa.delivered(), sb.delivered()), (2, 1));
    assert_eq!(ex.dispatch().unwrap(), 0);
}

fn two_sources(test: &str, pa: i32, pb: i32) -> (Feed, Feed, Executor<'static>, Arc<Stats>) {
    let (fa, fb) = (
        Feed::new(&format!("{test}_a")),
        Feed::new(&format!("{test}_b")),
    );
    let log = Arc::new(Stats::default());
    let mut ex = executor();
    ex.add(fa.source(1).0.log_into(&log), pa).unwrap();
    ex.add(fb.source(2).0.log_into(&log), pb).unwrap();
    (fa, fb, ex, log)
}

#[test]
fn equal_priorities_start_in_registration_order() {
    let (fa, fb, mut ex, log) = two_sources("regorder", 0, 0);
    fb.publish(1);
    fb.publish(2);
    fa.publish(3);
    fa.publish(4);
    assert_eq!(ex.dispatch().unwrap(), 4);
    assert_eq!(order(&log), [1, 2, 1, 2]);
}

#[test]
fn a_higher_priority_is_visited_first() {
    let (fa, fb, mut ex, log) = two_sources("prio", 0, 10);
    fa.publish(1);
    fa.publish(2);
    fb.publish(3);
    fb.publish(4);
    assert_eq!(ex.dispatch().unwrap(), 4);
    assert_eq!(order(&log), [2, 2, 1, 1]);
}

#[test]
fn a_negative_priority_goes_last() {
    let (fa, fb, mut ex, log) = two_sources("negprio", -1, 0);
    fa.publish(1);
    fb.publish(2);
    assert_eq!(ex.dispatch().unwrap(), 2);
    assert_eq!(order(&log), [2, 1]);
}

#[test]
fn equal_priorities_take_turns_frame_by_frame() {
    let feeds = [
        Feed::new("turn_a"),
        Feed::new("turn_b"),
        Feed::new("turn_c"),
    ];
    let log = Arc::new(Stats::default());
    let mut ex = executor();
    for (tag, f) in (1..).zip(&feeds) {
        ex.add(f.source(tag).0.log_into(&log), 0).unwrap();
    }
    for i in 1..=3 {
        for f in &feeds {
            f.publish(i);
        }
    }
    assert_eq!(ex.dispatch().unwrap(), 9);
    assert_eq!(order(&log), [1, 2, 3, 1, 2, 3, 1, 2, 3]);
}

#[test]
fn a_saturated_source_does_not_starve_an_equal_peer() {
    let (fa, fb) = (Feed::new("sat_a"), Feed::new("sat_b"));
    let again = fa.publisher();
    let a = fa.source(1).0.on_deliver(move || again(9));
    let (b, sb) = fb.source(2);
    let mut ex = executor();
    ex.add(a, 0).unwrap();
    ex.add(b, 0).unwrap();
    fa.publish(1);
    fb.publish(1);
    ex.dispatch().unwrap();
    assert_eq!(sb.delivered(), 1);
}

#[test]
fn a_frame_arriving_during_a_callback_goes_before_the_next_lower_one() {
    let (fh, fl) = (Feed::new("arrive_h"), Feed::new("arrive_l"));
    let log = Arc::new(Stats::default());
    let high = fh.publisher();
    let mut once = true;
    let low = fl
        .source(2)
        .0
        .on_deliver(move || {
            if std::mem::take(&mut once) {
                high(3);
            }
        })
        .log_into(&log);
    let mut ex = executor();
    ex.add(fh.source(1).0.log_into(&log), 10).unwrap();
    ex.add(low, 0).unwrap();
    fl.publish(1);
    fl.publish(2);
    assert_eq!(ex.dispatch().unwrap(), 3);
    assert_eq!(order(&log), [2, 1, 2]);
}

#[test]
fn the_pass_budget_covers_every_channel_together() {
    let (fa, fb, mut ex, log) = two_sources("budget", 10, 0);
    ex.set_pass_budget(3).unwrap();
    for i in 1..=2 {
        fa.publish(i);
        fb.publish(i);
    }
    assert_eq!(ex.dispatch().unwrap(), 3);
    assert_eq!(order(&log), [1, 1, 2]);
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(order(&log), [1, 1, 2, 2]);
}

#[test]
fn a_yield_ends_the_pass_at_the_next_callback_boundary() {
    let f = Feed::new("yield");
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    (1..=8).for_each(|i| f.publish(i));
    let mut asked = 0;
    let n = ex
        .dispatch_yielding(|| {
            asked += 1;
            true
        })
        .unwrap();
    assert_eq!((n, asked), (1, 1));
    assert!(ex.has_more());
    assert!(ex.dispatch().unwrap() > 1);
}

#[test]
fn a_yield_that_never_fires_changes_nothing() {
    let (fa, fb, mut ex, log) = two_sources("noyield", 10, 0);
    ex.set_pass_budget(3).unwrap();
    for i in 1..=2 {
        fa.publish(i);
        fb.publish(i);
    }
    assert_eq!(ex.dispatch_yielding(|| false).unwrap(), 3);
    assert_eq!(order(&log), [1, 1, 2]);
}

#[test]
fn a_budget_cut_pass_says_there_is_more() {
    let f = Feed::new("more");
    let mut ex = executor();
    ex.set_pass_budget(2).unwrap();
    ex.add(f.source(1).0, 0).unwrap();
    (1..=3).for_each(|i| f.publish(i));
    assert_eq!(ex.dispatch().unwrap(), 2);
    assert!(ex.has_more());
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert!(!ex.has_more(), "the pass ended on an empty channel");
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert!(!ex.has_more());
}

#[test]
fn the_pass_budget_rejects_an_empty_pass() {
    let mut ex = executor();
    assert_eq!(ex.pass_budget(), MAX_DRAIN);
    assert!(matches!(
        ex.set_pass_budget(0),
        Err(Error::InvalidArgument(_))
    ));
    ex.set_pass_budget(1).unwrap();
    assert_eq!(ex.pass_budget(), 1);
}

#[test]
fn dispatch_retries_a_source_that_cannot_attach_yet() {
    let f = Feed::new("late");
    let s = f.lazy_source(1);
    let st = Arc::clone(&s.st);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert!(st.attach_calls.load(Ordering::Relaxed) >= 2);
    assert_eq!(f.gate(), 0);

    st.attachable.store(true, Ordering::Relaxed);
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert_eq!(f.gate(), 1, "attached and armed");
    f.publish(7);
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(st.last_id(), 7);
}

/// Opens through a watch, which a publisher coming up wakes.
struct WatchedSource {
    watch: PublisherWatch,
    ch: Option<Channel>,
    delivered: Arc<AtomicU32>,
    asked: Arc<AtomicU32>,
}

impl Source for WatchedSource {
    fn attach(&mut self) -> Result<bool> {
        self.asked.fetch_add(1, Ordering::Relaxed);
        match Channel::open_watched(
            &self.watch,
            NO_SCHEMA,
            QoS::default(),
            MemoryPolicy::default(),
        ) {
            Ok(ch) => self.ch = Some(ch),
            Err(Error::NotReady(_)) => return Ok(false),
            Err(e) => return Err(e),
        }
        Ok(true)
    }

    fn deliver_one(&mut self) -> Result<bool> {
        let got = self.ch.as_mut().and_then(Channel::take).is_some();
        self.delivered.fetch_add(u32::from(got), Ordering::Relaxed);
        Ok(got)
    }

    fn channel(&self) -> Option<&Channel> {
        self.ch.as_ref()
    }

    fn watch(&self) -> Option<&PublisherWatch> {
        Some(&self.watch)
    }
}

/// A source made before its publisher sleeps on the signpost, and the publisher's arrival wakes
/// it: with a tick this long, a retry once a tick would deliver nothing in time.
#[test]
fn a_publisher_coming_up_wakes_a_source_waiting_for_it() {
    let topic = signpost_name(&format!("/x{}_lateattach", std::process::id()), NO_SCHEMA).unwrap();
    let delivered = Arc::new(AtomicU32::new(0));
    let mut ex = executor();
    ex.add(
        WatchedSource {
            watch: PublisherWatch::open(&topic).unwrap(),
            ch: None,
            delivered: Arc::clone(&delivered),
            asked: Arc::new(AtomicU32::new(0)),
        },
        0,
    )
    .unwrap();
    let handle = ex.handle();
    let spin = thread::spawn(move || ex.spin(10_000_000_000));
    while !handle.is_spinning() {
        thread::sleep(Duration::from_millis(1));
    }
    thread::sleep(Duration::from_millis(50));
    let mut p = Channel::create(
        &topic,
        64,
        SLOTS,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    let t0 = Instant::now();
    while delivered.load(Ordering::Relaxed) == 0 && ms_since(t0) < 2000 {
        assert_eq!(p.publish(&[1]), Published::Ok);
        thread::sleep(Duration::from_millis(1));
    }
    let took = ms_since(t0);
    handle.stop();
    spin.join().unwrap().unwrap();
    assert!(took < 500, "first frame after {took} ms");
}

/// Another channel's frames wake the executor 500 times a second. A source whose publisher never
/// came up is asked to attach at most once a probe period meanwhile, not on every pass; the
/// publisher coming up still attaches it at once.
#[test]
fn a_source_with_no_publisher_yet_is_not_asked_on_every_pass() {
    let f = Feed::new("busy");
    let topic = signpost_name(&format!("/x{}_neverup", std::process::id()), NO_SCHEMA).unwrap();
    let delivered = Arc::new(AtomicU32::new(0));
    let asked = Arc::new(AtomicU32::new(0));
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    ex.add(
        WatchedSource {
            watch: PublisherWatch::open(&topic).unwrap(),
            ch: None,
            delivered: Arc::clone(&delivered),
            asked: Arc::clone(&asked),
        },
        0,
    )
    .unwrap();
    let handle = ex.handle();
    let spin = thread::spawn(move || ex.spin(10_000_000_000));
    let publish = f.publisher();
    let t0 = Instant::now();
    while ms_since(t0) < 1000 {
        publish(1);
        thread::sleep(Duration::from_millis(2));
    }
    let n = asked.load(Ordering::Relaxed);
    let mut p = Channel::create(
        &topic,
        64,
        SLOTS,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    let t0 = Instant::now();
    while delivered.load(Ordering::Relaxed) == 0 && ms_since(t0) < 2000 {
        assert_eq!(p.publish(&[1]), Published::Ok);
        thread::sleep(Duration::from_millis(1));
    }
    let took = ms_since(t0);
    handle.stop();
    spin.join().unwrap().unwrap();
    assert!(n <= 15, "asked {n} times in 1 s");
    assert!(took < 50, "first frame after {took} ms");
}

/// Answers its first attach with nothing while its publisher is up at an unchanged epoch, as a GPU
/// attach does when the publisher's endpoint is busy, then attaches through its watch.
struct NotReadyOnce {
    watch: PublisherWatch,
    ch: Option<Channel>,
    asked: Arc<AtomicU32>,
    delivered: Arc<AtomicU32>,
}

impl Source for NotReadyOnce {
    fn attach(&mut self) -> Result<bool> {
        if self.asked.fetch_add(1, Ordering::Relaxed) == 0 {
            self.watch.arm();
            return Ok(false);
        }
        match Channel::open_watched(
            &self.watch,
            NO_SCHEMA,
            QoS::default(),
            MemoryPolicy::default(),
        ) {
            Ok(ch) => self.ch = Some(ch),
            Err(Error::NotReady(_)) => return Ok(false),
            Err(e) => return Err(e),
        }
        Ok(true)
    }

    fn deliver_one(&mut self) -> Result<bool> {
        let got = self.ch.as_mut().and_then(Channel::take).is_some();
        self.delivered.fetch_add(u32::from(got), Ordering::Relaxed);
        Ok(got)
    }

    fn channel(&self) -> Option<&Channel> {
        self.ch.as_ref()
    }

    fn watch(&self) -> Option<&PublisherWatch> {
        Some(&self.watch)
    }
}

/// Nothing moves the epoch after an attach that failed with its publisher up, so the wait ends by
/// itself once a look is due and the source is asked again.
#[test]
fn a_source_refused_while_its_publisher_is_up_is_asked_again_within_a_look() {
    let f = Feed::new("notready_once");
    let asked = Arc::new(AtomicU32::new(0));
    let delivered = Arc::new(AtomicU32::new(0));
    let mut ex = executor();
    ex.add(
        NotReadyOnce {
            watch: PublisherWatch::open(&f.topic).unwrap(),
            ch: None,
            asked: Arc::clone(&asked),
            delivered: Arc::clone(&delivered),
        },
        0,
    )
    .unwrap();
    let handle = ex.handle();
    let publish = f.publisher();
    let took = thread::scope(|sc| {
        let spin = sc.spawn(|| ex.spin(-1));
        let t0 = Instant::now();
        while delivered.load(Ordering::Relaxed) == 0 && ms_since(t0) < 2000 {
            publish(1);
            thread::sleep(Duration::from_millis(5));
        }
        let took = ms_since(t0);
        handle.stop();
        spin.join().unwrap().unwrap();
        took
    });
    assert!(asked.load(Ordering::Relaxed) >= 2, "asked only once");
    assert!(took < 500, "first frame after {took} ms");
}

/// As `NotReadyOnce`, its first answer an error.
struct FailsOnce(NotReadyOnce);

impl Source for FailsOnce {
    fn attach(&mut self) -> Result<bool> {
        if self.0.attach()? {
            return Ok(true);
        }
        Err(Error::Callback("test: attach failed".into()))
    }
    fn deliver_one(&mut self) -> Result<bool> {
        self.0.deliver_one()
    }
    fn channel(&self) -> Option<&Channel> {
        self.0.channel()
    }
    fn watch(&self) -> Option<&PublisherWatch> {
        self.0.watch()
    }
}

#[test]
fn a_wait_after_a_failed_attach_ends_while_the_publisher_is_up() {
    let f = Feed::new("attach_fails_once");
    let source = FailsOnce(NotReadyOnce {
        watch: PublisherWatch::open(&f.topic).unwrap(),
        ch: None,
        asked: Arc::default(),
        delivered: Arc::default(),
    });
    let mut ex = executor();
    ex.add(source, 0).unwrap();
    assert!(matches!(ex.dispatch(), Err(Error::Callback(_))));
    let handle = ex.handle();
    let (done, ended) = std::sync::mpsc::channel();
    thread::scope(|sc| {
        sc.spawn(move || {
            ex.wait_for_work(-1).unwrap();
            done.send(()).unwrap();
        });
        let ended = ended.recv_timeout(Duration::from_secs(5));
        handle.wake();
        assert!(ended.is_ok(), "still waiting after 5 s");
    });
}

/// No word tells an attached source that its publisher died and another took its place, so the
/// wait ends by itself once a look is due: a spin with no tick of its own still follows a restart.
#[test]
fn a_spin_with_no_tick_still_follows_a_restarted_publisher() {
    let f = Feed::new("restart_notick");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    let handle = ex.handle();
    let publish = f.publisher();
    let took = thread::scope(|sc| {
        let spin = sc.spawn(|| ex.spin(-1));
        publish(1);
        let t0 = Instant::now();
        while st.delivered() == 0 && ms_since(t0) < 2000 {
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(st.last_id(), 1);
        f.restart();
        // Idle meanwhile: only a look finds the new segment.
        thread::sleep(Duration::from_millis(150));
        let t0 = Instant::now();
        while st.last_id() != 2 && ms_since(t0) < 2000 {
            publish(2);
            thread::sleep(Duration::from_millis(5));
        }
        let took = ms_since(t0);
        handle.stop();
        spin.join().unwrap().unwrap();
        took
    });
    assert_eq!(st.last_id(), 2, "the restart was never noticed");
    assert!(took < 500, "followed the restart after {took} ms");
}

/// A source waiting on a watch has a word that ends the wait, so an idle spin passes no more
/// than its first time; one whose watch never saw a publisher is asked once a second.
#[test]
fn an_idle_spin_with_only_watched_sources_stays_asleep() {
    let gone = signpost_name(&format!("/x{}_wentaway", std::process::id()), NO_SCHEMA).unwrap();
    let never = signpost_name(&format!("/x{}_neverup2", std::process::id()), NO_SCHEMA).unwrap();
    let watched = |topic: &str| WatchedSource {
        watch: PublisherWatch::open(topic).unwrap(),
        ch: None,
        delivered: Arc::new(AtomicU32::new(0)),
        asked: Arc::new(AtomicU32::new(0)),
    };
    for (topic, most) in [(&gone, 1), (&never, 3)] {
        let source = watched(topic);
        if topic == &gone {
            // Its epoch stays on the signpost the watch holds.
            drop(
                Channel::create(
                    topic,
                    64,
                    SLOTS,
                    DEFAULT_MAX_SUBSCRIBERS,
                    0,
                    NO_SCHEMA,
                    MemoryPolicy::default(),
                )
                .unwrap(),
            );
        }
        let mut ex = executor();
        ex.add(source, 0).unwrap();
        let passes = Arc::new(AtomicU32::new(0));
        let counted = Arc::clone(&passes);
        ex.on_pass(move || {
            counted.fetch_add(1, Ordering::Relaxed);
            Ok(())
        });
        let handle = ex.handle();
        thread::scope(|sc| {
            let spin = sc.spawn(|| ex.spin(-1));
            thread::sleep(Duration::from_millis(1500));
            handle.stop();
            spin.join().unwrap().unwrap();
        });
        let n = passes.load(Ordering::Relaxed);
        assert!(n <= most + 1, "{topic}: {n} passes in 1.5 s");
    }
}

#[test]
fn a_publish_from_another_thread_ends_the_wait() {
    let f = Feed::new("xthread");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    ex.dispatch().unwrap();
    let publish = f.publisher();
    let t0 = Instant::now();
    let n = thread::scope(|sc| {
        sc.spawn(|| {
            thread::sleep(Duration::from_millis(100));
            publish(0x42);
        });
        spin_once(&mut ex, 5_000_000_000)
    });
    assert_eq!((n, st.last_id()), (1, 0x42));
    assert!(ms_since(t0) < 3000, "the publish did not wake the executor");
}

#[test]
fn an_interrupt_ends_exactly_one_wait() {
    let f = Feed::new("interrupt");
    let run = AtomicBool::new(true);
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    ex.on_pass(|| {
        run.store(false, Ordering::Relaxed);
        Ok(())
    });
    ex.handle().interrupt();
    let t0 = Instant::now();
    ex.spin_while(&run, 2_000_000_000).unwrap();
    assert!(ms_since(t0) < 1000, "interrupt did not end the wait");
    run.store(true, Ordering::Relaxed);
    let t0 = Instant::now();
    ex.spin_while(&run, 300_000_000).unwrap();
    assert!(
        ms_since(t0) >= 250,
        "the consumed interrupt ended a second wait"
    );
}

/// A stale interrupt would end the next wait at the first wake, with nothing delivered.
#[test]
fn clear_interrupt_drops_an_interrupt_no_call_consumed() {
    let f = Feed::new("clearint");
    let run = AtomicBool::new(true);
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    ex.on_pass(|| {
        run.store(false, Ordering::Relaxed);
        Ok(())
    });
    let h = ex.handle();
    h.interrupt();
    ex.wait_for_work(1_000_000_000).unwrap();
    ex.clear_interrupt();
    let t0 = Instant::now();
    thread::scope(|sc| {
        sc.spawn(|| {
            thread::sleep(Duration::from_millis(50));
            h.wake();
        });
        ex.spin_while(&run, 300_000_000).unwrap();
    });
    assert!(ms_since(t0) >= 250, "a stale interrupt ended a later wait");
}

#[test]
fn a_wake_breaks_the_wait_and_outlives_the_executor() {
    let f = Feed::new("waker");
    let h = {
        let mut ex = executor();
        ex.add(f.source(1).0, 0).unwrap();
        let h = ex.handle();
        ex.dispatch().unwrap();
        let t0 = Instant::now();
        thread::scope(|sc| {
            sc.spawn(|| {
                thread::sleep(Duration::from_millis(100));
                h.wake();
            });
            ex.wait_for_work(5_000_000_000).unwrap();
        });
        assert!(ms_since(t0) < 3000, "wake did not break the wait");
        h
    };
    h.wake();
    assert!(!h.is_spinning());
}

#[test]
fn a_pass_budget_below_the_channel_count_starves_no_channel() {
    let feeds: Vec<Feed> = (0..20).map(|i| Feed::new(&format!("starve{i}"))).collect();
    let mut ex = executor();
    ex.set_pass_budget(16).unwrap();
    let last = feeds.last().unwrap().source(1);
    for f in &feeds[..19] {
        ex.add(f.source(0).0, 0).unwrap();
    }
    ex.add(last.0, 0).unwrap();
    ex.dispatch().unwrap();
    feeds[19].publish(0x42);
    let mut delivered = 0;
    for _ in 0..8 {
        if delivered > 0 {
            break;
        }
        delivered += ex.dispatch().unwrap();
    }
    assert_eq!((delivered, last.1.last_id()), (1, 0x42));
}

#[test]
fn every_channel_of_a_full_executor_wakes() {
    let feeds: Vec<Feed> = (0..127).map(|i| Feed::new(&format!("full{i}"))).collect();
    let mut ex = executor();
    let stats: Vec<Arc<Stats>> = feeds
        .iter()
        .map(|f| {
            let (s, st) = f.source(0);
            ex.add(s, 0).unwrap();
            st
        })
        .collect();
    ex.dispatch().unwrap();
    for i in [0usize, 63, 64, 126] {
        let id = u8::try_from(i).unwrap();
        feeds[i].publish(id);
        let t0 = Instant::now();
        assert_eq!(spin_once(&mut ex, 5_000_000_000), 1, "channel {i}");
        assert!(ms_since(t0) < 3000, "channel {i} was never woken");
        assert_eq!(stats[i].last_id(), id);
    }
}

#[test]
fn wakes_reach_both_entries_when_priority_reverses_the_visit() {
    let (fl, fh, mut ex, log) = two_sources("reverse", 0, 10);
    assert_eq!(ex.dispatch().unwrap(), 0);
    let (low, high) = (fl.publisher(), fh.publisher());
    let mut want = Vec::new();
    for round in 0..4u8 {
        for (tag, publish) in [(1u32, &low), (2u32, &high)] {
            let t0 = Instant::now();
            let n = thread::scope(|sc| {
                sc.spawn(|| {
                    thread::sleep(Duration::from_millis(30));
                    publish(round);
                });
                spin_once(&mut ex, 3_000_000_000)
            });
            want.push(tag);
            assert_eq!(n, 1, "round {round}");
            assert_eq!(order(&log), want, "round {round}");
            assert!(
                ms_since(t0) < 1500,
                "round {round}: the wake never reached this entry"
            );
        }
    }
}

#[test]
fn a_stop_before_spin_ends_it_and_is_cleared_on_the_way_out() {
    let f = Feed::new("stopfirst");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    let h = ex.handle();
    h.stop();
    let t0 = Instant::now();
    ex.spin(5_000_000_000).unwrap();
    assert!(ms_since(t0) < 2000, "a stop placed before spin was lost");

    thread::scope(|sc| {
        sc.spawn(|| ex.spin(20_000_000).unwrap());
        while !h.is_spinning() {
            thread::sleep(Duration::from_millis(1));
        }
        f.publish(3);
        while st.last_id() != 3 {
            thread::sleep(Duration::from_millis(1));
        }
        h.stop();
    });
    assert!(!h.is_spinning());
}

/// A stop ends the spin at the next callback boundary: what else was ready stays for the next
/// spin or dispatch.
#[test]
fn a_stop_ends_the_spin_after_the_callback_in_progress() {
    let f = Feed::new("stopmid");
    let mut ex = executor();
    let h = ex.handle();
    let (s, st) = f.source(1);
    let late = h.clone();
    ex.add(s.on_deliver(move || h.stop()), 0).unwrap();
    (1..=8).for_each(|i| f.publish(i));
    // Ends the spin if no callback does: 500 ticks of 20 ms.
    let mut passes = 0;
    ex.on_pass(move || {
        passes += 1;
        if passes > 500 {
            late.stop();
        }
        Ok(())
    });
    ex.spin(20_000_000).unwrap();
    assert_eq!(st.delivered(), 1);
    assert_eq!(ex.dispatch().unwrap(), 7);
}

#[test]
fn a_cleared_run_flag_ends_the_spin() {
    let f = Feed::new("runflag");
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    let t0 = Instant::now();
    ex.spin_while(&AtomicBool::new(false), 5_000_000_000)
        .unwrap();
    assert!(ms_since(t0) < 2000);
}

#[test]
fn on_pass_runs_once_per_spin_pass() {
    let f = Feed::new("onpass");
    let passes = Arc::new(AtomicU32::new(0));
    let mut ex = executor();
    ex.add(f.source(1).0, 0).unwrap();
    let p = Arc::clone(&passes);
    ex.on_pass(move || {
        p.fetch_add(1, Ordering::Relaxed);
        Ok(())
    });
    let h = ex.handle();
    thread::scope(|sc| {
        sc.spawn(|| ex.spin(10_000_000).unwrap());
        while passes.load(Ordering::Relaxed) < 3 {
            thread::sleep(Duration::from_millis(2));
        }
        h.stop();
    });
}

#[test]
fn an_error_from_deliver_ends_the_spin_and_leaves_it_spinnable() {
    let f = Feed::new("fail");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    let h = ex.handle();
    f.publish(1);
    st.fail_next.store(true, Ordering::Relaxed);
    assert!(matches!(ex.spin(20_000_000), Err(Error::Callback(_))));
    assert!(!h.is_spinning());
    thread::scope(|sc| {
        sc.spawn(|| ex.spin(10_000_000).unwrap());
        while st.last_id() != 1 {
            thread::sleep(Duration::from_millis(1));
        }
        h.stop();
    });
}

/// The wait compares with words sampled before the callback failed, so no word ends it for a frame
/// that had already come.
#[test]
fn a_pass_a_callback_failed_says_there_is_more() {
    let f = Feed::new("fail_more");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    assert_eq!(ex.dispatch().unwrap(), 0);
    f.publish(1);
    f.publish(2);
    st.fail_next.store(true, Ordering::Relaxed);
    assert!(matches!(ex.dispatch(), Err(Error::Callback(_))));
    assert!(ex.has_more() && ex.ready());
    assert_eq!(ex.dispatch().unwrap(), 2);
    assert!(!ex.has_more());
}

/// Hands every view to `held`, as a callback that queues frames for a worker does.
struct Holding {
    ch: Channel,
    held: Arc<Mutex<Vec<flux_core::Frame>>>,
}

impl Source for Holding {
    fn attach(&mut self) -> Result<bool> {
        Ok(true)
    }
    fn deliver_one(&mut self) -> Result<bool> {
        let Some(v) = self.ch.take() else {
            return Ok(false);
        };
        lock(&self.held).push(v);
        Ok(true)
    }
    fn channel(&self) -> Option<&Channel> {
        Some(&self.ch)
    }
}

/// A frame refused for `max_borrow` goes out when a view is dropped, not on the next tick.
#[test]
fn a_view_release_wakes_a_source_at_max_borrow() {
    let f = Feed::new("release");
    let mut ch = Channel::open(&f.topic, NO_SCHEMA, MemoryPolicy::default()).unwrap();
    ch.set_qos(QoS::new(8).unwrap().max_borrow(2).unwrap())
        .unwrap();
    let held = Arc::new(Mutex::new(Vec::new()));
    let mut ex = executor();
    ex.add(
        Holding {
            ch,
            held: Arc::clone(&held),
        },
        0,
    )
    .unwrap();
    let h = ex.handle();
    let count = || lock(&held).len();
    thread::scope(|sc| {
        sc.spawn(|| ex.spin(10_000_000_000).unwrap());
        for id in 1..=2 {
            f.publish(id);
            while count() < usize::from(id) {
                thread::sleep(Duration::from_millis(1));
            }
        }
        f.publish(3);
        thread::sleep(Duration::from_millis(20));
        assert_eq!(count(), 2, "taken past max_borrow");
        let released = Instant::now();
        lock(&held).clear();
        while count() == 0 && released.elapsed() < Duration::from_secs(5) {
            thread::sleep(Duration::from_millis(1));
        }
        let waited = released.elapsed();
        h.stop();
        assert!(
            waited < Duration::from_secs(1),
            "{waited:?}: waited for the tick"
        );
    });
}

struct Mismatched;

impl Source for Mismatched {
    fn attach(&mut self) -> Result<bool> {
        Err(Error::Mismatch("test: wrong fingerprint".into()))
    }
    fn deliver_one(&mut self) -> Result<bool> {
        Ok(false)
    }
    fn channel(&self) -> Option<&Channel> {
        None
    }
}

#[test]
fn one_executor_holds_at_most_127_sources() {
    let mut ex = executor();
    for _ in 0..127 {
        ex.add(Mismatched, 0).unwrap();
    }
    // An executor of a PartitionedExecutor's group is full too, so the advice cannot be to use one.
    let Err(Error::InvalidArgument(why)) = ex.add(Mismatched, 0) else {
        panic!("the 128th source was taken");
    };
    assert!(why.contains("callback groups"), "{why}");
}

/// The publisher's own channel has no subscriber number until its first take, and the executor's
/// count must leave from where it went in.
struct OwnChannel<'c>(&'c mut Channel);

impl Source for OwnChannel<'_> {
    fn attach(&mut self) -> Result<bool> {
        Ok(true)
    }
    fn deliver_one(&mut self) -> Result<bool> {
        Ok(self.0.take().is_some())
    }
    fn channel(&self) -> Option<&Channel> {
        Some(self.0)
    }
}

#[test]
fn a_number_taken_while_bound_leaves_the_gate_balanced() {
    let key = format!("/x{}_own_gate", std::process::id());
    let topic = signpost_name(&key, NO_SCHEMA).unwrap();
    let mut p = Channel::create(
        &topic,
        64,
        SLOTS,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    assert_eq!(p.publish(&[1]), Published::Ok);
    {
        let mut ex = executor();
        ex.add(OwnChannel(&mut p), 0).unwrap();
        assert_eq!(ex.dispatch().unwrap(), 1);
        assert_eq!(read_channel_stats(&topic).waiters, 1);
    }
    assert_eq!(read_channel_stats(&topic).waiters, 0);
}

#[test]
fn an_error_from_attach_ends_the_spin() {
    let mut ex = executor();
    ex.add(Mismatched, 0).unwrap();
    assert!(matches!(ex.spin(20_000_000), Err(Error::Mismatch(_))));
}

/// An attach that goes on failing neither starves the other sources nor leaves `has_more` set, which
/// would keep a caller that goes on after errors from ever waiting.
#[test]
fn a_failed_attach_is_returned_once_the_other_sources_are_served() {
    let f = Feed::new("attach_error_others");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(Mismatched, 1).unwrap();
    ex.add(s, 0).unwrap();
    ex.add(Mismatched, -1).unwrap();
    assert!(matches!(ex.dispatch(), Err(Error::Mismatch(_))));
    f.publish(1);
    assert!(matches!(ex.dispatch(), Err(Error::Mismatch(_))));
    assert_eq!(st.delivered(), 1);
    assert!(!ex.has_more());
    st.fail_next.store(true, Ordering::Relaxed);
    f.publish(2);
    assert!(matches!(ex.dispatch(), Err(Error::Callback(_))));
    assert!(ex.has_more());
    assert!(matches!(ex.dispatch(), Err(Error::Mismatch(_))));
    assert_eq!((st.delivered(), st.last_id()), (2, 2));
    assert!(!ex.has_more());
}

#[test]
fn the_waiter_gate_is_balanced_across_the_executor_lifetime() {
    let f = Feed::new("gate");
    {
        let mut ex = executor();
        ex.add(f.source(1).0, 0).unwrap();
        assert_eq!(f.gate(), 0);
        ex.dispatch().unwrap();
        assert_eq!(f.gate(), 1);
        ex.dispatch().unwrap();
        ex.dispatch().unwrap();
        assert_eq!(f.gate(), 1, "repeated passes stacked waiter counts");
    }
    assert_eq!(f.gate(), 0, "the executor did not release its waiter count");
}

#[test]
fn an_orphaned_channel_restarts_the_entry_without_leaking_the_gate() {
    let f = Feed::new("orphan");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    f.publish(1);
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(f.gate(), 1);

    st.orphan_next.store(true, Ordering::Relaxed);
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert_eq!(
        f.gate(),
        0,
        "the waiter count stayed on the dropped channel's block"
    );
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert_eq!(f.gate(), 1);
    f.publish(2);
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(st.last_id(), 2);
}

/// The take that re-attaches finds the restarted publisher's segment empty, and its first frame
/// lands before the executor gates the new word, so the publisher wakes no one for it. The
/// executor must not then sleep on that frame.
#[test]
fn a_frame_landing_as_the_take_reattaches_is_not_slept_on() {
    let f = Feed::new("reattach_race");
    let (s, st) = f.source(1);
    let publish = f.publisher();
    let mut attached = None;
    let s = s.on_empty(move |ch| {
        let g = ch.attach_generation();
        if attached.replace(g).is_some_and(|before| before != g) {
            publish(2);
        }
    });
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    f.publish(1);
    assert_eq!(ex.dispatch().unwrap(), 1);
    // An empty take: the next one checks for a restart.
    assert_eq!(ex.dispatch().unwrap(), 0);
    f.restart();
    // The pass that re-attached samples the new word and takes again: no wait comes between.
    ex.dispatch().unwrap();
    assert_eq!(st.delivered(), 2, "the pass left a committed frame");
    assert_eq!(st.last_id(), 2);
}

#[test]
fn delivery_survives_a_publisher_restart() {
    let f = Feed::new("restart");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    f.publish(1);
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(st.last_id(), 1);

    f.restart();
    let mut recovered = false;
    for _ in 0..400 {
        f.publish(2);
        if ex.dispatch().unwrap() > 0 && st.last_id() == 2 {
            recovered = true;
            break;
        }
    }
    assert!(recovered, "delivery stopped across a publisher restart");

    // The wait must be armed on the new word too: a publish alone ends it.
    let publish = f.publisher();
    let t0 = Instant::now();
    let woke = thread::scope(|sc| {
        sc.spawn(|| {
            thread::sleep(Duration::from_millis(100));
            publish(3);
        });
        spin_once(&mut ex, 5_000_000_000)
    });
    assert!(woke > 0);
    assert!(
        ms_since(t0) < 3000,
        "the wait stayed on the replaced segment's word"
    );
}

/// Released once per pass, so no thread is created inside the window a pass aims at.
struct Shot {
    fire: AtomicBool,
    quit: AtomicBool,
    delay_ns: std::sync::atomic::AtomicU64,
}

impl Shot {
    fn new() -> Shot {
        Shot {
            fire: AtomicBool::new(false),
            quit: AtomicBool::new(false),
            delay_ns: 0.into(),
        }
    }

    fn serve(&self, action: impl Fn()) {
        loop {
            while !self.fire.load(Ordering::Acquire) {
                if self.quit.load(Ordering::Relaxed) {
                    return;
                }
            }
            let t0 = Instant::now();
            let d = Duration::from_nanos(self.delay_ns.load(Ordering::Relaxed));
            while t0.elapsed() < d {}
            action();
            self.fire.store(false, Ordering::Release);
        }
    }

    fn go(&self, delay_ns: u64) {
        self.delay_ns.store(delay_ns, Ordering::Relaxed);
        self.fire.store(true, Ordering::Release);
    }

    fn settle(&self) {
        while self.fire.load(Ordering::Acquire) {
            std::hint::spin_loop();
        }
    }
}

// The offset sweeps a nanosecond at a time across the pass's entry path. Three kinds of pass,
// because an interrupt on every pass would mask a lost frame re-arm.
#[test]
fn a_merged_wait_loses_neither_a_frame_nor_an_interrupt() {
    const PER_KIND: u64 = 150;
    const TIMEOUT_NS: i64 = 100_000_000;
    let f = Feed::new("merged");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    ex.dispatch().unwrap();
    let h = ex.handle();
    let publish = f.publisher();
    let ok = AtomicU32::new(0);
    let (publisher, interrupter) = (Shot::new(), Shot::new());
    let mut stalls = [0u32; 3];
    thread::scope(|sc| {
        sc.spawn(|| {
            publisher.serve(|| {
                publish(1);
                ok.fetch_add(1, Ordering::Relaxed);
            });
        });
        sc.spawn(|| interrupter.serve(|| h.interrupt()));
        for i in 0..PER_KIND * 3 {
            let kind = usize::try_from(i % 3).unwrap();
            if kind != 1 {
                publisher.go(i);
            }
            if kind != 0 {
                interrupter.go(i + 1);
            }
            let t0 = Instant::now();
            if ex.dispatch().unwrap() == 0 {
                ex.wait_for_work(TIMEOUT_NS).unwrap();
                ex.dispatch().unwrap();
            }
            let took = t0.elapsed();
            publisher.settle();
            interrupter.settle();
            if took >= Duration::from_nanos(TIMEOUT_NS.unsigned_abs()) {
                stalls[kind] += 1;
            }
        }
        publisher.quit.store(true, Ordering::Relaxed);
        interrupter.quit.store(true, Ordering::Relaxed);
    });
    for _ in 0..200 {
        if st.delivered() >= ok.load(Ordering::Relaxed) {
            break;
        }
        spin_once(&mut ex, 5_000_000);
    }
    assert_eq!(stalls, [0, 0, 0], "frame only, control only, collision");
    assert_eq!(st.delivered(), ok.load(Ordering::Relaxed));
}

/// A publisher restart moves the source to another word. The executor re-aims the parker it made
/// on `add` instead of starting a thread, and the re-aimed parker hears frames on the new word.
#[test]
fn a_reattach_moves_the_parker_without_a_new_thread() {
    if !alone_on_the_fallback("a_reattach_moves_the_parker_without_a_new_thread") {
        return;
    }
    let f = Feed::new("reaim");
    let (s, st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    // A new thread names itself, a moment after it starts.
    let t0 = Instant::now();
    while parker_threads().is_empty() && ms_since(t0) < 2000 {
        thread::sleep(Duration::from_millis(1));
    }
    let parkers = parker_threads();
    assert_eq!(parkers.len(), 1);
    f.publish(1);
    assert_eq!(spin_once(&mut ex, 5_000_000_000), 1);

    f.restart();
    for _ in 0..400 {
        f.publish(2);
        if ex.dispatch().unwrap() > 0 && st.last_id() == 2 {
            break;
        }
    }
    assert_eq!(
        st.last_id(),
        2,
        "delivery stopped across a publisher restart"
    );
    ex.dispatch().unwrap();
    // After the pass sampled the new word, before the wait aims the parker at it.
    f.publish(3);
    let t0 = Instant::now();
    ex.wait_for_work(5_000_000_000).unwrap();
    assert!(
        ms_since(t0) < 1000,
        "the frame before the re-aim was missed"
    );
    assert_eq!((ex.dispatch().unwrap(), st.last_id()), (1, 3));

    let publish = f.publisher();
    let t0 = Instant::now();
    let n = thread::scope(|sc| {
        sc.spawn(|| {
            thread::sleep(Duration::from_millis(100));
            publish(4);
        });
        spin_once(&mut ex, 5_000_000_000)
    });
    assert_eq!((n, st.last_id()), (1, 4));
    assert!(ms_since(t0) < 1000, "the re-aimed parker missed the frame");
    assert_eq!(parker_threads(), parkers);
}

// The fallback a kernel below 5.16 takes cannot be reached here unless forced: this binary again,
// every test, on parker threads.
#[test]
fn every_test_again_on_the_parker_fallback() {
    if !PARKER_FALLBACK || forced_fallback() {
        return;
    }
    let out = Command::new(std::env::current_exe().unwrap())
        .env(DISABLE_FUTEX_WAITV_ENV, "1")
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}

#[test]
fn the_wait_takes_the_path_the_environment_chose() {
    let f = Feed::new("path");
    let (s, _st) = f.source(1);
    let mut ex = executor();
    ex.add(s, 0).unwrap();
    ex.dispatch().unwrap();
    ex.wait_for_work(0).unwrap();
    assert_eq!(!parker_threads().is_empty(), forced_fallback());
}

/// Runs at a time, with or without a channel, as a join whose wait for an input is bounded does.
struct Timed {
    ch: Option<Channel>,
    /// Shared, so a test sets it once the source is in the executor.
    due: Arc<Mutex<Option<Instant>>>,
    runs: Arc<Mutex<Vec<Instant>>>,
    /// Times still past after a call that delivered nothing.
    stuck: bool,
    calls: Arc<AtomicU32>,
}

impl Timed {
    fn new(ch: Option<Channel>, after: Duration) -> Timed {
        Timed {
            ch,
            due: Arc::new(Mutex::new(Some(Instant::now() + after))),
            runs: Arc::default(),
            stuck: false,
            calls: Arc::default(),
        }
    }
}

impl Source for Timed {
    fn attach(&mut self) -> Result<bool> {
        Ok(self.ch.is_some())
    }
    fn deliver_one(&mut self) -> Result<bool> {
        self.calls.fetch_add(1, Ordering::Relaxed);
        let now = Instant::now();
        let mut due = lock(&self.due);
        if self.stuck || due.is_none_or(|t| now < t) {
            return Ok(false);
        }
        *due = None;
        lock(&self.runs).push(now);
        Ok(true)
    }
    fn channel(&self) -> Option<&Channel> {
        self.ch.as_ref()
    }
    fn due(&self) -> Option<u64> {
        let left = (*lock(&self.due))?.saturating_duration_since(Instant::now());
        Some(monotonic_ns() + u64::try_from(left.as_nanos()).unwrap())
    }
}

fn monotonic_ns() -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: a valid timespec.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &raw mut t) };
    u64::try_from(t.tv_sec).unwrap() * 1_000_000_000 + u64::try_from(t.tv_nsec).unwrap()
}

#[test]
fn a_due_time_ends_the_wait_and_runs_the_source_with_no_frame() {
    for ch in [None, Some(Channel::new(16, 4).unwrap())] {
        let attached = ch.is_some();
        // Far off while the early checks run, however late this thread runs them.
        let src = Timed::new(ch, Duration::from_secs(3600));
        let (at, runs) = (Arc::clone(&src.due), Arc::clone(&src.runs));
        let mut ex = executor();
        ex.add(src, 0).unwrap();
        assert_eq!(ex.dispatch().unwrap(), 0, "ran early");
        assert!(!ex.ready());
        let due = Instant::now() + Duration::from_millis(30);
        *lock(&at) = Some(due);
        assert_eq!(spin_once(&mut ex, 5_000_000_000), 1, "attached: {attached}");
        let late = lock(&runs)[0].saturating_duration_since(due);
        assert!(late < Duration::from_secs(1), "{late:?} after the time");
        let t0 = Instant::now();
        ex.wait_for_work(20_000_000).unwrap();
        assert!(
            ms_since(t0) >= 19,
            "a time that is gone still ends the wait"
        );
    }
}

#[test]
fn a_time_still_past_after_a_call_does_not_hold_the_pass() {
    let mut src = Timed::new(None, Duration::ZERO);
    src.stuck = true;
    let calls = Arc::clone(&src.calls);
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert_eq!(calls.load(Ordering::Relaxed), 1);
    assert!(ex.ready());
}

/// Whether `fd` turns readable within `ms`.
fn readable(fd: i32, ms: i32) -> bool {
    let mut p = libc::pollfd {
        fd,
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: one valid pollfd.
    let n = unsafe { libc::poll(&raw mut p, 1, ms) };
    n == 1 && p.revents & libc::POLLIN != 0
}

/// Passes until the descriptor stays quiet, as an event loop's reader does; the frames delivered.
/// Quiet for less than the 100 ms after which an attached source asks for a look.
fn settle(ex: &mut Executor<'_>, fd: i32) -> usize {
    let mut n = 0;
    while readable(fd, 30) {
        n += ex.dispatch().unwrap();
    }
    n
}

/// Well under the 100 ms look, which makes the descriptor readable whatever the wake path does:
/// ten rounds within this each do not pass on the look alone.
const SOON_MS: i32 = 20;
const ROUNDS: u8 = 10;

#[test]
fn the_descriptor_is_readable_once_a_frame_came_and_quiet_after_its_pass() {
    let feed = Feed::new("fd_frame");
    let (src, st) = feed.source(0);
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    let fd = ex.fd().unwrap();
    assert!(readable(fd, 2000), "the first pass is asked for");
    assert_eq!(settle(&mut ex, fd), 0);
    for id in 0..ROUNDS {
        feed.publish(id);
        assert!(readable(fd, SOON_MS), "frame {id} came");
        assert_eq!(ex.dispatch().unwrap(), 1);
        assert_eq!(st.last_id(), id);
        assert_eq!(settle(&mut ex, fd), 0);
    }
    assert_eq!(ex.fd().unwrap(), fd, "one descriptor an executor");
}

#[test]
fn a_pass_that_left_frames_keeps_the_descriptor_readable() {
    let feed = Feed::new("fd_more");
    let (src, st) = feed.source(0);
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    ex.set_pass_budget(1).unwrap();
    let fd = ex.fd().unwrap();
    assert_eq!(settle(&mut ex, fd), 0);
    for id in 0..ROUNDS {
        feed.publish(id);
        feed.publish(id + 100);
        assert!(readable(fd, SOON_MS));
        assert_eq!(ex.dispatch().unwrap(), 1);
        assert!(ex.has_more());
        assert!(readable(fd, SOON_MS), "a frame is left in round {id}");
        assert_eq!(ex.dispatch().unwrap(), 1);
        assert_eq!(st.last_id(), id + 100);
        assert_eq!(settle(&mut ex, fd), 0);
    }
}

#[test]
fn a_wake_from_another_thread_makes_the_descriptor_readable() {
    // No source, so no look: nothing but the wake ends the notifier's wait.
    let mut ex = executor();
    let fd = ex.fd().unwrap();
    assert!(readable(fd, 2000));
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert!(!readable(fd, 300), "nothing to do and no look");
    let handle = ex.handle();
    thread::spawn(move || handle.wake()).join().unwrap();
    assert!(readable(fd, 2000));
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert!(!readable(fd, 300));
}

#[test]
fn a_source_added_after_the_first_pass_is_served_through_the_descriptor() {
    let feed = Feed::new("fd_added");
    let mut ex = executor();
    let fd = ex.fd().unwrap();
    assert!(readable(fd, 2000));
    assert_eq!(ex.dispatch().unwrap(), 0);
    assert!(!readable(fd, 300));
    let (src, st) = feed.source(0);
    ex.add(src, 0).unwrap();
    assert!(readable(fd, SOON_MS), "the new source asks for a pass");
    assert_eq!(ex.dispatch().unwrap(), 0);
    feed.publish(4);
    assert!(readable(fd, SOON_MS));
    assert_eq!(ex.dispatch().unwrap(), 1);
    assert_eq!(st.last_id(), 4);
}

#[test]
fn frames_left_by_a_callback_that_failed_keep_the_descriptor_readable() {
    let feed = Feed::new("fd_failed");
    let (src, st) = feed.source(0);
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    let fd = ex.fd().unwrap();
    assert_eq!(settle(&mut ex, fd), 0);
    for id in 0..ROUNDS {
        feed.publish(id);
        st.fail_next.store(true, Ordering::Relaxed);
        assert!(readable(fd, SOON_MS));
        ex.dispatch().unwrap_err();
        assert!(
            readable(fd, SOON_MS),
            "the frame is still there in round {id}"
        );
        assert_eq!(ex.dispatch().unwrap(), 1);
        assert_eq!(settle(&mut ex, fd), 0);
    }
}

/// Read at once for ever, a loop that goes on after the error would never sleep.
#[test]
fn an_attach_that_goes_on_failing_is_asked_through_the_descriptor_once_a_look() {
    let mut ex = executor();
    ex.add(Mismatched, 0).unwrap();
    let fd = ex.fd().unwrap();
    let (t0, mut passes) = (Instant::now(), 0);
    while ms_since(t0) < 500 {
        if readable(fd, SOON_MS) {
            assert!(matches!(ex.dispatch(), Err(Error::Mismatch(_))));
            passes += 1;
        }
    }
    assert!((2..=20).contains(&passes), "{passes} passes in 500 ms");
}

#[test]
fn a_publisher_that_comes_up_later_is_served_at_the_next_look() {
    let feed = Feed::new("fd_late");
    *lock(&feed.publisher) = None;
    let src = feed.lazy_source(0);
    let st = Arc::clone(&src.st);
    st.attachable.store(true, Ordering::Relaxed);
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    let fd = ex.fd().unwrap();
    assert_eq!(settle(&mut ex, fd), 0);
    feed.restart();
    // A frame from before the attach is not this subscriber's, so one follows each pass.
    let t0 = Instant::now();
    let mut n = 0;
    while n == 0 && ms_since(t0) < 5000 {
        assert!(readable(fd, 1000), "a look is due every 100 ms");
        n += ex.dispatch().unwrap();
        feed.publish(9);
    }
    assert_eq!((n, st.last_id()), (1, 9));
}

#[test]
fn a_frame_published_before_the_pass_ends_is_not_missed() {
    let feed = Feed::new("fd_race");
    let publish = feed.publisher();
    let (src, st) = feed.source(0);
    // The callback publishes the next frame: it lands after the pass sampled and before it arms.
    let mut left = 50u8;
    let src = src.on_deliver(move || {
        if left > 0 {
            left -= 1;
            publish(left);
        }
    });
    let mut ex = executor();
    ex.add(src, 0).unwrap();
    ex.set_pass_budget(1).unwrap();
    let fd = ex.fd().unwrap();
    assert_eq!(settle(&mut ex, fd), 0);
    feed.publish(100);
    // Each of the 51 within the time one look takes.
    for _ in 0..51 {
        assert!(readable(fd, SOON_MS), "after {} frames", st.delivered());
        assert_eq!(ex.dispatch().unwrap(), 1);
    }
    assert_eq!((st.delivered(), st.last_id()), (51, 0));
}

#[test]
fn a_forked_childs_pass_leaves_the_parents_descriptor_as_it_is() {
    let mut ex = executor();
    let fd = ex.fd().unwrap();
    assert!(readable(fd, 2000));
    // SAFETY: the child only passes, drops and exits.
    let pid = unsafe { libc::fork() };
    if pid == 0 {
        let ok = ex.dispatch().is_ok() && ex.fd().is_err();
        drop(ex);
        // SAFETY: ends the child without the harness's exit handlers.
        unsafe { libc::_exit(i32::from(!ok)) };
    }
    let mut status = 0;
    // SAFETY: the child just forked.
    unsafe { libc::waitpid(pid, &raw mut status, 0) };
    assert_eq!(status, 0, "the child's pass, refusal and drop");
    assert!(readable(fd, 0), "the child took the parent's readiness");
}
