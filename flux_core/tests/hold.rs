//! Commits held until the executor callback that made them returns.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;

use flux_core::{
    Channel, DEFAULT_MAX_SUBSCRIBERS, DType, Error, Executor, MemoryPolicy, NO_SCHEMA, Published,
    QoS, Result, Source, hold, signpost_name,
};

const SLOTS: u32 = 4;

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn topic(what: &str) -> String {
    static N: AtomicU32 = AtomicU32::new(0);
    let key = format!(
        "/h{}_{}_{what}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    );
    signpost_name(&key, NO_SCHEMA).unwrap()
}

fn publisher(name: &str, after_callback: bool) -> Channel {
    let mut p = Channel::create(
        name,
        64,
        SLOTS,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    p.set_commit_after_callback(after_callback);
    p
}

fn subscriber(name: &str, depth: u32) -> Channel {
    let mut s = Channel::open(name, NO_SCHEMA, MemoryPolicy::default()).unwrap();
    s.set_qos(QoS::new(depth).unwrap()).unwrap();
    s
}

type Run = Box<dyn FnMut() -> Result<()> + Send>;

/// A stage: each frame on `input` runs `run`, the callback.
struct Stage {
    input: Channel,
    run: Run,
}

impl Source for Stage {
    fn attach(&mut self) -> Result<bool> {
        Ok(true)
    }
    fn deliver_one(&mut self) -> Result<bool> {
        if self.input.take().is_none() {
            return Ok(false);
        }
        (self.run)()?;
        Ok(true)
    }
    fn channel(&self) -> Option<&Channel> {
        Some(&self.input)
    }
}

/// An executor whose one stage runs `run` once, on a frame of a topic of its own.
fn run_once(run: impl FnMut() -> Result<()> + Send + 'static) -> Result<usize> {
    let name = topic("in");
    let mut feed = publisher(&name, false);
    let mut ex = Executor::new().unwrap();
    ex.add(
        Stage {
            input: subscriber(&name, 1),
            run: Box::new(run),
        },
        0,
    )
    .unwrap();
    assert_eq!(feed.publish(&[0]), Published::Ok);
    ex.dispatch()
}

fn taken(s: &mut Channel) -> Vec<u8> {
    std::iter::from_fn(|| s.take().map(|v| v.data()[0])).collect()
}

#[test]
fn a_commit_inside_a_callback_is_published_once_it_returns_in_the_order_made() {
    let name = topic("out");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let seen = Arc::new(Mutex::new(subscriber(&name, 8)));
    let (o, s) = (Arc::clone(&out), Arc::clone(&seen));
    let delivered = run_once(move || {
        let mut p = lock(&o);
        let wake = lock(&s).wake_seq();
        assert_eq!(p.publish(&[1]), Published::Ok);
        let mut l = p.loan_typed(DType::U8, &[1]).unwrap();
        l.data_mut()[0] = 2;
        assert_eq!(l.commit(), Published::Ok);
        assert_eq!(p.publish(&[3]), Published::Ok);
        let s = lock(&s);
        assert!(!s.ready(), "a held frame is visible inside its callback");
        assert_eq!(s.wake_seq(), wake, "a held frame woke its subscribers");
        Ok(())
    })
    .unwrap();
    assert_eq!(delivered, 1);
    assert_eq!(taken(&mut lock(&seen)), [1, 2, 3]);
}

#[test]
fn a_failed_callback_publishes_nothing_and_gives_its_slots_back() {
    let name = topic("fail");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let mut seen = subscriber(&name, 8);
    let o = Arc::clone(&out);
    let r = run_once(move || {
        let mut p = lock(&o);
        for _ in 0..2 * SLOTS {
            assert_eq!(p.publish(&[9]), Published::Ok);
        }
        Err(Error::Callback("test: the callback failed".into()))
    });
    assert!(matches!(r, Err(Error::Callback(_))));
    assert!(!seen.ready());
    let mut p = lock(&out);
    let before = p.dropped();
    for id in 1..=SLOTS {
        assert_eq!(p.publish(&[u8::try_from(id).unwrap()]), Published::Ok);
        assert_eq!(
            seen.take().map(|v| v.data()[0]),
            Some(u8::try_from(id).unwrap())
        );
    }
    assert_eq!(p.dropped(), before);
}

const PUBLISHED: u8 = 20;

/// Each held frame keeps a slot, as a loan does. A publish past them gives up the oldest frame
/// the callback holds, so the newest go out, in the order made.
#[test]
fn a_callback_past_its_slots_drops_its_oldest_held_frame_and_keeps_the_order() {
    let name = topic("full");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let mut seen = subscriber(&name, 64);
    let o = Arc::clone(&out);
    run_once(move || {
        let mut p = lock(&o);
        for id in 1..=PUBLISHED {
            assert_eq!(p.publish(&[id]), Published::Ok);
        }
        Ok(())
    })
    .unwrap();
    let got = taken(&mut seen);
    let kept = u8::try_from(got.len()).unwrap();
    assert!((2..PUBLISHED).contains(&kept), "{got:?}");
    assert_eq!(got, (PUBLISHED - kept + 1..=PUBLISHED).collect::<Vec<u8>>());
    assert_eq!(lock(&out).dropped(), u64::from(PUBLISHED - kept));
}

/// Slots a subscriber borrows are not the callback's to give up: with every slot borrowed and
/// nothing held, the publish is refused as outside a callback.
#[test]
fn a_held_publish_with_every_slot_borrowed_is_refused() {
    let name = topic("borrowed");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let mut seen = subscriber(&name, 64);
    let mut views = Vec::new();
    {
        let mut p = lock(&out);
        while p.publish(&[1]) == Published::Ok {
            views.extend(seen.take());
            assert!(views.len() < 200, "the ring never filled");
        }
    }
    let o = Arc::clone(&out);
    let refused = Arc::new(AtomicU32::new(0));
    let r = Arc::clone(&refused);
    run_once(move || {
        if lock(&o).publish(&[2]) == Published::Backpressure {
            r.fetch_add(1, Ordering::Relaxed);
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(refused.load(Ordering::Relaxed), 1);
    drop(views);
    assert!(taken(&mut seen).is_empty());
}

#[test]
fn a_commit_outside_a_callback_is_published_at_once() {
    let name = topic("outside");
    let mut p = publisher(&name, true);
    let mut seen = subscriber(&name, 8);
    assert_eq!(p.publish(&[1]), Published::Ok);
    assert_eq!(seen.take().map(|v| v.data()[0]), Some(1));
}

#[test]
fn a_publisher_that_did_not_opt_in_publishes_inside_a_callback_at_once() {
    let name = topic("off");
    let out = Arc::new(Mutex::new(publisher(&name, false)));
    let seen = Arc::new(Mutex::new(subscriber(&name, 8)));
    let (o, s) = (Arc::clone(&out), Arc::clone(&seen));
    run_once(move || {
        assert_eq!(lock(&o).publish(&[1]), Published::Ok);
        assert!(lock(&s).ready());
        Ok(())
    })
    .unwrap();
}

/// A publisher that goes inside the callback leaves what it held to the callback's end. Until then
/// its topic is taken, so no frame can land behind a later publisher's.
#[test]
fn a_publisher_dropped_in_a_callback_leaves_its_held_frames_to_the_end() {
    for completed in [true, false] {
        let name = topic("gone");
        let mut p = publisher(&name, true);
        let mut seen = subscriber(&name, 8);
        let again = || {
            Channel::create(
                &name,
                64,
                SLOTS,
                DEFAULT_MAX_SUBSCRIBERS,
                0,
                NO_SCHEMA,
                MemoryPolicy::default(),
            )
        };
        assert!(hold::open());
        assert_eq!(p.publish(&[1]), Published::Ok);
        drop(p);
        assert!(!seen.ready());
        assert!(matches!(again(), Err(Error::PublisherExists(_))));
        hold::close(completed);
        let want: &[u8] = if completed { &[1] } else { &[] };
        assert_eq!(taken(&mut seen), want);
        assert!(again().is_ok());
    }
}

/// The scope is the thread's: a publish from a thread that is not in a callback goes out at once.
#[test]
fn a_commit_from_another_thread_during_a_callback_is_published_at_once() {
    let name = topic("thread");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let seen = Arc::new(Mutex::new(subscriber(&name, 8)));
    let (o, s) = (Arc::clone(&out), Arc::clone(&seen));
    run_once(move || {
        let o = Arc::clone(&o);
        thread::spawn(move || assert_eq!(lock(&o).publish(&[1]), Published::Ok))
            .join()
            .unwrap();
        assert!(lock(&s).ready());
        Ok(())
    })
    .unwrap();
}

/// An executor spun inside a callback adds to its caller's scope rather than opening its own.
#[test]
fn a_scope_inside_a_scope_is_not_opened() {
    assert!(hold::open());
    assert!(!hold::open());
    hold::close(true);
    assert!(hold::open());
    hold::close(true);
}

/// An executor that runs a callback inside a scope its caller opened leaves that scope open: a
/// commit the callback made stays held until the caller closes it.
#[test]
fn an_executor_inside_a_scope_leaves_its_callers_scope_open() {
    let name = topic("nested");
    let out = Arc::new(Mutex::new(publisher(&name, true)));
    let mut seen = subscriber(&name, 8);
    let o = Arc::clone(&out);
    assert!(hold::open());
    let delivered = run_once(move || {
        assert_eq!(lock(&o).publish(&[1]), Published::Ok);
        Ok(())
    });
    let early = seen.ready();
    hold::close(true);
    assert_eq!(delivered.unwrap(), 1);
    assert!(!early, "the executor closed its caller's scope");
    assert_eq!(taken(&mut seen), [1]);
}

/// A held frame released at the end of one callback reaches the next stage on the same executor in
/// the same pass, also when that stage was visited first and found nothing.
#[test]
fn a_held_frame_reaches_a_later_stage_of_the_same_executor_in_the_pass() {
    let (first, mid) = (topic("first"), topic("mid"));
    let mut feed = publisher(&first, false);
    let out = Arc::new(Mutex::new(publisher(&mid, true)));
    let o = Arc::clone(&out);
    let got = Arc::new(AtomicU32::new(0));
    let g = Arc::clone(&got);
    let mut ex = Executor::new().unwrap();
    let a = Stage {
        input: subscriber(&first, 1),
        run: Box::new(move || {
            assert_eq!(lock(&o).publish(&[1]), Published::Ok);
            Ok(())
        }),
    };
    let b = Stage {
        input: subscriber(&mid, 1),
        run: Box::new(move || {
            g.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }),
    };
    ex.add(b, 1).unwrap();
    ex.add(a, 0).unwrap();
    assert_eq!(feed.publish(&[0]), Published::Ok);
    assert_eq!(ex.dispatch().unwrap(), 2);
    assert_eq!(got.load(Ordering::Relaxed), 1);
}

/// A callback that forks: the child's copy of the scope holds the same commits, in a process that
/// is not the publisher. The child takes no lock and exits at once, so the test need not run alone.
#[test]
fn a_forked_child_ending_the_scope_leaves_the_held_commit_to_its_parent() {
    let name = topic("fork_held");
    let mut p = publisher(&name, true);
    let mut seen = subscriber(&name, 4);
    assert!(hold::open());
    assert_eq!(p.publish(b"a"), Published::Ok);
    // SAFETY: the child ends its copy of the scope and exits without unwinding.
    let pid = unsafe { libc::fork() };
    assert!(pid >= 0);
    if pid == 0 {
        // SAFETY: plain syscall; a child that hangs dies of SIGALRM.
        unsafe { libc::alarm(60) };
        hold::close(true);
        // SAFETY: ends the child without the parent's destructors.
        unsafe { libc::_exit(0) };
    }
    let mut status = 0;
    // SAFETY: reaps our own child.
    assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
    assert!(libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0);
    assert!(!seen.ready(), "the child published its parent's frame");
    hold::close(true);
    assert_eq!(taken(&mut seen), b"a");
}

/// The callback that makes the process's first holding publisher is held like any later one: a
/// scope is open in every callback, whether or not a publisher holds yet. Alone in a child
/// process, so that no other test's publisher came first.
#[test]
fn the_first_holding_publisher_made_inside_a_callback_is_held_in_that_callback() {
    const ALONE: &str = "FLUX_TEST_HOLD_ALONE";
    if std::env::var_os(ALONE).is_none() {
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "the_first_holding_publisher_made_inside_a_callback_is_held_in_that_callback",
                "--exact",
                "--nocapture",
            ])
            .env(ALONE, "1")
            .output()
            .unwrap();
        let ran = String::from_utf8_lossy(&out.stdout).contains("1 passed");
        assert!(
            out.status.success() && ran,
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        return;
    }
    let name = topic("first");
    let out = Arc::new(Mutex::new(publisher(&name, false)));
    let seen = Arc::new(Mutex::new(subscriber(&name, 8)));
    let (o, s) = (Arc::clone(&out), Arc::clone(&seen));
    run_once(move || {
        let mut p = lock(&o);
        p.set_commit_after_callback(true);
        assert_eq!(p.publish(&[1]), Published::Ok);
        assert!(!lock(&s).ready(), "published inside the callback");
        Ok(())
    })
    .unwrap();
    assert_eq!(taken(&mut lock(&seen)), [1]);
}
