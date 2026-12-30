//! A publisher left at slot count 0 starts with `START_SLOTS` slots with memory and adds slots up to
//! its count; one given a count has them all from the start.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::os::unix::fs::MetadataExt;

use super::{Channel, Published, soon};
use crate::discovery::signpost_name;
use crate::layout::{DEFAULT_MAX_SUBSCRIBERS, NO_SCHEMA};
use crate::qos::{MemoryPolicy, QoS};
use crate::sizing::START_SLOTS;

const SLOT: u32 = 64 << 10;

fn name(what: &str) -> String {
    signpost_name(&format!("/grow{}_{what}", std::process::id()), NO_SCHEMA).unwrap()
}

fn publisher(name: &str, count: u32) -> Channel {
    Channel::create(
        name,
        SLOT,
        count,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap()
}

fn subscriber(name: &str, qos: QoS) -> Channel {
    let mut s = Channel::open(name, NO_SCHEMA, MemoryPolicy::default()).unwrap();
    s.set_qos(qos).unwrap();
    s
}

/// Bytes of /dev/shm the segment holds: the ones written or reserved, not its holes.
fn resident(p: &Channel) -> u64 {
    std::fs::metadata(format!("/dev/shm{}", p.sh.seg.name()))
        .unwrap()
        .blocks()
        * 512
}

#[test]
fn a_count_left_to_flux_reserves_only_its_start_slots() {
    let p = publisher(&name("start"), 0);
    assert_eq!(p.slot_count(), 256);
    assert_eq!(p.slots_ready(), START_SLOTS);
    let l = p.sh.seg.layout();
    let reserved = (l.payload_offset() + START_SLOTS as usize * l.payload_stride()) as u64;
    assert_eq!(resident(&p), reserved);
    assert!(reserved < l.total_bytes() as u64 / 20);
}

/// Without the added slots the ring of nine would lose all but the newest nine of the 30.
#[test]
fn a_deeper_subscriber_keeps_its_depth_of_frames() {
    let n = name("deep");
    let mut p = publisher(&n, 0);
    let mut s = subscriber(&n, QoS::new(20).unwrap());
    for i in 0..30u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
    }
    assert_eq!(p.slots_ready(), 21);
    let got: Vec<u8> = std::iter::from_fn(|| s.take().map(|v| v.data()[0])).collect();
    assert_eq!(got, (10..30).collect::<Vec<_>>());
    assert_eq!(s.lost(), 10);
}

#[test]
fn a_slot_is_added_when_every_slot_is_held() {
    let n = name("held");
    let mut p = publisher(&n, 0);
    let mut s = subscriber(&n, QoS::new(1).unwrap().max_borrow(12).unwrap());
    let mut held = Vec::new();
    for i in 0..12u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        held.push(s.take().unwrap());
    }
    assert_eq!(p.slots_ready(), 12);
    assert_eq!(p.publish(&[12]), Published::Ok);
    assert_eq!(p.slots_ready(), 13);
}

#[test]
fn a_count_asked_for_has_every_slot_and_never_adds() {
    let n = name("asked");
    let mut p = publisher(&n, 4);
    assert_eq!(p.slots_ready(), 4);
    let mut s = subscriber(&n, QoS::new(4).unwrap().max_borrow(4).unwrap());
    let mut held = Vec::new();
    for i in 0..4u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        held.push(s.take().unwrap());
    }
    assert_eq!(p.publish(&[4]), Published::Backpressure);
    assert_eq!(p.slots_ready(), 4);
}

/// No slot is added to a count asked for: a deeper subscriber gets the newest frames the slots
/// hold, in order, and counts the rest lost.
#[test]
fn a_subscriber_deeper_than_the_count_asked_for_gets_what_its_slots_hold() {
    let n = name("deeper");
    let mut p = publisher(&n, 4);
    let mut s = subscriber(&n, QoS::new(20).unwrap());
    for i in 0..30u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
    }
    assert_eq!(p.slots_ready(), 4);
    let got: Vec<u8> = std::iter::from_fn(|| s.take().map(|v| v.data()[0])).collect();
    assert_eq!(got, (26..30).collect::<Vec<_>>());
    assert_eq!(s.lost(), 26);
}

fn slot_publisher(name: &str, count: u32, max_count: u32, on_subscriber: bool) -> Channel {
    let config = crate::channel::PublisherConfig {
        alloc: crate::channel::Alloc::Slot,
        slot_size: SLOT,
        slot_count: count,
        max_slot_count: max_count,
        alloc_on_subscriber: on_subscriber,
        ..crate::channel::PublisherConfig::default()
    };
    let none = crate::gpu::Stream::default();
    Channel::create_config(
        name,
        &config,
        NO_SCHEMA,
        MemoryPolicy::default(),
        none,
        -1,
        None,
    )
    .unwrap()
}

#[test]
fn a_slot_publisher_has_its_slots_at_creation() {
    let p = slot_publisher(&name("at_create"), 0, 0, false);
    assert_eq!(p.slots_ready(), crate::sizing::SLOT_ALLOC_START_SLOTS);
}

/// A slot whose pages could not all be reserved leaves none reserved: nothing uses them, and
/// they would hold /dev/shm from every other channel until the publisher goes.
#[test]
fn a_slot_that_could_not_be_reserved_whole_leaves_no_pages() {
    // A slot of 4 MiB is reserved in four steps.
    let config = crate::channel::PublisherConfig {
        alloc: crate::channel::Alloc::Slot,
        slot_size: 4 << 20,
        slot_count: 2,
        max_slot_count: 4,
        ..crate::channel::PublisherConfig::default()
    };
    let none = crate::gpu::Stream::default();
    let p = Channel::create_config(
        &name("partial"),
        &config,
        NO_SCHEMA,
        MemoryPolicy::default(),
        none,
        -1,
        None,
    )
    .unwrap();
    let (ready, before) = (p.slots_ready(), resident(&p));
    crate::sys::ALLOCATE_STEPS.set(Some(2));
    assert!(p.sh.seg.add_slot(MemoryPolicy::default()).is_none());
    assert_eq!((p.slots_ready(), resident(&p)), (ready, before));
    assert!(p.sh.seg.add_slot(MemoryPolicy::default()).is_some());
}

#[test]
fn a_slot_publisher_that_allocs_on_subscriber_has_slot_memory_only_once_one_attaches() {
    let n = name("on_sub");
    let mut p = slot_publisher(&n, 0, 0, true);
    assert_eq!(p.slots_ready(), 0);
    assert_eq!(resident(&p), p.sh.seg.layout().payload_offset() as u64);
    assert!(p.loan().is_none());
    let mut s = subscriber(&n, QoS::new(1).unwrap());
    assert!(soon(
        || p.slots_ready() == crate::sizing::SLOT_ALLOC_START_SLOTS
    ));
    assert_eq!(p.publish(&[7]), Published::Ok);
    assert_eq!(s.take().map(|v| v.data()[0]), Some(7));
    assert_eq!(p.slots_ready(), crate::sizing::SLOT_ALLOC_START_SLOTS);
}

/// The loan that finds every slot held asks for one and fails; a later loan takes it.
#[test]
fn a_slot_publisher_with_every_slot_held_gets_one_more_off_its_loan() {
    let n = name("fill_held");
    let mut p = slot_publisher(&n, 4, 6, false);
    assert_eq!(p.slots_ready(), 4);
    let mut s = subscriber(&n, QoS::new(1).unwrap().max_borrow(6).unwrap());
    let mut held = Vec::new();
    for i in 0..4u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        held.push(s.take().unwrap());
    }
    assert_eq!(p.publish(&[4]), Published::Backpressure);
    assert!(soon(|| p.slots_ready() == 5));
    assert_eq!(p.publish(&[5]), Published::Ok);
    held.push(s.take().unwrap());
    assert_eq!(p.publish(&[6]), Published::Backpressure);
    assert!(soon(|| p.slots_ready() == 6));
    assert_eq!(p.publish(&[7]), Published::Ok);
    held.push(s.take().unwrap());
    assert_eq!(p.publish(&[8]), Published::Backpressure);
    std::thread::sleep(std::time::Duration::from_millis(50));
    assert_eq!(p.slots_ready(), 6, "max_slot_count");
}

/// A subscriber deeper than a slot publisher's limit has it add slots up to that limit and no
/// further; every frame is taken, in order, or counted lost.
#[test]
fn a_subscriber_deeper_than_a_slot_publishers_limit_gets_what_its_slots_hold() {
    let n = name("deeper_slots");
    let mut p = slot_publisher(&n, 0, 0, false);
    let mut s = subscriber(&n, QoS::new(100).unwrap());
    let mut sent = 0u32;
    assert!(soon(|| {
        assert_eq!(p.publish(&sent.to_le_bytes()), Published::Ok);
        sent += 1;
        p.slots_ready() == crate::sizing::SLOT_ALLOC_MAX_SLOTS
    }));
    // Each claim past the limit could ask for one more.
    for _ in 0..50 {
        assert_eq!(p.publish(&sent.to_le_bytes()), Published::Ok);
        sent += 1;
    }
    let got: Vec<u32> = std::iter::from_fn(|| {
        s.take()
            .map(|v| u32::from_le_bytes(v.data()[..4].try_into().unwrap()))
    })
    .collect();
    assert_eq!(p.slots_ready(), crate::sizing::SLOT_ALLOC_MAX_SLOTS);
    assert_eq!(got.len(), crate::sizing::SLOT_ALLOC_MAX_SLOTS as usize);
    assert!(got.windows(2).all(|w| w[0] + 1 == w[1]), "{got:?}");
    assert_eq!(got.last(), Some(&(sent - 1)));
    assert_eq!(u64::from(sent), got.len() as u64 + s.lost());
}

/// `flux-filler`'s task directory, once the thread sleeps: a count read before it started, or
/// while it ran, would take in its start.
fn sleeping_filler() -> std::path::PathBuf {
    let mut found = None;
    let asleep = soon(|| {
        found = std::fs::read_dir("/proc/self/task")
            .unwrap()
            .map(|task| task.unwrap().path())
            .find(|dir| {
                let field =
                    |file: &str| std::fs::read_to_string(dir.join(file)).unwrap_or_default();
                field("comm").trim() == "flux-filler" && field("status").contains("State:\tS")
            });
        found.is_some()
    });
    assert!(asleep, "no flux-filler thread asleep");
    found.unwrap()
}

/// The thread's voluntary context switches: one per wait it returned from. A preemption is not one.
fn voluntary_switches(task: &std::path::Path) -> u64 {
    std::fs::read_to_string(task.join("status"))
        .unwrap()
        .lines()
        .find_map(|l| l.strip_prefix("voluntary_ctxt_switches:"))
        .and_then(|n| n.trim().parse().ok())
        .unwrap()
}

/// A slot publisher with every slot it may have and a subscriber whose depth reaches its oldest
/// frame: the filler has nothing to add, so the publishes leave it asleep.
#[test]
fn a_slot_publisher_with_all_its_slots_does_not_wake_the_filler() {
    in_child("child_publishes_with_all_its_slots");
}

#[test]
fn child_publishes_with_all_its_slots() {
    if std::env::var_os(CHILD_ENV).is_none() {
        return;
    }
    let n = name("all_slots");
    let mut p = slot_publisher(&n, 4, 4, false);
    let mut s = subscriber(&n, QoS::new(4).unwrap());
    for i in 0..8u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        assert!(s.take().is_some());
    }
    let filler = sleeping_filler();
    let before = voluntary_switches(&filler);
    for i in 0..40u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        assert!(s.take().is_some());
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    let woke = voluntary_switches(&filler) - before;
    assert!(woke < 4, "40 publishes woke the filler {woke} times");
    assert_eq!(p.slots_ready(), 4);
}

/// A subscriber opened through a watch keeps its own depth of frames: more than the default, and
/// a publisher alone keeps none for it.
#[test]
fn a_watched_subscriber_announces_its_own_depth() {
    let n = name("watched");
    let mut p = publisher(&n, 0);
    let depth = || {
        p.sh.seg
            .ctrl()
            .depth_high
            .load(std::sync::atomic::Ordering::Relaxed)
    };
    assert_eq!(depth(), 0);
    let w = super::PublisherWatch::open(&n).unwrap();
    let qos = QoS::new(20).unwrap();
    let mut s = Channel::open_watched(&w, NO_SCHEMA, qos, MemoryPolicy::default()).unwrap();
    assert_eq!(depth(), 20);
    for i in 0..30u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
    }
    let got: Vec<u8> = std::iter::from_fn(|| s.take().map(|v| v.data()[0])).collect();
    assert_eq!(got, (10..30).collect::<Vec<_>>());
}

/// The depth is the deepest any subscriber announced: a shallower one does not lower it.
#[test]
fn a_shallower_subscriber_leaves_the_depth_a_deeper_one_announced() {
    let n = name("shallower");
    let p = publisher(&n, 0);
    let _deep = subscriber(&n, QoS::new(20).unwrap());
    let _shallow = subscriber(&n, QoS::new(2).unwrap());
    let depth =
        p.sh.seg
            .ctrl()
            .depth_high
            .load(std::sync::atomic::Ordering::Relaxed);
    assert_eq!(depth, 20);
}

#[test]
fn a_subscriber_that_commits_its_pages_commits_the_added_slots_it_reads() {
    let n = name("commit");
    let mut p = publisher(&n, 0);
    let mut s = Channel::open(
        &n,
        NO_SCHEMA,
        MemoryPolicy {
            precommit: true,
            lock: false,
        },
    )
    .unwrap();
    s.set_qos(QoS::new(20).unwrap()).unwrap();
    for i in 0..15u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
        assert_eq!(s.take().map(|v| v.data()[0]), Some(i));
    }
    let l = s.sh.seg.layout();
    let ready = p.slots_ready() as usize;
    assert!(ready > START_SLOTS as usize);
    assert_eq!(
        s.sh.seg.committed_bytes(),
        l.payload_offset() + ready * l.payload_stride()
    );
}

const CHILD_ENV: &str = "FLUX_GROW_CHILD";

/// Runs `test` of this file in a child process, which lowers its own `RLIMIT_MEMLOCK`.
fn in_child(test: &str) {
    let out = crate::sys::test_output(
        std::process::Command::new(std::env::current_exe().unwrap())
            .args([&format!("channel::grow::{test}"), "--exact", "--nocapture"])
            .env(CHILD_ENV, "1"),
    );
    assert!(
        out.status.success(),
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}

const LOCKED: MemoryPolicy = MemoryPolicy {
    precommit: true,
    lock: true,
};

#[test]
fn a_subscriber_that_cannot_lock_an_added_slot_takes_nothing_more() {
    in_child("child_subscriber_short_of_locked_memory");
}

#[test]
fn child_subscriber_short_of_locked_memory() {
    if std::env::var_os(CHILD_ENV).is_none() {
        return;
    }
    let n = name("sublock");
    let mut p = publisher(&n, 0);
    let mut s = Channel::open(&n, NO_SCHEMA, LOCKED).unwrap();
    s.set_qos(QoS::new(20).unwrap()).unwrap();
    if !crate::sys::lock_no_more() {
        println!("skipped: the memlock limit does not bind");
        return;
    }
    for i in 0..30u8 {
        assert_eq!(p.publish(&[i]), Published::Ok);
    }
    assert!(p.slots_ready() > START_SLOTS);
    let took = std::iter::from_fn(|| s.take()).count();
    assert!(took < 20, "took {took} frames from slots it could not lock");
    assert!(s.attach_error().is_some());
    assert_eq!(p.publish(&[30]), Published::Ok);
    assert!(s.take().is_none());
}

#[test]
fn a_publisher_does_not_add_a_slot_it_cannot_lock() {
    in_child("child_publisher_short_of_locked_memory");
}

#[test]
fn child_publisher_short_of_locked_memory() {
    if std::env::var_os(CHILD_ENV).is_none() {
        return;
    }
    let n = name("publock");
    let mut p =
        Channel::create(&n, SLOT, 0, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, LOCKED).unwrap();
    let mut s = subscriber(&n, QoS::new(1).unwrap().max_borrow(12).unwrap());
    // Locked before the limit is set and let go below, which leaves room to lock a slot.
    let spare = vec![0u8; 2 * SLOT as usize];
    // SAFETY: locks memory this test owns for the rest of it.
    let locked = unsafe { libc::mlock(spare.as_ptr().cast(), spare.len()) };
    assert_eq!(locked, 0);
    if !crate::sys::lock_no_more() {
        println!("skipped: the memlock limit does not bind");
        return;
    }
    let mut held = Vec::new();
    for i in 0..START_SLOTS {
        #[allow(clippy::cast_possible_truncation)]
        let b = i as u8;
        assert_eq!(p.publish(&[b]), Published::Ok);
        held.push(s.take().unwrap());
    }
    for _ in 0..2 {
        assert_eq!(p.publish(&[0]), Published::Backpressure);
        assert_eq!(p.slots_ready(), START_SLOTS);
    }
    // A slot could be locked now, and none is added: the publisher stopped at the first failure.
    // SAFETY: unlocks what was locked above.
    let unlocked = unsafe { libc::munlock(spare.as_ptr().cast(), spare.len()) };
    assert_eq!(unlocked, 0);
    assert_eq!(p.publish(&[0]), Published::Backpressure);
    assert_eq!(p.slots_ready(), START_SLOTS);
}

/// A child forked after the filler started has none: the filler's thread stayed in the parent. A
/// slot publisher the child makes, one that gives its slots memory once a subscriber attaches,
/// gives them that memory itself, so the child can publish.
#[test]
fn a_slot_publisher_made_in_a_forked_child_gets_its_slots_without_the_filler() {
    // The filler and the reaper, started in this process before the fork. The child's subscriber
    // would otherwise start its own reaper, and the thread sanitizer ends a child of a process
    // with threads that starts one.
    drop(slot_publisher(&name("before_fork"), 0, 0, true));
    crate::sys::start_reaper();
    let n = name("forked_child");
    // SAFETY: the child calls _exit, and a hung one dies of SIGALRM.
    let pid = unsafe { crate::sys::test_fork() };
    if pid == 0 {
        // SAFETY: plain syscall.
        unsafe { libc::alarm(60) };
        let code = std::panic::catch_unwind(|| {
            let mut p = slot_publisher(&n, 0, 0, true);
            let mut s = subscriber(&n, QoS::new(1).unwrap());
            let until = std::time::Instant::now() + std::time::Duration::from_secs(30);
            let mut w = p.loan();
            while w.is_none() && std::time::Instant::now() < until {
                std::thread::sleep(std::time::Duration::from_millis(1));
                w = p.loan();
            }
            let Some(mut w) = w else { return 2 };
            w.data_mut()[0] = 7;
            if w.commit_len(1) != Published::Ok {
                return 3;
            }
            i32::from(s.take().map(|v| v.data()[0]) != Some(7))
        })
        .unwrap_or(101);
        // SAFETY: ends the child without running the parent's destructors.
        unsafe { libc::_exit(code) };
    }
    let mut status = 0;
    // SAFETY: reaps our own child.
    unsafe { libc::waitpid(pid, &raw mut status, 0) };
    assert!(
        libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
        "the child's publisher: {status:#x} (2: no slot memory, 101: a panic)"
    );
}

/// Ends a forked child with `code`, or with 101 when `body` panicked.
fn child(body: impl FnOnce() -> i32 + std::panic::UnwindSafe) -> ! {
    // SAFETY: plain syscall; a child stuck on a lock its parent held dies of SIGALRM.
    unsafe { libc::alarm(60) };
    let code = std::panic::catch_unwind(body).unwrap_or(101);
    // SAFETY: ends the child without running the parent's destructors.
    unsafe { libc::_exit(code) }
}

fn exit_code(pid: libc::pid_t) -> i32 {
    let mut status = 0;
    // SAFETY: reaps our own child.
    assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
    assert!(libc::WIFEXITED(status), "the child was killed: {status:#x}");
    libc::WEXITSTATUS(status)
}

/// A subscriber announces its depth, and the publisher keeps that many frames. A forked child's
/// copy of the subscriber takes no frame, so a depth set on it is announced to nobody.
#[test]
fn a_forked_childs_set_qos_leaves_the_depth_its_parent_announced() {
    let n = name("fork_depth");
    let p = publisher(&n, 8);
    let mut s = subscriber(&n, QoS::new(2).unwrap());
    let announced = || {
        p.sh.seg
            .ctrl()
            .depth_high
            .load(std::sync::atomic::Ordering::Relaxed)
    };
    let before = announced();
    // SAFETY: the child sets a depth and ends with _exit.
    let pid = unsafe { crate::sys::test_fork() };
    assert!(pid >= 0);
    if pid == 0 {
        child(std::panic::AssertUnwindSafe(|| {
            i32::from(s.set_qos(QoS::new(before + 4).unwrap()).is_err())
        }));
    }
    assert_eq!(exit_code(pid), 0);
    assert_eq!(announced(), before, "the child raised it");
}

/// A callback that forks leaves its scope open in the parent only: the child may never return
/// through that callback. A publisher the child makes publishes at its commit.
#[test]
fn a_child_forked_inside_a_callback_holds_no_commit_of_its_own() {
    // The filler and the reaper, started before the fork as in the test above.
    drop(slot_publisher(&name("before_scope"), 0, 0, true));
    crate::sys::start_reaper();
    let n = name("fork_scope");
    assert!(super::hold::open());
    // SAFETY: the child publishes once and ends with _exit.
    let pid = unsafe { crate::sys::test_fork() };
    if pid == 0 {
        child(|| {
            let mut p = publisher(&n, 2);
            p.set_commit_after_callback(true);
            let s = subscriber(&n, QoS::new(1).unwrap());
            if p.publish(b"a") != Published::Ok {
                return 2;
            }
            i32::from(!s.ready())
        });
    }
    super::hold::close(true);
    assert!(pid >= 0);
    assert_eq!(exit_code(pid), 0, "1: the commit was held, 2: no publish");
}
