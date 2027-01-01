use flux_core::arena::{BLOCK_BYTES, HEAP_BASE, TRAILER_BYTES};
use flux_core::gpu::Stream;
use flux_core::{
    Alloc, Channel, DEFAULT_MAX_SUBSCRIBERS, MemoryPolicy, NO_SCHEMA, Published, PublisherConfig,
    SLOT_ALLOC_MAX_SLOTS, SLOT_ALLOC_SLOT_SIZE, SLOT_ALLOC_START_SLOTS, signpost_name,
};

fn pair(test: &str, slots: u32) -> (Channel, Channel) {
    // SAFETY: set before any thread reads it.
    unsafe { std::env::set_var("FLUX_ARENA_BYTES", (64u32 << 20).to_string()) };
    let name = signpost_name(&format!("/a{}_{test}", std::process::id()), NO_SCHEMA).unwrap();
    let p = Channel::create(
        &name,
        4096,
        slots,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    let s = Channel::open(&name, NO_SCHEMA, MemoryPolicy::default()).unwrap();
    (p, s)
}

/// One frame: an 8-byte offset into the arena, then a run there longer than the slot.
fn publish(p: &mut Channel, fill: u8, n: usize) -> u64 {
    let mut w = p.loan().unwrap();
    let heap = w.heap().unwrap();
    // SAFETY: w is live.
    let (dst, off) = unsafe { heap.alloc(n, 64) }.unwrap();
    // SAFETY: heap_alloc handed out n writable bytes.
    unsafe { std::ptr::write_bytes(dst, fill, n) };
    w.data_mut()[..8].copy_from_slice(&(HEAP_BASE + off).to_le_bytes());
    assert_eq!(w.commit_len(8), Published::Ok);
    off
}

#[test]
fn a_frame_carries_a_run_past_its_slot_and_frees_it_when_the_slot_comes_back() {
    let (mut p, mut s) = pair("run", 2);
    let off = publish(&mut p, 7, 1 << 20);
    let v = s.take().unwrap();
    assert_eq!(v.data().len(), 8 + BLOCK_BYTES + TRAILER_BYTES);
    let heap = v.heap().expect("the trailer names the arena");
    let at = u64::from_le_bytes(v.data()[..8].try_into().unwrap()) - HEAP_BASE;
    assert_eq!(at, off);
    let run = &heap[usize::try_from(at).unwrap()..][..1 << 20];
    assert!(run.iter().all(|&b| b == 7));

    // Held: the other slot takes the next frame, and this run stays put.
    let other = publish(&mut p, 9, 1 << 20);
    assert_ne!(other, off);
    assert!(run.iter().all(|&b| b == 7));
    drop(v);
    // Both slots claimed again: the first run was freed, so the arena hands its offset out again.
    let again = publish(&mut p, 1, 1 << 20);
    assert_eq!(again, off);
}

/// Runs `body` alone in a child process with an arena of `bytes`: the arena is per process, so
/// tests that fill it or count its mappings would see each other in one.
fn in_child(test: &str, bytes: usize, body: impl FnOnce()) {
    if std::env::var("FLUX_ARENA_CHILD").as_deref() == Ok(test) {
        body();
        return;
    }
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", test, "--nocapture", "--test-threads=1"])
        .env("FLUX_ARENA_CHILD", test)
        .env("FLUX_ARENA_BYTES", bytes.to_string())
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{test} failed in its child:\n{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}

fn channel(test: &str, slots: u32) -> (Channel, Channel) {
    let name = signpost_name(&format!("/a{}_{test}", std::process::id()), NO_SCHEMA).unwrap();
    let p = Channel::create(
        &name,
        4096,
        slots,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap();
    let s = Channel::open(&name, NO_SCHEMA, MemoryPolicy::default()).unwrap();
    (p, s)
}

/// The lines of /proc/self/maps that map an arena with `perms` ("r--s", "rw-s").
fn arena_mappings(perms: &str) -> usize {
    std::fs::read_to_string("/proc/self/maps")
        .unwrap()
        .lines()
        .filter(|l| l.contains(perms) && l.contains(".arena-"))
        .count()
}

#[test]
fn a_dropped_publisher_frees_the_blocks_no_reader_holds() {
    const RUN: usize = 12 << 20;
    in_child(
        "a_dropped_publisher_frees_the_blocks_no_reader_holds",
        64 << 20,
        || {
            let (mut p, mut s) = channel("drop", 4);
            let first = publish(&mut p, 1, RUN);
            for fill in 2..=4 {
                publish(&mut p, fill, RUN);
            }
            // Holds the first frame's block; the other three have none.
            let held = s.take().unwrap();
            drop(p);
            // 64 MiB less the held 12 MiB at the start: 40 MiB fits only if the other three went.
            // Under the same name: the held slot keeps neither the name's lock nor the signpost.
            let (mut q, _t) = channel("drop", 2);
            let off = publish(&mut q, 5, 40 << 20);
            assert!(off > first);
            let heap = held.heap().unwrap();
            let at = usize::try_from(first).unwrap();
            assert!(heap[at..at + RUN].iter().all(|&b| b == 1));
        },
    );
}

#[test]
fn a_subscribers_mapping_of_an_arena_goes_with_its_channel() {
    in_child(
        "a_subscribers_mapping_of_an_arena_goes_with_its_channel",
        64 << 20,
        || {
            let (mut p, mut s) = channel("map", 2);
            publish(&mut p, 3, 1 << 20);
            assert_eq!(arena_mappings("r--s"), 0);
            let v = s.take().unwrap();
            assert!(v.heap().is_some());
            assert_eq!(arena_mappings("r--s"), 1);
            drop(v);
            // The view gave its frame back; the channel still holds the mapping for the next.
            assert_eq!(arena_mappings("r--s"), 1);
            drop(s);
            assert_eq!(arena_mappings("r--s"), 0);
            assert_eq!(arena_mappings("rw-s"), 1, "the publisher's own arena stays");
        },
    );
}

/// Channels of one process that read the same arena share one mapping of it, which goes with
/// the last of them.
#[test]
fn channels_reading_one_arena_share_its_mapping() {
    let test = "channels_reading_one_arena_share_its_mapping";
    in_child(test, 64 << 20, || {
        let (mut p, mut one) = channel("share_a", 2);
        let (mut q, mut other) = channel("share_b", 2);
        publish(&mut p, 3, 1 << 20);
        publish(&mut q, 4, 1 << 20);
        let views = (one.take().unwrap(), other.take().unwrap());
        assert!(views.0.heap().is_some() && views.1.heap().is_some());
        assert_eq!(arena_mappings("r--s"), 1, "one mapping for each channel");
        drop((views.0, one));
        assert_eq!(arena_mappings("r--s"), 1);
        drop((views.1, other));
        assert_eq!(arena_mappings("r--s"), 0);
    });
}

#[test]
fn arena_pages_follow_the_publishers_memory_policy() {
    fn locked_kib() -> u64 {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        let line = status.lines().find(|l| l.starts_with("VmLck:")).unwrap();
        line.split_whitespace().nth(1).unwrap().parse().unwrap()
    }
    in_child(
        "arena_pages_follow_the_publishers_memory_policy",
        64 << 20,
        || {
            let mut lim = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            // SAFETY: plain syscall into a valid struct.
            let rc = unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &raw mut lim) };
            assert_eq!(rc, 0);
            if lim.rlim_cur < 64 << 20 {
                eprintln!("skipped: RLIMIT_MEMLOCK {} is below 64 MiB", lim.rlim_cur);
                return;
            }
            let name = signpost_name(&format!("/a{}_lock", std::process::id()), NO_SCHEMA).unwrap();
            let lock = MemoryPolicy {
                precommit: false,
                lock: true,
            };
            let mut p =
                Channel::create(&name, 4096, 2, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, lock)
                    .unwrap();
            let before = locked_kib();
            publish(&mut p, 1, 8 << 20);
            assert!(
                locked_kib() >= before + (8 << 10),
                "{} -> {}",
                before,
                locked_kib()
            );
        },
    );
}

#[test]
fn a_slot_publisher_loans_no_arena_and_starts_with_the_slot_defaults() {
    let (mut arena_pub, _s) = pair("arena_alloc", 2);
    assert_eq!(arena_pub.alloc(), Alloc::Arena);
    assert!(arena_pub.loan().unwrap().heap().is_some());

    let name = signpost_name(&format!("/a{}_slot_alloc", std::process::id()), NO_SCHEMA).unwrap();
    let config = PublisherConfig {
        alloc: Alloc::Slot,
        ..PublisherConfig::default()
    };
    let mut p = Channel::create_config(
        &name,
        &config,
        NO_SCHEMA,
        MemoryPolicy::default(),
        Stream::default(),
        -1,
        None,
    )
    .unwrap();
    assert_eq!(p.alloc(), Alloc::Slot);
    assert_eq!(p.slot_size(), SLOT_ALLOC_SLOT_SIZE);
    assert_eq!(p.slot_count(), SLOT_ALLOC_MAX_SLOTS);
    assert_eq!(p.slots_ready(), SLOT_ALLOC_START_SLOTS);
    assert!(p.loan().unwrap().heap().is_none());
}

/// A channel whose arena blocks are refused says why on the first refusal, counts the rest, and
/// says so once when it gets a block again.
#[test]
fn refused_arena_blocks_are_logged_once_per_change_with_why() {
    const TEST: &str = "refused_arena_blocks_are_logged_once_per_change_with_why";
    let mib = 1usize << 20;
    if std::env::var("FLUX_ARENA_CHILD").as_deref() == Ok(TEST) {
        let (mut p, _s) = channel("refused", 4);
        for n in [32 * mib, 32 * mib, mib, 32 * mib] {
            let mut w = p.loan().unwrap();
            let heap = w.heap().unwrap();
            // SAFETY: w is live.
            let got = unsafe { heap.alloc(n, 64) };
            assert_eq!(got.is_some(), n == mib, "{n}");
            w.data_mut()[..8].fill(0);
            assert_eq!(w.commit_len(8), Published::Ok);
        }
        return;
    }
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", TEST, "--nocapture", "--test-threads=1"])
        .env("FLUX_ARENA_CHILD", TEST)
        .env("FLUX_ARENA_BYTES", (16 * mib).to_string())
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{err}");
    let lines: Vec<&str> = err.lines().filter(|l| l.contains("the arena")).collect();
    assert_eq!(lines.len(), 3, "{err}");
    let refused = format!("refused a block of {} bytes", 32 * mib);
    assert!(
        lines[0].contains(&refused) && lines[0].contains("FLUX_ARENA_BYTES"),
        "{err}"
    );
    assert!(
        lines[1].contains("gives blocks again, 2 were refused"),
        "{err}"
    );
    assert!(lines[2].contains(&refused), "{err}");
}

#[test]
fn an_arena_of_0_bytes_is_off() {
    in_child("an_arena_of_0_bytes_is_off", 0, || {
        let (mut p, _s) = channel("off", 2);
        let w = p.loan().unwrap();
        assert!(w.heap().is_none());
        assert_eq!(arena_mappings("r--s") + arena_mappings("rw-s"), 0);
    });
}

#[test]
fn a_later_publishers_memory_policy_reaches_the_pages_already_reserved() {
    fn locked_kib() -> u64 {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        let line = status.lines().find(|l| l.starts_with("VmLck:")).unwrap();
        line.split_whitespace().nth(1).unwrap().parse().unwrap()
    }
    in_child(
        "a_later_publishers_memory_policy_reaches_the_pages_already_reserved",
        64 << 20,
        || {
            let mut lim = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            // SAFETY: plain syscall into a valid struct.
            let rc = unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &raw mut lim) };
            assert_eq!(rc, 0);
            if lim.rlim_cur < 64 << 20 {
                eprintln!("skipped: RLIMIT_MEMLOCK {} is below 64 MiB", lim.rlim_cur);
                return;
            }
            let (mut p, _s) = channel("unlocked", 2);
            publish(&mut p, 1, 8 << 20);
            let before = locked_kib();
            let name =
                signpost_name(&format!("/a{}_later", std::process::id()), NO_SCHEMA).unwrap();
            let lock = MemoryPolicy {
                precommit: false,
                lock: true,
            };
            let _q = Channel::create(&name, 4096, 2, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, lock)
                .unwrap();
            assert!(
                locked_kib() >= before + (8 << 10),
                "{} -> {}",
                before,
                locked_kib()
            );
        },
    );
}

/// A publisher that asks for a lock the arena cannot have is refused when it is made, and the
/// publishers that asked for none still get arena blocks (issue 23).
#[test]
fn a_lock_the_arena_cannot_have_is_refused_when_the_publisher_is_made() {
    const TEST: &str = "a_lock_the_arena_cannot_have_is_refused_when_the_publisher_is_made";
    in_child(TEST, 64 << 20, || {
        let (mut plain, _s) = channel("plain", 2);
        // Room for the publisher's own segment, not for the arena's first 4 MiB.
        let lim = libc::rlimit {
            rlim_cur: 1 << 20,
            rlim_max: 1 << 20,
        };
        // SAFETY: a valid rlimit, lowering this process's own.
        let set = unsafe { libc::setrlimit(libc::RLIMIT_MEMLOCK, &raw const lim) };
        assert_eq!(set, 0);
        let probe = vec![0u8; 2 << 20];
        // SAFETY: locks memory that outlives the call. It succeeds as root and under a sanitizer.
        if unsafe { libc::mlock(probe.as_ptr().cast(), probe.len()) } == 0 {
            eprintln!("skipped: RLIMIT_MEMLOCK does not bind here");
            return;
        }
        let locked = |alloc, what: &str| {
            let name =
                signpost_name(&format!("/a{}_{what}", std::process::id()), NO_SCHEMA).unwrap();
            let config = PublisherConfig {
                alloc,
                slot_size: 4096,
                slot_count: 2,
                ..PublisherConfig::default()
            };
            let lock = MemoryPolicy {
                precommit: false,
                lock: true,
            };
            Channel::create_config(&name, &config, NO_SCHEMA, lock, Stream::default(), -1, None)
        };
        // Its frames use no arena: it makes none and is not held to one.
        let slot = locked(Alloc::Slot, "slot").expect("only its segment is locked");
        assert_eq!(arena_mappings("rw-s"), 0);
        drop(slot);
        for _ in 0..2 {
            let e = locked(Alloc::Arena, "locked")
                .err()
                .expect("the lock is refused");
            assert!(e.to_string().contains("arena"), "{e}");
        }
        publish(&mut plain, 1, 8 << 20);
    });
}

#[test]
fn a_block_held_past_its_publisher_is_freed_once_its_reader_lets_go() {
    const RUN: usize = 12 << 20;
    in_child(
        "a_block_held_past_its_publisher_is_freed_once_its_reader_lets_go",
        64 << 20,
        || {
            let (mut p, mut s) = channel("orphan", 2);
            publish(&mut p, 1, RUN);
            let held = s.take().unwrap();
            drop(p);
            drop(held);
            // 56 MiB of the 64 fits only if the 12 MiB the reader held went back.
            let (mut q, _t) = channel("orphan_after", 2);
            let w = q.loan().unwrap();
            let heap = w.heap().unwrap();
            // SAFETY: w is live.
            assert!(unsafe { heap.alloc(56 << 20, 64) }.is_some());
            drop(w);
        },
    );
}

/// Orphans are swept when a publisher goes, not only when the arena has no room: the block is
/// free again while the arena could still give another.
#[test]
fn a_publisher_that_goes_frees_the_orphans_whose_readers_let_go() {
    let test = "a_publisher_that_goes_frees_the_orphans_whose_readers_let_go";
    in_child(test, 64 << 20, || {
        let (mut p, mut s) = channel("orphan_swept", 2);
        let off = publish(&mut p, 1, 1 << 20);
        let held = s.take().unwrap();
        drop(p);
        drop(held);
        drop(channel("orphan_sweeper", 2));
        let (mut q, _t) = channel("orphan_swept_after", 2);
        assert_eq!(
            publish(&mut q, 2, 1 << 20),
            off,
            "the orphan's block was not freed"
        );
    });
}

/// A forked child that drops its copy of the publisher leaves the parent's frames and their arena
/// blocks alone: it claims no slot and frees no block.
#[test]
fn a_forked_child_dropping_an_inherited_publisher_leaves_its_frames_and_blocks() {
    // In a process of its own: the offset test above counts on the arena being its alone.
    let test = "a_forked_child_dropping_an_inherited_publisher_leaves_its_frames_and_blocks";
    in_child(test, 64 << 20, || {
        let (mut p, mut s) = pair("fork_drop", 2);
        let off = publish(&mut p, 5, 1 << 16);
        // SAFETY: fork; the child drops its copy of the publisher and exits without unwinding.
        let pid = unsafe { libc::fork() };
        if pid == 0 {
            let code = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(p)))
                .map_or(101, |()| 0);
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(code) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        unsafe { libc::waitpid(pid, &raw mut status, 0) };
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "{status:#x}"
        );
        let v = s
            .take()
            .expect("the frame the child's copy held is still there");
        let heap = v.heap().expect("the trailer names the arena");
        let run = &heap[usize::try_from(off).unwrap()..][..1 << 16];
        assert!(
            run.iter().all(|&b| b == 5),
            "the frame's block was rewritten"
        );
        // Still owned by its slot: the next frame's block is another.
        let other = publish(&mut p, 6, 1 << 16);
        assert_ne!(other, off, "the frame's block was freed");
        assert!(run.iter().all(|&b| b == 5));
    });
}

/// A forked child's sweep leaves the orphans its parent made: it claims no slot of theirs and
/// runs no release of the memory their frames adopted.
#[test]
fn a_forked_childs_sweep_leaves_its_parents_orphans() {
    thread_local! {
        static RELEASED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }
    extern "C" fn released(_: *mut std::ffi::c_void) {
        RELEASED.set(true);
    }
    let test = "a_forked_childs_sweep_leaves_its_parents_orphans";
    in_child(test, 64 << 20, || {
        let (mut p, mut s) = channel("fork_orphan", 2);
        let mut w = p.loan().unwrap();
        let heap = w.heap().unwrap();
        // SAFETY: w is live.
        let (run, off) = unsafe { heap.alloc(1 << 16, 64) }.unwrap();
        // SAFETY: w is live, and the release only sets a flag.
        let adopted = unsafe { heap.adopt(run, 1 << 16, released, std::ptr::null_mut()) };
        assert_eq!(adopted, Some(off));
        w.data_mut()[..8].fill(0);
        assert_eq!(w.commit_len(8), Published::Ok);
        let held = s.take().unwrap();
        // Orphaned while read, and free to claim from here on.
        drop(p);
        drop(held);
        // SAFETY: fork; the child drops a publisher of its own, which sweeps, and exits.
        let pid = unsafe { libc::fork() };
        if pid == 0 {
            let swept = std::panic::catch_unwind(|| drop(channel("fork_orphan_child", 2)));
            let code = swept.map_or(101, |()| i32::from(RELEASED.get()));
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(code) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        unsafe { libc::waitpid(pid, &raw mut status, 0) };
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "the child released what its parent's orphan owns ({status:#x})"
        );
    });
}

/// Runs only as the child of `a_process_that_exits_normally_leaves_none_of_its_names`: makes a
/// channel whose frame needs the arena, names what it made, and exits normally.
#[test]
fn child_makes_an_arena_and_exits() {
    if std::env::var("FLUX_ARENA_CHILD").as_deref() != Ok("exits") {
        return;
    }
    let (mut p, mut s) = pair("exits", 2);
    publish(&mut p, 3, 1 << 16);
    assert!(s.take().is_some());
    let arena = flux_core::arena::existing().expect("the frame made the arena");
    let exists = |n: &str| {
        std::path::Path::new("/dev/shm")
            .join(n.trim_start_matches('/'))
            .exists()
    };
    assert!(exists(arena.name()), "the arena file is there");
    let signpost = signpost_name(&format!("/a{}_exits", std::process::id()), NO_SCHEMA).unwrap();
    let epoch = flux_core::read_channel_stats(&signpost).epoch;
    println!("\nleft name {}", arena.name());
    println!("left name {signpost}");
    println!("left name {signpost}.e{epoch}");
}

/// A clean exit leaves no name behind: the channels go with their drops, the arena file at exit.
#[test]
fn a_process_that_exits_normally_leaves_none_of_its_names() {
    let test = "child_makes_an_arena_and_exits";
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", test, "--nocapture", "--test-threads=1"])
        .env("FLUX_ARENA_CHILD", "exits")
        .env("FLUX_ARENA_BYTES", (64u32 << 20).to_string())
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "{test} failed in its child:\n{stdout}{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let names: Vec<&str> = stdout
        .lines()
        .filter_map(|l| l.strip_prefix("left name "))
        .collect();
    assert_eq!(names.len(), 3, "{stdout}");
    for n in names {
        let path = std::path::Path::new("/dev/shm").join(n.trim_start_matches('/'));
        assert!(!path.exists(), "{n} is left after a clean exit");
    }
}
