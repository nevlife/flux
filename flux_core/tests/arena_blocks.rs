use std::os::fd::AsRawFd;

use flux_core::arena::HEAP_POS;
use flux_core::{
    Channel, DEFAULT_MAX_SUBSCRIBERS, MemoryPolicy, NO_SCHEMA, Published, fuzz, read_channel_stats,
    signpost_name,
};

/// Runs `body` alone in a child process with an arena of `bytes`: the arena is per process, and
/// these tests depend on where its blocks land.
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

fn topic(test: &str) -> String {
    signpost_name(&format!("/b{}_{test}", std::process::id()), NO_SCHEMA).unwrap()
}

fn publisher(name: &str, slot_size: u32) -> Channel {
    Channel::create(
        name,
        slot_size,
        2,
        DEFAULT_MAX_SUBSCRIBERS,
        0,
        NO_SCHEMA,
        MemoryPolicy::default(),
    )
    .unwrap()
}

fn subscriber(name: &str) -> Channel {
    Channel::open(name, NO_SCHEMA, MemoryPolicy::default()).unwrap()
}

/// One frame: an 8-byte arena offset, then `n` bytes of `fill` there.
fn publish_run(p: &mut Channel, fill: u8, n: usize) -> u64 {
    let mut w = p.loan().unwrap();
    let heap = w.heap().unwrap();
    // SAFETY: w is live.
    let (dst, off) = unsafe { heap.alloc(n, 64) }.unwrap();
    // SAFETY: alloc handed out n writable bytes.
    unsafe { std::ptr::write_bytes(dst, fill, n) };
    w.data_mut()[..8].copy_from_slice(&(HEAP_POS + off).to_le_bytes());
    assert_eq!(w.commit_len(8), Published::Ok);
    off
}

/// Holds subscriber number `number` of `signpost`'s segment with a lock of its own, as another
/// subscribing process would, so the next subscription of this process gets a higher number.
fn hold_number(signpost: &str, number: i64) -> std::fs::File {
    let epoch = read_channel_stats(signpost).epoch;
    let f = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(format!("/dev/shm{signpost}.e{epoch}"))
        .unwrap();
    // SAFETY: flock is plain integers; all-zero is a valid value.
    let mut fl: libc::flock = unsafe { std::mem::zeroed() };
    fl.l_type = libc::c_short::try_from(libc::F_WRLCK).unwrap();
    fl.l_whence = libc::c_short::try_from(libc::SEEK_SET).unwrap();
    fl.l_start = 1 + number;
    fl.l_len = 1;
    // SAFETY: fl is a valid flock that outlives the call.
    let r = unsafe { libc::fcntl(f.as_raw_fd(), libc::F_OFD_SETLK, &raw const fl) };
    assert_eq!(r, 0);
    f
}

/// A dropped publisher's slot borrowed by subscriber number 1 keeps its arena block: the sweep of
/// the publisher's leftover slots reads every number in use, not number 0 alone.
#[test]
fn a_block_borrowed_by_a_later_subscriber_number_outlives_its_publisher() {
    const RUN: usize = 12 << 20;
    in_child(
        "a_block_borrowed_by_a_later_subscriber_number_outlives_its_publisher",
        64 << 20,
        || {
            let name = topic("number");
            let mut p = publisher(&name, 4096);
            let other = hold_number(&name, 0);
            let mut s = subscriber(&name);
            let first = publish_run(&mut p, 1, RUN);
            let held = s.take().unwrap();
            assert_eq!(
                fuzz::borrows(&name, NO_SCHEMA).unwrap(),
                [0, 1],
                "the frame is not borrowed under number 1"
            );
            drop(p);
            // The arena's only other block: freed, the held one would be the first reused.
            let mut q = publisher(&topic("number_after"), 4096);
            let off = publish_run(&mut q, 5, 40 << 20);
            assert_ne!(off, first, "the held block was handed out again");
            let heap = held.heap().unwrap();
            let at = usize::try_from(first).unwrap();
            assert!(heap[at..at + RUN].iter().all(|&b| b == 1));
            drop((held, other));
        },
    );
}

/// The block list of a frame with more blocks than its header has room to list goes to the arena,
/// arrives with the frame, and goes back with the frame's blocks each time the slot is claimed
/// again: an arena of 1 MiB holds the lists of far fewer frames than are published here.
#[test]
fn a_block_list_too_long_for_its_header_is_kept_in_the_arena_and_freed_with_its_frame() {
    const BLOCKS: usize = 40;
    in_child(
        "a_block_list_too_long_for_its_header_is_kept_in_the_arena_and_freed_with_its_frame",
        1 << 20,
        || {
            let name = topic("list");
            let mut p = publisher(&name, 256);
            let mut s = subscriber(&name);
            for round in 0..4000u32 {
                let mut w = p.loan().unwrap();
                let heap = w.heap().unwrap();
                let mut want = Vec::new();
                for i in 0..BLOCKS {
                    let len = 16 * (1 + i % 3);
                    // SAFETY: w is live.
                    let (dst, off) = unsafe { heap.alloc(len, 16) }.expect("arena full");
                    // SAFETY: alloc handed out len writable bytes.
                    unsafe { std::ptr::write_bytes(dst, 7, len) };
                    want.push((HEAP_POS + off, len as u64));
                }
                w.data_mut()[..4].copy_from_slice(&round.to_le_bytes());
                assert_eq!(w.commit_len(4), Published::Ok, "round {round}");
                let v = s.take().unwrap();
                assert_eq!(v.data(), round.to_le_bytes());
                let got = v.block_list();
                assert_eq!(got, want, "round {round}");
            }
        },
    );
}

/// A commit puts its block list in the arena when the header has no room for it. With the arena
/// full, that too first frees the blocks of a dropped publisher's frame its reader let go of.
#[test]
fn a_commit_whose_list_finds_the_arena_full_frees_a_dropped_publishers_blocks() {
    in_child(
        "a_commit_whose_list_finds_the_arena_full_frees_a_dropped_publishers_blocks",
        1 << 20,
        || {
            let mut p = publisher(&topic("listgone"), 4096);
            let mut s = subscriber(&topic("listgone"));
            publish_run(&mut p, 1, 256 << 10);
            let held = s.take().unwrap();
            drop(p);
            let mut q = publisher(&topic("listfull"), 256);
            let mut w = q.loan().unwrap();
            let heap = w.heap().unwrap();
            // More blocks than the slot's header has room to list.
            for _ in 0..24 {
                // SAFETY: w is live.
                unsafe { heap.alloc(16, 16) }.unwrap();
            }
            for shift in (4..20).rev() {
                // SAFETY: w is live.
                while unsafe { heap.alloc(1 << shift, 16) }.is_some() {}
            }
            drop(held);
            w.data_mut()[..4].fill(0);
            assert_eq!(w.commit_len(4), Published::Ok);
        },
    );
}
