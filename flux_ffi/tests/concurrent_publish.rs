//! A publisher handle after `flux_channel_set_concurrent_publish`, used by two threads at once.
//! The in-process channel is its own subscriber, so its takes wait for the turn as well.

#![allow(clippy::disallowed_types, reason = "a test")]

use flux_ffi::*;

const EACH: u8 = 24;
const ROUNDS: u32 = if cfg!(miri) { 2 } else { 200 };

struct Handle(*mut flux_channel);
// SAFETY: what the test is about: the handle's calls take turns.
unsafe impl Send for Handle {}
// SAFETY: as above.
unsafe impl Sync for Handle {}

fn channel(concurrent: bool) -> Handle {
    let mut ch: *mut flux_channel = std::ptr::null_mut();
    // SAFETY: a live local for the handle.
    let made = unsafe { flux_channel_new(64, 64, &raw mut ch) };
    assert_eq!(made, flux_status::FLUX_OK);
    let q = flux_qos {
        depth: 64,
        replay: 0,
        max_borrow: 1,
    };
    // SAFETY: a live handle.
    assert_eq!(unsafe { flux_channel_set_qos(ch, q) }, flux_status::FLUX_OK);
    // SAFETY: as above.
    let set = unsafe { flux_channel_set_concurrent_publish(ch, concurrent) };
    assert_eq!(set, flux_status::FLUX_OK);
    Handle(ch)
}

/// Every frame as (thread, number), in the order taken.
fn taken(ch: &Handle) -> Vec<(u8, u8)> {
    let mut v = flux_frame { opaque: [0; 32] };
    let mut len = 0usize;
    let mut got = Vec::new();
    // SAFETY: a live handle, and frame storage zeroed before its first use.
    while unsafe { flux_channel_take(ch.0, &raw mut v) } == flux_status::FLUX_OK {
        // SAFETY: a taken frame of 64 bytes.
        let p = unsafe { flux_frame_data(&raw const v, &raw mut len) };
        // SAFETY: as above.
        let thread = unsafe { p.read() };
        // SAFETY: as above.
        let second = unsafe { p.add(1) };
        // SAFETY: as above.
        got.push((thread, unsafe { second.read() }));
        // SAFETY: as above.
        unsafe { flux_frame_release(&raw mut v) };
    }
    got
}

/// Both threads' numbers came, each thread's in the order it sent them.
fn whole(got: &[(u8, u8)]) -> bool {
    (0..2).all(|t| {
        let of: Vec<u8> = got.iter().filter(|f| f.0 == t).map(|f| f.1).collect();
        of == (0..EACH).collect::<Vec<u8>>()
    })
}

#[test]
fn two_threads_publish_on_one_handle_and_neither_is_refused() {
    let ch = channel(true);
    for round in 0..ROUNDS {
        let start = std::sync::Barrier::new(2);
        std::thread::scope(|s| {
            for t in 0..2u8 {
                let (ch, start) = (&ch, &start);
                s.spawn(move || {
                    start.wait();
                    for n in 0..EACH {
                        let mut frame = [0u8; 64];
                        (frame[0], frame[1]) = (t, n);
                        // SAFETY: a live handle and 64 readable bytes.
                        let sent = unsafe { flux_channel_publish(ch.0, frame.as_ptr(), 64) };
                        assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
                        // SAFETY: a live handle.
                        assert_eq!(unsafe { flux_channel_dropped(ch.0) }, 0);
                    }
                });
            }
        });
        let got = taken(&ch);
        // SAFETY: a live handle.
        assert_eq!(unsafe { flux_channel_lost(ch.0) }, 0, "round {round}");
        assert!(whole(&got), "round {round}: {got:?}");
    }
    // SAFETY: the handle, freed once.
    unsafe { flux_channel_free(ch.0) };
}

#[test]
fn two_threads_loan_and_commit_on_one_handle_and_every_frame_is_taken() {
    let ch = channel(true);
    for round in 0..ROUNDS {
        let start = std::sync::Barrier::new(2);
        std::thread::scope(|s| {
            for t in 0..2u8 {
                let (ch, start) = (&ch, &start);
                s.spawn(move || {
                    let mut l = flux_loan { opaque: [0; 32] };
                    let mut cap = 0usize;
                    start.wait();
                    for n in 0..EACH {
                        // SAFETY: a live handle and loan storage zeroed before its first use.
                        let loaned = unsafe { flux_channel_loan(ch.0, &raw mut l) };
                        assert_eq!(loaned, flux_published::FLUX_PUBLISHED_OK);
                        // SAFETY: a loan of 64 bytes.
                        let p = unsafe { flux_loan_data(&raw mut l, &raw mut cap) };
                        // SAFETY: as above.
                        unsafe { p.write(t) };
                        // SAFETY: as above.
                        let second = unsafe { p.add(1) };
                        // SAFETY: as above.
                        unsafe { second.write(n) };
                        // SAFETY: as above.
                        let sent = unsafe { flux_loan_commit_len(&raw mut l, 64) };
                        assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
                        // SAFETY: as above.
                        unsafe { flux_loan_abort(&raw mut l) };
                    }
                });
            }
        });
        let got = taken(&ch);
        // SAFETY: a live handle.
        assert_eq!(unsafe { flux_channel_lost(ch.0) }, 0, "round {round}");
        assert!(whole(&got), "round {round}: {got:?}");
    }
    // SAFETY: the handle, freed once.
    unsafe { flux_channel_free(ch.0) };
}

/// Without the option the second thread's call is refused, as before.
#[test]
fn a_handle_that_does_not_wait_refuses_a_call_that_meets_another() {
    let ch = channel(false);
    let refused = std::sync::atomic::AtomicBool::new(false);
    let limit = std::time::Instant::now() + std::time::Duration::from_secs(20);
    std::thread::scope(|s| {
        for _ in 0..2 {
            let (ch, refused) = (&ch, &refused);
            s.spawn(move || {
                let frame = [0u8; 64];
                while !refused.load(std::sync::atomic::Ordering::Relaxed) {
                    assert!(std::time::Instant::now() < limit, "no call met another");
                    // SAFETY: a live handle and 64 readable bytes.
                    let sent = unsafe { flux_channel_publish(ch.0, frame.as_ptr(), 64) };
                    if sent == flux_published::FLUX_PUBLISHED_IN_USE {
                        refused.store(true, std::sync::atomic::Ordering::Relaxed);
                    }
                }
            });
        }
    });
    // SAFETY: the handle, freed once.
    unsafe { flux_channel_free(ch.0) };
}

static RELEASING: std::sync::atomic::AtomicPtr<flux_channel> =
    std::sync::atomic::AtomicPtr::new(std::ptr::null_mut());
static RELEASED_WITH: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// A binding's release that calls its own publisher, as a Python one waits for the GIL.
unsafe extern "C" fn release(_: *mut std::ffi::c_void) {
    let ch = RELEASING.load(std::sync::atomic::Ordering::Relaxed);
    // SAFETY: the test keeps the handle live.
    let size = unsafe { flux_channel_slot_size(ch) };
    RELEASED_WITH.store(size, std::sync::atomic::Ordering::Relaxed);
}

/// The release of adopted memory runs once the call that claimed its slot has let the handle go:
/// run inside it, a release that calls the handle would wait for its own thread.
#[test]
fn a_release_of_adopted_memory_runs_after_the_call_let_go_of_the_handle() {
    let mut ch: *mut flux_channel = std::ptr::null_mut();
    // SAFETY: a live local for the handle.
    let made = unsafe { flux_channel_new(4096, 2, &raw mut ch) };
    assert_eq!(made, flux_status::FLUX_OK);
    // SAFETY: a live handle.
    let set = unsafe { flux_channel_set_concurrent_publish(ch, true) };
    assert_eq!(set, flux_status::FLUX_OK);
    RELEASING.store(ch, std::sync::atomic::Ordering::Relaxed);
    let mut l = flux_loan { opaque: [0; 32] };
    // SAFETY: a live handle and loan storage zeroed before its first use.
    let loaned = unsafe { flux_channel_loan(ch, &raw mut l) };
    assert_eq!(loaned, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: a live loan.
    let arena = unsafe { flux_loan_arena(&raw const l) };
    let mut off = 0u64;
    // SAFETY: the loan's arena handle.
    let block = unsafe { flux_arena_alloc(&raw const arena, 64, 8, &raw mut off) };
    assert!(!block.is_null(), "no arena block to adopt");
    // SAFETY: a block of the arena, and a release that needs no context.
    let adopted = unsafe {
        flux_arena_adopt(
            &raw const arena,
            block,
            64,
            release,
            std::ptr::null_mut(),
            &raw mut off,
        )
    };
    assert!(adopted);
    // SAFETY: a live loan.
    let sent = unsafe { flux_loan_commit_len(&raw mut l, 8) };
    assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: as above.
    unsafe { flux_loan_abort(&raw mut l) };
    let frame = [0u8; 64];
    // The second publish claims the slot of the adopted frame.
    for _ in 0..2 {
        // SAFETY: a live handle and 64 readable bytes.
        let sent = unsafe { flux_channel_publish(ch, frame.as_ptr(), 64) };
        assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
    }
    assert_eq!(
        RELEASED_WITH.load(std::sync::atomic::Ordering::Relaxed),
        4096,
        "the release did not run"
    );
    // SAFETY: the handle, freed once.
    unsafe { flux_channel_free(ch) };
}

/// The option is a publisher's: a subscriber's handle refuses it.
#[test]
fn a_subscribers_handle_refuses_the_option() {
    let key = format!("/concurrent_publish_{}\0", std::process::id());
    let mut name = [0u8; 256];
    let mut len = 0usize;
    // SAFETY: a NUL-terminated key and 256 writable bytes.
    let named = unsafe {
        flux_signpost_name(
            key.as_ptr().cast(),
            0,
            name.as_mut_ptr().cast(),
            name.len(),
            &raw mut len,
        )
    };
    assert_eq!(named, flux_status::FLUX_OK);
    let mut config = flux_publisher_config_default();
    (config.slot_size, config.slot_count) = (64, 2);
    let (mut publisher, mut sub) = (std::ptr::null_mut(), std::ptr::null_mut());
    // SAFETY: the name written above, a filled config and a live local for the handle.
    let made = unsafe {
        flux_channel_create(
            name.as_ptr().cast(),
            &raw const config,
            0,
            FLUX_MEMORY_DEFAULT,
            std::ptr::null(),
            &raw mut publisher,
        )
    };
    assert_eq!(made, flux_status::FLUX_OK);
    // SAFETY: as above.
    let opened = unsafe {
        flux_channel_open(
            name.as_ptr().cast(),
            0,
            FLUX_MEMORY_DEFAULT,
            std::ptr::null(),
            &raw mut sub,
        )
    };
    assert_eq!(opened, flux_status::FLUX_OK);
    // SAFETY: live handles.
    let on_sub = unsafe { flux_channel_set_concurrent_publish(sub, true) };
    assert_eq!(on_sub, flux_status::FLUX_INVALID_ARGUMENT);
    // SAFETY: as above.
    let on_publisher = unsafe { flux_channel_set_concurrent_publish(publisher, true) };
    assert_eq!(on_publisher, flux_status::FLUX_OK);
    // SAFETY: the handles, each freed once.
    unsafe { flux_channel_free(sub) };
    // SAFETY: as above.
    unsafe { flux_channel_free(publisher) };
}

unsafe extern "C" {
    fn fork() -> i32;
    fn _exit(code: i32) -> !;
    fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
    fn gettid() -> i32;
}

/// A child forked while another thread is in a call on the handle finds the handle's lock held by
/// a thread it does not have. Its calls are refused as before, and none waits: the child is done
/// before that call of its parent's is.
#[test]
fn a_forked_child_does_not_wait_for_a_call_its_parent_was_in() {
    let ch = channel(true);
    let (tid_tx, tid_rx) = std::sync::mpsc::channel::<i32>();
    let over = std::sync::atomic::AtomicBool::new(false);
    std::thread::scope(|s| {
        let (ch, over) = (&ch, &over);
        s.spawn(move || {
            let mut v = flux_frame { opaque: [0; 32] };
            // SAFETY: no arguments.
            tid_tx.send(unsafe { gettid() }).unwrap();
            // SAFETY: a live handle and frame storage zeroed before its first use. No frame
            // comes: the take holds the handle for its three seconds.
            let taken = unsafe { flux_channel_take_blocking(ch.0, 3_000_000_000, &raw mut v) };
            over.store(true, std::sync::atomic::Ordering::Relaxed);
            assert_eq!(taken, flux_status::FLUX_NO_FRAME);
        });
        // The thread sleeps in its take, the handle held.
        let stat = format!("/proc/self/task/{}/stat", tid_rx.recv().unwrap());
        let limit = std::time::Instant::now() + std::time::Duration::from_secs(20);
        loop {
            let line = std::fs::read_to_string(&stat).unwrap();
            let state = line.rsplit(") ").next();
            if state.is_some_and(|rest| rest.starts_with('S')) {
                break;
            }
            assert!(std::time::Instant::now() < limit, "the take did not sleep");
            std::thread::yield_now();
        }
        // SAFETY: the child calls the handle and exits.
        let pid = unsafe { fork() };
        if pid == 0 {
            // SAFETY: the inherited handle.
            let inherited = unsafe { flux_channel_inherited(ch.0) };
            let frame = [0u8; 64];
            // SAFETY: as above.
            let sent = unsafe { flux_channel_publish(ch.0, frame.as_ptr(), 64) };
            let refused = sent == flux_published::FLUX_PUBLISHED_NOT_PUBLISHER;
            // SAFETY: no destructors of the parent's state run in the child.
            unsafe { _exit(i32::from(!(inherited && refused))) };
        }
        let mut status = 0;
        // SAFETY: the child's pid and a live local.
        assert_eq!(unsafe { waitpid(pid, &raw mut status, 0) }, pid);
        // A child that waited for the lock got it when the thread that held it was gone.
        let waited = over.load(std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            (status, waited),
            (0, false),
            "the child's calls were not refused, or waited for the parent's take"
        );
    });
    // SAFETY: the handle, freed once.
    unsafe { flux_channel_free(ch.0) };
}
