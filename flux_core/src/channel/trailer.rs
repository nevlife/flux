//! Where a commit puts a frame's block list and arena trailer, at the edges of the slot.

use std::sync::Arc;

use super::{Channel, ChannelShared, Published};
use crate::arena::{self, BLOCK_BYTES, HEAP_BASE, TRAILER_BYTES};
use crate::qos::MemoryPolicy;
use crate::segment::Segment;

/// One page less a trailer, so each slot ends in bytes of its page that no frame may write.
const CAP: usize = 4096 - TRAILER_BYTES;

/// Two blocks: 16 bytes of list.
const LIST: usize = 2 * BLOCK_BYTES;

struct Outcome {
    published: Published,
    /// The frame's bytes and where its list is, when it was published.
    frame: Option<(Vec<u8>, bool)>,
    /// The slot's bytes past its capacity were left as they were.
    past_capacity_clean: bool,
    /// So were the bytes inside it. The frame writes none, so only a list or a trailer does.
    slot_clean: bool,
}

/// Commits a frame of `nbytes` that owns two arena blocks and takes it back.
fn commit_with_two_blocks(nbytes: usize) -> Outcome {
    let seg = Segment::create_heap(u32::try_from(CAP).unwrap(), 2, 0, 0).unwrap();
    assert_eq!(seg.layout().payload_stride(), CAP + TRAILER_BYTES);
    let sh = Arc::new(ChannelShared::new(Arc::new(seg), crate::trace::NO_STAMP));
    let mut p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let mut s = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let w = p.loan().unwrap();
    let slot = w.slot;
    let heap = w.heap().expect("the arena is on");
    let mut want = Vec::new();
    for _ in 0..2 {
        // SAFETY: w is live.
        let (_, off) = unsafe { heap.alloc(16, 16) }.expect("arena memory");
        want.extend_from_slice(
            &u32::try_from(HEAP_BASE + off / arena::UNIT)
                .unwrap()
                .to_le_bytes(),
        );
        want.extend_from_slice(&16u32.to_le_bytes());
    }
    let published = w.commit_len(nbytes);
    let past = sh.seg.payload(slot).wrapping_add(CAP);
    // SAFETY: the padding between this slot's capacity and the next payload, inside the segment.
    let past = unsafe { std::slice::from_raw_parts(past, TRAILER_BYTES) };
    let past_capacity_clean = past.iter().all(|&b| b == 0);
    // SAFETY: the slot's payload, inside the segment, which nothing writes meanwhile.
    let inside = unsafe { std::slice::from_raw_parts(sh.seg.payload(slot), CAP) };
    let slot_clean = inside.iter().all(|&b| b == 0);
    let frame = (published == Published::Ok).then(|| {
        let v = s.take().expect("the frame");
        let list = arena::blocks(v.data(), v.heap()).expect("a list the reader finds");
        assert_eq!(list, want, "the list names other blocks");
        let in_frame = v.data().as_ptr_range().contains(&list.as_ptr());
        (v.data().to_vec(), in_frame)
    });
    Outcome {
        published,
        frame,
        past_capacity_clean,
        slot_clean,
    }
}

/// The list fits between the frame and the trailer with no byte to spare: it stays in the slot.
#[test]
fn a_block_list_that_exactly_fits_the_slot_stays_in_it() {
    let nbytes = CAP - LIST - TRAILER_BYTES;
    let o = commit_with_two_blocks(nbytes);
    assert_eq!(o.published, Published::Ok);
    let (data, in_frame) = o.frame.unwrap();
    assert_eq!(data.len(), CAP);
    assert!(in_frame, "the list went to the arena");
    assert!(o.past_capacity_clean);
}

/// One more byte of frame, rounded up to the list's alignment, leaves the list no room: it goes to
/// the arena and the trailer follows the frame.
#[test]
fn a_block_list_one_byte_short_of_room_goes_to_the_arena() {
    let nbytes = CAP - LIST - TRAILER_BYTES + 1;
    let o = commit_with_two_blocks(nbytes);
    assert_eq!(o.published, Published::Ok);
    let (data, in_frame) = o.frame.unwrap();
    assert_eq!(data.len(), nbytes.next_multiple_of(8) + TRAILER_BYTES);
    assert!(!in_frame, "the list stayed in the slot");
    assert!(o.past_capacity_clean, "written past the slot");
}

/// The trailer alone fills the slot to its last byte; the list is in the arena.
#[test]
fn a_trailer_that_exactly_fills_the_slot_is_published() {
    let o = commit_with_two_blocks(CAP - TRAILER_BYTES);
    assert_eq!(o.published, Published::Ok);
    let (data, in_frame) = o.frame.unwrap();
    assert_eq!(data.len(), CAP);
    assert!(!in_frame);
    assert!(o.past_capacity_clean);
}

/// A trailer that would end past the slot is refused, and nothing is written past it.
#[test]
fn a_trailer_with_no_room_left_in_the_slot_is_refused_unwritten() {
    for nbytes in [CAP - TRAILER_BYTES + 1, CAP - 8, CAP] {
        let o = commit_with_two_blocks(nbytes);
        assert_eq!(o.published, Published::TooLarge, "{nbytes}");
        assert!(o.past_capacity_clean, "written past the slot at {nbytes}");
    }
}

/// A length whose rounding or trailer would wrap past the address space is refused like any other
/// past the slot, and the frame's start is not overwritten by a list placed at the wrapped offset.
#[test]
fn a_length_that_wraps_with_its_trailer_is_refused_unwritten() {
    for nbytes in [
        usize::MAX,
        usize::MAX - 6,
        usize::MAX - 7,
        usize::MAX - TRAILER_BYTES + 1,
    ] {
        let o = commit_with_two_blocks(nbytes);
        assert_eq!(o.published, Published::TooLarge, "{nbytes:#x}");
        assert!(o.slot_clean, "written into the slot at {nbytes:#x}");
    }
}

/// A forked child's copy of a loan commits nothing. It writes no block list either: the slot is
/// its parent's, which still commits the frame.
#[test]
fn a_forked_childs_commit_writes_no_list_into_its_parents_slot() {
    let seg = Segment::create_heap(u32::try_from(CAP).unwrap(), 2, 0, 0).unwrap();
    let sh = Arc::new(ChannelShared::new(Arc::new(seg), crate::trace::NO_STAMP));
    let mut p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let w = p.loan().unwrap();
    let slot = w.slot;
    let heap = w.heap().expect("the arena is on");
    // SAFETY: w is live.
    unsafe { heap.alloc(16, 16) }.expect("arena memory");
    let payload = || {
        // SAFETY: the slot's payload, inside the segment, which nothing writes meanwhile.
        unsafe { std::slice::from_raw_parts(sh.seg.payload(slot), CAP) }.to_vec()
    };
    let before = payload();
    // SAFETY: the child commits once and ends with _exit.
    let pid = unsafe { crate::sys::test_fork() };
    assert!(pid >= 0);
    if pid == 0 {
        // SAFETY: plain syscall; a child stuck on a lock its parent held dies of SIGALRM.
        unsafe { libc::alarm(60) };
        let code = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let refused = w.commit_len(8) == Published::NotPublisher;
            i32::from(!refused) + 2 * i32::from(payload() != before)
        }))
        .unwrap_or(101);
        // SAFETY: ends the child without the parent's destructors.
        unsafe { libc::_exit(code) };
    }
    let mut status = 0;
    // SAFETY: reaps our own child.
    assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
    assert!(
        libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
        "the child's commit: {status:#x} (1: not refused, 2: the slot was written, 3: both, 101: a panic)"
    );
    assert_eq!(w.commit_len(8), Published::Ok);
}
