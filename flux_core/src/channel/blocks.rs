//! Where a commit lists a frame's arena blocks: in the slot's header, never in the slot.

use std::sync::Arc;

use super::{Channel, ChannelShared, Published};
use crate::arena::HEAP_POS;
use crate::layout::{DType, INLINE_BLOCKS};
use crate::qos::MemoryPolicy;
use crate::segment::Segment;

const CAP: usize = 4096;

fn channel(slot_size: usize) -> (Arc<ChannelShared>, Channel, Channel) {
    let seg = Segment::create_heap(u32::try_from(slot_size).unwrap(), 2, 0, 0).unwrap();
    let sh = Arc::new(ChannelShared::new(Arc::new(seg), crate::trace::NO_STAMP));
    let p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let s = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    (sh, p, s)
}

/// `n` blocks of 16 bytes for the loan, as its frame's list should give them.
fn blocks(w: &super::Loan, n: usize) -> Vec<(u64, u64)> {
    let heap = w.heap().expect("the arena is on");
    (0..n)
        .map(|_| {
            // SAFETY: w is live.
            let (_, off) = unsafe { heap.alloc(16, 16) }.expect("arena memory");
            (HEAP_POS + off, 16)
        })
        .collect()
}

/// A frame is the bytes its publisher committed, whatever it has in the arena: every length up to
/// a full slot is published with its list, which takes none of the slot.
#[test]
fn a_frame_of_any_length_keeps_its_length_and_its_list() {
    let (_, mut p, mut s) = channel(CAP);
    for len in [0, 1, 8, CAP - 64, CAP - 1, CAP] {
        for n in [1, INLINE_BLOCKS, INLINE_BLOCKS + 1, 40] {
            let mut w = p.loan().unwrap();
            w.data_mut().fill(7);
            let want = blocks(&w, n);
            assert_eq!(w.commit_len(len), Published::Ok, "{len} bytes, {n} blocks");
            let v = s.take().unwrap();
            assert_eq!(v.data(), vec![7; len], "{n} blocks");
            assert_eq!(v.block_list(), want, "{len} bytes");
        }
    }
}

/// The length a loan was made for is the frame's own: its blocks do not count against it.
#[test]
fn a_loan_of_a_declared_length_with_blocks_commits_that_length() {
    let (_, mut p, mut s) = channel(CAP);
    let w = p.loan_typed(DType::U8, &[100]).unwrap();
    let want = blocks(&w, 2);
    assert_eq!(w.commit_len(100), Published::Ok);
    let v = s.take().unwrap();
    assert_eq!((v.data().len(), v.block_list()), (100, want));
    drop(v);
    // A shape of any rank, committed whole.
    let w = p.loan_typed(DType::F32, &[4, 5]).unwrap();
    let want = blocks(&w, 1);
    assert_eq!(w.commit(), Published::Ok);
    let v = s.take().unwrap();
    assert_eq!((v.meta().shape(), v.block_list()), (&[4, 5][..], want));
}

/// A slot past 2 GiB, whose offsets once read as the arena's.
#[test]
fn a_frame_past_two_gib_keeps_its_list() {
    let (_, mut p, mut s) = channel((2 << 30) + CAP);
    let w = p.loan().unwrap();
    let want = blocks(&w, 1);
    assert_eq!(w.commit_len(2 << 30), Published::Ok);
    let v = s.take().unwrap();
    assert_eq!((v.meta().nbytes, v.block_list()), (2 << 30, want));
}

/// A length past the slot is refused, whatever it would wrap to, and the slot is not written.
#[test]
fn a_length_past_the_slot_is_refused_unwritten() {
    for len in [CAP + 1, usize::MAX - 63, usize::MAX - 7, usize::MAX] {
        let (sh, mut p, mut s) = channel(CAP);
        let w = p.loan().unwrap();
        let slot = w.slot;
        blocks(&w, 2);
        assert_eq!(w.commit_len(len), Published::TooLarge, "{len:#x}");
        // SAFETY: the slot's payload, inside the segment, which nothing writes meanwhile.
        let inside = unsafe { std::slice::from_raw_parts(sh.seg.payload(slot), CAP) };
        assert!(inside.iter().all(|&b| b == 0), "{len:#x}");
        assert!(s.take().is_none());
    }
}

/// A slot's list is its frame's alone: the next frame in the slot, with no block, has none.
#[test]
fn a_frame_without_blocks_in_a_slot_that_had_some_lists_none() {
    let (_, mut p, mut s) = channel(CAP);
    for round in 0..6 {
        let w = p.loan().unwrap();
        let want = blocks(&w, usize::from(round % 2 == 0) * 2);
        assert_eq!(w.commit_len(8), Published::Ok);
        let v = s.take().unwrap();
        assert_eq!(v.block_list(), want, "round {round}");
        assert_eq!(v.heap().is_some(), !want.is_empty(), "round {round}");
        drop(v);
        if round >= 2 {
            assert_eq!(p.publish(&[1, 2]), Published::Ok);
            let v = s.take().unwrap();
            assert!(
                v.heap().is_none() && v.block_list().is_empty(),
                "round {round}"
            );
        }
    }
}

/// A forked child's copy of a loan commits nothing. It lists no blocks either: the slot is its
/// parent's, which still commits the frame.
#[test]
fn a_forked_childs_commit_writes_no_list_into_its_parents_slot() {
    let (sh, mut p, _) = channel(CAP);
    let w = p.loan().unwrap();
    let slot = w.slot;
    blocks(&w, 1);
    let listed = || {
        // SAFETY: the claimed slot's header, which nothing writes meanwhile.
        unsafe { *sh.seg.slot(slot).blocks.get() }
    };
    let before = listed();
    // SAFETY: the child commits once and ends with _exit.
    let pid = unsafe { crate::sys::test_fork() };
    assert!(pid >= 0);
    if pid == 0 {
        // SAFETY: plain syscall; a child stuck on a lock its parent held dies of SIGALRM.
        unsafe { libc::alarm(60) };
        let code = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let refused = w.commit_len(8) == Published::NotPublisher;
            i32::from(!refused) + 2 * i32::from(listed() != before)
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
        "the child's commit: {status:#x} (1: not refused, 2: blocks were listed, 3: both, 101: a panic)"
    );
    assert_eq!(w.commit_len(8), Published::Ok);
}
