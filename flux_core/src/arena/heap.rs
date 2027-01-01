//! The allocator both arenas use: segregated free lists over boundary-tagged blocks, two levels
//! of them as in TLSF, so finding a block never walks a list.

use std::io;
use std::ptr::NonNull;

// Block header: size | flags, then the previous block's offset (meaningful while that is free).
// A free block's body links its bin: next, prev.
const GRAIN: u64 = 16;
const HEADER: u64 = 16;
const MIN_BLOCK: u64 = 32;
const USED: u64 = 1;
const PREV_USED: u64 = 2;
const FLAGS: u64 = GRAIN - 1;
const NIL: u64 = u64::MAX;
/// Each power of two of block sizes is split into this many lists.
const SL_BITS: u32 = 3;
const SL: usize = 1 << SL_BITS;
/// Powers of two: blocks below 2^40 bytes, well past the largest arena.
const FL: usize = 40;

/// Makes `[from, to)` of an allocator's memory usable before the allocator writes there.
pub(crate) type Grow<'a> = &'a mut dyn FnMut(u64, u64) -> io::Result<()>;

/// Segregated free lists over boundary-tagged blocks. The tags live at `base`: the memory itself
/// for the host arena, a host shadow of it for memory the CPU cannot write (the GPU arena).
pub(crate) struct Heap {
    base: NonNull<u8>,
    size: u64,
    heads: [[u64; SL]; FL],
    /// Bit i: some list of power i has a block. Bit j of `sl_map[i]`: list j of it has one.
    fl_map: u64,
    sl_map: [u8; FL],
    /// Bytes from the start made usable. Nothing past it is written.
    pub(super) committed: u64,
    /// How far `committed` moves at a time.
    step: u64,
}

// SAFETY: reached only under the arena's lock.
unsafe impl Send for Heap {}

/// The list a free block of `size` bytes (at least `MIN_BLOCK`) goes on: its power of two, then
/// which eighth of that power.
#[allow(clippy::cast_possible_truncation)]
fn list_of(size: u64) -> (usize, usize) {
    let fl = size.ilog2();
    let sl = (size >> (fl - SL_BITS)) as usize & (SL - 1);
    ((fl as usize).min(FL - 1), sl)
}

fn round_up(n: u64, a: u64) -> u64 {
    n.div_ceil(a) * a
}

impl Heap {
    /// Over `size` bytes at `base`. With `grow`, they are made usable `step` at a time as blocks
    /// reach them; without, they all are already.
    pub(crate) fn new(
        base: NonNull<u8>,
        size: u64,
        step: u64,
        grow: Option<Grow<'_>>,
    ) -> io::Result<Heap> {
        let size = size / GRAIN * GRAIN;
        let mut h = Heap {
            base,
            size,
            heads: [[NIL; SL]; FL],
            fl_map: 0,
            sl_map: [0; FL],
            committed: if grow.is_some() { 0 } else { size },
            step,
        };
        if let Some(grow) = grow {
            h.reach(MIN_BLOCK, grow)?;
        }
        h.make_free(0, h.size, true);
        Ok(h)
    }

    fn reach(&mut self, end: u64, grow: Grow<'_>) -> io::Result<()> {
        if end <= self.committed {
            return Ok(());
        }
        let to = round_up(end, self.step).min(self.size);
        // A step at a time: one that fails leaves those before it made, and the next reach must
        // start after them, since the GPU arena cannot map a chunk twice.
        while self.committed < to {
            let next = (self.committed + self.step).min(to);
            grow(self.committed, next)?;
            self.committed = next;
        }
        Ok(())
    }

    fn word(&self, off: u64) -> *mut u64 {
        // SAFETY: every offset passed is inside the arena, on an 8-byte boundary.
        #[allow(clippy::cast_possible_truncation)]
        unsafe {
            self.base.as_ptr().add(off as usize).cast()
        }
    }

    fn get(&self, off: u64) -> u64 {
        // SAFETY: see word.
        unsafe { self.word(off).read() }
    }

    fn set(&mut self, off: u64, v: u64) {
        debug_assert!(
            off + 8 <= self.committed,
            "arena store at {off} past its pages"
        );
        // SAFETY: see word; the lock makes this the only writer.
        unsafe { self.word(off).write(v) }
    }

    fn block_size(&self, b: u64) -> u64 {
        self.get(b) & !FLAGS
    }

    fn insert(&mut self, b: u64) {
        let (f, s) = list_of(self.block_size(b));
        let next = self.heads[f][s];
        self.set(b + 16, next);
        self.set(b + 24, NIL);
        if next != NIL {
            self.set(next + 24, b);
        }
        self.heads[f][s] = b;
        self.sl_map[f] |= 1 << s;
        self.fl_map |= 1 << f;
    }

    fn remove(&mut self, b: u64) {
        let (f, s) = list_of(self.block_size(b));
        let (next, prev) = (self.get(b + 16), self.get(b + 24));
        if prev == NIL {
            self.heads[f][s] = next;
        } else {
            self.set(prev + 16, next);
        }
        if next != NIL {
            self.set(next + 24, prev);
        }
        if self.heads[f][s] == NIL {
            self.sl_map[f] &= !(1 << s);
            if self.sl_map[f] == 0 {
                self.fl_map &= !(1 << f);
            }
        }
    }

    fn make_free(&mut self, b: u64, size: u64, prev_used: bool) {
        self.set(b, size | if prev_used { PREV_USED } else { 0 });
        let n = b + size;
        if n < self.size {
            let h = self.get(n);
            self.set(n, h & !PREV_USED);
            self.set(n + 8, b);
        }
        self.insert(b);
    }

    fn make_used(&mut self, b: u64, size: u64, prev_used: bool) {
        self.set(b, size | USED | if prev_used { PREV_USED } else { 0 });
        let n = b + size;
        if n < self.size {
            let h = self.get(n);
            self.set(n, h | PREV_USED);
        }
    }

    /// The head of `need`'s own list when it fits, the common case of frames of one size; else
    /// the head of the first list at or above `need` rounded up to the next list, every block of
    /// which fits. Either way no list is walked.
    fn find(&self, need: u64) -> Option<u64> {
        let (f, s) = list_of(need);
        let head = self.heads[f][s];
        if head != NIL && self.block_size(head) >= need {
            return Some(head);
        }
        let up = need.checked_add((1 << (need.ilog2() - SL_BITS)) - 1)?;
        let (f, s) = list_of(up);
        let here = u32::from(self.sl_map[f]) & (u32::MAX << s);
        let (f, s) = if here != 0 {
            (f, here.trailing_zeros() as usize)
        } else {
            let above = self.fl_map
                & u64::MAX
                    .checked_shl(u32::try_from(f + 1).ok()?)
                    .unwrap_or(0);
            if above == 0 {
                return None;
            }
            let f = above.trailing_zeros() as usize;
            (f, self.sl_map[f].trailing_zeros() as usize)
        };
        Some(self.heads[f][s])
    }

    /// The payload offset, on an `align` boundary (a power of two). None when no block fits or
    /// its memory cannot be made usable.
    pub(crate) fn alloc(&mut self, bytes: u64, align: u64, grow: Grow<'_>) -> Option<u64> {
        let need = bytes
            .checked_add(HEADER)?
            .checked_next_multiple_of(GRAIN)?
            .max(MIN_BLOCK);
        let align = align.max(GRAIN);
        let slack = if align > GRAIN { align + MIN_BLOCK } else { 0 };
        let b = self.find(need.checked_add(slack)?)?;
        // The block, its split-off tail's header and links: every byte this call writes.
        self.reach((b + slack + need + MIN_BLOCK).min(self.size), grow)
            .ok()?;
        self.remove(b);
        let mut size = self.block_size(b);
        let mut prev_used = self.get(b) & PREV_USED != 0;
        let mut start = b;
        if align > GRAIN {
            let mut p = round_up(b + HEADER, align);
            while p - HEADER != b && p - HEADER - b < MIN_BLOCK {
                p += align;
            }
            start = p - HEADER;
            if start > b {
                self.make_free(b, start - b, prev_used);
                size -= start - b;
                prev_used = false;
                self.set(start + 8, b);
            }
        }
        if size - need >= MIN_BLOCK {
            self.make_used(start, need, prev_used);
            self.make_free(start + need, size - need, true);
        } else {
            self.make_used(start, size, prev_used);
        }
        Some(start + HEADER)
    }

    /// How far `committed` moves at a time.
    pub(crate) fn step(&self) -> u64 {
        self.step
    }

    /// Takes pages up to `to` as usable: someone made them so outside the lock.
    pub(crate) fn extend(&mut self, to: u64) {
        self.committed = self.committed.max(to.min(self.size));
    }

    pub(crate) fn free(&mut self, payload: u64) {
        let mut b = payload - HEADER;
        let h = self.get(b);
        debug_assert!(h & USED != 0, "arena block at {b} freed twice");
        let mut size = h & !FLAGS;
        let mut prev_used = h & PREV_USED != 0;
        let n = b + size;
        if n < self.size && self.get(n) & USED == 0 {
            self.remove(n);
            size += self.block_size(n);
        }
        if !prev_used {
            let p = self.get(b + 8);
            self.remove(p);
            size += self.block_size(p);
            prev_used = self.get(p) & PREV_USED != 0;
            b = p;
        }
        self.make_free(b, size, prev_used);
    }

    pub(crate) fn usable(&self, payload: u64) -> u64 {
        self.block_size(payload - HEADER) - HEADER
    }

    /// Lists with a free block: one once everything has coalesced back.
    #[cfg(test)]
    pub(super) fn lists_in_use(&self) -> u32 {
        self.sl_map.iter().map(|m| m.count_ones()).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn no_grow(_: u64, _: u64) -> io::Result<()> {
        unreachable!("all of a test heap is usable")
    }

    /// A grow that fails partway leaves the steps before the failure made. The next reach starts
    /// after them: the GPU arena cannot map a chunk twice.
    #[test]
    fn a_grow_that_fails_partway_counts_the_steps_it_made() {
        use std::cell::{Cell, RefCell};
        const STEP: u64 = 4096;
        // Eight steps, in words.
        let mut mem = vec![0u64; 8 * 4096 / 8];
        let base = NonNull::new(mem.as_mut_ptr().cast::<u8>()).unwrap();
        let made = RefCell::new(Vec::new());
        let fail_at = Cell::new(None);
        let mut grow = |from: u64, to: u64| -> io::Result<()> {
            let mut at = from;
            while at < to {
                if made.borrow().contains(&at) {
                    return Err(io::Error::other("step made twice"));
                }
                if fail_at.get() == Some(at) {
                    fail_at.set(None);
                    return Err(io::Error::other("out of memory"));
                }
                made.borrow_mut().push(at);
                at += STEP;
            }
            Ok(())
        };
        let mut h = Heap::new(base, 8 * STEP, STEP, Some(&mut grow)).unwrap();
        assert_eq!(h.committed, STEP);
        // The block reaches into the third step: the second is made, the third fails.
        fail_at.set(Some(2 * STEP));
        assert!(h.alloc(2 * STEP, 16, &mut grow).is_none());
        assert_eq!(h.committed, 2 * STEP, "the second step was made");
        let p = h.alloc(2 * STEP, 16, &mut grow).expect("memory is back");
        assert_eq!(*made.borrow(), [0, STEP, 2 * STEP]);
        h.free(p);
    }

    fn heap(bytes: usize) -> (Vec<u64>, Heap) {
        let mut mem = vec![0u64; bytes / 8];
        let base = NonNull::new(mem.as_mut_ptr().cast::<u8>()).unwrap();
        (mem, Heap::new(base, bytes as u64, GRAIN, None).unwrap())
    }

    /// A size that passes 2^64 with its header or once rounded to the grain is refused, not
    /// wrapped to the smallest block.
    #[test]
    fn a_size_that_wraps_is_refused() {
        let (_mem, mut h) = heap(1 << 16);
        for under in 0..=64 {
            for align in [16, 4096] {
                let p = h.alloc(u64::MAX - under, align, &mut no_grow);
                assert_eq!(p, None, "2^64 - {} at {align}", under + 1);
            }
        }
        assert!(h.alloc(100, 16, &mut no_grow).is_some());
    }

    #[test]
    fn blocks_do_not_overlap_and_coalesce_back_to_one() {
        let (_mem, mut h) = heap(1 << 16);
        let mut got = Vec::new();
        for (i, n) in [1u64, 17, 100, 4000, 64, 3, 900].iter().enumerate() {
            let align = if i % 2 == 0 { 16 } else { 64 };
            let p = h.alloc(*n, align, &mut no_grow).unwrap();
            assert_eq!(p % align, 0);
            assert!(h.usable(p) >= *n);
            got.push((p, *n));
        }
        let mut sorted = got.clone();
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert!(w[0].0 + w[0].1 <= w[1].0);
        }
        for (i, (p, _)) in got.iter().enumerate() {
            if i % 2 == 0 {
                h.free(*p);
            }
        }
        for (i, (p, _)) in got.iter().enumerate() {
            if i % 2 == 1 {
                h.free(*p);
            }
        }
        assert_eq!(h.lists_in_use(), 1);
        let (f, s) = list_of(h.size);
        assert_eq!(h.block_size(h.heads[f][s]), h.size);
    }

    /// A list full of free blocks too small for the request is not walked: the request goes to a
    /// later list, whose every block fits.
    #[test]
    fn a_request_skips_a_list_of_blocks_too_small_for_it() {
        let (_mem, mut h) = heap(1 << 20);
        let all: Vec<_> = (0..2000)
            .map(|_| h.alloc(80, 16, &mut no_grow).unwrap())
            .collect();
        for p in all.iter().step_by(2) {
            h.free(*p);
        }
        let p = h.alloc(96, 16, &mut no_grow).unwrap();
        assert!(h.usable(p) >= 96);
        assert!(
            all.iter().all(|&q| q + 80 <= p - HEADER || q >= p + 96),
            "overlaps a block"
        );
    }

    /// Freed blocks of one size between blocks still used cannot coalesce; once nothing else is
    /// left, a request of that size still gets one of them. 1024 bytes make a 1040-byte block,
    /// inside its list rather than at its start, so rounding up alone would pass them over.
    #[test]
    fn a_freed_block_between_used_ones_serves_a_request_of_its_size() {
        let (_mem, mut h) = heap(1 << 16);
        let mut mine = Vec::new();
        while let Some(p) = h.alloc(1024, 16, &mut no_grow) {
            mine.push(p);
            if h.alloc(100, 16, &mut no_grow).is_none() {
                break;
            }
        }
        for p in &mine {
            h.free(*p);
        }
        for _ in 0..mine.len() {
            assert!(
                h.alloc(1024, 16, &mut no_grow).is_some(),
                "a freed block fits"
            );
        }
    }

    /// ns per alloc and free with `n` free blocks too small for the request on its list, for
    /// `n` from 10 to 10000: flat when no list is walked. `cargo test --release -- --ignored`.
    #[test]
    #[ignore = "a timing run"]
    fn alloc_time_against_free_blocks_on_its_list() {
        for n in [10usize, 100, 1000, 10_000] {
            let (_mem, mut h) = heap(4 << 20);
            let all: Vec<_> = (0..2 * n)
                .map(|_| h.alloc(80, 16, &mut no_grow).unwrap())
                .collect();
            for p in all.iter().step_by(2) {
                h.free(*p);
            }
            // Fewer rounds where each is slow, so a run stays short on the timing cores.
            let rounds = (2_000_000 / u32::try_from(n).unwrap()).clamp(2000, 200_000);
            let t = std::time::Instant::now();
            for _ in 0..rounds {
                let p = h.alloc(96, 16, &mut no_grow).unwrap();
                h.free(std::hint::black_box(p));
            }
            let ns = t.elapsed().as_nanos() / u128::from(rounds);
            println!("free blocks {n:>6}: {ns} ns per alloc and free");
        }
    }

    #[test]
    fn it_runs_out_and_recovers() {
        let (_mem, mut h) = heap(4096);
        let a = h.alloc(3000, 16, &mut no_grow).unwrap();
        assert!(h.alloc(3000, 16, &mut no_grow).is_none());
        h.free(a);
        assert!(h.alloc(4000, 16, &mut no_grow).is_some());
    }

    /// Words past the end of a test heap's memory, which the heap must never touch.
    const GUARD_WORDS: usize = 8;
    const GUARD: u64 = 0;

    /// A heap over the first `bytes` of a buffer that has guard words after them.
    fn guarded(bytes: usize, step: Option<u64>) -> (Vec<u64>, Heap) {
        let mut mem = vec![GUARD; bytes / 8 + GUARD_WORDS];
        let base = NonNull::new(mem.as_mut_ptr().cast::<u8>()).unwrap();
        let h = match step {
            None => Heap::new(base, bytes as u64, GRAIN, None),
            Some(step) => Heap::new(
                base,
                bytes as u64,
                step,
                Some(&mut |_: u64, _: u64| -> io::Result<()> { Ok(()) }),
            ),
        };
        (mem, h.unwrap())
    }

    fn guard_intact(h: &Heap) -> bool {
        (0..GUARD_WORDS as u64).all(|i| h.get(h.size + 8 * i) == GUARD)
    }

    /// A live block of the model: payload offset, bytes asked, alignment asked, fill byte.
    #[derive(Clone, Copy)]
    struct Live {
        at: u64,
        bytes: u64,
        align: u64,
        fill: u8,
    }

    #[allow(clippy::cast_possible_truncation)]
    fn body(h: &Heap, l: &Live) -> *mut u8 {
        // SAFETY: the block is live, inside the test's memory.
        unsafe { h.base.as_ptr().add(l.at as usize) }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn fill(h: &Heap, l: &Live) {
        let at = body(h, l);
        // SAFETY: the block is live and at least `bytes` long; the test owns its memory.
        unsafe { at.write_bytes(l.fill, l.bytes as usize) };
    }

    #[allow(clippy::cast_possible_truncation)]
    fn filled(h: &Heap, l: &Live) -> bool {
        let at = body(h, l);
        // SAFETY: as in fill.
        let bytes = unsafe { std::slice::from_raw_parts(at, l.bytes as usize) };
        bytes.iter().all(|&b| b == l.fill)
    }

    /// Checks the heap against the model after a step: every live block is as large as asked,
    /// aligned, inside the arena and apart from every other; the blocks tile the arena, each
    /// either live or on the list its size names, with no two free ones side by side; and the
    /// tags agree with their neighbours.
    fn check(h: &Heap, live: &[Live], step: usize) {
        let mut want: Vec<u64> = Vec::with_capacity(live.len());
        for l in live {
            assert_eq!(
                l.at % l.align,
                0,
                "step {step}: block at {} off its alignment",
                l.at
            );
            assert!(
                l.at >= HEADER,
                "step {step}: block at {} before the arena",
                l.at
            );
            assert!(
                h.usable(l.at) >= l.bytes,
                "step {step}: block at {} holds {} of {} bytes asked",
                l.at,
                h.usable(l.at),
                l.bytes
            );
            assert!(
                l.at + h.usable(l.at) <= h.size,
                "step {step}: block at {} runs past the arena",
                l.at
            );
            assert!(
                l.at + l.bytes <= h.committed,
                "step {step}: block at {} runs past the usable pages",
                l.at
            );
            want.push(l.at - HEADER);
        }
        want.sort_unstable();
        let mut sorted: Vec<&Live> = live.iter().collect();
        sorted.sort_unstable_by_key(|l| l.at);
        for w in sorted.windows(2) {
            assert!(
                w[0].at + w[0].bytes <= w[1].at - HEADER,
                "step {step}: blocks at {} and {} overlap",
                w[0].at,
                w[1].at
            );
        }

        let listed = listed(h, step);
        let (used, free) = walk(h, step);
        assert_eq!(used, want, "step {step}: used blocks are not the live ones");
        assert_eq!(
            free, listed,
            "step {step}: free blocks are not the listed ones"
        );
        assert!(
            guard_intact(h),
            "step {step}: the words past the arena changed"
        );
    }

    /// Every block on a free list, each on the list its size names and linked both ways.
    fn listed(h: &Heap, step: usize) -> Vec<u64> {
        let mut listed = Vec::new();
        for f in 0..FL {
            for s in 0..SL {
                let mut b = h.heads[f][s];
                assert_eq!(
                    h.sl_map[f] & (1 << s) != 0,
                    b != NIL,
                    "step {step}: list ({f}, {s}) and its bit disagree"
                );
                let mut prev = NIL;
                while b != NIL {
                    assert!(
                        b < h.size,
                        "step {step}: list ({f}, {s}) links past the arena"
                    );
                    assert_eq!(
                        list_of(h.block_size(b)),
                        (f, s),
                        "step {step}: block {b} on another size's list"
                    );
                    assert_eq!(h.get(b + 24), prev, "step {step}: block {b}'s back link");
                    listed.push(b);
                    prev = b;
                    b = h.get(b + 16);
                }
            }
        }
        listed.sort_unstable();
        listed
    }

    /// The used and the free blocks in arena order, walked by their tags from the start.
    fn walk(h: &Heap, step: usize) -> (Vec<u64>, Vec<u64>) {
        let (mut used, mut free) = (Vec::new(), Vec::new());
        let (mut off, mut left, mut left_used) = (0, 0, true);
        while off < h.size {
            let tag = h.get(off);
            let size = tag & !FLAGS;
            assert!(
                size >= MIN_BLOCK && off + size <= h.size,
                "step {step}: block at {off} of {size} bytes"
            );
            assert_eq!(
                tag & PREV_USED != 0,
                left_used,
                "step {step}: block at {off} has the wrong mark of its left neighbour"
            );
            if !left_used {
                assert_eq!(
                    h.get(off + 8),
                    left,
                    "step {step}: block at {off} links its free neighbour"
                );
            }
            let is_used = tag & USED != 0;
            assert!(
                is_used || left_used,
                "step {step}: free blocks at {left} and {off} side by side"
            );
            if is_used { &mut used } else { &mut free }.push(off);
            (left, left_used) = (off, is_used);
            off += size;
        }
        assert_eq!(
            off, h.size,
            "step {step}: the blocks do not end at the arena's end"
        );
        (used, free)
    }

    /// Byte counts whose block sizes land on, just under and just over the start of each list,
    /// and a few inside them.
    fn boundary_sizes(max_block: u64) -> Vec<u64> {
        let mut out = vec![0, 1, 8, 15, 16, 17];
        for fl in 5..=max_block.ilog2() {
            for j in 0..SL as u64 {
                let start = (1u64 << fl) + j * (1 << (fl - SL_BITS));
                for block in [start - GRAIN, start, start + GRAIN] {
                    if (MIN_BLOCK..=max_block).contains(&block) {
                        out.extend([block - HEADER, block - HEADER - 1, block - HEADER - 9]);
                    }
                }
            }
        }
        out
    }

    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            // xorshift64*
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }
        #[allow(clippy::cast_possible_truncation)]
        fn below(&mut self, n: usize) -> usize {
            (self.next() % n as u64) as usize
        }
    }

    const MIXED: &[u64] = &[16, 16, 16, 16, 32, 64, 64, 256];

    fn model_run(seed: u64, bytes: usize, step: Option<u64>, aligns: &[u64], steps: usize) {
        let (_mem, mut h) = guarded(bytes, step);
        let mut grow = |_: u64, _: u64| -> io::Result<()> { Ok(()) };
        let sizes = boundary_sizes(4096);
        let mut rng = Rng(seed);
        let mut live: Vec<Live> = Vec::new();
        check(&h, &live, 0);
        for i in 1..=steps {
            let alloc = live.is_empty() || rng.below(10) < 6;
            if alloc {
                let n = if rng.below(4) == 0 {
                    rng.next() % 3000
                } else {
                    sizes[rng.below(sizes.len())]
                };
                let align = aligns[rng.below(aligns.len())];
                if let Some(at) = h.alloc(n, align, &mut grow) {
                    #[allow(clippy::cast_possible_truncation)]
                    let l = Live {
                        at,
                        bytes: n,
                        align,
                        fill: (i % 251) as u8 + 1,
                    };
                    fill(&h, &l);
                    live.push(l);
                } else {
                    assert!(
                        !live.is_empty(),
                        "step {i}: an empty arena refused {n} bytes"
                    );
                }
            } else {
                let l = live.swap_remove(rng.below(live.len()));
                assert!(
                    filled(&h, &l),
                    "step {i}: block at {} was written by someone else",
                    l.at
                );
                h.free(l.at);
            }
            check(&h, &live, i);
        }
        while !live.is_empty() {
            let l = live.swap_remove(rng.below(live.len()));
            assert!(
                filled(&h, &l),
                "block at {} was written by someone else",
                l.at
            );
            h.free(l.at);
            check(&h, &live, steps);
        }
        assert_eq!(
            h.lists_in_use(),
            1,
            "everything freed leaves one free block"
        );
        let (f, s) = list_of(h.size);
        assert_eq!(
            h.block_size(h.heads[f][s]),
            h.size,
            "the one free block is the whole arena"
        );
        let all = h.alloc(h.size - HEADER, 16, &mut grow);
        assert_eq!(all, Some(HEADER), "the whole arena is one block again");
    }

    /// Allocations and frees of many sizes, on every list's boundary, in a seeded order, checked
    /// after each step against a model of the live blocks.
    #[test]
    fn a_random_run_of_allocs_and_frees_keeps_every_block_whole_and_apart() {
        for seed in [1, 0x9E37_79B9_7F4A_7C15, 0xDEAD_BEEF] {
            model_run(seed, 32 << 10, None, MIXED, 3000);
        }
    }

    /// As above, with the arena's memory made usable a step at a time as blocks reach it. A run
    /// without alignment slack reaches no further than each block needs.
    #[test]
    fn a_random_run_on_a_growing_heap_writes_only_pages_made_usable() {
        for seed in [7, 0x1234_5678_9ABC_DEF1] {
            model_run(seed, 64 << 10, Some(4096), &[GRAIN], 3000);
            model_run(seed, 64 << 10, Some(4096), MIXED, 3000);
        }
    }

    /// A free block on a list that also holds smaller sizes is not handed to a request it cannot
    /// hold: a 1024-byte hole heads the list a 1040-byte request starts at.
    #[test]
    fn a_hole_smaller_than_the_request_on_its_list_is_passed_over() {
        let (_mem, mut h) = guarded(1 << 16, None);
        let hole = h.alloc(1024 - HEADER, 16, &mut no_grow).unwrap();
        let fence = h.alloc(16, 16, &mut no_grow).unwrap();
        h.free(hole);
        assert_eq!(list_of(h.block_size(hole - HEADER)), list_of(1024 + HEADER));
        let p = h.alloc(1024, 16, &mut no_grow).unwrap();
        assert_ne!(p, hole, "the hole is too small");
        assert!(h.usable(p) >= 1024);
        assert!(
            p > fence,
            "the block is past the fence, apart from the hole"
        );
    }

    /// A block that takes a hole whole marks itself used to its right neighbour, so freeing that
    /// neighbour does not merge into it.
    #[test]
    fn freeing_the_neighbour_of_a_block_that_filled_a_hole_exactly_leaves_it_alone() {
        let (_mem, mut h) = guarded(1 << 16, None);
        let hole = h.alloc(1024 - HEADER, 16, &mut no_grow).unwrap();
        let right = h.alloc(16, 16, &mut no_grow).unwrap();
        let _fence = h.alloc(16, 16, &mut no_grow).unwrap();
        h.free(hole);
        let a = h.alloc(1024 - HEADER, 16, &mut no_grow).unwrap();
        assert_eq!(a, hole, "the hole is taken whole");
        h.free(right);
        let b = h.alloc(1024 - HEADER, 16, &mut no_grow).unwrap();
        assert!(
            b + (1024 - HEADER) <= a - HEADER || b >= a + (1024 - HEADER),
            "a new block at {b} overlaps the one at {a}"
        );
    }

    /// The gap split off before an aligned block can be exactly the smallest block; it stays a
    /// proper member of its list, so it is handed out once.
    #[test]
    fn the_smallest_gap_before_an_aligned_block_is_handed_out_once() {
        let (_mem, mut h) = guarded(1 << 16, None);
        let first = h.alloc(64, 16, &mut no_grow).unwrap();
        let aligned = h.alloc(100, 64, &mut no_grow).unwrap();
        let gap = first - HEADER + h.block_size(first - HEADER);
        assert_eq!(
            aligned - HEADER - gap,
            MIN_BLOCK,
            "the test needs a gap of the smallest block"
        );
        let a = h.alloc(16, 16, &mut no_grow).unwrap();
        assert_eq!(a, gap + HEADER, "the gap serves the first small request");
        let b = h.alloc(16, 16, &mut no_grow).unwrap();
        assert_ne!(a, b, "the gap is handed out twice");
        h.free(aligned);
        h.free(a);
        h.free(b);
        h.free(first);
        assert_eq!(h.lists_in_use(), 1);
    }

    /// Blocks that reach the arena's last byte are made and freed without a read or write past
    /// it, taken whole or split.
    #[test]
    fn blocks_at_the_arenas_end_touch_nothing_past_it() {
        let (_mem, mut h) = guarded(4096, None);
        // Taken whole: the arena's only block.
        let all = h.alloc(4096 - HEADER, 16, &mut no_grow).unwrap();
        assert!(guard_intact(&h));
        h.free(all);
        assert!(guard_intact(&h));
        // Split: blocks to the end, then freed from the end back.
        let mut got = Vec::new();
        while let Some(p) = h.alloc(100, 16, &mut no_grow) {
            got.push(p);
        }
        let last = *got.last().unwrap();
        assert_eq!(
            last - HEADER + h.block_size(last - HEADER),
            h.size,
            "the last block ends the arena"
        );
        assert!(guard_intact(&h));
        for p in got.iter().rev() {
            h.free(*p);
            assert!(guard_intact(&h));
        }
        assert_eq!(h.lists_in_use(), 1);
    }

    /// A request larger than every list is refused rather than looked up past them.
    #[test]
    fn a_request_past_the_largest_list_is_refused() {
        let (_mem, mut h) = guarded(4096, None);
        assert!(h.alloc(1 << 40, 16, &mut no_grow).is_none());
        assert!(h.alloc(1 << 41, 16, &mut no_grow).is_none());
        assert!(h.alloc(16, 16, &mut no_grow).is_some());
    }
}
