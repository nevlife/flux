//! The flat frame layout `flux_gen` computes, read side. Twin of `flux/wire.hpp`'s Reader.
//!
//! A frame is `[ scalar block | var region ]`. Fixed values sit inline in the scalar block;
//! everything variable is a 12-byte descriptor `{u64 pos, u32 len}` pointing into the var
//! region, positions measured from the frame start so the blob stays pointer-free.
//!
//! A frame is written by another process, so `Reader` trusts none of it: every descriptor is
//! checked against the frame size and the alignment its type needs. A violation latches `bad`
//! and turns further reads into `None`. Values are native-endian, as both ends share the host.
//!
//! A position's top byte says where the rest counts from: 0 the frame's start, `HEAP_POS` the
//! publisher's arena, `GPU_POS` its GPU arena (`flux_core::arena` has the same numbers).

use std::cell::Cell;

use crate::layout::{DESC_ALIGN, DESC_SIZE};

pub const HEAP_POS: usize = 1 << 56;
pub const GPU_POS: usize = 2 << 56;

/// The descriptor of `len` elements at position `pos`.
pub fn desc(pos: usize, len: u32) -> [u8; DESC_SIZE] {
    let mut d = [0u8; DESC_SIZE];
    d[..8].copy_from_slice(&(pos as u64).to_ne_bytes());
    d[8..].copy_from_slice(&len.to_ne_bytes());
    d
}

/// The position and length a descriptor gives.
pub fn read_desc(d: [u8; DESC_SIZE]) -> Option<(usize, usize)> {
    let [p0, p1, p2, p3, p4, p5, p6, p7, l0, l1, l2, l3] = d;
    let pos = u64::from_ne_bytes([p0, p1, p2, p3, p4, p5, p6, p7]);
    let len = u32::from_ne_bytes([l0, l1, l2, l3]);
    Some((usize::try_from(pos).ok()?, len as usize))
}

fn fits(off: usize, bytes: usize, size: usize) -> bool {
    off <= size && bytes <= size - off
}

/// Read side of a received frame. Offsets assume the frame starts 8-byte aligned, as a flux
/// slot does (it starts on a page).
pub struct Reader<'a> {
    buf: &'a [u8],
    heap: &'a [u8],
    bad: Cell<bool>,
}

impl<'a> Reader<'a> {
    pub fn new(buf: &'a [u8]) -> Reader<'a> {
        Reader::with_heap(buf, &[])
    }

    /// A frame whose descriptors may name `heap`, its publisher's arena. GPU arena
    /// positions are not the CPU's: reading one latches bad.
    pub fn with_heap(buf: &'a [u8], heap: &'a [u8]) -> Reader<'a> {
        Reader {
            buf,
            heap,
            bad: Cell::new(false),
        }
    }

    pub fn bad(&self) -> bool {
        self.bad.get()
    }

    fn fail<T>(&self) -> Option<T> {
        self.bad.set(true);
        None
    }

    /// `n` elements of `esize` bytes at position `off`, which must be a multiple of `align`.
    pub fn region(&self, off: usize, n: usize, esize: usize, align: usize) -> Option<&'a [u8]> {
        let (mem, at) = if off >= GPU_POS {
            return self.fail();
        } else if off >= HEAP_POS {
            if self.heap.is_empty() {
                return self.fail();
            }
            (self.heap, off - HEAP_POS)
        } else {
            (self.buf, off)
        };
        let size = mem.len();
        if self.bad() || !at.is_multiple_of(align) || at > size || n > (size - at) / esize {
            return self.fail();
        }
        Some(&mem[at..at + n * esize])
    }

    /// Bytes descriptors can name: the frame's and its arena's.
    pub fn budget(&self) -> usize {
        self.buf.len() + self.heap.len()
    }

    /// `N` bytes at position `off`, unaligned.
    pub fn bytes<const N: usize>(&self, off: usize) -> Option<[u8; N]> {
        let (mem, at) = if off >= GPU_POS {
            return self.fail();
        } else if off >= HEAP_POS {
            if self.heap.is_empty() {
                return self.fail();
            }
            (self.heap, off - HEAP_POS)
        } else {
            (self.buf, off)
        };
        if self.bad() || !fits(at, N, mem.len()) {
            return self.fail();
        }
        mem[at..at + N].try_into().ok()
    }

    pub fn u32(&self, off: usize) -> Option<u32> {
        self.bytes(off).map(u32::from_ne_bytes)
    }

    /// `(position, len)` of the descriptor at `off`.
    pub fn desc(&self, off: usize) -> Option<(usize, usize)> {
        read_desc(self.bytes(off)?)
    }

    /// Element count of a variable array, checked to fit in the frame.
    pub fn len_of(&self, off: usize, esize: usize, align: usize) -> Option<usize> {
        let (at, n) = self.desc(off)?;
        self.region(at, n, esize, align).map(|_| n)
    }

    /// The bytes of a variable array whose elements are `esize` bytes.
    pub fn span(&self, off: usize, esize: usize, align: usize) -> Option<&'a [u8]> {
        let (at, n) = self.desc(off)?;
        self.region(at, n, esize, align)
    }

    pub fn str(&self, off: usize) -> Option<&'a [u8]> {
        self.span(off, 1, 1)
    }

    /// Entry `i` of a string array whose descriptor is at `off`.
    pub fn str_at(&self, off: usize, i: usize) -> Option<&'a [u8]> {
        let at = self.elem(off, i, DESC_SIZE, DESC_ALIGN)?;
        self.str(at)
    }

    /// Frame offset of element `i` of a record/jagged array whose descriptor is at `off`.
    pub fn elem(&self, off: usize, i: usize, stride: usize, align: usize) -> Option<usize> {
        let (at, n) = self.desc(off)?;
        self.region(at, n, stride, align)?;
        if i >= n {
            return self.fail();
        }
        Some(at + i * stride)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A frame of `size` bytes with the descriptor `(at, n)` at offset 0.
    fn frame(size: usize, at: usize, n: u32) -> Vec<u8> {
        let mut f = vec![0u8; size];
        f[..DESC_SIZE].copy_from_slice(&desc(at, n));
        f
    }

    #[test]
    fn a_descriptor_inside_the_frame_reads() {
        let mut f = frame(16, 12, 3);
        f[12..15].copy_from_slice(b"map");
        let r = Reader::new(&f);
        assert_eq!(r.str(0), Some(&b"map"[..]));
        assert!(!r.bad());
    }

    #[test]
    fn a_descriptor_past_the_frame_latches_bad() {
        let f = frame(16, 12, 100);
        let r = Reader::new(&f);
        assert_eq!(r.str(0), None);
        assert!(r.bad());
        assert_eq!(r.u32(8), None, "a latched reader reads nothing more");
    }

    #[test]
    fn a_misaligned_span_latches_bad() {
        let f = frame(32, 13, 1);
        let r = Reader::new(&f);
        assert_eq!(r.span(0, 4, 4), None);
        assert!(r.bad());
    }

    #[test]
    fn an_index_past_the_array_latches_bad() {
        let f = frame(32, 16, 2);
        let r = Reader::new(&f);
        assert_eq!(r.elem(0, 1, 8, 8), Some(24));
        assert_eq!(r.elem(0, 2, 8, 8), None);
        assert!(r.bad());
    }

    #[test]
    fn a_string_array_entry_reads_through_its_own_descriptor() {
        let mut f = frame(32, 12, 1);
        f[12..24].copy_from_slice(&desc(24, 2));
        f[24..26].copy_from_slice(b"ok");
        let r = Reader::new(&f);
        assert_eq!(r.len_of(0, DESC_SIZE, DESC_ALIGN), Some(1));
        assert_eq!(r.str_at(0, 0), Some(&b"ok"[..]));
    }
    /// Positions past 4 GiB, and the three places one can name, read back as written.
    #[test]
    fn a_descriptor_reads_back_as_written() {
        for pos in [
            0,
            1 << 33,
            HEAP_POS,
            HEAP_POS + (20 << 30),
            GPU_POS,
            GPU_POS + 7,
        ] {
            assert_eq!(read_desc(desc(pos, 9)), Some((pos, 9)), "{pos:#x}");
        }
    }
}
