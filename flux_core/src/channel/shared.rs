//! The state one end of a channel shares with its views and loans: the segment, the claim and
//! borrow protocol, the GPU fences, and the arena memory frames own.

#![allow(
    clippy::disallowed_types,
    reason = "the slot, reader and wake words; orderings tagged `order:`"
)]

use std::cell::{Cell, RefCell};
use std::ffi::{CString, c_void};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock, Weak};

use crate::arena::{self, ArenaMap};
use crate::error::{Error, Result};
use crate::executor::Control;
use crate::gpu::arena::{GpuArena, GpuArenaImport, gpu_arena};
use crate::gpu::{
    self, DevicePayload, FenceStats, Fenced, Late, Route, Seam, SlotRegistrations, Stream, ledger,
};
use crate::layout::{
    BlockRef, FrameMeta, SlotHeader, TICKET_CLAIMED, TICKET_EMPTY, reader_lock_byte,
};
use crate::reader::ReaderLease;
use crate::segment::{ControlArea, Segment};
use crate::sys::{self, PiMutex};
use crate::trace::event;

use super::view::{GpuBlock, GpuHeap, Memory};
use super::{COUNT_CORRUPT, SWEEP_NS};

/// Where each block's copy starts in a subscriber's buffer, as the device's blocks do.
const COPY_ALIGN: usize = 256;

/// The descriptor range a copy reads, and how many bytes from its start the source holds.
#[derive(Clone, Copy)]
struct Source {
    from: u64,
    to: u64,
    size: usize,
}

/// A channel that declared a stream, or a host subscriber of a device payload: the device address
/// of slot 0's payload and the stream both seams wait for.
pub(super) struct GpuState {
    pub(super) stream: Stream,
    pub(super) base: u64,
    pub(super) stats: Arc<FenceStats>,
    pub(super) staged: Staged,
}

/// A subscriber on a discrete GPU whose payload sits across `PCIe` reads its own copy, which each
/// take makes.
pub(super) enum Staged {
    InPlace,
    /// A host payload the device reaches through each slot's registration.
    Registered,
    /// A host payload copied to the device. `GpuState::base` is this buffer's.
    Device(gpu::DeviceBuffer),
    /// A device payload, imported at `from`, copied to the host on a stream of flux's own. Such a
    /// subscriber declared no stream, so its views show neither a device address nor a stream.
    Host {
        buf: gpu::HostBuffer,
        from: u64,
    },
}

/// What views and loans keep alive past their Channel: the mapping and this consumer's number.
pub struct ChannelShared {
    /// Shared by every subscription of the process on the segment.
    pub(super) seg: Arc<Segment>,
    pub(super) lease: OnceLock<Arc<ReaderLease>>,
    pub(super) next_ticket: AtomicU64,
    /// Publisher only: commits may come from two threads at once, and take `commit_turn`.
    pub(super) concurrent: AtomicBool,
    /// Held from a commit's ticket to its `latest`, so `latest` never passes a ticket not yet
    /// in its slot.
    pub(super) commit_turn: PiMutex<()>,
    pub(super) dropped: AtomicU64,
    pub(super) outstanding: AtomicU32,
    /// An executor whose take was refused for `max_borrow`, poked by the release that unblocks it.
    pub(super) release_waker: PiMutex<Weak<Control>>,
    pub(super) release_armed: AtomicBool,
    /// Publisher only: when `reclaim_dead` last ran for parked counts.
    pub(super) last_sweep_ns: AtomicU64,
    /// OFD locks do not exclude threads sharing the description: two reclaims would both take a
    /// dead number's byte, and one's unlock could hand it to a new subscriber the other then zeroes.
    pub(super) reclaiming: PiMutex<()>,
    /// The fork generation this was made in. A forked child's copy leaves shared counts alone:
    /// they are the parent's, and the parent may be reading the slot they hold.
    pub(super) born: u32,
    /// The segment name for trace events; empty for a heap channel.
    pub(super) trace_name: CString,
    /// Where `header.stamp` sits in a frame, for trace events; `trace::NO_STAMP` without one.
    pub(super) stamp_offset: i32,
    pub(super) gpu: Option<GpuState>,
    /// Views whose release fence failed: their borrows are never given back, unless the wait
    /// only timed out and the work finishes later.
    pub(super) leases_leaked: AtomicU32,
    /// Releases refused by `end_borrow`.
    pub(super) misreleased: AtomicU64,
    /// Deferred releases and timed-out fences, given back by the channel's next take, claim or
    /// executor pass once the waiter saw their work done.
    pub(super) late: PiMutex<Vec<Deferred>>,
    /// What a reap took out of `late`, empty between reaps. Swapped with `late` so both keep their
    /// room and a reap allocates nothing.
    reaping: PiMutex<Vec<Deferred>>,
    pub(super) late_count: AtomicU32,
    /// Set when the `Channel` goes: deferred work from views still out is handed to the waiter
    /// instead, since nobody is left to reap it.
    pub(super) orphaned_late: AtomicBool,
    /// The executor serving this channel, poked by the waiter when such work is done.
    pub(super) gpu_waker: PiMutex<Weak<Control>>,
    pub(super) gpu_waker_of: AtomicUsize,
    /// Publisher only, per slot: the arena memory its frame points into, freed when the slot is
    /// claimed again.
    pub(super) owned: PiMutex<Vec<Vec<Owned>>>,
    /// Slots with arena memory, so a claim of a channel that never used the arena skips the lock.
    pub(super) owned_slots: AtomicU32,
    /// Publisher only: arena blocks refused since the last one given, so the refusals are logged
    /// once when they start and once when they end.
    pub(super) arena_refused: AtomicU64,
    /// Publisher only: slots are added by `filler`, never by a claim.
    pub(super) filled: bool,
    /// Publisher only: the start slots `filler` gives memory once a subscriber attaches; 0 once
    /// it did, or when it never had to.
    pub(super) fill_start: AtomicU32,
    /// Publisher only: a claim asked `filler` for one more slot.
    pub(super) want_slot: AtomicBool,
    /// Publisher side: `Alloc::Slot`, so loans hand out no arena.
    pub(super) slot_only: AtomicBool,
    /// Publisher only: how its slots grow, when their size was left to flux (`resize`). Set once
    /// the publisher is on this channel: one `resize` made but not taken holds none, so it does
    /// not keep itself.
    pub(super) grow: OnceLock<Arc<super::resize::Grow>>,
    /// Publisher only: held by `filler` while it is on this channel; false once the publisher's
    /// drop told it to stay away.
    pub(super) watched: OnceLock<Arc<PiMutex<bool>>>,
    /// Subscriber side: the publisher's arena, mapped by the first frame that named it. One
    /// publisher process, so one arena, per segment.
    pub(super) arena_map: OnceLock<Arc<ArenaMap>>,
    /// Publisher side: the GPU arena of the stream's device, made by the first device block.
    pub(super) gpu_arena: OnceLock<Option<&'static GpuArena>>,
    /// Subscriber side: the publisher's GPU arena, imported by the first frame that named it;
    /// None once that failed.
    pub(super) gpu_import: OnceLock<Option<Arc<gpu::arena::GpuArenaImport>>>,
    /// Per slot, a subscriber's copy of the blocks of the frame it read last there that sit on
    /// the other side of `PCIe`: a CPU subscriber's of GPU arena blocks in device memory, a
    /// discrete GPU subscriber's of host arena blocks.
    pub(super) copies: PiMutex<Vec<SlotCopy>>,
    /// The stream a CPU subscriber's copies run on, made by the first.
    pub(super) copy_stream: OnceLock<Option<Stream>>,
    /// Publisher only: commits held for a callback's end (`hold`), which keep a resize waiting.
    pub(super) held: AtomicU32,
}

/// One slot's copy of a frame's blocks. Rewritten only for another frame in the slot, which
/// cannot come while a view of this one holds the slot.
#[derive(Default)]
pub(super) struct SlotCopy {
    ticket: u64,
    buf: Option<CopyBuf>,
    cap: usize,
    blocks: Vec<GpuBlock>,
}

enum CopyBuf {
    Host(gpu::HostBuffer),
    Device(gpu::DeviceBuffer),
}

// SAFETY: the block pointers are into `buf`, which the copy owns.
unsafe impl Send for SlotCopy {}

impl SlotCopy {
    /// A buffer of at least `total` bytes, made by `make` when the one held is smaller. None when
    /// `make` fails, and then none is held, so the next frame makes one whatever its size.
    fn reserve(&mut self, total: usize, make: impl FnOnce(usize) -> Option<CopyBuf>) -> Option<()> {
        if self.cap < total {
            self.buf = None;
            self.cap = 0;
            self.buf = Some(make(total)?);
            self.cap = total;
        }
        Some(())
    }
}

/// Arena memory a frame owns. Each host block has its arena offset and length.
pub enum Owned {
    Block(u64, u64),
    /// Memory a binding allocated in the arena and keeps alive until `release(ctx)`.
    Adopted(unsafe extern "C" fn(*mut c_void), *mut c_void, u64, u64),
    /// A block of the GPU arena: its offset and length.
    Gpu(&'static GpuArena, u64, u64),
}

impl Owned {
    /// The block's entry in its frame's list.
    pub(super) fn entry(&self) -> BlockRef {
        let (base, off, len) = match *self {
            Owned::Block(off, len) | Owned::Adopted(_, _, off, len) => (arena::HEAP_POS, off, len),
            Owned::Gpu(_, off, len) => (arena::GPU_POS, off, len),
        };
        BlockRef {
            pos: base + off,
            len,
        }
    }
}

// SAFETY: the adopter promises its release may run on whichever thread claims the slot.
unsafe impl Send for Owned {}

/// A slot whose work nobody waited for yet, kept until it is done. It keeps the channel too, as a
/// failed fence does, so the mapping and the reader number stay while the device may use them.
pub(super) struct Deferred {
    pub(super) late: Late,
    pub(super) slot: u32,
    /// A release's view ticket; a commit has none.
    pub(super) ticket: u64,
    pub(super) seam: Seam,
    /// A timed-out release, counted in `leases_leaked` meanwhile; a deferred one is not.
    pub(super) leaked: bool,
    /// A fence that ran out of time, counted as failed then; work nobody waited for is not.
    pub(super) counted: bool,
    pub(super) keep: Arc<ChannelShared>,
}

impl Deferred {
    pub(super) fn orphan(self) {
        let late = self.late.clone();
        late.hand_off(Box::new(Orphaned(self)));
    }
}

/// Deferred work whose channel went first, let go on the reaper once it is done (`Late::hand_off`).
/// A claim that was never published is given back then, so the publisher's drop, which letting go
/// may run, frees the slot's arena blocks; held claimed, the slot would keep them for the process's
/// life. A borrow is given back then too: another subscription of the process keeps the subscriber
/// number, so the publisher cannot reclaim it as a dead subscriber's.
struct Orphaned(Deferred);

impl Drop for Orphaned {
    fn drop(&mut self) {
        let d = &self.0;
        if !d.late.done() || d.late.failed() {
            return;
        }
        match d.seam {
            Seam::Commit => d.keep.abort(d.slot),
            Seam::Release => {
                if d.leaked {
                    d.keep.leases_leaked.fetch_sub(1, Ordering::Release); // order: leases_leaked
                }
                ledger::fenced(d.keep.trace_handle(), d.slot);
                d.keep.end_borrow(d.slot, d.ticket);
            }
        }
    }
}

impl ChannelShared {
    /// The publisher set `Alloc::Slot`.
    pub(super) fn slot_only(&self) -> bool {
        self.slot_only.load(Ordering::Relaxed)
    }

    pub(super) fn new(seg: Arc<Segment>, stamp_offset: i32) -> ChannelShared {
        sys::watch_fork();
        crate::dev::prime();
        ChannelShared {
            born: sys::fork_gen(),
            trace_name: CString::new(seg.name()).unwrap_or_default(),
            stamp_offset,
            seg,
            lease: OnceLock::new(),
            next_ticket: AtomicU64::new(1),
            concurrent: AtomicBool::new(false),
            commit_turn: PiMutex::new(()),
            dropped: AtomicU64::new(0),
            outstanding: AtomicU32::new(0),
            release_waker: PiMutex::new(Weak::new()),
            release_armed: AtomicBool::new(false),
            last_sweep_ns: AtomicU64::new(0),
            reclaiming: PiMutex::new(()),
            gpu: None,
            leases_leaked: AtomicU32::new(0),
            misreleased: AtomicU64::new(0),
            late: PiMutex::new(Vec::new()),
            reaping: PiMutex::new(Vec::new()),
            late_count: AtomicU32::new(0),
            orphaned_late: AtomicBool::new(false),
            gpu_waker: PiMutex::new(Weak::new()),
            gpu_waker_of: AtomicUsize::new(0),
            owned: PiMutex::new(Vec::new()),
            owned_slots: AtomicU32::new(0),
            arena_refused: AtomicU64::new(0),
            filled: false,
            fill_start: AtomicU32::new(0),
            want_slot: AtomicBool::new(false),
            slot_only: AtomicBool::new(false),
            grow: OnceLock::new(),
            watched: OnceLock::new(),
            arena_map: OnceLock::new(),
            gpu_arena: OnceLock::new(),
            gpu_import: OnceLock::new(),
            copies: PiMutex::new(Vec::new()),
            copy_stream: OnceLock::new(),
            held: AtomicU32::new(0),
        }
    }

    /// The frame `ticket` in `slot` with its GPU blocks (from `list`, the frame's) copied from
    /// `m` to this subscriber's pinned memory, once per frame. The view's borrow keeps the
    /// publisher from freeing the blocks meanwhile. None when the list names bytes `m` has not
    /// imported, or the driver refused.
    pub(super) fn copy_gpu_blocks(
        &self,
        slot: u32,
        ticket: u64,
        m: &GpuArenaImport,
        list: &[u8],
    ) -> Option<GpuHeap> {
        if self.inherited() {
            return None;
        }
        let stream = self
            .copy_stream
            .get_or_init(|| Stream::on_device(m.ordinal()).ok())
            .as_ref()?;
        let src = Source {
            from: arena::GPU_POS,
            to: u64::MAX,
            size: m.mapped_bytes(),
        };
        let blocks = self.copy_blocks(
            slot,
            ticket,
            list,
            src,
            |bytes| {
                gpu::HostBuffer::new(bytes, bytes, bytes, m.ordinal())
                    .ok()
                    .map(CopyBuf::Host)
            },
            |b| {
                #[allow(clippy::cast_possible_truncation)]
                stream.copy_to_host(
                    b.host.cast_mut(),
                    m.device_ptr(b.off - arena::GPU_POS),
                    b.len as usize,
                )
            },
            || stream.wait(),
        )?;
        Some(GpuHeap {
            size: m.mapped_bytes(),
            ..blocks
        })
    }

    /// A discrete GPU subscriber of host slots, which reads its own device copy of each frame.
    pub(super) fn stages_to_device(&self) -> bool {
        self.gpu
            .as_ref()
            .is_some_and(|g| matches!(g.staged, Staged::Device(_)))
    }

    /// The frame `ticket` in `slot` with its host arena blocks (from `list`) copied from the
    /// mapping `heap` to this discrete GPU subscriber's device memory, once per frame. The copies
    /// are queued on the channel's stream, which the subscriber's work follows. None without such
    /// a stream, when the list names bytes outside `heap`, or the driver refused.
    pub(super) fn copy_host_blocks(
        &self,
        slot: u32,
        ticket: u64,
        heap: &[u8],
        list: &[u8],
    ) -> Option<GpuHeap> {
        let g = self.gpu.as_ref().filter(|_| self.stages_to_device())?;
        if self.inherited() {
            return None;
        }
        let src = Source {
            from: arena::HEAP_POS,
            to: arena::GPU_POS,
            size: heap.len(),
        };
        self.copy_blocks(
            slot,
            ticket,
            list,
            src,
            |bytes| {
                gpu::DeviceBuffer::new(bytes, bytes, g.stream.device())
                    .ok()
                    .map(CopyBuf::Device)
            },
            |b| {
                #[allow(clippy::cast_possible_truncation)]
                let (at, len) = ((b.off - arena::HEAP_POS) as usize, b.len as usize);
                // SAFETY: copy_blocks checked the block against the mapping's length.
                let from = unsafe { heap.as_ptr().add(at) };
                g.stream.copy_to_device(b.device, from, len)
            },
            || true,
        )
    }

    /// The blocks of `list` inside `src` copied by `copy` into `make`'s buffer, unless `ticket`'s
    /// already are; `done` then waits for them where the caller needs that.
    #[allow(clippy::too_many_arguments)]
    fn copy_blocks(
        &self,
        slot: u32,
        ticket: u64,
        list: &[u8],
        src: Source,
        make: impl FnOnce(usize) -> Option<CopyBuf>,
        copy: impl Fn(&GpuBlock) -> bool,
        done: impl FnOnce() -> bool,
    ) -> Option<GpuHeap> {
        let mut copies = self.copies.lock();
        if copies.is_empty() {
            copies.resize_with(self.seg.layout().slot_count as usize, SlotCopy::default);
        }
        let c = copies.get_mut(slot as usize)?;
        if c.ticket != ticket {
            c.ticket = 0;
            c.blocks.clear();
            let mut total = 0usize;
            for e in arena::entries_in(list, src.from, src.to, src.size) {
                let (off, len) = e?;
                c.blocks.push(GpuBlock {
                    off,
                    len,
                    host: std::ptr::null(),
                    device: 0,
                });
                total = total
                    .checked_next_multiple_of(COPY_ALIGN)?
                    .checked_add(usize::try_from(len).ok()?)?;
            }
            c.reserve(total, make)?;
            let mut place = 0usize;
            for b in &mut c.blocks {
                place = place.next_multiple_of(COPY_ALIGN);
                match &c.buf {
                    // SAFETY: the place is inside total, which the buffer holds.
                    Some(CopyBuf::Host(h)) => b.host = unsafe { h.base().add(place) },
                    Some(CopyBuf::Device(d)) => b.device = d.base() + place as u64,
                    None => {}
                }
                #[allow(clippy::cast_possible_truncation)]
                {
                    place += b.len as usize;
                }
                if !copy(b) {
                    return None;
                }
            }
            if !done() {
                return None;
            }
            c.ticket = ticket;
        }
        Some(GpuHeap {
            blocks: c.blocks.as_ptr(),
            count: c.blocks.len(),
            ..GpuHeap::default()
        })
    }

    /// The frame `ticket` in `slot` with its host arena blocks (from `list`) read in place by this
    /// subscriber of registered host slots, an integrated GPU's: each block's device address in
    /// the arena's registration, which is made to reach as far as the blocks do. The registration
    /// is made with `copies` let go, so no lock is held under another. None for another
    /// subscriber, when the list names bytes outside the mapping, or the arena has no device
    /// address.
    pub(super) fn map_host_blocks(&self, slot: u32, ticket: u64, list: &[u8]) -> Option<GpuHeap> {
        let g = self
            .gpu
            .as_ref()
            .filter(|g| matches!(g.staged, Staged::Registered))?;
        let m = self.arena_map.get()?;
        if self.inherited() {
            return None;
        }
        let size = m.bytes().len();
        let held = |copies: &mut Vec<SlotCopy>| {
            if copies.is_empty() {
                copies.resize_with(self.seg.layout().slot_count as usize, SlotCopy::default);
            }
            let c = copies.get(slot as usize)?;
            (c.ticket == ticket).then(|| GpuHeap {
                blocks: c.blocks.as_ptr(),
                count: c.blocks.len(),
                ..GpuHeap::default()
            })
        };
        if let Some(h) = held(&mut self.copies.lock()) {
            return Some(h);
        }
        // Read once: the addresses handed out are of the blocks the registration was made for.
        let blocks: Vec<_> = arena::entries_in(list, arena::HEAP_POS, arena::GPU_POS, size)
            .collect::<Option<_>>()?;
        let end = blocks
            .iter()
            .map(|(off, len)| off - arena::HEAP_POS + len)
            .max();
        let base = m.device_reach(usize::try_from(end.unwrap_or(0)).ok()?, g.stream.device());
        if base == 0 {
            return None;
        }
        let mut copies = self.copies.lock();
        if let Some(h) = held(&mut copies) {
            return Some(h);
        }
        let c = copies.get_mut(slot as usize)?;
        c.ticket = 0;
        c.blocks.clear();
        for (off, len) in blocks {
            c.blocks.push(GpuBlock {
                off,
                len,
                host: std::ptr::null(),
                device: base + (off - arena::HEAP_POS),
            });
        }
        c.ticket = ticket;
        Some(GpuHeap {
            blocks: c.blocks.as_ptr(),
            count: c.blocks.len(),
            ..GpuHeap::default()
        })
    }

    /// A publisher's GPU arena: host slots on a channel that declared a stream. None elsewhere,
    /// and when the arena is off or could not be made.
    pub(super) fn gpu_arena(&self) -> Option<&'static GpuArena> {
        *self.gpu_arena.get_or_init(|| {
            let g = self.gpu.as_ref()?;
            if !self.seg.host_payload() || !g.stream.declared() {
                return None;
            }
            gpu_arena(g.stream.device())
                .inspect_err(|e| eprintln!("flux: no GPU arena, so device fields are refused: {e}"))
                .ok()
        })
    }

    /// Names the host arena in the control header, once: before the commit of the first frame with
    /// a block there, whose ticket a subscriber reads first. Under `owned`, as `name_gpu_arena`.
    pub(super) fn name_host_arena(&self, a: &arena::Arena) {
        let at = self.seg.ctrl().arenas.host.get();
        // SAFETY: only this publisher writes it, under `owned`.
        if unsafe { (*at)[0] } == 0 {
            // SAFETY: as above, and no subscriber reads it before a frame says it is there.
            unsafe { at.write(a.key()) };
        }
    }

    pub(super) fn name_gpu_arena(&self, g: &GpuArena) {
        let at = self.seg.ctrl().arenas.gpu.get();
        // SAFETY: only this publisher writes it, under `owned`.
        if unsafe { *at }.iter().all(|&b| b == 0) {
            // SAFETY: as `name_host_arena`'s.
            unsafe { at.write(g.frame().encode()) };
        }
    }

    pub(super) fn own(&self, slot: u32, o: Owned) {
        let mut owned = self.owned.lock();
        if owned.is_empty() {
            owned.resize_with(self.seg.layout().slot_count as usize, Vec::new);
        }
        if let Some(v) = owned.get_mut(slot as usize) {
            if v.is_empty() {
                self.owned_slots.fetch_add(1, Ordering::Relaxed);
            }
            v.push(o);
        }
    }

    /// The block of an arena allocation for this channel. The first refusal is logged with why,
    /// later ones are counted, and the next block given ends them with a line of its own.
    pub(super) fn arena_block(
        &self,
        r: std::result::Result<u64, arena::Refusal>,
        a: &arena::Arena,
        bytes: usize,
    ) -> Option<u64> {
        if let Some(line) = self.arena_note(&r, a.name(), bytes) {
            eprintln!("{line}");
        }
        r.ok()
    }

    pub(super) fn arena_note(
        &self,
        r: &std::result::Result<u64, arena::Refusal>,
        arena: &str,
        bytes: usize,
    ) -> Option<String> {
        let name = self.seg.name();
        match r {
            Ok(_) if self.arena_refused.load(Ordering::Relaxed) == 0 => None,
            Ok(_) => {
                let n = self.arena_refused.swap(0, Ordering::Relaxed);
                (n != 0).then(|| {
                    format!("flux: {name}: the arena {arena} gives blocks again, {n} were refused")
                })
            }
            Err(why) => (self.arena_refused.fetch_add(1, Ordering::Relaxed) == 0).then(|| {
                format!(
                    "flux: {name}: the arena {arena} refused a block of {bytes} bytes: {why}. \
                     Frames that need the arena fail as too large until it has room; later \
                     refusals are counted, not logged"
                )
            }),
        }
    }

    /// Whether any slot owns arena memory: false lets a channel that never used the arena skip
    /// the lock.
    pub(super) fn may_own(&self) -> bool {
        self.owned_slots.load(Ordering::Relaxed) != 0
    }

    /// An aborted loan of a slot that owns GPU arena blocks: work it queued on the stream may still
    /// write them, and the next claim of the slot frees them to any channel of the process. So
    /// the slot stays claimed until the stream passes this point, as a late commit's does, or the
    /// stream is waited for here when no mark can be had. False: abort now.
    pub(super) fn hold_aborted(self: &Arc<Self>, slot: u32) -> bool {
        let Some(g) = &self.gpu else {
            return false;
        };
        let owns_gpu = self.may_own()
            && self
                .owned
                .lock()
                .get(slot as usize)
                .is_some_and(|v| v.iter().any(|o| matches!(o, Owned::Gpu(..))));
        if !owns_gpu || self.inherited() {
            return false;
        }
        if let Some(late) = g.stream.mark(self.waker()) {
            self.defer(late, slot, 0, Seam::Commit, false, false);
            return true;
        }
        let _ = g.stream.wait();
        false
    }

    pub(super) fn owns_any(&self, slot: u32) -> bool {
        self.may_own()
            && self
                .owned
                .lock()
                .get(slot as usize)
                .is_some_and(|v| !v.is_empty())
    }

    /// Outside the lock: a release may run a binding's code, which may publish.
    pub(super) fn free_owned(&self, slot: u32) {
        if !self.may_own() {
            return;
        }
        let mut list = match self.owned.lock().get_mut(slot as usize) {
            Some(v) if !v.is_empty() => std::mem::take(v),
            _ => return,
        };
        self.owned_slots.fetch_sub(1, Ordering::Relaxed);
        // The next frame here may own none. Only a slot that owns blocks has any listed.
        // SAFETY: the claim makes this the only access to the slot's header fields.
        let listed = unsafe { &mut *self.seg.slot(slot).blocks.get() };
        listed.arenas = 0;
        listed.count = 0;
        free_all(&mut list);
        // Back with its capacity, so the slot's next frame records its blocks without allocating.
        // Nothing owns this slot meanwhile: its claim is this call's.
        if let Some(v) = self.owned.lock().get_mut(slot as usize) {
            *v = list;
        }
    }

    /// Judges the stream against the payload and makes it device-addressable. Every refusal is
    /// permanent: retrying never turns a host payload into a device one.
    /// A publisher's host payload is the CPU's to write, so a discrete GPU gets no copy of it: its
    /// device data goes to the GPU arena.
    pub(super) fn attach_device(
        &mut self,
        stream: &Stream,
        stats: &Arc<FenceStats>,
        publisher: bool,
    ) -> Result<()> {
        if !stream.declared() {
            if self.seg.host_payload() {
                return Ok(());
            }
            return self.attach_host_copy(stats);
        }
        let seg = &self.seg;
        let route = gpu::require_route(stream.device())?.route;
        let mut staged = Staged::InPlace;
        // Slot by slot, as slots get memory (`SlotRegistrations`).
        // A subscriber's image slot is registered at its first use, once `reach` has mapped it.
        let ready = if seg.header().image_payload() && !publisher {
            0
        } else {
            seg.slots_ready()
        };
        let register = || {
            seg.device_payload(|| {
                SlotRegistrations::new(
                    seg.payload(0),
                    seg.layout().payload_stride(),
                    seg.layout().slot_count,
                    ready,
                    seg.payload_readonly(),
                    stream.device(),
                    seg.image_devices(),
                )
                .map(DevicePayload::Registered)
            })
        };
        let base = if seg.host_payload() {
            match route {
                Route::ShmDirect => seg.payload(0) as u64,
                Route::ShmRegistered => {
                    register()?;
                    staged = Staged::Registered;
                    0
                }
                Route::DeviceHandle | Route::None if publisher => 0,
                // A discrete GPU reads host memory across `PCIe` at every access, so the frame is
                // copied once. Registering the mapping keeps that copy off the calling thread.
                Route::DeviceHandle | Route::None => {
                    if !seg.payload_readonly() || gpu::registers_read_only(stream.device()) {
                        register()?;
                    }
                    let buf = gpu::DeviceBuffer::new(
                        seg.layout().payload_bytes(),
                        self.ready_bytes(),
                        stream.device(),
                    )?;
                    let base = buf.base();
                    staged = Staged::Device(buf);
                    base
                }
            }
        } else {
            if route != Route::DeviceHandle {
                return Err(Error::Mismatch(format!(
                    "the payload of '{}' is a device allocation, which this host's {route} route \
                     does not import",
                    seg.name()
                )));
            }
            let ordinal = self.payload_device()?;
            if ordinal != stream.device() {
                return Err(Error::Mismatch(format!(
                    "the payload of '{}' is on device {ordinal} and the stream on device {}, \
                     which cannot reach it",
                    seg.name(),
                    stream.device()
                )));
            }
            self.import(ordinal)?
        };
        self.gpu = Some(GpuState {
            stream: stream.clone(),
            base,
            stats: Arc::clone(stats),
            staged,
        });
        Ok(())
    }

    /// A host subscriber of a device payload: the payload is imported and each take copies the
    /// frame to pinned host memory of this subscriber's.
    pub(super) fn attach_host_copy(&mut self, stats: &Arc<FenceStats>) -> Result<()> {
        let ordinal = self.payload_device()?;
        let route = gpu::require_route(ordinal)?.route;
        if route != Route::DeviceHandle {
            return Err(Error::Mismatch(format!(
                "the payload of '{}' is a device allocation, which this host's {route} route does \
                 not import",
                self.seg.name()
            )));
        }
        let from = self.import(ordinal)?;
        let buf = gpu::HostBuffer::new(
            self.seg.layout().payload_bytes(),
            self.seg.layout().payload_stride(),
            self.ready_bytes(),
            ordinal,
        )?;
        self.gpu = Some(GpuState {
            stream: Stream::on_device(ordinal)?,
            base: 0,
            stats: Arc::clone(stats),
            staged: Staged::Host { buf, from },
        });
        Ok(())
    }

    /// This process's ordinal of the device the payload was allocated on.
    pub(super) fn payload_device(&self) -> Result<i32> {
        gpu::device_for_uuid(&self.seg.header().device_uuid).ok_or_else(|| {
            Error::Mismatch(format!(
                "the payload of '{}' is in GPU memory, and no device in this process has the UUID \
                 it was allocated on",
                self.seg.name()
            ))
        })
    }

    pub(super) fn import(&self, ordinal: i32) -> Result<u64> {
        let seg = &self.seg;
        Ok(seg
            .device_payload(|| {
                gpu::DeviceImport::open(
                    &gpu::endpoint(seg.id()),
                    seg.layout().payload_bytes(),
                    seg.layout().payload_stride(),
                    self.ready_bytes(),
                    ordinal,
                )
                .map(DevicePayload::Imported)
            })?
            .base())
    }

    /// The payload bytes of the slots with memory now.
    fn ready_bytes(&self) -> usize {
        self.seg.slots_ready() as usize * self.seg.layout().payload_stride()
    }

    pub(super) fn slot_offset(&self, slot: u32) -> usize {
        slot as usize * self.seg.layout().payload_stride()
    }

    /// 0 also for a publisher's host slots on a discrete GPU, which the device does not read.
    pub(super) fn device_ptr(&self, slot: u32) -> u64 {
        match &self.gpu {
            Some(g) if matches!(g.staged, Staged::Registered) => {
                self.seg.registrations().map_or(0, |r| r.device_ptr(slot))
            }
            Some(g) if g.base != 0 && !matches!(g.staged, Staged::Host { .. }) => {
                g.base + self.slot_offset(slot) as u64
            }
            _ => 0,
        }
    }

    pub(super) fn stream(&self) -> Stream {
        match &self.gpu {
            Some(g) if !matches!(g.staged, Staged::Host { .. }) => g.stream.clone(),
            _ => Stream::default(),
        }
    }

    /// The bytes of `slot` the host reads: the mapping, or this subscriber's copy of a device
    /// payload.
    pub(super) fn host_slot(&self, slot: u32) -> Option<*mut u8> {
        if self.seg.host_payload() {
            return Some(self.seg.payload(slot));
        }
        match &self.gpu {
            Some(GpuState {
                staged: Staged::Host { buf, .. },
                ..
            }) => {
                // SAFETY: the copy is payload_bytes long, as the payload.
                Some(unsafe { buf.base().add(self.slot_offset(slot)) })
            }
            _ => None,
        }
    }

    pub(super) fn memory(&self, slot: u32, size: usize) -> Memory {
        let host_ptr = self.host_slot(slot).unwrap_or(std::ptr::null_mut());
        let device_ptr = self.device_ptr(slot);
        // A discrete GPU's subscriber of a host payload reads its own device copy.
        let device_type = if device_ptr == 0 {
            Memory::CPU
        } else if host_ptr.is_null() || self.stages_to_device() {
            Memory::CUDA
        } else {
            Memory::CUDA_HOST
        };
        let device_id = match &self.gpu {
            Some(g) if device_ptr != 0 => g.stream.device(),
            _ => 0,
        };
        Memory {
            device_type,
            device_id,
            host_ptr,
            device_ptr,
            size,
        }
    }

    #[cfg(test)]
    pub(super) fn device_copy_backed(&self) -> usize {
        match &self.gpu {
            Some(GpuState {
                staged: Staged::Device(buf),
                ..
            }) => buf.backed(),
            _ => 0,
        }
    }

    /// Whether this subscriber reaches `slot`: its import of a device payload and its copy have
    /// memory there, mapped or given now if not, and a registered slot its registration. False when
    /// the device refused or the publisher's chunks have not come: nothing was copied, so the
    /// borrow can go back.
    pub(super) fn reach(&self, slot: u32) -> bool {
        if !self.seg.reach_image(slot) {
            return false;
        }
        let end = self.slot_offset(slot) + self.seg.layout().payload_stride();
        if let Some(i) = self.seg.imported()
            && i.reach(end).is_err()
        {
            return false;
        }
        match &self.gpu {
            Some(GpuState {
                staged: Staged::Device(buf),
                ..
            }) => buf.back(end).is_ok(),
            Some(GpuState {
                staged: Staged::Host { buf, .. },
                ..
            }) => buf.back(end).is_ok(),
            Some(GpuState {
                staged: Staged::Registered,
                ..
            }) => self.device_ptr(slot) != 0,
            _ => true,
        }
    }

    /// Copies the borrowed `slot` to where this subscriber reads it. A host copy is waited for
    /// here, since the caller reads it once the take returns; a device copy is queued on the
    /// channel's stream, which the caller's work follows. False once the driver refused, when the
    /// copy may have run in part.
    pub(super) fn stage(&self, slot: u32, nbytes: usize) -> bool {
        let Some(g) = &self.gpu else {
            return true;
        };
        let at = self.slot_offset(slot);
        match &g.staged {
            // In place, or registered by `reach`.
            Staged::InPlace | Staged::Registered => true,
            Staged::Device(buf) => {
                // Pinned, the copy leaves the calling thread; a slot that will not pin is copied
                // anyway.
                if let Some(r) = self.seg.registrations() {
                    let _ = r.slot(slot);
                }
                g.stream
                    .copy_to_device(buf.base() + at as u64, self.seg.payload(slot), nbytes)
            }
            Staged::Host { buf, from } => {
                // SAFETY: at + nbytes is inside the copy, as inside the payload.
                let to = unsafe { buf.base().add(at) };
                g.stream.copy_to_host(to, from + at as u64, nbytes) && g.stream.wait()
            }
        }
    }

    /// Before a commit or a release declares done what the stream may still be doing. A forked
    /// child has no CUDA and returns no borrow anyway. After a sticky error the driver is not
    /// asked: it would answer with that error, and another context's stream might not.
    pub(super) fn fence(&self, seam: Seam) -> Fenced {
        match &self.gpu {
            Some(g) if !self.inherited() => {
                if gpu::wedged().is_some() {
                    g.stats.count_failed();
                    return Fenced::Failed;
                }
                g.stats.fence(&g.stream, seam, self.waker())
            }
            _ => Fenced::Done,
        }
    }

    pub(super) fn waker(&self) -> Weak<Control> {
        self.gpu_waker.lock().clone()
    }

    /// A deferred release's mark, or None to wait as usual: no stream, a forked child, or a mark
    /// the driver refused.
    pub(super) fn defer_release(&self) -> Option<Late> {
        let g = self.gpu.as_ref()?;
        if self.inherited() || !g.stats.deferred.load(Ordering::Relaxed) {
            return None;
        }
        g.stream.mark(self.waker())
    }

    pub(super) fn defer(
        self: &Arc<Self>,
        late: Late,
        slot: u32,
        ticket: u64,
        seam: Seam,
        leaked: bool,
        counted: bool,
    ) {
        let keep = Arc::clone(self);
        let d = Deferred {
            late,
            slot,
            ticket,
            seam,
            leaked,
            counted,
            keep,
        };
        let mut l = self.late.lock();
        if self.orphaned_late.load(Ordering::Relaxed) {
            drop(l);
            d.orphan();
            return;
        }
        l.push(d);
        self.late_count.fetch_add(1, Ordering::Release); // order: late_count
    }

    /// The channel is going: what it already reaped is given back here, on its thread; the rest
    /// is handed to the waiter and let go on the reaper once done (`Orphaned`).
    pub(super) fn orphan_late(&self) {
        self.reap_late();
        let pending = {
            let mut l = self.late.lock();
            self.orphaned_late.store(true, Ordering::Relaxed);
            std::mem::take(&mut *l)
        };
        for d in pending {
            d.orphan();
        }
    }

    /// Gives back what deferred work held once it is done: a borrow, or a claim that was never
    /// published. Work that failed keeps its slot for the process's life, as a failed fence does.
    pub(super) fn reap_late(&self) {
        // order: late_count
        if self.late_count.load(Ordering::Acquire) == 0 {
            return;
        }
        // Asked with the lock let go: `done` may call into the driver, and a release on another
        // thread takes this lock to defer. Only this channel's thread reaps, so what it took out
        // is its alone.
        let mut work = self.reaping.lock();
        std::mem::swap(&mut *self.late.lock(), &mut *work);
        let mut n = 0u32;
        for d in work.drain(..) {
            if !d.late.done() && !d.late.failed() {
                self.late.lock().push(d);
                continue;
            }
            n += 1;
            if d.late.failed() {
                if d.seam == Seam::Release {
                    ledger::kept(self.trace_handle(), d.slot);
                }
                if !d.leaked && d.seam == Seam::Release {
                    self.leases_leaked.fetch_add(1, Ordering::Release); // order: leases_leaked
                }
                if !d.counted
                    && let Some(g) = &self.gpu
                {
                    g.stats.count_failed();
                }
                if d.seam == Seam::Release {
                    self.release_failed(d.slot);
                }
                std::mem::forget(d.keep);
                continue;
            }
            match d.seam {
                Seam::Release => {
                    if d.leaked {
                        self.leases_leaked.fetch_sub(1, Ordering::Release); // order: leases_leaked
                    }
                    ledger::fenced(self.trace_handle(), d.slot);
                    self.end_borrow(d.slot, d.ticket);
                }
                Seam::Commit => self.abort(d.slot),
            }
        }
        self.late_count.fetch_sub(n, Ordering::Release); // order: late_count
    }

    pub(super) fn trace_handle(&self) -> *const c_void {
        std::ptr::from_ref(self).cast()
    }

    /// After the Arc exists: the event names the channel by its address.
    pub(super) fn traced(self: Arc<Self>) -> Arc<Self> {
        let id = self.seg.id();
        let l = self.seg.layout();
        event!(flux_trace_channel_init(
            self.trace_handle(),
            id.dev,
            id.ino,
            self.trace_name.as_ptr(),
            i32::from(self.seg.is_publisher()),
            l.slot_count,
            l.slot_size,
            self.stamp_offset,
        ));
        self
    }

    /// The `header.stamp` of the frame in `slot`, in nanoseconds: None when the type has none or
    /// the frame is too short or in device memory. The caller owns the slot: claimed or borrowed.
    pub(super) fn stamp(&self, slot: u32, nbytes: u64) -> Option<i64> {
        let at = usize::try_from(self.stamp_offset).ok()?;
        let base = self.host_slot(slot)?;
        if at as u64 + 8 > nbytes {
            return None;
        }
        // SAFETY: at + 8 <= nbytes <= slot_size: inside the slot.
        let p = unsafe { base.add(at) };
        // SAFETY: the caller owns the slot, so nobody writes it meanwhile.
        let b = unsafe { std::ptr::read_unaligned(p.cast::<[u8; 8]>()) };
        let sec = i64::from(i32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        let nanosec = i64::from(u32::from_le_bytes([b[4], b[5], b[6], b[7]]));
        Some(sec.saturating_mul(1_000_000_000).saturating_add(nanosec))
    }

    pub(super) fn inherited(&self) -> bool {
        sys::fork_gen() != self.born
    }

    pub(super) fn gpu_wedged(&self) -> bool {
        self.gpu.is_some() && gpu::wedged().is_some()
    }

    pub(super) fn index(&self) -> u32 {
        self.lease.get().map_or(0, |l| l.index)
    }

    pub(super) fn reader(&self, slot: u32) -> &AtomicU32 {
        self.seg.reader(slot, self.index())
    }

    /// Whether `s` is claimed or a reader holds it, read as `try_claim` first reads it.
    pub(super) fn held(&self, s: u32) -> bool {
        let readers = self.seg.readers(s);
        self.seg.slot(s).commit_ticket.load(Ordering::Relaxed) == TICKET_CLAIMED
            // order: readers
            || !readers_free(readers, self.seg.readers_in_use(Ordering::Acquire), Ordering::Acquire)
    }

    /// Claims `s` if no reader holds it, and leaves it as it was otherwise.
    pub(super) fn try_claim(&self, s: u32) -> bool {
        try_claim(self.seg.slot(s), self.seg.readers(s), |o| {
            self.seg.readers_in_use(o)
        })
    }

    /// When starved, and at most once a `SWEEP_NS` while anyone is parked. A number whose byte
    /// lock can be taken belongs to a dead process.
    pub(super) fn reclaim_dead(&self) -> bool {
        let Some(fd) = self.seg.publisher_fd() else {
            return false;
        };
        let _reclaiming = self.reclaiming.lock();
        let slots = self.seg.layout().slot_count;
        let mut reclaimed = false;
        #[allow(clippy::cast_possible_truncation)]
        let numbers = self.seg.readers_in_use(Ordering::Acquire) as u32; // order: readers_high
        for i in 0..numbers {
            let held = self.seg.waiter(i).load(Ordering::Acquire) != 0 // order: waiters
                // order: readers
                || (0..slots).any(|s| self.seg.reader(s, i).load(Ordering::Acquire) != 0);
            if !held || !sys::lock_write(fd, reader_lock_byte(i)) {
                continue;
            }
            self.seg.clear_reader(i);
            sys::unlock(fd, reader_lock_byte(i));
            reclaimed = true;
        }
        reclaimed
    }

    /// A commit's ticket, its index entry and slot ticket, then `latest`: the ticket and the time
    /// it was given. Under `commit_turn` when commits may overlap.
    #[allow(
        clippy::inline_always,
        reason = "two callers in one function, one of them under the lock; a call would cost every commit"
    )]
    #[inline(always)]
    fn put(&self, s: u32, sl: &SlotHeader) -> (u64, u64) {
        let ticket = self.next_ticket.fetch_add(1, Ordering::Relaxed);
        #[cfg(test)]
        hook(&AFTER_TICKET);
        let now = sys::monotonic_ns();
        sl.publish_ns.store(now, Ordering::Relaxed);
        self.seg.index_entry(ticket).store(s, Ordering::Relaxed);
        sl.commit_ticket.store(ticket, Ordering::Release); // order: ticket
        #[cfg(test)]
        if let Some(f) = BEFORE_LATEST.take() {
            f();
        }
        // Commits may overlap: a store from the older ticket landing last would hide the newer
        // frame, since a take reads up to `latest`.
        let before = self.seg.ctrl().latest.fetch_max(ticket, Ordering::Release); // order: latest
        if before > ticket {
            self.overtaken(ticket);
        }
        (ticket, now)
    }

    pub(super) fn finish_commit(&self, s: u32, meta: &FrameMeta) {
        let sl = self.seg.slot(s);
        // SAFETY: the slot is claimed, so no reader holds or reads this meta.
        unsafe { sl.meta.get().write(*meta) };
        // While claimed: once the ticket is out, the next claim may rewrite the payload.
        #[cfg(not(flux_trace_off))]
        let stamp = self.stamp(s, meta.nbytes).unwrap_or(0);
        #[cfg(flux_trace_off)]
        let stamp = 0_i64;
        let (ticket, now) = if self.concurrent.load(Ordering::Relaxed) {
            let _turn = self.commit_turn.lock();
            self.put(s, sl)
        } else {
            self.put(s, sl)
        };
        let ctrl = self.seg.ctrl();
        // Dekkers with wait(): bump, then read waiters; wait announces, then reads the word.
        ctrl.wakeup.fetch_add(1, Ordering::SeqCst); // order: wakeup
        let woke = ctrl.waiters.load(Ordering::SeqCst) > 0 // order: waiters
            || self
                .seg
                .waiters()
                .iter()
                .take(self.seg.readers_in_use(Ordering::SeqCst)) // order: readers_high
                .any(|w| w.load(Ordering::SeqCst) > 0); // order: waiters
        // Before the wake: a subscriber on an idle CPU would take, and may even publish, first.
        event!(flux_trace_commit(
            self.trace_handle(),
            ticket,
            s,
            meta.nbytes,
            i32::from(woke),
            stamp,
        ));
        if woke {
            sys::futex_wake(&ctrl.wakeup);
            // A subscriber killed while parked never takes its count back, and then every
            // publish pays the wake syscall.
            // Saturating: a commit that overtook this one may have stored a later time.
            if now.saturating_sub(self.last_sweep_ns.load(Ordering::Relaxed)) >= SWEEP_NS {
                self.last_sweep_ns.store(now, Ordering::Relaxed);
                self.reclaim_dead();
            }
        }
    }

    pub(super) fn abort(&self, s: u32) {
        if self.inherited() {
            return;
        }
        // The loan may have overwritten the bytes, so the old frame goes too.
        self.seg
            .slot(s)
            .commit_ticket
            .store(TICKET_EMPTY, Ordering::SeqCst); // order: ticket
    }

    /// A release the borrow protocol cannot have made, a view's storage copied and released twice
    /// say, is refused: it changes no count, so it can neither underflow this number's counter nor
    /// give back a borrow another view still stands on.
    pub(super) fn end_borrow(&self, slot: u32, ticket: u64) {
        if self.inherited() {
            return;
        }
        // While the borrow stands no claim succeeds, so another ticket means it was given back
        // already. A claim about to fail shows `TICKET_CLAIMED` for a moment.
        let now = self.seg.slot(slot).commit_ticket.load(Ordering::Relaxed);
        if now != ticket && now != TICKET_CLAIMED {
            self.misreleased(slot, ticket, "the slot holds another frame");
            return;
        }
        let counter = self.reader(slot);
        let prev = counter.fetch_sub(1, Ordering::Release); // order: readers
        if prev == 0 || prev >= COUNT_CORRUPT {
            // Undone. A count found at 0 is left at 1 instead: the slot stays held until the
            // segment goes, a leak rather than a rewrite under a view that still reads it.
            counter.fetch_add(if prev == 0 { 2 } else { 1 }, Ordering::Relaxed);
            self.misreleased(
                slot,
                ticket,
                "this subscriber's count on the slot was not above 0",
            );
            return;
        }
        if self.gpu.is_some() {
            ledger::returned(self.trace_handle(), slot);
        }
        // Dekkers with arm_release: drop, then read the flag; arm sets it, then reads the count.
        self.outstanding.fetch_sub(1, Ordering::SeqCst); // order: outstanding
        if self.release_armed.load(Ordering::SeqCst) // order: outstanding
            && self.release_armed.swap(false, Ordering::SeqCst) // order: outstanding
            && let Some(ctl) = self.release_waker.lock().upgrade()
        {
            ctl.poke();
        }
    }

    /// The name development mode prints; a heap channel has none.
    fn named(&self) -> &str {
        match self.seg.name() {
            "" => "(heap)",
            name => name,
        }
    }

    /// Development mode's line for a publish, loan or commit that did not go out.
    #[cold]
    pub(super) fn publish_failed(&self, why: super::Published) {
        crate::dev::failed(format_args!(
            "a publish, loan or commit on '{}' gave {why:?}",
            self.named()
        ));
    }

    /// A publisher's option: a subscriber commits nothing.
    #[cold]
    #[inline(never)]
    pub(super) fn set_concurrent(&self, on: bool) -> Result<()> {
        if !(self.seg.is_publisher() || self.seg.is_heap()) {
            return Err(Error::InvalidArgument(
                "concurrent publish is set on a publisher".into(),
            ));
        }
        self.concurrent.store(on, Ordering::Relaxed);
        Ok(())
    }

    /// Development mode's line for a commit a later one finished before: `latest` was past its
    /// ticket before the frame was in its slot, and a take in between passed over the frame.
    #[cold]
    fn overtaken(&self, ticket: u64) {
        crate::dev::failed(format_args!(
            "the commit of ticket {ticket} on '{}' finished after a later one, so a subscriber \
             may have skipped its frame: two threads commit this publisher's loans at once, \
             which needs its concurrent publish option",
            self.named()
        ));
    }

    /// Development mode's line for a take that gave nothing, for a reason no load explains.
    #[cold]
    pub(super) fn take_failed(&self, why: &dyn std::fmt::Display) {
        crate::dev::failed(format_args!(
            "a take on '{}' gave nothing: {why}",
            self.named()
        ));
    }

    /// Development mode's line for a view whose release fence failed: its borrow stays for the
    /// process's life.
    #[cold]
    pub(super) fn release_failed(&self, slot: u32) {
        crate::dev::failed(format_args!(
            "the view of slot {slot} of '{}' is not given back: its release fence failed",
            self.named()
        ));
    }

    /// A frame header this build refuses: the publisher's bug, or a peer writing over it.
    #[cold]
    pub(super) fn bad_frame(&self, slot: u32, ticket: u64) {
        crate::dev::impossible(format_args!(
            "the header of the frame of ticket {ticket} in slot {slot} of '{}' is refused: \
             its size, shape or dtype is not one this build takes",
            self.named()
        ));
    }

    #[cold]
    pub(super) fn misreleased(&self, slot: u32, ticket: u64, why: &str) {
        static WARNED: AtomicBool = AtomicBool::new(false);
        self.misreleased.fetch_add(1, Ordering::Relaxed);
        crate::dev::impossible(format_args!(
            "a release of the view of ticket {ticket} in slot {slot} of '{}' was refused: {why}",
            self.named()
        ));
        if !WARNED.swap(true, Ordering::Relaxed) {
            eprintln!(
                "flux: refused a second release of the view of ticket {ticket} in slot {slot} of \
                 '{}': {why}. Counted in misreleased(); later ones are only counted",
                self.seg.name()
            );
        }
    }

    pub(super) fn arm_release(&self, ctl: &Arc<Control>) {
        *self.release_waker.lock() = Arc::downgrade(ctl);
        self.release_armed.store(true, Ordering::SeqCst); // order: outstanding
    }

    pub fn wake_seq(&self) -> u32 {
        self.seg.ctrl().wakeup.load(Ordering::Acquire) // order: wakeup
    }

    pub fn wake_word(&self) -> &AtomicU32 {
        &self.seg.ctrl().wakeup
    }

    /// Wakes every subscriber parked on the segment, as a commit does, with no frame: for one the
    /// publisher left, so they find the new epoch.
    pub(super) fn wake_all(&self) {
        let ctrl = self.seg.ctrl();
        ctrl.wakeup.fetch_add(1, Ordering::SeqCst); // order: wakeup
        sys::futex_wake(&ctrl.wakeup);
    }

    /// One store, under this process's subscriber number if it has one, so a process killed at
    /// any point leaves nothing the sweep cannot take back.
    pub(crate) fn add_waiter(&self) -> Waiter {
        let number = self.lease.get().map(|l| l.index);
        if !self.inherited() {
            self.waiter_count(number).fetch_add(1, Ordering::SeqCst); // order: waiters
        }
        Waiter(number)
    }

    pub(crate) fn remove_waiter(&self, w: Waiter) {
        if !self.inherited() {
            self.waiter_count(w.0).fetch_sub(1, Ordering::SeqCst); // order: waiters
        }
    }

    pub(super) fn waiter_count(&self, number: Option<u32>) -> &AtomicI32 {
        number.map_or(&self.seg.ctrl().waiters, |i| self.seg.waiter(i))
    }

    /// False only on a timeout. `timeout_ns` < 0 waits forever.
    pub fn wait(&self, last_seq: u32, timeout_ns: i64) -> bool {
        let w = self.add_waiter();
        let word = &self.seg.ctrl().wakeup;
        let woken =
            // order: wakeup
            word.load(Ordering::SeqCst) != last_seq || sys::futex_wait(word, last_seq, timeout_ns);
        self.remove_waiter(w);
        woken
    }
}

impl Drop for ChannelShared {
    fn drop(&mut self) {
        if let Some(g) = &self.gpu {
            // An aborted loan's work, or a copy a take queued, can still be running on the stream:
            // it must not land in device memory freed below. A commit already waited for its own.
            // A wait that fails (a wedged GPU) frees it anyway: nothing more runs on that context.
            let _ = g.stream.wait();
            ledger::channel_gone(self.trace_handle());
        }
        // A frame left in a slot can still be taken after the publisher is gone, so its arena
        // memory goes only with a claim, which a borrow refuses. A slot still borrowed hands its
        // blocks to ORPHANS, with the mapping that says when its readers let go.
        if self.may_own() && !self.inherited() {
            let mut orphans = Vec::new();
            for s in 0..self.seg.layout().slot_count {
                if !self.owns_any(s) {
                    continue;
                }
                if self.try_claim(s) {
                    self.abort(s);
                    self.free_owned(s);
                } else if let Some(v) = self.owned.lock().get_mut(s as usize) {
                    orphans.push(Orphan {
                        area: self.seg.control_area(),
                        slot: s,
                        owned: std::mem::take(v),
                        born: self.born,
                    });
                }
            }
            if !orphans.is_empty() {
                ORPHANS.lock().append(&mut orphans);
            }
        }
        sweep_orphans();
    }
}

/// A dropped publisher's slot that was borrowed when it went, with the arena memory its frame
/// points into.
struct Orphan {
    area: ControlArea,
    slot: u32,
    owned: Vec<Owned>,
    /// The fork generation of the publisher: a forked child leaves the parent's slots alone.
    born: u32,
}

/// The process's orphans, swept when a publisher goes and when an arena has no room. A slot whose
/// reader died holding it stays here: nothing tells a gone publisher that the reader is dead.
static ORPHANS: PiMutex<Vec<Orphan>> = PiMutex::new(Vec::new());

/// Claims each orphan no reader holds any more and frees its memory. True if any was freed.
pub(crate) fn sweep_orphans() -> bool {
    let mut freed = Vec::new();
    {
        let mut orphans = ORPHANS.lock();
        let born = sys::fork_gen();
        orphans.retain_mut(|o| {
            let a = &o.area;
            if o.born != born
                || !try_claim(a.slot(o.slot), a.readers(o.slot), |order| {
                    a.readers_in_use(order)
                })
            {
                return true;
            }
            // Nobody publishes to it again; empty, the slot is not taken either.
            a.slot(o.slot)
                .commit_ticket
                .store(TICKET_EMPTY, Ordering::SeqCst); // order: ticket
            freed.push(std::mem::take(&mut o.owned));
            false
        });
    }
    // Outside the lock: a release may run a binding's code, which may publish.
    for list in &mut freed {
        free_all(list);
    }
    !freed.is_empty()
}

type Release = unsafe extern "C" fn(*mut c_void);

thread_local! {
    /// This thread keeps the releases of adopted memory back, and has some kept.
    static KEEPING: Cell<bool> = const { Cell::new(false) };
    static ANY_KEPT: Cell<bool> = const { Cell::new(false) };
    static KEPT: RefCell<Vec<(Release, *mut c_void)>> = const { RefCell::new(Vec::new()) };
}

/// From here on this thread, the releases of adopted memory wait for `release_kept`. For a
/// binding that holds a lock over its call: a release runs a binding's code, which may wait for
/// that lock, or for one a thread waiting for that lock holds.
pub fn keep_releases() {
    KEEPING.set(true);
}

/// Runs the releases kept back since `keep_releases`; from here on they run at once again.
pub fn release_kept() {
    KEEPING.set(false);
    if ANY_KEPT.replace(false) {
        run_kept();
    }
}

#[cold]
#[inline(never)]
fn run_kept() {
    // Taken out: a release may publish, and keep releases of its own.
    let Ok(mut kept) = KEPT.try_with(|k| std::mem::take(&mut *k.borrow_mut())) else {
        return;
    };
    for (release, ctx) in kept.drain(..) {
        // SAFETY: the adopter's contract.
        unsafe { release(ctx) };
    }
    // Back with its room, unless a release kept some meanwhile.
    let _ = KEPT.try_with(|k| {
        let mut k = k.borrow_mut();
        if k.capacity() == 0 {
            *k = kept;
        }
    });
}

/// Runs a release of adopted memory, or keeps it back for `release_kept`.
#[cold]
#[inline(never)]
fn release_adopted(release: Release, ctx: *mut c_void) {
    if KEEPING.get()
        && KEPT
            .try_with(|k| k.borrow_mut().push((release, ctx)))
            .is_ok()
    {
        ANY_KEPT.set(true);
        return;
    }
    // SAFETY: the adopter's contract.
    unsafe { release(ctx) };
}

fn free_all(list: &mut Vec<Owned>) {
    let a = arena::existing();
    for o in list.drain(..) {
        match o {
            Owned::Block(off, _) => {
                if let Some(a) = a {
                    a.free(off);
                }
            }
            Owned::Adopted(release, ctx, ..) => release_adopted(release, ctx),
            Owned::Gpu(a, off, _) => a.free(off),
        }
    }
}

fn readers_free(readers: &[AtomicU32], in_use: usize, order: Ordering) -> bool {
    readers.iter().take(in_use).all(|r| r.load(order) == 0)
}

/// Claims slot `sl` if none of `readers` holds it, and leaves it as it was otherwise.
/// `in_use(order)` is the segment's `readers_in_use`.
fn try_claim(sl: &SlotHeader, readers: &[AtomicU32], in_use: impl Fn(Ordering) -> usize) -> bool {
    let old = sl.commit_ticket.load(Ordering::Relaxed);
    // order: readers
    if old == TICKET_CLAIMED || !readers_free(readers, in_use(Ordering::Acquire), Ordering::Acquire)
    {
        #[cfg(test)]
        hook(&CLAIM_HELD);
        return false;
    }
    if sl
        .commit_ticket
        // order: ticket
        .compare_exchange(old, TICKET_CLAIMED, Ordering::SeqCst, Ordering::Relaxed)
        .is_err()
    {
        return false;
    }
    #[cfg(test)]
    hook(&AFTER_CLAIM_CAS);
    // order: readers
    if !readers_free(readers, in_use(Ordering::SeqCst), Ordering::SeqCst) {
        // Borrowed under us before a byte was written: the frame is still whole.
        sl.commit_ticket.store(old, Ordering::Release); // order: ticket
        return false;
    }
    true
}

#[cfg(test)]
thread_local! {
    /// Runs once on this thread between a commit's ticket and its `latest`, to order two commits.
    pub(super) static BEFORE_LATEST: std::cell::Cell<Option<Box<dyn FnOnce()>>> =
        const { std::cell::Cell::new(None) };
    /// Runs once on this thread between a commit's ticket and the frame's entry and slot ticket.
    pub(super) static AFTER_TICKET: Hook = const { std::cell::Cell::new(None) };
    /// Runs once on this thread when a claim first finds a slot held, to let go of one under it.
    pub(super) static CLAIM_HELD: Hook = const { std::cell::Cell::new(None) };
    /// Runs once on this thread between a claim's CAS and its re-check, to borrow under it.
    pub(super) static AFTER_CLAIM_CAS: Hook = const { std::cell::Cell::new(None) };
    /// Runs once on this thread when a claim starts its scan over.
    pub(super) static RESCAN: Hook = const { std::cell::Cell::new(None) };
    /// Runs once on this thread when a publisher has taken the channel made for its resize.
    pub(super) static RESIZE_TAKEN: Hook = const { std::cell::Cell::new(None) };
    /// Runs once on this thread after a take that could not attach looked for the publisher.
    pub(super) static AFTER_PROBE: Hook = const { std::cell::Cell::new(None) };
}

#[cfg(test)]
pub(super) type Hook = std::cell::Cell<Option<Box<dyn FnOnce()>>>;

/// Runs and clears `hook`. A publisher dropped while thread-locals go claims its slots, after the
/// hook itself may be gone.
#[cfg(test)]
pub(super) fn hook(hook: &'static std::thread::LocalKey<Hook>) {
    if let Some(f) = hook.try_with(Hook::take).ok().flatten() {
        f();
    }
}

/// Where an `add_waiter` counted: a lease can arrive before the matching remove.
#[derive(Clone, Copy)]
pub(crate) struct Waiter(Option<u32>);

#[cfg(test)]
mod tests {
    use super::*;

    /// A buffer that could not be made leaves none held: a later frame needing less makes one
    /// rather than copying into the buffer that went.
    #[test]
    fn a_copy_buffer_that_could_not_be_made_is_made_by_the_next_frame() {
        let host = |n| gpu::HostBuffer::new(n, n, n, 0).ok().map(CopyBuf::Host);
        let Some(first) = host(4096) else { return };
        let mut c = SlotCopy::default();
        assert!(c.reserve(4096, |_| Some(first)).is_some());
        assert!(c.reserve(8192, |_| None).is_none(), "out of memory");
        assert!(c.reserve(1024, host).is_some());
        assert!(c.buf.is_some(), "a later frame has no buffer to copy into");
    }
}
