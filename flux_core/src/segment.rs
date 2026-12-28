//! Backing memory of one channel, heap or POSIX shm. Mechanics only; naming, creation and
//! unlinking policy is in `discovery`.

#![allow(
    clippy::disallowed_types,
    reason = "the segment header words; orderings tagged `order:`"
)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use std::alloc::{self, Layout};
use std::os::fd::RawFd;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};

use crate::discovery::SignpostMap;
use crate::error::{Error, Result};
use crate::gpu::DevicePayload;
use crate::layout::{
    ControlHeader, DEFAULT_MAX_SUBSCRIBERS, HeaderConfig, INIT_READY, MAX_AUX_SIZE, MAX_SLOT_COUNT,
    MAX_SUBSCRIBERS, PAYLOAD_ALIGN, SegmentLayout, SlotHeader, StorageKind, layout_config_ok,
};
use crate::qos::MemoryPolicy;
use crate::sys::{self, LiveFd, PiMutex};

/// (dev, ino) of a shm object. Unlink and recreate binds a name to another object.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct SegmentId {
    pub dev: u64,
    pub ino: u64,
}

enum Backing {
    Heap(Layout),
    Shm,
}

/// The memory alone, apart from the publisher's claim on the name: a loaned array can outlive
/// its publisher without keeping the publisher alive to subscribers.
struct Mapping {
    base: NonNull<u8>,
    bytes: usize,
    backing: Backing,
}

// SAFETY: as Segment.
unsafe impl Send for Mapping {}
// SAFETY: as Segment.
unsafe impl Sync for Mapping {}

impl Drop for Mapping {
    fn drop(&mut self) {
        match self.backing {
            // SAFETY: allocated in create_heap with this layout; no reference outlives self.
            Backing::Heap(l) => unsafe { alloc::dealloc(self.base.as_ptr(), l) },
            // SAFETY: mapped by discovery with self.bytes; no reference outlives self.
            Backing::Shm => unsafe { sys::munmap(self.base, self.bytes) },
        }
    }
}

/// Keeps a segment's memory mapped, nothing more.
pub struct Mapped(#[allow(dead_code)] Arc<Mapping>);

/// A segment's slot headers and reader counters, apart from the publisher's claim on the name:
/// what a dropped publisher keeps of a slot still borrowed, to free its arena memory later.
pub(crate) struct ControlArea {
    map: Arc<Mapping>,
    layout: SegmentLayout,
}

impl ControlArea {
    fn slot_ptr(&self, i: u32) -> NonNull<u8> {
        // SAFETY: the mapping is a segment of this layout.
        unsafe { slot_ptr(self.map.base, &self.layout, i) }
    }

    pub(crate) fn slot(&self, i: u32) -> &SlotHeader {
        // SAFETY: an initialized SlotHeader in the mapping, which lives as long as self.
        unsafe { self.slot_ptr(i).cast::<SlotHeader>().as_ref() }
    }

    pub(crate) fn readers(&self, i: u32) -> &[AtomicU32] {
        // SAFETY: the mapping lives as long as self.
        unsafe { readers_at(self.slot_ptr(i), &self.layout) }
    }

    pub(crate) fn readers_in_use(&self, order: Ordering) -> usize {
        // SAFETY: the mapping starts with an initialized ControlHeader and lives as long as self.
        let ctrl = unsafe { self.map.base.cast::<ControlHeader>().as_ref() };
        (ctrl.readers_high.load(order) as usize).min(self.layout.max_subscribers as usize)
    }
}

/// Slot `i` of a segment of `layout` mapped at `base`.
///
/// # Safety
/// `base` maps such a segment, and `i < slot_count`.
unsafe fn slot_ptr(base: NonNull<u8>, layout: &SegmentLayout, i: u32) -> NonNull<u8> {
    debug_assert!(i < layout.slot_count);
    let off = layout.slots_offset() + i as usize * layout.slot_stride();
    // SAFETY: i < slot_count keeps the offset inside the mapping.
    unsafe { base.add(off) }
}

/// The reader counters that follow the slot header at `slot`.
///
/// # Safety
/// `slot` is a slot of a mapped segment of `layout` that outlives `'a`.
unsafe fn readers_at<'a>(slot: NonNull<u8>, layout: &SegmentLayout) -> &'a [AtomicU32] {
    // SAFETY: the counters follow the slot header inside the slot stride.
    let p = unsafe { slot.add(size_of::<SlotHeader>()) };
    // SAFETY: max_subscribers zero-initialized u32s, valid as AtomicU32, live for 'a.
    unsafe {
        std::slice::from_raw_parts(
            p.cast::<AtomicU32>().as_ptr(),
            layout.max_subscribers as usize,
        )
    }
}

pub struct Segment {
    base: NonNull<u8>,
    bytes: usize,
    layout: SegmentLayout,
    /// As checked at attach; the mapping's copy may have changed since.
    header: HeaderConfig,
    map: Arc<Mapping>,
    /// Publisher only: the segment fd holding a read lock on `PUBLISHER_LOCK_BYTE`.
    pub(crate) publisher: Option<LiveFd>,
    /// Publisher only: the signpost, holding `SIGNPOST_PUBLISHER_BYTE`. Dropped after the
    /// segment is unlinked. A resize moves it to the new segment (`take_resized`), so a loan
    /// still out on this one does not keep the lock.
    pub(crate) signpost: PiMutex<Option<Arc<SignpostMap>>>,
    name: String,
    id: SegmentId,
    payload_readonly: bool,
    /// The publisher's slots with payload memory (`ControlHeader::slots_ready`), its own count.
    ready: AtomicU32,
    /// A slot would not commit or lock as the publisher asked: it adds no more.
    grown_out: AtomicBool,
    /// The union of what the subscriptions sharing the mapping asked for, and the slots it covers.
    pages_committed: AtomicBool,
    pages_locked: AtomicBool,
    committed_to: AtomicUsize,
    locked_to: AtomicUsize,
    cover: PiMutex<()>,
    /// What makes the payload device-addressable, made once for every channel on this mapping.
    device: OnceLock<DevicePayload>,
    device_init: PiMutex<()>,
    /// An image segment's slot memory: the publisher's export, or this mapping's import of it.
    image: OnceLock<ImagePayload>,
}

pub(crate) enum ImagePayload {
    Export(crate::gpu::ImageExport),
    Import(crate::gpu::ImageImport),
}

// SAFETY: the mapping is shared memory accessed through atomics and the ticket/borrow protocol;
// nothing in Segment is tied to the creating thread.
unsafe impl Send for Segment {}
// SAFETY: as above; &Segment only hands out atomics and raw payload pointers.
unsafe impl Sync for Segment {}

impl Segment {
    pub fn create_heap(
        slot_size: u32,
        slot_count: u32,
        aux_size: u32,
        fingerprint: u64,
    ) -> Result<Segment> {
        let layout = checked_layout(slot_size, slot_count, DEFAULT_MAX_SUBSCRIBERS, aux_size)?;
        let bytes = layout.total_bytes();
        let alloc_layout = Layout::from_size_align(bytes, PAYLOAD_ALIGN)
            .map_err(|e| Error::InvalidArgument(e.to_string()))?;
        // SAFETY: bytes > 0, since every layout has a control header.
        let p = unsafe { alloc::alloc_zeroed(alloc_layout) };
        let Some(base) = NonNull::new(p) else {
            return Err(Error::io(
                "alloc",
                "heap channel",
                std::io::Error::from(std::io::ErrorKind::OutOfMemory),
            ));
        };
        // SAFETY: base is a fresh zeroed allocation of total_bytes, aligned to a page.
        let header =
            unsafe { init_header(base, layout, fingerprint, None, None, layout.slot_count) };
        Ok(Segment::adopt(
            base,
            bytes,
            header,
            Backing::Heap(alloc_layout),
            String::new(),
            SegmentId::default(),
        ))
    }

    /// `header` passed `layout_config_ok` and fits `bytes`.
    pub(crate) fn adopt_shm(
        base: NonNull<u8>,
        bytes: usize,
        header: HeaderConfig,
        name: String,
        id: SegmentId,
    ) -> Segment {
        let seg = Segment::adopt(base, bytes, header, Backing::Shm, name, id);
        seg.pin_control();
        seg
    }

    /// Whatever the `MemoryPolicy`, the control plane stays resident: a swapped-out page of it
    /// (zram on Jetson) is a major fault in take, and in `futex_wake`, which looks up the page of
    /// a shared word. Best effort: a refusal (`RLIMIT_MEMLOCK`) costs only that. The payload is
    /// left out of core dumps, where it is the bulk and rarely the evidence.
    fn pin_control(&self) {
        let control = self.layout.payload_offset().min(self.bytes);
        // SAFETY: the start of this mapping.
        unsafe { libc::mlock(self.base.as_ptr().cast(), control) };
        if control < self.bytes {
            // SAFETY: control < bytes keeps the range inside the mapping.
            let payload = unsafe { self.base.add(control) };
            // SAFETY: as above; only the dump flag of the range changes.
            unsafe {
                libc::madvise(
                    payload.as_ptr().cast(),
                    self.bytes - control,
                    libc::MADV_DONTDUMP,
                )
            };
        }
        #[cfg(debug_assertions)]
        sys::dump_shared_mappings();
    }

    fn adopt(
        base: NonNull<u8>,
        bytes: usize,
        header: HeaderConfig,
        backing: Backing,
        name: String,
        id: SegmentId,
    ) -> Segment {
        let layout = header.layout();
        // SAFETY: the mapping starts with a ControlHeader that passed layout_config_ok.
        let ready = unsafe { base.cast::<ControlHeader>().as_ref() }
            .slots_ready
            .load(Ordering::Acquire) // order: slots_ready
            .min(layout.slot_count);
        Segment {
            base,
            bytes,
            layout,
            header,
            map: Arc::new(Mapping {
                base,
                bytes,
                backing,
            }),
            publisher: None,
            signpost: PiMutex::new(None),
            name,
            id,
            payload_readonly: false,
            ready: AtomicU32::new(ready),
            grown_out: AtomicBool::new(false),
            pages_committed: AtomicBool::new(false),
            pages_locked: AtomicBool::new(false),
            committed_to: AtomicUsize::new(0),
            locked_to: AtomicUsize::new(0),
            cover: PiMutex::new(()),
            device: OnceLock::new(),
            device_init: PiMutex::new(()),
            image: OnceLock::new(),
        }
    }

    pub fn ctrl(&self) -> &ControlHeader {
        // SAFETY: the mapping starts with an initialized ControlHeader and outlives &self.
        unsafe { self.base.cast::<ControlHeader>().as_ref() }
    }

    fn slot_ptr(&self, i: u32) -> NonNull<u8> {
        // SAFETY: self.base maps a segment of self.layout.
        unsafe { slot_ptr(self.base, &self.layout, i) }
    }

    pub fn slot(&self, i: u32) -> &SlotHeader {
        // SAFETY: slot_ptr points at an initialized SlotHeader inside the mapping.
        unsafe { self.slot_ptr(i).cast::<SlotHeader>().as_ref() }
    }

    /// Number `index`'s reader counter in slot `i`. Both are this process's own values: a slot
    /// below `slot_count` and a number below `max_subscribers`, never one read from the mapping.
    pub fn reader(&self, i: u32, index: u32) -> &AtomicU32 {
        debug_assert!(index < self.layout.max_subscribers);
        let off = size_of::<SlotHeader>() + index as usize * size_of::<AtomicU32>();
        // SAFETY: the counters follow the slot header inside the slot stride, max_subscribers of
        // them.
        let p = unsafe { self.slot_ptr(i).add(off) };
        // SAFETY: a zero-initialized u32, valid as AtomicU32 for as long as self.
        unsafe { p.cast::<AtomicU32>().as_ref() }
    }

    /// Reader counters of slot `i`, one per subscriber number.
    pub fn readers(&self, i: u32) -> &[AtomicU32] {
        // SAFETY: the mapping outlives &self.
        unsafe { readers_at(self.slot_ptr(i), &self.layout) }
    }

    /// How many subscriber numbers have ever been taken, at most `max_subscribers`: the counters a
    /// claim and the wake gate read. `SeqCst` where it pairs with a subscriber's `raise_readers`.
    pub fn readers_in_use(&self, order: Ordering) -> usize {
        (self.ctrl().readers_high.load(order) as usize).min(self.layout.max_subscribers as usize)
    }

    /// Before number `index` borrows or waits for the first time.
    pub fn raise_readers(&self, index: u32) {
        self.ctrl()
            .readers_high
            .fetch_max(index + 1, Ordering::SeqCst); // order: readers_high
    }

    /// Number `index`'s count of waits, `index` below `max_subscribers` as in `reader`.
    pub fn waiter(&self, index: u32) -> &AtomicI32 {
        debug_assert!(index < self.layout.max_subscribers);
        let off = SegmentLayout::WAITERS_OFFSET + index as usize * size_of::<AtomicI32>();
        // SAFETY: the counts follow the control header, max_subscribers of them.
        let p = unsafe { self.base.add(off) };
        // SAFETY: a zero-initialized i32, valid as AtomicI32 for as long as self.
        unsafe { p.cast::<AtomicI32>().as_ref() }
    }

    /// Waits of each subscriber number. With `ControlHeader::waiters`, the publisher's wake gate.
    pub fn waiters(&self) -> &[AtomicI32] {
        // SAFETY: the counters follow the control header inside the mapping.
        let p = unsafe { self.base.add(SegmentLayout::WAITERS_OFFSET) };
        // SAFETY: max_subscribers zero-initialized i32s, valid as AtomicI32, live as long as self.
        unsafe {
            std::slice::from_raw_parts(
                p.cast::<AtomicI32>().as_ptr(),
                self.layout.max_subscribers as usize,
            )
        }
    }

    /// Takes back what a dead holder of subscriber number `index` left: its borrows and its
    /// share of the parked count. The caller holds that number's lock.
    pub fn clear_reader(&self, index: u32) {
        for s in 0..self.layout.slot_count {
            self.reader(s, index).store(0, Ordering::Release); // order: readers
        }
        self.waiter(index).store(0, Ordering::Release); // order: waiters
    }

    /// The slot the commit of `ticket` wrote, as the publisher recorded it: a hint any process can
    /// write, so a take checks the slot's own ticket before trusting it.
    pub fn index_entry(&self, ticket: u64) -> &AtomicU32 {
        #[allow(clippy::cast_possible_truncation)]
        let i = (ticket % self.layout.index_len() as u64) as usize;
        // SAFETY: the index follows the waiter counts, index_len u32s, zero-initialized.
        let p = unsafe {
            self.base
                .add(self.layout.index_offset() + i * size_of::<AtomicU32>())
        };
        // SAFETY: an aligned u32 inside the mapping, valid as AtomicU32 for as long as self.
        unsafe { p.cast::<AtomicU32>().as_ref() }
    }

    /// False for a device-backed segment, whose payload is not in this mapping.
    pub fn host_payload(&self) -> bool {
        self.header.host_payload()
    }

    pub(crate) fn header(&self) -> &HeaderConfig {
        &self.header
    }

    /// The import of a device payload, once a channel on this mapping made it.
    pub(crate) fn imported(&self) -> Option<&crate::gpu::DeviceImport> {
        match self.device.get()? {
            DevicePayload::Imported(i) => Some(i),
            _ => None,
        }
    }

    /// The slot registrations of a host payload, once a channel on this mapping made them.
    pub(crate) fn registrations(&self) -> Option<&crate::gpu::SlotRegistrations> {
        match self.device.get()? {
            DevicePayload::Registered(r) => Some(r),
            _ => None,
        }
    }

    /// The publisher's image slots, set once when the segment is made.
    pub(crate) fn set_image_export(&self, e: crate::gpu::ImageExport) {
        let _ = self.image.set(ImagePayload::Export(e));
    }

    /// The device addresses of the publisher's image slot allocations; None elsewhere.
    pub(crate) fn image_devices(&self) -> Option<crate::gpu::SlotDevices> {
        match self.image.get()? {
            ImagePayload::Export(e) => Some(e.devices()),
            ImagePayload::Import(_) => None,
        }
    }

    /// An image segment's frame layout, if its publisher declared a format a slot holds.
    pub(crate) fn image_layout(&self) -> Option<crate::image_format::ImageLayout> {
        if !self.header.image_payload() {
            return None;
        }
        let l = self.header.image.layout().ok()?;
        (l.bytes as usize <= self.layout.payload_stride()).then_some(l)
    }

    /// Slot `s`'s dmabuf on an image segment, once this mapping has it; owned by the segment.
    pub(crate) fn dmabuf_fd(&self, s: u32) -> Option<RawFd> {
        match self.image.get()? {
            ImagePayload::Export(e) => e.fd(s),
            ImagePayload::Import(i) => i.fd(s),
        }
    }

    /// Whether slot `s`'s payload is mapped here: always but for an image segment's subscriber,
    /// which maps each slot's dmabuf as it comes.
    pub(crate) fn reach_image(&self, s: u32) -> bool {
        if !self.header.image_payload() || self.is_publisher() {
            return true;
        }
        let p = self.image.get_or_init(|| {
            ImagePayload::Import(crate::gpu::ImageImport::new(
                &crate::gpu::endpoint(self.id),
                self.payload(0),
                self.layout.payload_stride(),
            ))
        });
        match p {
            ImagePayload::Import(i) => i.reach(s).is_ok(),
            ImagePayload::Export(_) => true,
        }
    }

    /// Made by `init` on first use, then shared by every channel on this mapping.
    pub(crate) fn device_payload(
        &self,
        init: impl FnOnce() -> Result<DevicePayload>,
    ) -> Result<&DevicePayload> {
        if let Some(d) = self.device.get() {
            return Ok(d);
        }
        let _g = self.device_init.lock();
        if let Some(d) = self.device.get() {
            return Ok(d);
        }
        let d = init()?;
        Ok(self.device.get_or_init(|| d))
    }

    /// Start of slot `i`'s payload, `payload_stride` apart. Outside the mapping when the payload
    /// is on the device: only a host segment's may be dereferenced.
    pub fn payload(&self, i: u32) -> *mut u8 {
        debug_assert!(i < self.layout.slot_count);
        let off = self.layout.payload_offset() + i as usize * self.layout.payload_stride();
        self.base.as_ptr().wrapping_add(off)
    }

    /// Start of slot `i`'s aux region, `aux_size` bytes in this mapping whatever the payload is.
    pub fn aux(&self, i: u32) -> *mut u8 {
        debug_assert!(i < self.layout.slot_count);
        let off = self.layout.aux_offset() + i as usize * self.layout.aux_stride();
        self.base.as_ptr().wrapping_add(off)
    }

    /// The whole mapping, for a fuzz target to overwrite.
    #[cfg(any(test, feature = "fuzz"))]
    pub(crate) fn raw(&self) -> (NonNull<u8>, usize) {
        (self.base, self.bytes)
    }

    /// The same memory as another process would see it: a second view with no publisher role.
    #[cfg(test)]
    pub(crate) fn alias(&self) -> Segment {
        Segment {
            base: self.base,
            bytes: self.bytes,
            layout: self.layout,
            header: self.header,
            map: Arc::clone(&self.map),
            publisher: None,
            signpost: PiMutex::new(None),
            name: self.name.clone(),
            id: self.id,
            payload_readonly: self.payload_readonly,
            ready: AtomicU32::new(self.ready.load(Ordering::Relaxed)),
            grown_out: AtomicBool::new(false),
            pages_committed: AtomicBool::new(false),
            pages_locked: AtomicBool::new(false),
            committed_to: AtomicUsize::new(0),
            locked_to: AtomicUsize::new(0),
            cover: PiMutex::new(()),
            device: OnceLock::new(),
            device_init: PiMutex::new(()),
            image: OnceLock::new(),
        }
    }

    pub fn layout(&self) -> &SegmentLayout {
        &self.layout
    }
    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn id(&self) -> SegmentId {
        self.id
    }
    pub fn is_heap(&self) -> bool {
        matches!(self.map.backing, Backing::Heap(_))
    }
    pub fn mapped(&self) -> Mapped {
        Mapped(Arc::clone(&self.map))
    }
    pub(crate) fn control_area(&self) -> ControlArea {
        ControlArea {
            map: Arc::clone(&self.map),
            layout: self.layout,
        }
    }
    pub fn is_publisher(&self) -> bool {
        self.publisher.is_some()
    }
    pub(crate) fn publisher_fd(&self) -> Option<RawFd> {
        self.publisher.as_ref().map(LiveFd::raw)
    }

    /// Skipped when the page size does not divide `PAYLOAD_ALIGN` or mprotect refuses.
    pub(crate) fn protect_payload(&mut self) {
        // SAFETY: no preconditions.
        let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
        let Ok(page) = usize::try_from(page) else {
            return;
        };
        if page == 0 || !PAYLOAD_ALIGN.is_multiple_of(page) {
            return;
        }
        let off = self.layout.payload_offset();
        // SAFETY: off < bytes keeps the pointer inside the mapping.
        let payload = unsafe { self.base.add(off) };
        // SAFETY: page-aligned range inside the mapping; no &mut into the payload exists here.
        let r =
            unsafe { libc::mprotect(payload.as_ptr().cast(), self.bytes - off, libc::PROT_READ) };
        self.payload_readonly = r == 0;
    }

    pub fn payload_readonly(&self) -> bool {
        self.payload_readonly
    }
    pub fn pages_committed(&self) -> bool {
        self.pages_committed.load(Ordering::Relaxed)
    }
    pub fn pages_locked(&self) -> bool {
        self.pages_locked.load(Ordering::Relaxed)
    }

    /// Slots whose payload has memory: the publisher's own count, or for a subscriber the
    /// header's, at most `slot_count`. A host payload past them is a hole.
    pub fn slots_ready(&self) -> u32 {
        if self.is_publisher() {
            return self.ready.load(Ordering::Acquire); // order: slots_ready
        }
        self.ctrl()
            .slots_ready
            .load(Ordering::Acquire) // order: slots_ready
            .min(self.layout.slot_count)
    }

    /// Whether `add_slot` may still add one: a slot without memory is left, and no slot has
    /// failed to commit or lock.
    pub(crate) fn may_add_slot(&self) -> bool {
        self.ready.load(Ordering::Relaxed) < self.layout.slot_count
            && !self.grown_out.load(Ordering::Relaxed)
    }

    /// The publisher of a shm segment gives the next slot its memory, in `/dev/shm` committed or
    /// locked as `mem` asks, or on the device, and returns it. None once every slot has memory,
    /// when there is no room, and from the first slot that would not commit or lock: a slot short
    /// of what `mem` asks is not used. A registered payload's slot is registered before it is
    /// counted. One thread per segment calls this: the publisher's, or for a fixed-slot channel
    /// `channel::filler`'s.
    pub(crate) fn add_slot(&self, mem: MemoryPolicy) -> Option<u32> {
        let fd = self.publisher_fd()?;
        if !self.may_add_slot() {
            return None;
        }
        let s = self.ready.load(Ordering::Relaxed);
        let stride = self.layout.payload_stride();
        if self.header.image_payload() {
            let Some(ImagePayload::Export(e)) = self.image.get() else {
                return None;
            };
            e.back(s).ok()?;
        } else if self.host_payload() {
            let at = self.layout.payload_offset() + s as usize * stride;
            if sys::allocate_range(fd, at, stride).is_err() {
                // No slot reads these pages, and only this thread adds slots.
                sys::release_range(fd, at, stride);
                return None;
            }
        } else {
            let DevicePayload::Exported(alloc) = self.device.get()? else {
                return None;
            };
            alloc.back((s as usize + 1) * stride).ok()?;
        }
        if self.cover_to(s + 1, mem).is_err() {
            self.grown_out.store(true, Ordering::Relaxed);
            return None;
        }
        // Registered here rather than at its first use, which may be a loan.
        if let Some(r) = self.registrations() {
            let _ = r.slot(s);
        }
        self.ready.store(s + 1, Ordering::Release); // order: slots_ready
        self.ctrl().slots_ready.store(s + 1, Ordering::Release); // order: slots_ready
        Some(s)
    }

    /// Adds to what earlier calls did; never undoes it. Covers the slots with memory now.
    pub(crate) fn apply(&self, mem: MemoryPolicy) -> Result<()> {
        if !mem.lock && !mem.precommit {
            return Ok(());
        }
        self.cover_to(self.slots_ready(), mem)
    }

    /// Before a subscriber reads slot `s`: covers the slots added since, as `mem` asks. A check of
    /// one word unless `mem` commits or locks and `s` is past what is covered.
    pub(crate) fn cover_slot(&self, s: u32, mem: MemoryPolicy) -> Result<()> {
        let covered = if mem.lock {
            self.locked_to.load(Ordering::Relaxed)
        } else if mem.precommit {
            self.committed_to.load(Ordering::Relaxed)
        } else {
            return Ok(());
        };
        if self.cover_end(s + 1) > covered {
            return self.cover_to(self.slots_ready().max(s + 1), mem);
        }
        Ok(())
    }

    #[cfg(test)]
    pub(crate) fn committed_bytes(&self) -> usize {
        self.committed_to.load(Ordering::Relaxed)
    }

    /// The bytes up to slot `slots`'s payload: the whole mapping where every slot has memory.
    fn cover_end(&self, slots: u32) -> usize {
        if self.is_heap() || !self.host_payload() {
            return self.bytes;
        }
        // An image slot is page-locked memory of its own, not the segment's pages.
        if self.header.image_payload() {
            return self.layout.payload_offset().min(self.bytes);
        }
        (self.layout.payload_offset() + slots as usize * self.layout.payload_stride())
            .min(self.bytes)
    }

    /// Commits or locks, as `mem` asks, the mapping up to slot `slots`'s payload, from where an
    /// earlier call stopped. A lock commits too.
    fn cover_to(&self, slots: u32, mem: MemoryPolicy) -> Result<()> {
        let _g = self.cover.lock();
        let to = self.cover_end(slots);
        if mem.lock {
            let from = self.locked_to.load(Ordering::Relaxed);
            if to > from {
                self.lock_pages(from, to)?;
                self.locked_to.store(to, Ordering::Relaxed);
                self.committed_to.fetch_max(to, Ordering::Relaxed);
            }
            self.pages_locked.store(true, Ordering::Relaxed);
            self.pages_committed.store(true, Ordering::Relaxed);
        } else if mem.precommit {
            let from = self.committed_to.load(Ordering::Relaxed);
            if to > from {
                self.commit_pages(from, to)?;
                self.committed_to.store(to, Ordering::Relaxed);
            }
            self.pages_committed.store(true, Ordering::Relaxed);
        }
        Ok(())
    }

    // MADV_POPULATE_* rather than storing into every page: a store into a shared mapping is
    // visible to peers, and on a full tmpfs it is a SIGBUS instead of an error.
    fn commit_pages(&self, from: usize, to: usize) -> Result<()> {
        const MADV_POPULATE_READ: libc::c_int = 22;
        const MADV_POPULATE_WRITE: libc::c_int = 23;
        // A read-only payload refuses POPULATE_WRITE, and a read fault is enough to make it resident.
        let split = if self.payload_readonly {
            self.layout.payload_offset().clamp(from, to)
        } else {
            to
        };
        if split > from {
            // SAFETY: from < split <= bytes keeps the range inside the mapping.
            let p = unsafe { self.base.add(from) };
            // SAFETY: the range is inside the mapping.
            if unsafe { libc::madvise(p.as_ptr().cast(), split - from, MADV_POPULATE_WRITE) } != 0 {
                return Err(Error::io(
                    "madvise(MADV_POPULATE_WRITE), needs Linux 5.14",
                    &self.name,
                    std::io::Error::last_os_error(),
                ));
            }
        }
        if to > split {
            // SAFETY: split < to <= bytes keeps the range inside the mapping.
            let rest = unsafe { self.base.add(split) };
            // SAFETY: the range is inside the mapping.
            if unsafe { libc::madvise(rest.as_ptr().cast(), to - split, MADV_POPULATE_READ) } != 0 {
                return Err(Error::io(
                    "madvise(MADV_POPULATE_READ)",
                    &self.name,
                    std::io::Error::last_os_error(),
                ));
            }
        }
        Ok(())
    }

    fn lock_pages(&self, from: usize, to: usize) -> Result<()> {
        if to <= from {
            return Ok(());
        }
        // SAFETY: from < to <= bytes keeps the range inside the mapping.
        let p = unsafe { self.base.add(from) };
        // SAFETY: the range is inside the mapping.
        if unsafe { libc::mlock(p.as_ptr().cast(), to - from) } != 0 {
            return Err(Error::io(
                "mlock (RLIMIT_MEMLOCK must cover the segment)",
                &self.name,
                std::io::Error::last_os_error(),
            ));
        }
        Ok(())
    }
}

impl Drop for Segment {
    fn drop(&mut self) {
        // Single publisher: its segment ends with it. A forked child's copy is not the publisher.
        if let Some(fd) = &self.publisher
            && fd.owned_here()
            && !self.name.is_empty()
        {
            sys::shm_unlink(&self.name);
        }
        // Fields drop in order, `map` (the munmap) before `device`: the fd server's thread is
        // stopped and the registration undone here, while the memory is still mapped.
        drop(self.device.take());
        drop(self.image.take());
    }
}

pub(crate) fn checked_layout(
    slot_size: u32,
    slot_count: u32,
    max_subscribers: u32,
    aux_size: u32,
) -> Result<SegmentLayout> {
    if !layout_config_ok(slot_size, slot_count, max_subscribers, aux_size) {
        return Err(Error::InvalidArgument(format!(
            "slot_size must be >= 1, slot_count in 1..={MAX_SLOT_COUNT}, max_subscribers in \
             1..={MAX_SUBSCRIBERS} and aux_size at most {MAX_AUX_SIZE}"
        )));
    }
    Ok(SegmentLayout {
        slot_size,
        slot_count,
        max_subscribers,
        aux_size,
    })
}

/// Writes the control header and publishes `INIT_READY` last, and returns what it wrote. Zeroes only
/// the headers: shm from fallocate is already zero, and touching the payload would fault in every
/// page. `ready` slots have their payload memory.
///
/// # Safety
/// `base` must point at `layout.payload_offset()` writable bytes, and `total_bytes()` for a host
/// payload, that no other process reads yet.
pub(crate) unsafe fn init_header(
    base: NonNull<u8>,
    layout: SegmentLayout,
    fingerprint: u64,
    device: Option<(u32, [u8; 16])>,
    image: Option<crate::image_format::ImageFormat>,
    ready: u32,
) -> HeaderConfig {
    // SAFETY: the header region is inside the allocation and nobody else reads it yet.
    unsafe { base.write_bytes(0, layout.payload_offset()) };
    let ctrl = base.cast::<ControlHeader>();
    // SAFETY: as above.
    unsafe {
        let kind = if device.is_some() {
            StorageKind::CudaIpc
        } else if image.is_some() {
            StorageKind::HostImage
        } else {
            StorageKind::HostInline
        };
        let mut h = ControlHeader::new(layout, fingerprint, kind, ready);
        if let Some((ordinal, uuid)) = device {
            h.device_id = ordinal;
            h.device_uuid = uuid;
        }
        if let Some(f) = image {
            h.image_encoding = f.encoding as u32;
            h.image_width = f.width;
            h.image_height = f.height;
        }
        ctrl.write(h);
    }
    // SAFETY: just written, and no other process reads it yet.
    let header = unsafe { HeaderConfig::read(ctrl.as_ptr()) };
    // SAFETY: just written.
    let ctrl = unsafe { ctrl.as_ref() };
    ctrl.init_state
        .store(INIT_READY, std::sync::atomic::Ordering::Release); // order: seg_init
    header
}

#[cfg(test)]
mod tests {
    use super::Segment;

    /// The index checks are `debug_assert!`s: a test build that left them out would let the next
    /// wrong index pass silently.
    #[test]
    #[cfg_attr(
        not(debug_assertions),
        ignore = "release builds leave the debug checks out"
    )]
    fn the_debug_checks_are_built_into_the_test_profile() {
        let seg = Segment::create_heap(64, 2, 0, 0).unwrap();
        let seg = std::panic::AssertUnwindSafe(&seg);
        let past = |f: fn(&Segment)| std::panic::catch_unwind(|| f(*seg)).is_err();
        assert!(past(|s| {
            s.slot(2);
        }));
        assert!(past(|s| {
            s.payload(2);
        }));
        assert!(past(|s| {
            s.aux(2);
        }));
        assert!(!past(|s| {
            s.slot(1);
        }));
    }

    /// A segment of `layout` in a memory file of its own, as a subscriber maps a publisher's.
    fn shm_segment(layout: crate::layout::SegmentLayout) -> Segment {
        use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
        // SAFETY: a valid C string and no other arguments.
        let raw = unsafe { libc::memfd_create(c"flux-layout".as_ptr(), libc::MFD_CLOEXEC) };
        assert!(raw >= 0);
        // SAFETY: a fresh descriptor this process owns.
        let file = std::fs::File::from(unsafe { OwnedFd::from_raw_fd(raw) });
        let bytes = layout.total_bytes();
        file.set_len(bytes as u64).unwrap();
        let base = crate::sys::map_shared(file.as_raw_fd(), bytes).unwrap();
        // SAFETY: a fresh mapping of total_bytes that nothing else uses.
        let header = unsafe { super::init_header(base, layout, 7, None, None, layout.slot_count) };
        Segment::adopt_shm(
            base,
            bytes,
            header,
            String::new(),
            super::SegmentId::default(),
        )
    }

    /// Every counter a number uses, every index entry, slot header, aux region and payload is
    /// bytes of its own inside the mapping, for layouts with more than the default 16 numbers.
    #[test]
    fn every_counter_and_region_of_a_segment_has_bytes_of_its_own() {
        use crate::layout::{ControlHeader, MAX_SUBSCRIBERS, SegmentLayout, SlotHeader};
        for (max_subscribers, slot_count, aux_size) in [
            (16, 2, 0),
            (17, 3, 100),
            (64, 5, 1000),
            (MAX_SUBSCRIBERS, 2, 64),
        ] {
            let layout = SegmentLayout {
                slot_size: 100,
                slot_count,
                max_subscribers,
                aux_size,
            };
            let seg = shm_segment(layout);
            let (base, len) = seg.raw();
            let at = |p: *const u8| p as usize - base.as_ptr() as usize;
            let word = |w: &std::sync::atomic::AtomicU32| at(std::ptr::from_ref(w).cast());
            let mut regions = vec![(0, size_of::<ControlHeader>(), "control header".to_owned())];
            for i in 0..max_subscribers {
                let w = seg.waiter(i);
                assert!(
                    std::ptr::eq(w, &raw const seg.waiters()[i as usize]),
                    "waiter {i}"
                );
                regions.push((at(std::ptr::from_ref(w).cast()), 4, format!("waiter {i}")));
            }
            for t in 0..layout.index_len() as u64 {
                regions.push((word(seg.index_entry(t)), 4, format!("index entry {t}")));
            }
            for s in 0..slot_count {
                let header = std::ptr::from_ref(seg.slot(s)).cast();
                regions.push((at(header), size_of::<SlotHeader>(), format!("slot {s}")));
                for i in 0..max_subscribers {
                    let r = seg.reader(s, i);
                    assert!(
                        std::ptr::eq(r, &raw const seg.readers(s)[i as usize]),
                        "reader {s} {i}"
                    );
                    regions.push((word(r), 4, format!("reader {i} of slot {s}")));
                }
                if aux_size > 0 {
                    regions.push((at(seg.aux(s)), aux_size as usize, format!("aux {s}")));
                }
                regions.push((at(seg.payload(s)), 100, format!("payload {s}")));
            }
            regions.sort();
            for pair in regions.windows(2) {
                let [(a, n, what), (b, _, other)] = pair else {
                    unreachable!()
                };
                assert!(
                    a + n <= *b,
                    "{what} overlaps {other} ({max_subscribers} numbers)"
                );
            }
            let (a, n, what) = regions.last().unwrap();
            assert!(a + n <= len, "{what} is past the mapping");
            for (a, n, what) in &regions {
                assert!(*n != 4 || a % 4 == 0, "{what} is not aligned");
            }
        }
    }
}
