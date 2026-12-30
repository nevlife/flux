//! Rendezvous through `/dev/shm`. A fixed-name signpost carries the epoch of the current segment,
//! and the segment is `<signpost>.e<epoch>`. One publisher per signpost. Every process that has a
//! signpost open holds a read lock on it; the last one out unlinks it.

#![allow(
    clippy::disallowed_types,
    reason = "the signpost words; orderings tagged `order:`"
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

use std::io;
use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::os::unix::fs::MetadataExt;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use crate::arena;
use crate::error::{Error, Result};
use crate::gpu;
use crate::layout::{
    CACHE_LINE, ControlHeader, HeaderConfig, INIT_READY, LAYOUT_VERSION, MAGIC,
    PUBLISHER_LOCK_BYTE, SIGNPOST_BOOTSTRAP_BYTE, SIGNPOST_BYTES, SIGNPOST_MAGIC,
    SIGNPOST_PUBLISHER_BYTE, SIGNPOST_USER_BYTE, SegmentLayout, Signpost, SignpostPage,
    StorageKind, layout_config_ok,
};
use crate::segment::{Segment, SegmentId, checked_layout, init_header};
use crate::sys::{self, LiveFd};

pub const MAX_KEY_LEN: usize = 185;

const NAME_MAX: usize = 255;
const NAP: Duration = Duration::from_micros(100);
const BOOTSTRAP_SPINS: u32 = 5000;
const MAX_EPOCH_TRIES: u32 = 64;
pub(crate) const SKEW_PROBE_NS: u64 = 100_000_000;

const _: () = {
    // "flux.v<ver>." "d<domain>." key ".<fp16>" ".e<epoch>", each at its widest.
    assert!(6 + 10 + 1 + 12 + MAX_KEY_LEN + 17 + 2 + 10 <= NAME_MAX);
};

/// The ROS domain channels are scoped to, as DDS scopes topics: `ROS_DOMAIN_ID`, 0 when unset.
/// Read once per process. shortcut: a domain set through rcl init options instead is not seen;
/// take it from the node's context once a user sets it there.
pub fn domain() -> u32 {
    static DOMAIN: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *sys::once_unforked(&DOMAIN, || {
        #[cfg(test)]
        sys::in_start();
        match std::env::var("ROS_DOMAIN_ID") {
            Err(_) => 0,
            Ok(v) if v.trim().is_empty() => 0,
            Ok(v) => v.trim().parse().unwrap_or_else(|_| {
                eprintln!("flux: ROS_DOMAIN_ID={v:?} is not a number; flux channels use domain 0");
                0
            }),
        }
    })
}

/// `flux.v<layout>.d<domain>.`, the start of every channel object of this process's domain.
pub(crate) fn channel_prefix() -> &'static str {
    static PREFIX: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    sys::once_unforked(&PREFIX, || format!("flux.v{LAYOUT_VERSION}.d{}.", domain()))
}

/// Every byte but alnum and '_' becomes '.'. '_' stays so `/cam_left` and `/cam/left` differ.
pub fn flatten_key(key: &str) -> String {
    key.chars()
        .map(|c| if key_char(c) && c != '/' { c } else { '.' })
        .collect()
}

/// The bytes `flatten_key` keeps apart. ROS names use no others.
fn key_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_' || c == '/'
}

/// Layout version, domain and fingerprint are all in the name: an object written under another
/// value of any is never opened. A key with a byte `flatten_key` would merge with '/' is refused, so two
/// keys never share a channel.
pub fn signpost_name(key: &str, fingerprint: u64) -> Result<String> {
    if key.len() > MAX_KEY_LEN {
        return Err(Error::InvalidArgument(format!(
            "channel key is {} characters, past the limit of {MAX_KEY_LEN}",
            key.len()
        )));
    }
    if !key.chars().all(key_char) {
        return Err(Error::InvalidArgument(format!(
            "channel key {key:?} has a character other than A-Z, a-z, 0-9, '_' and '/'"
        )));
    }
    Ok(format!(
        "/{}{}.{fingerprint:016x}",
        channel_prefix(),
        flatten_key(key)
    ))
}

pub fn segment_name(signpost: &str, epoch: u32) -> String {
    format!("{signpost}.e{epoch}")
}

pub(crate) fn is_signpost_entry(entry: &str) -> bool {
    entry
        .rsplit_once('.')
        .is_some_and(|(_, fp)| fp.len() == 16 && fp.bytes().all(|b| b.is_ascii_hexdigit()))
}

fn is_segment_entry(entry: &str) -> bool {
    entry
        .rsplit_once(".e")
        .is_some_and(|(_, ep)| !ep.is_empty() && ep.bytes().all(|b| b.is_ascii_digit()))
}

fn id_of(fd: RawFd) -> SegmentId {
    sys::fstat(fd)
        .map(|st| SegmentId {
            dev: st.dev,
            ino: st.ino,
        })
        .unwrap_or_default()
}

/// Called with a lock held on `fd`, which pins the binding: an unlinker needs the write lock.
/// By path, so it costs no descriptor: at the fd limit an open would fail and read as unbound.
pub(crate) fn name_still_bound(name: &str, fd: RawFd) -> bool {
    std::fs::metadata(format!("/dev/shm{name}")).is_ok_and(|m| {
        SegmentId {
            dev: m.dev(),
            ino: m.ino(),
        } == id_of(fd)
    })
}

/// An open signpost. Holds the user read lock for its lifetime, so no one unlinks it meanwhile.
pub(crate) struct SignpostMap {
    live: LiveFd,
    base: NonNull<u8>,
    name: String,
}

// SAFETY: a shared mapping read and written through atomics only.
unsafe impl Send for SignpostMap {}
// SAFETY: as above; &self hands out only atomics.
unsafe impl Sync for SignpostMap {}

impl SignpostMap {
    /// Creates and bootstraps the signpost if absent.
    pub(crate) fn open(name: &str) -> Result<SignpostMap> {
        for _ in 0..BOOTSTRAP_SPINS {
            let live = LiveFd::open(|| sys::shm_open(name, libc::O_CREAT | libc::O_RDWR)).map_err(
                |e| refused_open(name, std::path::Path::new(&format!("/dev/shm{name}")), e),
            )?;
            let st = sys::fstat(live.raw()).map_err(|e| Error::io("signpost fstat", name, e))?;
            if !st.ours() {
                return Err(not_ours(name, &st));
            }
            // Refused: an unlinker holds the write lock. Unbound: it finished. Either way the name
            // is or will be another object.
            if sys::lock_read(live.raw(), SIGNPOST_USER_BYTE) && name_still_bound(name, live.raw())
            {
                return SignpostMap::bootstrap(name, live);
            }
            std::thread::sleep(NAP);
        }
        Err(Error::NotReady(format!(
            "signpost '{name}' kept being removed"
        )))
    }

    fn bootstrap(name: &str, live: LiveFd) -> Result<SignpostMap> {
        let raw = live.raw();
        let base = match SignpostMap::map(name, raw) {
            Ok(base) => base,
            Err(e) => {
                // As in drop: the last user out unlinks, here what this open may have created.
                leave(name, raw);
                return Err(e);
            }
        };
        let map = SignpostMap {
            live,
            base,
            name: name.to_owned(),
        };
        let sp = map.sp();
        // order: sp_init
        if sp.init_state.load(Ordering::Acquire) != INIT_READY {
            if sys::lock_write(raw, SIGNPOST_BOOTSTRAP_BYTE) {
                // order: sp_init
                if sp.init_state.load(Ordering::Acquire) != INIT_READY {
                    sp.magic.store(SIGNPOST_MAGIC, Ordering::Relaxed);
                    sp.version.store(LAYOUT_VERSION, Ordering::Relaxed);
                    sp.epoch.store(0, Ordering::Relaxed);
                    sp.init_state.store(INIT_READY, Ordering::Release); // order: sp_init
                }
                sys::unlock(raw, SIGNPOST_BOOTSTRAP_BYTE);
            } else {
                for _ in 0..BOOTSTRAP_SPINS {
                    // order: sp_init
                    if sp.init_state.load(Ordering::Acquire) == INIT_READY {
                        break;
                    }
                    std::thread::sleep(NAP);
                }
            }
        }
        // order: sp_init
        if sp.init_state.load(Ordering::Acquire) != INIT_READY {
            return Err(Error::NotReady(format!(
                "signpost '{name}' never became ready"
            )));
        }
        if sp.magic.load(Ordering::Relaxed) != SIGNPOST_MAGIC
            || sp.version.load(Ordering::Relaxed) != LAYOUT_VERSION
        {
            return Err(Error::Mismatch(format!(
                "'{name}' is not a flux v{LAYOUT_VERSION} signpost; remove /dev/shm{name} to recover"
            )));
        }
        Ok(map)
    }

    fn map(name: &str, raw: RawFd) -> Result<NonNull<u8>> {
        let st = sys::fstat(raw).map_err(|e| Error::io("signpost fstat", name, e))?;
        if st.size < SIGNPOST_BYTES {
            sys::allocate(raw, SIGNPOST_BYTES)
                .map_err(|e| Error::io("signpost fallocate", name, e))?;
        }
        sys::map_shared(raw, SIGNPOST_BYTES).map_err(|e| Error::io("signpost mmap", name, e))
    }

    pub(crate) fn fd(&self) -> &LiveFd {
        &self.live
    }

    pub(crate) fn name(&self) -> &str {
        &self.name
    }

    pub(crate) fn epoch(&self) -> u32 {
        self.sp().epoch.load(Ordering::Acquire) // order: sp_epoch
    }

    /// The last epoch a publisher moved to for larger slots; read after `epoch`.
    pub(crate) fn resized_epoch(&self) -> u32 {
        self.sp().resized_epoch.load(Ordering::Relaxed)
    }

    /// A publisher holds this signpost: one that is up, or one about to store its epoch. Also
    /// when the kernel would not say: a wait with no limit needs to know that none is.
    pub(crate) fn publisher_up(&self) -> bool {
        sys::lock_state(self.live.raw(), SIGNPOST_PUBLISHER_BYTE) != Some(libc::F_UNLCK)
    }

    /// Woken by every publisher that stores a new epoch.
    pub(crate) fn epoch_word(&self) -> &AtomicU32 {
        &self.sp().epoch
    }

    fn sp(&self) -> &Signpost {
        &self.page().head
    }

    pub(crate) fn page(&self) -> &SignpostPage {
        // SAFETY: the mapping is SIGNPOST_BYTES long, zero-filled or initialized, and every
        // SignpostPage field is an atomic or padding.
        unsafe { self.base.cast::<SignpostPage>().as_ref() }
    }
}

impl Drop for SignpostMap {
    fn drop(&mut self) {
        // SAFETY: mapped in open with SIGNPOST_BYTES; no reference outlives self.
        unsafe { sys::munmap(self.base, SIGNPOST_BYTES) };
        if self.live.owned_here() {
            leave(&self.name, self.live.raw());
        }
    }
}

/// The last user out unlinks, under the write lock, before the fd closes. Upgrading the read lock
/// succeeds only if no other user holds one, so two users leaving at once would each see the
/// other's and leave the signpost behind: each lets go of its own and tries once more, and the
/// one that lets go last finds none. Meanwhile a sweeper may have removed the name and another
/// opener made it anew, so that try checks the name still binds this object.
fn leave(name: &str, raw: RawFd) {
    if sys::lock_write(raw, SIGNPOST_USER_BYTE) {
        sys::shm_unlink(name);
        return;
    }
    sys::unlock(raw, SIGNPOST_USER_BYTE);
    if sys::lock_write(raw, SIGNPOST_USER_BYTE) && name_still_bound(name, raw) {
        sys::shm_unlink(name);
    }
}

/// The returned segment holds the publisher locks for its lifetime and is unlinked on drop.
/// `device`: the ordinal to allocate the payload on, for the device-handle route. The segment then
/// holds the control plane only, and the allocation is served before the epoch advertises it.
/// The payload has memory for its first `ready` slots (at least one on a device), the rest only
/// once `add_slot` adds them.
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub fn open_publisher_segment(
    name: &str,
    slot_size: u32,
    slot_count: u32,
    max_subscribers: u32,
    aux_size: u32,
    fingerprint: u64,
    device: Option<i32>,
    ready: u32,
) -> Result<Segment> {
    let payload = device.map_or(SegmentPayload::Host, SegmentPayload::Device);
    open_publisher_segment_in(
        name,
        slot_size,
        slot_count,
        max_subscribers,
        aux_size,
        fingerprint,
        payload,
        ready,
    )
}

/// Where a publisher's segment keeps its payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SegmentPayload {
    /// In the segment's own pages.
    Host,
    /// A device allocation on this ordinal, for the device-handle route.
    Device(i32),
    /// Image slots of an integrated GPU's context on this ordinal (`gpu::ImageExport`), in the
    /// format the header carries for subscribers (encoding `None` for bytes).
    Image(i32, crate::image_format::ImageFormat),
}

/// `open_publisher_segment` with the payload's place named.
#[allow(clippy::too_many_arguments)]
pub(crate) fn open_publisher_segment_in(
    name: &str,
    slot_size: u32,
    slot_count: u32,
    max_subscribers: u32,
    aux_size: u32,
    fingerprint: u64,
    payload: SegmentPayload,
    ready: u32,
) -> Result<Segment> {
    let layout = checked_layout(slot_size, slot_count, max_subscribers, aux_size)?;
    sweep_dead_once();

    let map = SignpostMap::open(name)?;
    if !sys::lock_write(map.fd().raw(), SIGNPOST_PUBLISHER_BYTE) {
        return Err(Error::PublisherExists(name.to_owned()));
    }
    let map = Arc::new(map);
    let last = map.epoch();
    // A predecessor that crashed after this process swept. With the signpost lock held, no
    // segment under it has a live publisher.
    if last != 0 {
        remove_if_dead(&segment_name(name, last), PUBLISHER_LOCK_BYTE);
    }
    let (seg, epoch) = segment_under(&map, layout, fingerprint, payload, ready)?;
    // A predecessor's resize names none of this publisher's epochs.
    map.sp().resized_epoch.store(0, Ordering::Relaxed);
    advertise(&map, epoch);
    Ok(seg)
}

/// A segment like `seg`, the publisher's, with slots of `slot_size` and memory for `ready` of
/// them, under the signpost `seg` holds; not advertised until `advertise_resized`.
pub(crate) fn resized_segment(
    seg: &Segment,
    slot_size: u32,
    payload: SegmentPayload,
    ready: u32,
) -> Result<(Segment, u32)> {
    let Some(map) = seg.signpost.lock().clone() else {
        return Err(Error::InvalidArgument(
            "only a publisher resizes its slots".into(),
        ));
    };
    let l = seg.layout();
    let layout = checked_layout(slot_size, l.slot_count, l.max_subscribers, l.aux_size)?;
    segment_under(&map, layout, seg.header().fingerprint, payload, ready)
}

/// Points the signpost at `epoch`, a segment `resized_segment` made, as a resize.
pub(crate) fn advertise_resized(map: &SignpostMap, epoch: u32) {
    map.sp().resized_epoch.store(epoch, Ordering::Relaxed);
    advertise(map, epoch);
}

fn advertise(map: &SignpostMap, epoch: u32) {
    map.sp().epoch.store(epoch, Ordering::Release); // order: sp_epoch
    // For subscriptions waiting for a publisher. Rare enough to need no gate.
    sys::futex_wake(&map.sp().epoch);
}

/// A segment of `layout` at the next free epoch under `map`, whose publisher lock the caller
/// holds, and that epoch; holding `map` for its lifetime.
fn segment_under(
    map: &Arc<SignpostMap>,
    layout: SegmentLayout,
    fingerprint: u64,
    payload: SegmentPayload,
    ready: u32,
) -> Result<(Segment, u32)> {
    let name = map.name();
    let image = match payload {
        SegmentPayload::Image(_, f) => Some(f),
        _ => None,
    };
    let device = match payload {
        SegmentPayload::Device(o) => Some(o),
        _ => None,
    };
    let device = match device {
        Some(ordinal) => Some((
            ordinal,
            gpu::device_uuid(ordinal)
                .ok_or_else(|| Error::Unsupported(format!("device {ordinal} has no UUID")))?,
        )),
        None => None,
    };
    // A host payload may start with none (`channel::filler`). A device one keeps one: its first
    // chunk is made with the allocation.
    let ready = ready.clamp(u32::from(device.is_some()), layout.slot_count);
    let bytes = if device.is_some() {
        layout.payload_offset()
    } else {
        layout.total_bytes()
    };
    let reserved = if device.is_some() || image.is_some() {
        layout.payload_offset().min(bytes)
    } else {
        layout.payload_offset() + ready as usize * layout.payload_stride()
    };
    let last = map.epoch();
    // 0 means "no publisher", so the count skips it on wrapping.
    let mut epoch = last.wrapping_add(1).max(1);
    for _ in 0..MAX_EPOCH_TRIES {
        let seg_name = segment_name(name, epoch);
        let live = match LiveFd::open(|| {
            sys::shm_open(&seg_name, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR)
        }) {
            Ok(live) => live,
            // Not ours, or alive: anyone can create a name they can predict, so the next one is
            // drawn at random.
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {
                if !remove_if_dead(&seg_name, PUBLISHER_LOCK_BYTE) {
                    epoch = random_epoch(last);
                }
                continue;
            }
            Err(e) => return Err(Error::io("shm_open", &seg_name, e)),
        };
        let raw = live.raw();
        // A sweeper may unlink a fresh object before it is locked.
        if !sys::lock_read(raw, PUBLISHER_LOCK_BYTE) || !name_still_bound(&seg_name, raw) {
            continue;
        }
        if let Err(e) = sys::truncate(raw, bytes).and_then(|()| sys::allocate(raw, reserved)) {
            sys::shm_unlink(&seg_name);
            return Err(Error::io("fallocate (/dev/shm too small?)", &seg_name, e));
        }
        let base = sys::map_shared(raw, bytes).map_err(|e| {
            sys::shm_unlink(&seg_name);
            Error::io("mmap", &seg_name, e)
        })?;
        #[allow(clippy::cast_sign_loss)]
        let header_device = device.map(|(ordinal, uuid)| (ordinal as u32, uuid));
        // SAFETY: a fresh mapping of `bytes`, not yet advertised to anyone.
        let header = unsafe { init_header(base, layout, fingerprint, header_device, image, ready) };
        let mut seg = Segment::adopt_shm(base, bytes, header, seg_name, id_of(raw));
        seg.publisher = Some(live);
        // Dropping seg on failure unlinks it; nothing was advertised.
        give_payload(&seg, payload, ready)?;
        *seg.signpost.get_mut() = Some(Arc::clone(map));
        return Ok((seg, epoch));
    }
    Err(Error::NotReady(format!(
        "no free segment name under '{name}'"
    )))
}

/// Makes a device or image payload's memory for the first `ready` slots, served at the segment's
/// endpoint before the epoch advertises it.
fn give_payload(seg: &Segment, payload: SegmentPayload, ready: u32) -> Result<()> {
    let layout = seg.layout();
    match payload {
        SegmentPayload::Host => {}
        SegmentPayload::Device(ordinal) => {
            let alloc = gpu::DeviceAlloc::create(
                &gpu::endpoint(seg.id()),
                layout.payload_bytes(),
                layout.payload_stride(),
                ready as usize * layout.payload_stride(),
                ordinal,
            )?;
            seg.device_payload(|| Ok(gpu::DevicePayload::Exported(alloc)))?;
        }
        SegmentPayload::Image(ordinal, _) => {
            let e = gpu::ImageExport::create(
                &gpu::endpoint(seg.id()),
                seg.payload(0),
                layout.payload_stride(),
                ready,
                layout.slot_count,
                ordinal,
            )?;
            seg.set_image_export(e);
        }
    }
    Ok(())
}

/// Neither 0 nor `last`, which subscribers would not see as a restart. From the clock where
/// `getrandom` fails, and the caller's tries are bounded.
fn random_epoch(last: u32) -> u32 {
    #[allow(clippy::cast_possible_truncation)]
    let e = arena::random() as u32;
    if e == 0 || e == last {
        last.wrapping_add(2).max(1)
    } else {
        e
    }
}

/// Device, inode and ctime of `dir`: a create, unlink or rename in it sets its ctime. None when it
/// cannot vouch for a listing: a change in the clock tick that set the ctime would leave it as it
/// is, so a ctime younger than `SKEW_PROBE_NS` is not trusted.
fn dir_stamp(dir: &str) -> Option<(u64, u64, i64, i64)> {
    let m = std::fs::metadata(dir).ok()?;
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?;
    let at = Duration::new(
        u64::try_from(m.ctime()).ok()?,
        u32::try_from(m.ctime_nsec()).ok()?,
    );
    if now.saturating_sub(at) < Duration::from_nanos(SKEW_PROBE_NS) {
        return None;
    }
    Some((m.dev(), m.ino(), m.ctime(), m.ctime_nsec()))
}

#[cfg(test)]
const LISTING_DIR_ENV: &str = "FLUX_TEST_LISTING_DIR";
#[cfg(test)]
static LISTINGS: AtomicU32 = AtomicU32::new(0);

fn listing_dir() -> String {
    #[cfg(test)]
    if let Some(d) = std::env::var_os(LISTING_DIR_ENV) {
        return d.to_string_lossy().into_owned();
    }
    "/dev/shm".to_owned()
}

/// The layout version of another build's signpost for the same key and fingerprint, from a listing
/// of /dev/shm the process shares. A subscriber with no publisher yet asks on every attach, and an
/// executor attaches on every pass: at most once a `SKEW_PROBE_NS` the directory's stamp is read,
/// and the listing renewed only when the stamp changed. A signpost of that name counts while a
/// process holds it, asked at most once a `SKEW_PROBE_NS` too.
fn other_layout(signpost: &str) -> Option<u32> {
    struct Name {
        version: u32,
        rest: String,
        /// When `held` was asked, 0 before the first time.
        asked_ns: u64,
        held: bool,
    }
    struct Listing {
        at_ns: u64,
        stamp: Option<(u64, u64, i64, i64)>,
        names: Vec<Name>,
    }
    static LISTING: Mutex<Listing> = Mutex::new(Listing {
        at_ns: 0,
        stamp: None,
        names: Vec::new(),
    });
    let ours = signpost.strip_prefix(&format!("/flux.v{LAYOUT_VERSION}."))?;
    // Layouts before 11 had no domain in the name.
    let ours_bare = ours.split_once('.').map_or(ours, |(_, k)| k);
    sys::fork_safe(|| {
        let mut l = LISTING.lock().unwrap_or_else(PoisonError::into_inner);
        let now = sys::monotonic_ns();
        if l.at_ns == 0 || now.saturating_sub(l.at_ns) >= SKEW_PROBE_NS {
            l.at_ns = now;
            let dir = listing_dir();
            // Before the listing: a change after it moves the ctime past this one.
            let stamp = dir_stamp(&dir);
            if stamp.is_none() || stamp != l.stamp {
                #[cfg(test)]
                LISTINGS.fetch_add(1, Ordering::Relaxed);
                l.names = std::fs::read_dir(&dir)
                    .into_iter()
                    .flatten()
                    .flatten()
                    .filter_map(|e| {
                        let n = e.file_name().into_string().ok()?;
                        let (v, rest) = n.strip_prefix("flux.v")?.split_once('.')?;
                        let version = v.parse().ok().filter(|&v| v != LAYOUT_VERSION)?;
                        Some(Name {
                            version,
                            rest: rest.to_owned(),
                            asked_ns: 0,
                            held: false,
                        })
                    })
                    .collect();
            }
            l.stamp = stamp;
        }
        l.names
            .iter_mut()
            .filter(|n| n.rest == if n.version < 11 { ours_bare } else { ours })
            .find_map(|n| {
                // Asked as seldom as the listing: this runs on every attach of a subscription
                // that has no publisher yet.
                if n.asked_ns == 0 || now.saturating_sub(n.asked_ns) >= SKEW_PROBE_NS {
                    n.asked_ns = now.max(1);
                    n.held = in_use(n.version, &n.rest);
                }
                n.held.then_some(n.version)
            })
    })
}

/// Whether a process holds another layout's signpost: every layout's users lock a byte of it,
/// whichever byte. One nobody holds is what a killed process left, and no build to meet. A
/// signpost that cannot be opened and is still there counts as held.
fn in_use(version: u32, rest: &str) -> bool {
    use std::os::unix::fs::OpenOptionsExt;
    // Any user can plant the name: a FIFO or a link there must not hold this open, which runs
    // under the fork lock.
    let opened = std::fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_NOFOLLOW | libc::O_NOCTTY)
        .open(format!("{}/flux.v{version}.{rest}", listing_dir()));
    match opened {
        Ok(f) => sys::locked_anywhere(f.as_raw_fd()),
        Err(e) => e.kind() != std::io::ErrorKind::NotFound,
    }
}

/// The current segment of `signpost`, opened but not mapped: a process maps a segment once for all
/// its subscriptions. The fd is the subscriber's own description, for its reader lock.
pub(crate) fn open_subscriber_fd(signpost: &SignpostMap) -> Result<(LiveFd, String, u32)> {
    let name = signpost.name();
    let epoch = signpost.epoch();
    if epoch == 0 {
        if let Some(theirs) = other_layout(name) {
            return Err(Error::Mismatch(format!(
                "'{name}' has no publisher of flux layout v{LAYOUT_VERSION}, and a flux build of \
                 layout v{theirs} uses this channel; the two never meet, so build both from one \
                 flux"
            )));
        }
        return Err(Error::NotReady(format!("no publisher on '{name}' yet")));
    }
    let seg_name = segment_name(name, epoch);
    let fd = LiveFd::open(|| sys::shm_open(&seg_name, libc::O_RDWR)).map_err(|e| {
        if e.kind() == io::ErrorKind::NotFound {
            Error::NotReady(format!("segment '{seg_name}' is gone"))
        } else {
            Error::io("shm_open", &seg_name, e)
        }
    })?;
    Ok((fd, seg_name, epoch))
}

/// Maps for a subscriber what `open_subscriber_fd` opened. Holds no publisher lock.
pub(crate) fn map_subscriber(fd: RawFd, name: &str, fingerprint: u64) -> Result<Segment> {
    let (base, bytes, header) = map_validate(fd, name, fingerprint)?;
    let mut seg = Segment::adopt_shm(base, bytes, header, name.to_owned(), id_of(fd));
    check_publisher(fd, name)?;
    seg.protect_payload();
    Ok(seg)
}

pub(crate) fn check_publisher(fd: RawFd, name: &str) -> Result<()> {
    if publisher_holds(fd) {
        return Ok(());
    }
    Err(Error::NotReady(format!(
        "segment '{name}' has no live publisher"
    )))
}

pub(crate) fn segment_id(fd: RawFd) -> SegmentId {
    id_of(fd)
}

/// Every header field it checks is read once into a `HeaderConfig`, and the checks and the layout
/// use that copy: a peer rewriting the header meanwhile changes nothing here.
pub(crate) fn map_validate(
    fd: RawFd,
    name: &str,
    fingerprint: u64,
) -> Result<(NonNull<u8>, usize, HeaderConfig)> {
    let st = sys::fstat(fd).map_err(|e| Error::io("fstat", name, e))?;
    if !st.ours() {
        return Err(not_ours(name, &st));
    }
    let bytes = st.size;
    if bytes < size_of::<ControlHeader>() {
        return Err(Error::Mismatch(format!(
            "segment '{name}' is shorter than its header"
        )));
    }
    let base = sys::map_shared(fd, bytes).map_err(|e| Error::io("mmap", name, e))?;
    let reject = |why: &str| {
        // SAFETY: mapped just above; nothing references it yet.
        unsafe { sys::munmap(base, bytes) };
        Err(Error::Mismatch(format!("{why} '{name}'")))
    };
    // Every atomic offset is a multiple of its size (layout.rs), so a page-aligned base aligns
    // them all.
    debug_assert!((base.as_ptr() as usize).is_multiple_of(CACHE_LINE));
    let ctrl = base.cast::<ControlHeader>();
    // SAFETY: at least a header's worth of mapped bytes.
    let init = unsafe { ctrl.as_ref() }.init_state.load(Ordering::Acquire); // order: seg_init
    if init != INIT_READY {
        return reject("segment not initialized");
    }
    // SAFETY: as above.
    let h = unsafe { HeaderConfig::read(ctrl.as_ptr()) };
    if h.magic != MAGIC {
        return reject("bad magic");
    }
    if h.version != LAYOUT_VERSION {
        return reject("layout version mismatch");
    }
    if h.fingerprint != fingerprint {
        return reject("fingerprint mismatch");
    }
    let device_backed = match h.storage_kind {
        k if k == StorageKind::HostInline as u8 => false,
        k if k == StorageKind::CudaIpc as u8 => true,
        k if k == StorageKind::HostImage as u8 => false,
        _ => return reject("payload storage unknown to this build"),
    };
    // Bounded before any offset is derived from them. Within these bounds no offset wraps
    // (layout.rs asserts the widest layout).
    if !layout_config_ok(h.slot_size, h.slot_count, h.max_subscribers, h.aux_size) {
        return reject("slot_size/slot_count/max_subscribers/aux_size out of range");
    }
    let layout = h.layout();
    // A device-backed segment keeps only the control plane in shm.
    let expected = if device_backed {
        layout.payload_offset()
    } else {
        layout.total_bytes()
    };
    if expected != bytes {
        return reject("segment size does not match its header");
    }
    Ok((base, bytes, h))
}

/// A signpost is 0600, so another user's refuses the open before its owner can be read from it:
/// the owner is read from its name at `path` instead.
fn refused_open(name: &str, path: &std::path::Path, e: io::Error) -> Error {
    if e.kind() == io::ErrorKind::PermissionDenied
        && let Ok(m) = std::fs::metadata(path)
        && m.uid() != sys::euid()
    {
        return Error::Mismatch(format!(
            "'{name}' belongs to uid {}, not to this user; flux maps only its own objects",
            m.uid()
        ));
    }
    Error::io("signpost shm_open", name, e)
}

fn not_ours(name: &str, st: &sys::Stat) -> Error {
    Error::Mismatch(format!(
        "'{name}' belongs to uid {}, not to this user; flux maps only its own objects",
        st.uid
    ))
}

/// A read lock on the publisher byte is a live publisher. A write lock there is a prober or a
/// sweeper, neither of which is one.
pub(crate) fn publisher_holds(fd: RawFd) -> bool {
    sys::lock_held(fd, PUBLISHER_LOCK_BYTE) == libc::F_RDLCK
}

pub fn segment_publisher_dead(segment: &str) -> bool {
    match sys::shm_open(segment, libc::O_RDWR) {
        Ok(fd) => !publisher_holds(fd.as_raw_fd()),
        Err(e) => e.kind() == io::ErrorKind::NotFound,
    }
}

/// Read-only mapping of a signpost. Rotations update it in place, so it stays valid.
pub struct SignpostView {
    base: Option<NonNull<u8>>,
}

// SAFETY: a read-only shared mapping read through atomics.
unsafe impl Send for SignpostView {}

impl SignpostView {
    pub fn new(name: &str) -> SignpostView {
        SignpostView::open(name).map_or(SignpostView { base: None }, |(v, _)| v)
    }

    /// Also returns the read-only fd, for probing locks on the signpost.
    pub(crate) fn open(name: &str) -> Option<(SignpostView, OwnedFd)> {
        let fd = sys::shm_open(name, libc::O_RDONLY).ok()?;
        // A created but unsized object raises SIGBUS on access.
        if sys::fstat(fd.as_raw_fd()).map_or(true, |st| st.size < SIGNPOST_BYTES || !st.ours()) {
            return None;
        }
        let base = sys::map_readonly(fd.as_raw_fd(), SIGNPOST_BYTES).ok()?;
        let view = SignpostView { base: Some(base) };
        let sp = view.sp()?;
        (sp.init_state.load(Ordering::Acquire) == INIT_READY // order: sp_init
            && sp.magic.load(Ordering::Relaxed) == SIGNPOST_MAGIC)
            .then_some((view, fd))
    }

    fn sp(&self) -> Option<&Signpost> {
        self.page().map(|p| &p.head)
    }

    pub(crate) fn page(&self) -> Option<&SignpostPage> {
        // SAFETY: a SIGNPOST_BYTES mapping whose SignpostPage fields are all atomics or padding.
        self.base
            .map(|b| unsafe { b.cast::<SignpostPage>().as_ref() })
    }

    pub fn epoch(&self) -> Option<u32> {
        self.sp().map(|sp| sp.epoch.load(Ordering::Acquire)) // order: sp_epoch
    }
}

impl Drop for SignpostView {
    fn drop(&mut self) {
        if let Some(b) = self.base {
            // SAFETY: mapped in new with SIGNPOST_BYTES; no reference outlives self.
            unsafe { sys::munmap(b, SIGNPOST_BYTES) };
        }
    }
}

/// Unlinks segments with no live publisher and signposts with no user: what crashed processes
/// left. A clean exit leaves neither. Sweepers need no turn: each proves an object dead by its own
/// lock, and checks the name still binds it.
pub fn sweep_dead() {
    let Ok(dir) = std::fs::read_dir("/dev/shm") else {
        return;
    };
    for entry in dir.flatten() {
        let file = entry.file_name();
        let Some(n) = file.to_str() else { continue };
        gpu::remove_dead_endpoint(n);
        // Liveness is judged by this layout's lock bytes; another version may hold others.
        if !n.starts_with(&format!("flux.v{LAYOUT_VERSION}.")) {
            continue;
        }
        let byte = if arena::is_arena_entry(n) {
            arena::LOCK_BYTE
        } else if is_signpost_entry(n) {
            SIGNPOST_USER_BYTE
        } else if is_segment_entry(n) {
            PUBLISHER_LOCK_BYTE
        } else {
            continue;
        };
        remove_if_dead(&format!("/{n}"), byte);
    }
}

/// Unlinks `name` if this user owns it and no process holds a read lock on `byte`.
pub(crate) fn remove_if_dead(name: &str, byte: i64) -> bool {
    let Ok(fd) = sys::shm_open(name, libc::O_RDWR) else {
        return false;
    };
    let raw = fd.as_raw_fd();
    // Exclusive: success proves no holder of the read lock, and blocks one from taking it until
    // the unlink is done. Bound: the name was not rebound since the open.
    let dead = sys::fstat(raw).is_ok_and(|st| st.ours())
        && sys::lock_write(raw, byte)
        && name_still_bound(name, raw);
    if dead {
        sys::shm_unlink(name);
    }
    dead
}

/// On the first publisher or subscription of a process, and again in a forked child. Nothing here
/// blocks, unlike a `Once`, which a child forked during the first sweep would find running forever.
pub fn sweep_dead_once() {
    static SWEPT_IN: AtomicU32 = AtomicU32::new(u32::MAX);
    let generation = sys::fork_gen();
    if SWEPT_IN.swap(generation, Ordering::Relaxed) != generation {
        sweep_dead();
    }
}

#[cfg(test)]
mod tests {
    use std::os::fd::AsRawFd;
    use std::sync::atomic::Ordering;

    use super::{
        SignpostMap, open_publisher_segment, open_subscriber_fd, remove_if_dead, signpost_name,
        sweep_dead,
    };
    use crate::error::Error;
    use crate::layout::LAYOUT_VERSION;
    use crate::layout::{DEFAULT_MAX_SUBSCRIBERS, NO_SCHEMA};
    use crate::manifest::read_channel_stats;

    /// An end-to-end check needs a second uid (root or newuidmap), so this pins the rule every
    /// open applies before it maps.
    #[test]
    fn only_this_users_objects_are_ours() {
        let name = signpost_name(&format!("/d{}_own", std::process::id()), NO_SCHEMA).unwrap();
        let map = SignpostMap::open(&name).unwrap();
        let mut st = crate::sys::fstat(map.fd().raw()).unwrap();
        assert!(st.ours());
        st.uid = st.uid.wrapping_add(1);
        assert!(!st.ours());
    }

    /// What another user owns is refused before it is mapped: the signpost, its read-only view
    /// and the segment.
    #[test]
    fn another_users_signpost_and_segment_are_not_mapped() {
        let name = signpost_name(&format!("/d{}_theirmap", std::process::id()), NO_SCHEMA).unwrap();
        let _p =
            open_publisher_segment(&name, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1)
                .unwrap();
        let map = SignpostMap::open(&name).unwrap();
        let (fd, segment, _) = open_subscriber_fd(&map).unwrap();
        assert!(super::map_subscriber(fd.raw(), &segment, NO_SCHEMA).is_ok());
        crate::sys::AS_ANOTHER_USER.set(true);
        let signpost = SignpostMap::open(&name).map(drop);
        let view = super::SignpostView::open(&name).is_some();
        let mapped = super::map_subscriber(fd.raw(), &segment, NO_SCHEMA).map(drop);
        crate::sys::AS_ANOTHER_USER.set(false);
        assert!(matches!(signpost, Err(Error::Mismatch(_))), "{signpost:?}");
        assert!(!view, "the view mapped another user's signpost");
        assert!(matches!(mapped, Err(Error::Mismatch(_))), "{mapped:?}");
    }

    /// A signpost whose publisher lock the kernel will not tell of reads as having a publisher:
    /// a wait with no limit must not take an unknown for none.
    #[test]
    fn a_publisher_lock_the_kernel_will_not_tell_of_reads_as_a_publisher() {
        use std::os::unix::fs::OpenOptionsExt;
        let name = signpost_name(&format!("/d{}_untold", std::process::id()), NO_SCHEMA).unwrap();
        let map = SignpostMap::open(&name).unwrap();
        assert!(!map.publisher_up());
        // A descriptor opened with O_PATH answers no lock question.
        let untold = std::fs::OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_PATH)
            .open(format!("/dev/shm{name}"))
            .unwrap();
        let raw = map.fd().raw();
        // SAFETY: replaces the map's descriptor in one step; the map closes the number as its own.
        assert_eq!(unsafe { libc::dup2(untold.as_raw_fd(), raw) }, raw);
        let up = map.publisher_up();
        drop(map);
        crate::sys::shm_unlink(&name);
        assert!(up, "an unknown lock state read as no publisher");
    }

    /// An open refused for permission names the owner of the name, here the root directory's;
    /// any other failure stays the system's error.
    #[test]
    fn an_open_refused_for_permission_names_the_owner() {
        use std::io;
        use std::os::unix::fs::MetadataExt;

        use super::refused_open;
        use crate::error::Error;

        // The root directory is another user's unless the test runs as root.
        let owner = std::fs::metadata("/").unwrap().uid();
        let denied = || io::Error::from(io::ErrorKind::PermissionDenied);
        let root = std::path::Path::new("/");
        let e = refused_open("/x", root, denied());
        if owner == crate::sys::euid() {
            assert!(matches!(e, Error::Io { .. }), "{e}");
        } else {
            let named = format!("uid {owner},");
            assert!(
                matches!(&e, Error::Mismatch(m) if m.contains(&named)),
                "{e}"
            );
        }
        let e = refused_open("/x", root, io::Error::from_raw_os_error(24));
        assert!(matches!(e, Error::Io { .. }), "{e}");
        let e = refused_open("/x", std::path::Path::new("/no/such/name"), denied());
        assert!(matches!(e, Error::Io { .. }), "{e}");
    }

    /// A name of this user's that refuses the open is no other user's, and a name that is no
    /// name is an error, not a panic.
    #[test]
    fn a_refused_open_of_an_own_or_a_bad_name_is_the_systems_error() {
        use std::os::unix::fs::PermissionsExt;

        let name = format!("/flux_test_{}_own_refused", std::process::id());
        let path = format!("/dev/shm{name}");
        std::fs::write(&path, b"x").unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o000)).unwrap();
        let e = SignpostMap::open(&name).err();
        std::fs::remove_file(&path).unwrap();
        // Root opens it whatever its mode.
        if crate::sys::euid() != 0 {
            assert!(matches!(e, Some(Error::Io { .. })), "{e:?}");
        }
        for bad in ["", "\u{e9}/x"] {
            assert!(SignpostMap::open(bad).is_err(), "{bad:?}");
        }
    }

    /// A signpost of another layout that no process holds is what a killed process left, not a
    /// build to meet: the subscriber goes on waiting for a publisher.
    #[test]
    fn a_signpost_another_layout_left_behind_is_not_reported() {
        let name = signpost_name(&format!("/d{}_left", std::process::id()), NO_SCHEMA).unwrap();
        let ours = name
            .strip_prefix(&format!("/flux.v{LAYOUT_VERSION}."))
            .unwrap();
        let theirs = format!("/flux.v11.{ours}");
        let planted = crate::sys::shm_open(&theirs, libc::O_CREAT | libc::O_RDWR).unwrap();
        let fd = std::os::fd::AsRawFd::as_raw_fd(&planted);
        assert!(crate::sys::lock_read(fd, crate::layout::SIGNPOST_USER_BYTE));
        let map = SignpostMap::open(&name).unwrap();
        let start = std::time::Instant::now();
        // Held, it is reported once the listing has it.
        while !matches!(open_subscriber_fd(&map), Err(Error::Mismatch(_))) {
            assert!(
                start.elapsed().as_secs() < 10,
                "the held signpost was never reported"
            );
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        drop(planted);
        // Within a probe, and once no child another test forked still holds a copy of the lock.
        let start = std::time::Instant::now();
        let mut left = open_subscriber_fd(&map);
        while !matches!(left, Err(Error::NotReady(_))) && start.elapsed().as_secs() < 10 {
            std::thread::sleep(std::time::Duration::from_millis(20));
            left = open_subscriber_fd(&map);
        }
        crate::sys::shm_unlink(&theirs);
        assert!(matches!(left, Err(Error::NotReady(_))), "{:?}", left.err());
    }

    /// Another build's signpost has the same key and fingerprint under its own layout version, so
    /// the two never share an object; the subscriber says so instead of waiting for good.
    #[test]
    fn a_publisher_of_another_layout_is_reported() {
        let name = signpost_name(&format!("/d{}_skew", std::process::id()), NO_SCHEMA).unwrap();
        let ours = name
            .strip_prefix(&format!("/flux.v{LAYOUT_VERSION}."))
            .unwrap();
        // Layout 10, the last without the domain in the name, and 11, the last before this one.
        let bare = name
            .strip_prefix(&format!("/{}", super::channel_prefix()))
            .unwrap();
        for (v, rest) in [(10, bare), (11, ours)] {
            let theirs = format!("/flux.v{v}.{rest}");
            let planted = crate::sys::shm_open(&theirs, libc::O_CREAT | libc::O_RDWR).unwrap();
            // In use, as the other build holds it: one nobody holds is not reported.
            assert!(crate::sys::lock_read(
                std::os::fd::AsRawFd::as_raw_fd(&planted),
                crate::layout::SIGNPOST_USER_BYTE
            ));
            let start = std::time::Instant::now();
            let err = loop {
                let map = SignpostMap::open(&name).unwrap();
                match open_subscriber_fd(&map) {
                    Err(Error::NotReady(_)) if start.elapsed().as_millis() < 1000 => {
                        std::thread::sleep(std::time::Duration::from_millis(20));
                    }
                    Err(e) => break e,
                    Ok(_) => panic!("attached to nothing"),
                }
            };
            crate::sys::shm_unlink(&theirs);
            drop(planted);
            // The listing is kept this long; the next layout's name must not meet this one's.
            std::thread::sleep(std::time::Duration::from_nanos(super::SKEW_PROBE_NS));
            let text = err.to_string();
            assert!(matches!(err, Error::Mismatch(_)), "layout {v}: {text}");
            assert!(
                text.contains(&format!("v{LAYOUT_VERSION}")) && text.contains(&format!("v{v} ")),
                "{text}"
            );
        }
    }

    /// A subscription with no publisher is attached on every pass of its executor, which another
    /// channel's frames wake 30 times a second and more. In steady state that reads no listing.
    /// Alone in a child, on a directory of its own: a host's /dev/shm changes under it.
    #[test]
    fn a_waiting_subscription_lists_no_unchanged_directory() {
        use std::time::{Duration, Instant};

        use crate::channel::{Channel, PublisherWatch};
        use crate::qos::{MemoryPolicy, QoS};

        const TEST: &str = "discovery::tests::a_waiting_subscription_lists_no_unchanged_directory";
        let Some(dir) = std::env::var_os(super::LISTING_DIR_ENV) else {
            let dir = format!("/dev/shm/flux_test_listing_{}", std::process::id());
            std::fs::create_dir(&dir).unwrap();
            let mut child = std::process::Command::new(std::env::current_exe().unwrap());
            child
                .args([TEST, "--exact", "--test-threads=1"])
                .env(super::LISTING_DIR_ENV, &dir);
            let out = crate::sys::test_output(&mut child);
            std::fs::remove_dir_all(&dir).unwrap();
            let stdout = String::from_utf8_lossy(&out.stdout);
            assert!(
                out.status.success() && stdout.contains("1 passed"),
                "{stdout}{}",
                String::from_utf8_lossy(&out.stderr)
            );
            return;
        };
        let name = signpost_name(&format!("/d{}_waiting", std::process::id()), NO_SCHEMA).unwrap();
        let watch = PublisherWatch::open(&name).unwrap();
        let attach = || {
            let r =
                Channel::open_watched(&watch, NO_SCHEMA, QoS::default(), MemoryPolicy::default());
            r.err().unwrap()
        };
        // Past the first listing and a ctime too young to vouch for one.
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(300) {
            assert!(matches!(attach(), Error::NotReady(_)));
            std::thread::sleep(Duration::from_millis(25));
        }
        let before = super::LISTINGS.load(Ordering::Relaxed);
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(2) {
            assert!(matches!(attach(), Error::NotReady(_)));
            std::thread::sleep(Duration::from_millis(25));
        }
        let listed = super::LISTINGS.load(Ordering::Relaxed) - before;
        assert_eq!(listed, 0, "{listed} listings in 2 s of nothing new");
        // A name the directory gains is still seen within a probe or two.
        let rest = name
            .strip_prefix(&format!("/flux.v{LAYOUT_VERSION}."))
            .unwrap();
        let theirs = std::path::Path::new(&dir).join(format!("flux.v11.{rest}"));
        // Held, as the other build holds it.
        let held = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&theirs)
            .unwrap();
        assert!(crate::sys::lock_read(
            held.as_raw_fd(),
            crate::layout::SIGNPOST_USER_BYTE
        ));
        let start = Instant::now();
        let err = loop {
            match attach() {
                Error::NotReady(_) if start.elapsed() < Duration::from_secs(1) => {
                    std::thread::sleep(Duration::from_millis(25));
                }
                e => break e,
            }
        };
        assert!(matches!(err, Error::Mismatch(_)), "{err}");
        assert!(
            start.elapsed() < Duration::from_nanos(3 * super::SKEW_PROBE_NS),
            "seen after {:?}",
            start.elapsed()
        );
    }

    #[test]
    fn a_sweep_leaves_another_layouts_objects_alone() {
        let name = signpost_name(&format!("/d{}_old", std::process::id()), NO_SCHEMA).unwrap();
        let theirs = name.replacen(
            &format!("v{LAYOUT_VERSION}."),
            &format!("v{}.", LAYOUT_VERSION - 1),
            1,
        );
        drop(crate::sys::shm_open(&theirs, libc::O_CREAT | libc::O_RDWR).unwrap());
        sweep_dead();
        let left = std::path::Path::new("/dev/shm").join(&theirs[1..]).exists();
        crate::sys::shm_unlink(&theirs);
        assert!(left);
    }

    /// Every other byte flattens to '.', as '/' does, so `/cam.left`, `/cam-left` and `/cam/left`
    /// would be one channel.
    #[test]
    fn a_key_that_would_share_a_name_with_another_is_refused() {
        for bad in [
            "/cam.left",
            "/cam-left",
            "/cam left",
            "/cam\u{1b}[31m",
            "/c\u{e9}m",
        ] {
            assert!(
                matches!(
                    signpost_name(bad, NO_SCHEMA),
                    Err(Error::InvalidArgument(_))
                ),
                "{bad:?}"
            );
        }
        let ok = signpost_name("/cam/left_1/A", NO_SCHEMA).unwrap();
        assert!(ok.contains(".cam.left_1.A."), "{ok}");
    }

    /// Two users leaving at once each see the other's read lock when they upgrade theirs.
    #[test]
    fn two_last_users_leaving_together_remove_the_signpost() {
        let name = signpost_name(&format!("/d{}_leave", std::process::id()), NO_SCHEMA).unwrap();
        let path = format!("/dev/shm{name}");
        for _ in 0..2000 {
            let barrier = std::sync::Barrier::new(2);
            let maps = [
                SignpostMap::open(&name).unwrap(),
                SignpostMap::open(&name).unwrap(),
            ];
            std::thread::scope(|s| {
                for m in maps {
                    let barrier = &barrier;
                    s.spawn(move || {
                        barrier.wait();
                        drop(m);
                    });
                }
            });
            assert!(!std::path::Path::new(&path).exists(), "left behind");
        }
    }

    /// A child that shares the publisher's open files without running the fork handlers, as
    /// `posix_spawn`'s does until it execs, does not keep a publisher that is gone alive.
    #[test]
    fn a_child_sharing_the_publishers_files_does_not_keep_it_alive() {
        let name = signpost_name(&format!("/d{}_spawned", std::process::id()), NO_SCHEMA).unwrap();
        let open =
            || open_publisher_segment(&name, 64, 2, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 2);
        // A subscriber keeps the signpost, so the next publisher locks the same file.
        let _keep = SignpostMap::open(&name).unwrap();
        let p = open().unwrap();
        // SAFETY: a raw clone runs no fork handler; the child only sleeps and exits, both plain
        // syscalls.
        let pid = unsafe { libc::syscall(libc::SYS_clone, libc::SIGCHLD, 0, 0, 0, 0) };
        if pid == 0 {
            let nap = libc::timespec {
                tv_sec: 0,
                tv_nsec: 300_000_000,
            };
            // Raw syscalls, not the libc functions: a sanitizer intercepts those, and its
            // interceptor can wait on a lock another thread of the parent held at the clone.
            // SAFETY: plain syscall.
            unsafe {
                libc::syscall(
                    libc::SYS_nanosleep,
                    &raw const nap,
                    std::ptr::null_mut::<libc::timespec>(),
                )
            };
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::syscall(libc::SYS_exit_group, 0) };
            unreachable!("exit_group returned");
        }
        drop(p);
        let again = open();
        let mut status = 0;
        // SAFETY: reaps our own child.
        #[allow(clippy::cast_possible_truncation)]
        unsafe {
            libc::waitpid(pid as libc::pid_t, &raw mut status, 0)
        };
        assert!(again.is_ok(), "{:?}", again.err());
    }

    #[test]
    fn the_epoch_wraps_past_zero() {
        let name = signpost_name(&format!("/d{}_wrap", std::process::id()), NO_SCHEMA).unwrap();
        let keep = SignpostMap::open(&name).unwrap();
        keep.sp().epoch.store(u32::MAX - 1, Ordering::Release); // order: sp_epoch
        drop(
            open_publisher_segment(&name, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1)
                .unwrap(),
        );
        assert_eq!(keep.epoch(), u32::MAX);
        let _p =
            open_publisher_segment(&name, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1)
                .unwrap();
        assert_eq!(read_channel_stats(&name).epoch, 1);
    }

    /// A live object under the next epoch's name sends the publisher to a random one. It opens
    /// even where `getrandom` fails: a seccomp filter, an old kernel.
    #[test]
    fn a_publisher_opens_past_a_live_object_under_its_next_name() {
        let name = signpost_name(&format!("/d{}_squat", std::process::id()), NO_SCHEMA).unwrap();
        let next = super::segment_name(&name, 1);
        let planted = crate::sys::shm_open(&next, libc::O_CREAT | libc::O_RDWR).unwrap();
        assert!(crate::sys::lock_read(
            planted.as_raw_fd(),
            crate::layout::PUBLISHER_LOCK_BYTE
        ));
        let p =
            open_publisher_segment(&name, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1);
        crate::sys::shm_unlink(&next);
        let epoch = read_channel_stats(&name).epoch;
        assert!(p.is_ok(), "{:?}", p.err());
        assert!(epoch != 0 && epoch != 1, "epoch {epoch}");
    }

    /// A dead object under the next epoch's name, as a publisher that died before it advertised
    /// leaves, is removed and its name taken: no random epoch is drawn for it.
    #[test]
    fn a_publisher_removes_a_dead_object_under_its_next_name_and_takes_the_name() {
        let key = format!("/d{}_dead_next", std::process::id());
        let name = signpost_name(&key, NO_SCHEMA).unwrap();
        // The first sweep of the process would remove the planted object itself.
        super::sweep_dead_once();
        let next = super::segment_name(&name, 1);
        drop(crate::sys::shm_open(&next, libc::O_CREAT | libc::O_RDWR).unwrap());
        let p =
            open_publisher_segment(&name, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1);
        let epoch = read_channel_stats(&name).epoch;
        if epoch != 1 {
            crate::sys::shm_unlink(&next);
        }
        assert!(p.is_ok(), "{:?}", p.err());
        assert_eq!(epoch, 1, "the dead object was left under its name");
    }

    /// A segment whose publisher died with it still named is removed by the sweep, and so is its
    /// signpost that nobody uses; a live publisher's segment is kept.
    #[test]
    fn the_sweep_removes_a_dead_publishers_segment_and_keeps_a_live_one() {
        let exists = |n: &str| std::path::Path::new("/dev/shm").join(&n[1..]).exists();
        let dead =
            signpost_name(&format!("/d{}_sweep_dead", std::process::id()), NO_SCHEMA).unwrap();
        let live =
            signpost_name(&format!("/d{}_sweep_live", std::process::id()), NO_SCHEMA).unwrap();
        // SAFETY: the child makes a publisher's segment and leaves without running a destructor.
        let pid = unsafe { crate::sys::test_fork() };
        if pid == 0 {
            let made = open_publisher_segment(
                &dead,
                64,
                1,
                DEFAULT_MAX_SUBSCRIBERS,
                0,
                NO_SCHEMA,
                None,
                1,
            );
            let ok = made.is_ok();
            std::mem::forget(made);
            // SAFETY: ends the child without running the parent's destructors.
            unsafe { libc::_exit(i32::from(!ok)) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        unsafe { libc::waitpid(pid, &raw mut status, 0) };
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "{status:#x}"
        );
        let left = super::segment_name(&dead, read_channel_stats(&dead).epoch);
        let p =
            open_publisher_segment(&live, 64, 1, DEFAULT_MAX_SUBSCRIBERS, 0, NO_SCHEMA, None, 1)
                .unwrap();
        let kept = super::segment_name(&live, read_channel_stats(&live).epoch);
        // Another process's sweep may have removed it already; then this one has nothing to do.
        let was_left = exists(&left);
        sweep_dead();
        let (gone, signpost_gone, still) = (!exists(&left), !exists(&dead), exists(&kept));
        crate::sys::shm_unlink(&left);
        crate::sys::shm_unlink(&dead);
        drop(p);
        assert!(
            gone,
            "the dead publisher's segment is left (it was there: {was_left})"
        );
        assert!(signpost_gone, "the signpost nobody uses is left");
        assert!(still, "the live publisher's segment was removed");
    }

    /// A sweep that opened a dead object and took its lock must not unlink the name once another
    /// object holds it: the dead one was replaced, and the new one is live. Tries the window
    /// many times, with four sweeps at once: it is a few system calls wide, and a sweep is in it
    /// that long only when another holds it up.
    #[test]
    fn a_sweep_does_not_remove_a_name_rebound_to_a_live_object() {
        use std::sync::atomic::AtomicBool;
        let byte = crate::layout::SIGNPOST_USER_BYTE;
        let name = signpost_name(&format!("/d{}_rebound", std::process::id()), NO_SCHEMA).unwrap();
        let stop = AtomicBool::new(false);
        let tries = 2_000;
        let mut removed = 0;
        std::thread::scope(|s| {
            for _ in 0..4 {
                s.spawn(|| {
                    while !stop.load(Ordering::Relaxed) {
                        remove_if_dead(&name, byte);
                    }
                });
            }
            for _ in 0..tries {
                // Over a dead object, as its successor: removed, made anew, locked, checked.
                let live = loop {
                    remove_if_dead(&name, byte);
                    let flags = libc::O_CREAT | libc::O_EXCL | libc::O_RDWR;
                    let Ok(fd) = crate::sys::shm_open(&name, flags) else {
                        continue;
                    };
                    let raw = fd.as_raw_fd();
                    if crate::sys::lock_read(raw, byte) && super::name_still_bound(&name, raw) {
                        break fd;
                    }
                };
                std::thread::yield_now();
                if !super::name_still_bound(&name, live.as_raw_fd()) {
                    removed += 1;
                }
                // Closed still bound: the dead object of the next try.
            }
            stop.store(true, Ordering::Relaxed);
        });
        crate::sys::shm_unlink(&name);
        assert_eq!(
            removed, 0,
            "a sweep removed the live object {removed} times in {tries}"
        );
    }

    /// An object of another user is left alone, dead or not: root would otherwise remove it, and
    /// any user could on a /dev/shm without the sticky bit.
    #[test]
    fn another_users_dead_object_is_not_removed() {
        let name = signpost_name(&format!("/d{}_theirs", std::process::id()), NO_SCHEMA).unwrap();
        let planted = crate::sys::shm_open(&name, libc::O_CREAT | libc::O_RDWR).unwrap();
        drop(planted);
        crate::sys::AS_ANOTHER_USER.set(true);
        let removed = remove_if_dead(&name, crate::layout::SIGNPOST_USER_BYTE);
        crate::sys::AS_ANOTHER_USER.set(false);
        crate::sys::shm_unlink(&name);
        assert!(!removed);
    }
}
