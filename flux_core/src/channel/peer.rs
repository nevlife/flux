//! Values another process can write into a segment or a signpost, read the way a broken or hostile
//! peer leaves them: each is refused or skipped, never followed out of bounds.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::sync::atomic::Ordering;

use super::{Channel, ChannelShared, Published};
use crate::discovery::{SignpostView, map_validate};
use crate::error::Error;
use crate::layout::{
    ControlHeader, DType, INIT_READY, MAX_DIMS, SIGNPOST_BYTES, SIGNPOST_MAGIC, SegmentLayout,
    StorageKind,
};
use crate::qos::{MemoryPolicy, QoS};
use crate::segment::Segment;

fn pair() -> (Arc<ChannelShared>, Channel, Channel) {
    let sh = Arc::new(ChannelShared::new(
        Arc::new(Segment::create_heap(64, 2, 0, 0).unwrap()),
        crate::trace::NO_STAMP,
    ));
    let p = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    let s = Channel::with_shared(Arc::clone(&sh), MemoryPolicy::default());
    (sh, p, s)
}

/// A ticket index entry naming the first slot past the last is not followed: the take finds the
/// frame in its slot instead.
#[test]
fn an_index_entry_past_the_last_slot_is_skipped() {
    let (sh, mut p, mut s) = pair();
    s.set_qos(QoS::new(2).unwrap()).unwrap();
    assert_eq!(p.publish(b"a"), Published::Ok);
    assert_eq!(p.publish(b"b"), Published::Ok);
    sh.seg.index_entry(1).store(2, Ordering::Relaxed);
    let took = catch_unwind(AssertUnwindSafe(|| s.take().map(|v| v.data().to_vec())));
    let took = took.expect("the take read a slot past the last");
    assert_eq!(took.as_deref(), Some(&b"a"[..]));
}

/// A header whose rank is past `MAX_DIMS`, or whose item size is not its type's, is refused even
/// when its shape multiplies out to its byte count.
#[test]
fn a_header_with_a_wrong_rank_or_item_size_is_refused() {
    let wrong_rank = |m: &mut crate::layout::FrameMeta| {
        m.ndim = u8::try_from(MAX_DIMS + 1).unwrap();
        m.shape = [8, 1, 1, 1, 1, 1, 1, 1];
    };
    let wrong_itemsize = |m: &mut crate::layout::FrameMeta| {
        m.itemsize = 2;
        m.shape[0] = 4;
    };
    let outcome = [
        (
            "rank",
            &wrong_rank as &dyn Fn(&mut crate::layout::FrameMeta),
        ),
        ("item size", &wrong_itemsize),
    ]
    .map(|(what, rewrite)| {
        let (sh, mut p, mut s) = pair();
        assert_eq!(p.publish(&[0; 8]), Published::Ok);
        for slot in 0..2 {
            // SAFETY: single-threaded test; stands in for another process writing the header.
            rewrite(unsafe { &mut *sh.seg.slot(slot).meta.get() });
        }
        let took = catch_unwind(AssertUnwindSafe(|| s.take().is_some()));
        (what, took.ok(), s.refused().bad_frame)
    });
    assert_eq!(
        outcome,
        [("rank", Some(false), 1), ("item size", Some(false), 1)],
        "(what was wrong, a frame taken, frames refused)"
    );
}

/// The most dimensions a frame may have are published and taken.
#[test]
fn a_frame_of_the_most_dimensions_is_taken() {
    let (_sh, mut p, mut s) = pair();
    let mut shape = [1u64; MAX_DIMS];
    shape[MAX_DIMS - 1] = 8;
    assert_eq!(p.publish_typed(&[3; 8], DType::U8, &shape), Published::Ok);
    let v = s.take().unwrap();
    assert_eq!(v.meta().shape(), shape);
    assert_eq!(v.data(), &[3; 8]);
}

/// A memory file holding `bytes` of a segment of `layout` whose header is sound, with `edit`
/// applied to the header, then cut to `len` bytes.
fn segment_file(
    layout: SegmentLayout,
    len: usize,
    edit: impl FnOnce(&mut ControlHeader),
) -> std::fs::File {
    // SAFETY: a valid C string and no other arguments.
    let raw = unsafe { libc::memfd_create(c"flux-peer".as_ptr(), libc::MFD_CLOEXEC) };
    assert!(raw >= 0);
    // SAFETY: a fresh descriptor this process owns.
    let file = std::fs::File::from(unsafe { OwnedFd::from_raw_fd(raw) });
    let bytes = layout.total_bytes();
    file.set_len(bytes as u64).unwrap();
    let base = crate::sys::map_shared(file.as_raw_fd(), bytes).unwrap();
    // SAFETY: a fresh mapping of total_bytes that nothing else uses.
    unsafe { crate::segment::init_header(base, layout, 7, None, None, layout.slot_count) };
    // SAFETY: the mapping starts with the ControlHeader just written; nothing else refers to it.
    edit(unsafe { base.cast::<ControlHeader>().as_mut() });
    // SAFETY: mapped above with this length; nothing refers to it any more.
    unsafe { crate::sys::munmap(base, bytes) };
    file.set_len(len as u64).unwrap();
    file
}

const LAYOUT: SegmentLayout = SegmentLayout {
    slot_size: 64,
    slot_count: 2,
    max_subscribers: 4,
    aux_size: 0,
};

fn refusal(file: &std::fs::File) -> String {
    match map_validate(file.as_raw_fd(), "peer", 7) {
        Err(Error::Mismatch(why)) => why,
        Err(e) => panic!("refused as {e:?}, not as a mismatch"),
        Ok((base, len, _)) => {
            // SAFETY: the mapping map_validate made; nothing refers to it.
            unsafe { crate::sys::munmap(base, len) };
            panic!("accepted")
        }
    }
}

/// A segment file shorter than its header is refused as such before it is mapped; one of a
/// header's length is refused for its size.
#[test]
fn a_segment_shorter_than_its_header_is_refused() {
    for len in [0, 1, size_of::<ControlHeader>() - 1] {
        let why = refusal(&segment_file(LAYOUT, len, |_| {}));
        assert!(why.contains("shorter than its header"), "{len}: {why}");
    }
    let why = refusal(&segment_file(LAYOUT, size_of::<ControlHeader>(), |_| {}));
    assert!(why.contains("size does not match"), "{why}");
}

/// A storage kind this build does not know is refused, though the rest of the segment is sound.
#[test]
fn a_segment_of_an_unknown_storage_kind_is_refused() {
    let whole = LAYOUT.total_bytes();
    let (base, len, _) = map_validate(segment_file(LAYOUT, whole, |_| {}).as_raw_fd(), "peer", 7)
        .expect("the sound segment");
    // SAFETY: the mapping map_validate made; nothing refers to it.
    unsafe { crate::sys::munmap(base, len) };
    for kind in [StorageKind::HostImage as u8 + 1, 0xEE] {
        let why = refusal(&segment_file(LAYOUT, whole, |h| h.storage_kind = kind));
        assert!(why.contains("storage unknown"), "{kind}: {why}");
    }
}

/// A shm object of `len` bytes named for this test, starting with a signpost head of `init` and
/// `magic`, and unlinked on drop.
struct FakeSignpost(String);

impl FakeSignpost {
    fn new(len: usize, init: u32, magic: u32) -> FakeSignpost {
        use std::os::unix::fs::FileExt;
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let name = format!(
            "/peer_signpost_{}_{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        );
        let fd = crate::sys::shm_open(&name, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR).unwrap();
        let file = std::fs::File::from(fd);
        file.set_len(len as u64).unwrap();
        let mut head = [0u8; 8];
        head[..4].copy_from_slice(&init.to_ne_bytes());
        head[4..].copy_from_slice(&magic.to_ne_bytes());
        file.write_all_at(&head[..len.min(8)], 0).unwrap();
        FakeSignpost(name)
    }

    fn opens(&self) -> bool {
        SignpostView::open(&self.0).is_some()
    }
}

impl Drop for FakeSignpost {
    fn drop(&mut self) {
        crate::sys::shm_unlink(&self.0);
    }
}

/// A signpost shorter than its page, or not both ready and of the signpost magic, is not opened.
/// The short ones keep a sound head, which their first page holds.
#[test]
fn a_short_or_unready_signpost_is_not_opened() {
    assert!(FakeSignpost::new(SIGNPOST_BYTES, INIT_READY, SIGNPOST_MAGIC).opens());
    for len in [64, 4096, SIGNPOST_BYTES - 1] {
        let short = FakeSignpost::new(len, INIT_READY, SIGNPOST_MAGIC);
        assert!(!short.opens(), "{len} bytes");
    }
    assert!(!FakeSignpost::new(SIGNPOST_BYTES, INIT_READY, !SIGNPOST_MAGIC).opens());
    assert!(!FakeSignpost::new(SIGNPOST_BYTES, INIT_READY - 1, SIGNPOST_MAGIC).opens());
}

/// A ready signpost of the flux magic but another layout version is refused, and so is one of
/// this version with another magic. A held user lock keeps it from any sweep meanwhile.
#[test]
fn a_ready_signpost_of_another_version_or_magic_is_refused() {
    use crate::discovery::{SignpostMap, signpost_name};
    use crate::layout::{LAYOUT_VERSION, NO_SCHEMA, SIGNPOST_USER_BYTE, SignpostPage};
    use crate::sys::{self, LiveFd};
    for (round, (magic, version)) in [
        (SIGNPOST_MAGIC, LAYOUT_VERSION + 1),
        (!SIGNPOST_MAGIC, LAYOUT_VERSION),
    ]
    .into_iter()
    .enumerate()
    {
        let key = format!("/peer{}_{round}", std::process::id());
        let name = signpost_name(&key, NO_SCHEMA).unwrap();
        let live =
            LiveFd::open(|| sys::shm_open(&name, libc::O_CREAT | libc::O_EXCL | libc::O_RDWR))
                .unwrap();
        assert!(sys::lock_read(live.raw(), SIGNPOST_USER_BYTE));
        std::fs::File::from(sys::reopen(live.raw()).unwrap())
            .set_len(SIGNPOST_BYTES as u64)
            .unwrap();
        let base = sys::map_shared(live.raw(), SIGNPOST_BYTES).unwrap();
        {
            // SAFETY: a SIGNPOST_BYTES mapping of atomics and padding, which nothing else uses.
            let sp = unsafe { &base.cast::<SignpostPage>().as_ref().head };
            sp.magic.store(magic, Ordering::Relaxed);
            sp.version.store(version, Ordering::Relaxed);
            sp.init_state.store(INIT_READY, Ordering::Release);
        }
        // SAFETY: mapped above with this length; nothing refers to it any more.
        unsafe { sys::munmap(base, SIGNPOST_BYTES) };
        let opened = SignpostMap::open(&name);
        sys::shm_unlink(&name);
        assert!(
            matches!(opened, Err(Error::Mismatch(_))),
            "magic {magic:#x} version {version} was not refused"
        );
    }
}
