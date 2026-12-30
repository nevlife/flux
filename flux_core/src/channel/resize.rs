//! A publisher whose slot size was left to flux moves to a segment of larger slots when a frame
//! does not fit. That frame is refused; `flux-filler` makes the segment, and the publisher's next
//! publish or loan advertises it and moves over.
//! Subscribers re-attach as on a restart and count it in `resizes`.

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::discovery::{SegmentPayload, advertise_resized, resized_segment};
use crate::error::Result;
use crate::gpu::{FenceStats, Stream};
use crate::qos::MemoryPolicy;
use crate::sizing::next_slot_size;
use crate::sys::{self, PiMutex};

use super::shared::ChannelShared;
use super::{Channel, ClaimOrder, Growth, filler, next_attach_generation};

/// What a growable publisher keeps across its resizes, and what `flux-filler` makes its next
/// channel with.
pub(super) struct Grow {
    growth: Growth,
    /// The slot size of the segment the publisher is on: an older one, kept by a loan still out,
    /// makes none.
    slot: AtomicU32,
    /// The largest slot; 0 once a resize failed, which stops further ones.
    max: AtomicU32,
    payload: SegmentPayload,
    mem: MemoryPolicy,
    stream: Stream,
    fence: Arc<FenceStats>,
    /// Bytes of the largest frame that did not fit since the last resize; 0 for none.
    want: AtomicU64,
    /// The channel `flux-filler` made for `want` and its segment's epoch, not yet advertised.
    made: PiMutex<Option<(Arc<ChannelShared>, u32)>>,
}

impl Grow {
    /// Drops the channel made for a resize the publisher never took. It holds the publisher lock
    /// as the publisher's own does, and a loan still out would keep it with this `Grow`.
    pub(super) fn drop_made(&self) {
        // Out of `made` first: the filler takes that lock while it is on the channel.
        let made = self.made.lock().take();
        if let Some((sh, _)) = made {
            filler::unwatch(&sh);
        }
    }

    pub(super) fn new(
        growth: Growth,
        slot: u32,
        max: u32,
        payload: SegmentPayload,
        mem: MemoryPolicy,
        stream: &Stream,
        fence: &Arc<FenceStats>,
    ) -> Self {
        Grow {
            growth,
            slot: AtomicU32::new(slot),
            max: AtomicU32::new(max),
            payload,
            mem,
            stream: stream.clone(),
            fence: Arc::clone(fence),
            want: AtomicU64::new(0),
            made: PiMutex::new(None),
        }
    }

    /// Stops resizing, for a resize that failed: told once, and not tried again.
    fn give_up(&self, name: &str, e: &crate::error::Error) {
        self.max.store(0, Ordering::Relaxed);
        self.want.store(0, Ordering::Relaxed);
        eprintln!("flux: '{name}' keeps its slots, larger ones failed: {e}");
    }
}

impl ChannelShared {
    /// A frame of `bytes` did not fit: asks `flux-filler` for larger slots, if it may have them.
    pub(super) fn want_larger(&self, bytes: u64) {
        let Some(g) = self.grow.get() else {
            return;
        };
        let slot = u64::from(self.seg.layout().slot_size);
        if bytes <= slot || bytes > u64::from(g.max.load(Ordering::Relaxed)) {
            return;
        }
        if g.want.fetch_max(bytes, Ordering::Relaxed) < bytes {
            filler::wake();
        }
    }

    /// For `flux-filler`: makes the channel the largest refused frame asked for, once. The
    /// publisher does not wait on this: `made` is held only to look and to store.
    pub(super) fn make_resized(&self) {
        let Some(g) = self.grow.get() else {
            return;
        };
        let current = self.seg.layout().slot_size;
        // Read under `made`, where the publisher's move writes them: a pass that comes during the
        // move sees it whole, and makes no second channel for the frame the first was made for.
        let want = {
            let made = g.made.lock();
            let want = g.want.load(Ordering::Relaxed);
            if want == 0 || current != g.slot.load(Ordering::Relaxed) || made.is_some() {
                return;
            }
            want
        };
        let Some(size) = next_slot_size(g.growth, current, want, g.max.load(Ordering::Relaxed))
        else {
            g.want.store(0, Ordering::Relaxed);
            return;
        };
        match self.resized(g, size) {
            Ok(m) => *g.made.lock() = Some(m),
            Err(e) => g.give_up(self.seg.name(), &e),
        }
    }

    /// This publisher's channel again, with slots of `size`. Slots given memory keep it; a
    /// publisher still waiting for its first subscriber gives the start slots theirs later.
    fn resized(&self, g: &Arc<Grow>, size: u32) -> Result<(Arc<ChannelShared>, u32)> {
        let start = self.fill_start.load(Ordering::Relaxed);
        let ready = if start == 0 {
            self.seg.slots_ready()
        } else {
            0
        };
        let (seg, epoch) = resized_segment(&self.seg, size, g.payload, ready)?;
        seg.apply(g.mem)?;
        let mut sh = ChannelShared::new(Arc::new(seg), self.stamp_offset);
        sh.attach_device(&g.stream, &g.fence, true)?;
        sh.filled = true;
        sh.fill_start.store(start, Ordering::Relaxed);
        sh.slot_only.store(self.slot_only(), Ordering::Relaxed);
        let sh = Arc::new(sh).traced();
        if !filler::watch(&sh, g.mem) {
            return Err(crate::error::Error::Unsupported(
                "flux-filler stopped".into(),
            ));
        }
        Ok((sh, epoch))
    }
}

impl Channel {
    /// Moves a publisher to the channel `flux-filler` made, if there is one: its segment is
    /// advertised and the old one's parked subscribers woken, so they re-attach. Loans and views
    /// still out keep the old one until they end.
    pub(super) fn take_resized(&mut self) {
        let Some(g) = self.sh.grow.get() else {
            return;
        };
        if g.want.load(Ordering::Relaxed) == 0 {
            return;
        }
        // The publish or loan that follows is refused in a forked child; the resize stays its
        // parent's.
        if self.sh.inherited() {
            return;
        }
        // A held commit lands on this segment once its callback ends; subscribers that moved on
        // by then would never see it.
        if self.sh.held.load(Ordering::Relaxed) > 0 {
            return;
        }
        let (sh, epoch) = {
            let mut made = g.made.lock();
            let Some(taken) = made.take() else {
                return;
            };
            #[cfg(test)]
            super::shared::hook(&super::shared::RESIZE_TAKEN);
            g.slot
                .store(taken.0.seg.layout().slot_size, Ordering::Relaxed);
            g.want.store(0, Ordering::Relaxed);
            taken
        };
        let _ = sh.grow.set(Arc::clone(g));
        let concurrent = self.sh.concurrent.load(Ordering::Relaxed);
        sh.concurrent.store(concurrent, Ordering::Relaxed);
        // The publisher's count, not the segment's.
        let dropped = self.sh.dropped.load(Ordering::Relaxed);
        sh.dropped.store(dropped, Ordering::Relaxed);
        // The new segment holds the signpost too; the old one lets go, or a loan still out on it
        // would keep the publisher lock after this publisher is gone.
        if let Some(map) = self.sh.seg.signpost.lock().take() {
            advertise_resized(&map, epoch);
        }
        self.sh.wake_all();
        self.sh.orphan_late();
        sys::retire(std::mem::replace(&mut self.sh, sh));
        self.order = ClaimOrder::default();
        self.attach_gen = next_attach_generation();
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::disallowed_types, reason = "a test")]

    use std::cell::Cell;
    use std::rc::Rc;
    use std::sync::Arc;

    use super::super::header::{WAKE_BOUND, this_thread, until_blocked, without_park_limit};
    use super::super::{Alloc, Channel, Growth, Published, PublisherConfig, hold, soon};
    use crate::discovery::{segment_publisher_dead, signpost_name};
    use crate::gpu::Stream;
    use crate::layout::NO_SCHEMA;
    use crate::qos::{MemoryPolicy, QoS};
    use crate::sizing::{SLOT_ALLOC_MAX_SLOT_SIZE, SLOT_ALLOC_SLOT_SIZE};

    const MIB: usize = 1 << 20;

    fn name(what: &str) -> String {
        signpost_name(&format!("/resize{}_{what}", std::process::id()), NO_SCHEMA).unwrap()
    }

    fn publisher(name: &str, slot_size: u32, growth: Growth) -> Channel {
        let config = PublisherConfig {
            alloc: Alloc::Slot,
            slot_size,
            slot_count: 4,
            growth,
            ..PublisherConfig::default()
        };
        let none = Stream::default();
        Channel::create_config(
            name,
            &config,
            NO_SCHEMA,
            MemoryPolicy::default(),
            none,
            -1,
            None,
        )
        .unwrap()
    }

    fn subscriber(name: &str) -> Channel {
        let mut s = Channel::open(name, NO_SCHEMA, MemoryPolicy::default()).unwrap();
        s.set_qos(QoS::new(4).unwrap()).unwrap();
        s
    }

    /// Publishes `frame` until the publisher has moved to slots it fits in.
    fn publish_soon(p: &mut Channel, frame: &[u8]) -> bool {
        soon(|| p.publish(frame) == Published::Ok)
    }

    /// What the publisher dropped is its count, not its slots': it goes on over a move.
    #[test]
    fn dropped_keeps_counting_across_a_move_to_larger_slots() {
        let n = name("grow_dropped");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        let slots = p.slot_count();
        let mut held = Vec::new();
        for i in 0..slots {
            assert_eq!(p.publish(&[u8::try_from(i).unwrap()]), Published::Ok);
            held.push(s.take().unwrap());
        }
        assert_eq!(p.publish(&[9]), Published::Backpressure);
        assert_eq!(p.dropped(), 1);
        let big = vec![7u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert_eq!(p.dropped(), 1, "the count started over");
    }

    /// A subscription's refused releases are its count too, over a re-attach.
    #[test]
    fn misreleased_keeps_counting_across_a_re_attach() {
        let n = name("reattach_misreleased");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        assert_eq!(p.publish(&[1]), Published::Ok);
        let v = s.take().unwrap();
        let twin = super::super::Frame {
            sh: Arc::clone(&v.sh),
            slot: v.slot,
            ticket: v.ticket,
            meta: v.meta,
        };
        drop(v);
        drop(twin);
        assert_eq!(s.misreleased(), 1);
        let gen0 = s.attach_generation();
        drop(p);
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        assert!(soon(|| {
            let _ = p.publish(&[2]);
            drop(s.take());
            s.attach_generation() != gen0
        }));
        assert_eq!(s.misreleased(), 1, "the count started over");
    }

    /// The channel a publisher moves to takes turns at its commits as the one it left did.
    #[test]
    fn a_publisher_that_moved_to_larger_slots_keeps_its_concurrent_publish() {
        let n = name("grow_concurrent");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        p.set_concurrent_publish(true).unwrap();
        let old = Arc::clone(&p.sh);
        let big = vec![7u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert!(!Arc::ptr_eq(&old, &p.sh));
        assert!(p.sh.concurrent.load(std::sync::atomic::Ordering::Relaxed));
    }

    /// The frame past the slot is refused; the publisher then moves to the next power of two and
    /// its subscriber follows, counting a resize, not a restart.
    #[test]
    fn a_frame_past_a_slot_left_to_flux_moves_the_publisher_to_larger_slots() {
        let n = name("grow");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        assert_eq!(p.slot_size() as usize, SLOT_ALLOC_SLOT_SIZE as usize);
        assert_eq!(p.publish(&[1]), Published::Ok);
        assert_eq!(s.take().map(|v| v.data()[0]), Some(1));
        let gen0 = s.attach_generation();
        // Not taken before the move: lost.
        assert_eq!(p.publish(&[2]), Published::Ok);
        assert_eq!(p.publish(&[3]), Published::Ok);

        let big = vec![7u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert_eq!(p.slot_size() as usize, 8 * MIB);

        let got = {
            let mut got = None;
            assert!(soon(|| {
                got = s.take().map(|v| (v.data().len(), v.data()[5 * MIB - 1]));
                got.is_some()
            }));
            got
        };
        assert_eq!(got, Some((5 * MIB, 7)));
        assert_ne!(s.attach_generation(), gen0);
        assert_eq!(s.resizes(), 1);
        assert_eq!(s.lost(), 2);
        assert_eq!(s.slot_size() as usize, 8 * MIB);
    }

    #[test]
    fn best_fit_moves_to_the_frame_in_pages() {
        let n = name("fit");
        let mut p = publisher(&n, 0, Growth::BestFit);
        let frame = vec![1u8; 5 * MIB + 1];
        assert_eq!(p.publish(&frame), Published::TooLarge);
        assert!(publish_soon(&mut p, &frame));
        assert_eq!(p.slot_size() as usize, 5 * MIB + 4096);
    }

    /// A given size, `Static`, and a frame past `max_slot_size` keep the slot.
    #[test]
    fn a_given_size_static_and_a_frame_past_the_most_keep_the_slot() {
        let frame = vec![1u8; 5 * MIB];
        let mut given = publisher(&name("given"), 4 << 20, Growth::PowerOfTwo);
        let mut fixed = publisher(&name("static"), 0, Growth::Static);
        let mut most = publisher(&name("most"), 0, Growth::PowerOfTwo);
        let past = vec![1u8; SLOT_ALLOC_MAX_SLOT_SIZE as usize + 1];
        assert!(given.sh.grow.get().is_none() && fixed.sh.grow.get().is_none());
        assert_eq!(given.publish(&frame), Published::TooLarge);
        assert_eq!(fixed.publish(&frame), Published::TooLarge);
        assert_eq!(most.publish(&past), Published::TooLarge);
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert_eq!(most.publish(&[1]), Published::Ok);
        assert_eq!(most.slot_size() as usize, 4 * MIB);
    }

    /// A loan's writer that ran past the slot commits the length it wanted, which asks for the
    /// larger slot as a refused publish does. A loan still out on the old slots commits there.
    #[test]
    fn a_commit_past_the_slot_asks_for_larger_slots_and_a_loan_out_commits_on_the_old() {
        let n = name("loan");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut sub = subscriber(&n);
        let out = p.loan().unwrap();
        let over = p.loan().unwrap();
        let cap = over.capacity();
        assert_eq!(over.commit_len(cap + 1), Published::TooLarge);
        let mut larger = None;
        assert!(soon(|| {
            larger = p.loan().filter(|l| l.capacity() > cap);
            larger.is_some()
        }));
        assert_eq!(larger.unwrap().capacity(), 8 * MIB);
        assert_eq!(out.commit_len(1), Published::Ok);
        // The subscriber may take that frame before it moves over, or never.
        let _ = sub.take();
    }

    /// A publisher that restarts is no resize. A loan still out on the slots it left does not
    /// keep its publisher lock.
    #[test]
    fn a_restarted_publisher_is_not_counted_as_a_resize() {
        let n = name("restart");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        let out = p.loan().unwrap();
        let big = vec![1u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert!(soon(|| s.take().is_some()));
        drop(p);
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        drop(out);
        assert_eq!(p.publish(&[2]), Published::Ok);
        assert!(soon(|| s.take().is_some_and(|v| v.data() == [2])));
        assert_eq!(s.resizes(), 1);
    }

    /// A commit held for a callback's end lands on the segment it was claimed on, so the publisher
    /// stays there until it is published; its subscriber takes it before following the resize.
    #[test]
    fn a_held_commit_keeps_the_publisher_on_its_segment() {
        let n = name("held");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        p.set_commit_after_callback(true);
        let mut s = subscriber(&n);
        assert!(hold::open());
        assert_eq!(p.publish(&[1]), Published::Ok);
        let big = vec![1u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(soon(|| p.sh.grow.get().unwrap().made.lock().is_some()));
        assert_eq!(p.publish(&[2]), Published::Ok);
        assert_eq!(p.slot_size(), SLOT_ALLOC_SLOT_SIZE);
        hold::close(true);
        assert_eq!(s.take().map(|v| v.data()[0]), Some(1));
        assert_eq!(s.take().map(|v| v.data()[0]), Some(2));
        assert!(publish_soon(&mut p, &big));
        assert!(soon(|| s.take().is_some_and(|v| v.data().len() == 5 * MIB)));
    }

    /// Segments left under the signpost `name`: its own object and its `.e<epoch>` ones.
    fn segments(name: &str) -> usize {
        let prefix = format!("{}.e", &name[1..]);
        std::fs::read_dir("/dev/shm")
            .unwrap()
            .filter(|e| {
                e.as_ref()
                    .is_ok_and(|e| e.file_name().to_string_lossy().starts_with(&prefix))
            })
            .count()
    }

    /// A publisher gone before it took the segment made for it leaves neither that segment nor
    /// its lock; the segments it left are gone once nothing holds them.
    #[test]
    fn a_publisher_gone_before_its_resize_leaves_no_segment_or_lock() {
        let n = name("gone");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        assert_eq!(p.publish(&vec![1u8; 5 * MIB]), Published::TooLarge);
        assert!(soon(|| p.sh.grow.get().unwrap().made.lock().is_some()));
        assert_eq!(segments(&n), 2);
        drop(p);
        assert_eq!(segments(&n), 0);
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let big = vec![1u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert!(
            soon(|| segments(&n) == 1),
            "the segment it left is still there"
        );
        drop(p);
        assert_eq!(segments(&n), 0);
    }

    /// A subscriber asleep on the old segment is woken there and follows. Its park has no limit,
    /// so only the wake ends it. The frames before give the old wake word a value the new one
    /// does not reach here.
    #[test]
    fn a_parked_subscriber_is_woken_to_follow_the_publisher_to_larger_slots() {
        let n = name("parked");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        for i in 0..2 {
            assert_eq!(p.publish(&[i]), Published::Ok);
            assert!(s.take().is_some());
        }
        let (tid_tx, tid) = std::sync::mpsc::channel();
        let (got_tx, got) = std::sync::mpsc::channel();
        // Left asleep if the wake is lost.
        std::thread::spawn(move || {
            without_park_limit();
            tid_tx.send(this_thread()).unwrap();
            let v = s.take_blocking(-1);
            let _ = got_tx.send(v.map(|v| v.data().len()));
        });
        assert!(
            until_blocked(tid.recv().unwrap(), libc::SYS_futex),
            "the blocking take never slept"
        );
        let old = std::sync::Arc::clone(&p.sh);
        let seq = old.wake_seq();
        let big = vec![3u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert_ne!(
            old.wake_seq(),
            seq,
            "the old segment's subscribers were not woken"
        );
        let len = got
            .recv_timeout(WAKE_BOUND)
            .expect("the move did not wake the take asleep on the old segment");
        assert_eq!(len, Some(5 * MIB));
    }

    /// A publish in a forked child is refused. It is refused before it takes over a resize the
    /// parent has waiting, which would send the parent's subscribers to a segment the parent is
    /// not on yet.
    #[test]
    fn a_forked_childs_publish_leaves_a_resize_its_parent_has_not_taken() {
        let n = name("fork_move");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        assert_eq!(p.publish(&vec![1u8; 5 * MIB]), Published::TooLarge);
        assert!(soon(|| p.sh.grow.get().unwrap().made.lock().is_some()));
        let epoch = crate::manifest::read_channel_stats(&n).epoch;
        let seq = p.wake_seq();
        // SAFETY: the child publishes once and ends with _exit.
        let pid = unsafe { crate::sys::test_fork() };
        assert!(pid >= 0);
        if pid == 0 {
            // SAFETY: plain syscall; a child stuck on a lock its parent held dies of SIGALRM.
            unsafe { libc::alarm(60) };
            let refused = p.publish(&[1]) == Published::NotPublisher;
            // SAFETY: ends the child without the parent's destructors.
            unsafe { libc::_exit(i32::from(!refused)) };
        }
        let mut status = 0;
        // SAFETY: reaps our own child.
        assert_eq!(unsafe { libc::waitpid(pid, &raw mut status, 0) }, pid);
        assert!(libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0);
        assert_eq!(crate::manifest::read_channel_stats(&n).epoch, epoch);
        assert_eq!(p.wake_seq(), seq, "the child woke the parent's subscribers");
        assert!(publish_soon(&mut p, &vec![1u8; 5 * MIB]));
    }

    /// Has the filler stop on `sh` at its next pass. Returns once it is there; it stays until the
    /// returned sender is used or dropped.
    fn filler_on(sh: &Arc<super::ChannelShared>) -> std::sync::mpsc::Sender<()> {
        let (there_tx, there_rx) = std::sync::mpsc::channel();
        let (go_tx, go_rx) = std::sync::mpsc::channel::<()>();
        let hook = Box::new(move || {
            let _ = there_tx.send(());
            let _ = go_rx.recv();
        });
        super::filler::ON_PASS
            .lock()
            .unwrap()
            .push((Arc::as_ptr(sh) as usize, hook));
        super::filler::wake();
        there_rx
            .recv_timeout(std::time::Duration::from_secs(30))
            .expect("the filler did not come to the channel");
        go_tx
    }

    /// Whether a thread came to wait for `lock` within `limit`.
    fn waited_for<T>(lock: &crate::sys::PiMutex<T>, limit: std::time::Duration) -> bool {
        let end = std::time::Instant::now() + limit;
        while lock.word() & libc::FUTEX_WAITERS == 0 {
            if std::time::Instant::now() >= end {
                return false;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        true
    }

    /// Drops `p` on another thread while the filler is on the channel `gate` is of, and lets the
    /// filler go once the drop waits for it.
    fn drop_under_the_filler(
        p: Channel,
        gate: &crate::sys::PiMutex<bool>,
        go: std::sync::mpsc::Sender<()>,
    ) {
        let dropper = std::thread::spawn(move || drop(p));
        let waited = waited_for(gate, std::time::Duration::from_secs(2));
        drop(go);
        dropper.join().unwrap();
        assert!(waited, "the drop did not wait for the filler");
    }

    /// The filler holds a publisher's channel while it is on it. The publisher's drop waits for
    /// it, so the name is free when the drop returns: a publisher of it can be made at once.
    #[test]
    fn a_publisher_dropped_while_the_filler_is_on_it_can_be_made_again_at_once() {
        let n = name("refill");
        let p = publisher(&n, 65536, Growth::Static);
        let go = filler_on(&p.sh);
        let gate = Arc::clone(p.sh.watched.get().unwrap());
        drop_under_the_filler(p, &gate, go);
        drop(try_publisher(&n, 65536, Growth::Static).expect("the name was still taken"));
    }

    /// The same for the channel the filler made for a resize the publisher has not taken: it holds
    /// the publisher lock too.
    #[test]
    fn a_publisher_dropped_with_a_resize_waiting_can_be_made_again_at_once() {
        let n = name("refill_made");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        assert_eq!(p.publish(&vec![1u8; 5 * MIB]), Published::TooLarge);
        let made = || {
            let g = p.sh.grow.get().unwrap().made.lock();
            g.as_ref().map(|(sh, _)| Arc::clone(sh))
        };
        assert!(soon(|| made().is_some()));
        let waiting = made().unwrap();
        let go = filler_on(&waiting);
        let gate = Arc::clone(waiting.watched.get().unwrap());
        drop(waiting);
        drop_under_the_filler(p, &gate, go);
        drop(try_publisher(&n, 0, Growth::PowerOfTwo).expect("the name was still taken"));
    }

    /// A loan still out on slots the publisher left keeps their channel, and with it what the
    /// filler made for a later resize. The publisher's drop lets go of that, or the loan would
    /// keep the name. A loan on the slots the publisher is on keeps it: it may still commit.
    #[test]
    fn a_loan_on_slots_the_publisher_left_does_not_keep_a_resize_it_never_took() {
        let n = name("refill_loan");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let out = p.loan().unwrap();
        let big = vec![1u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        assert_eq!(p.publish(&vec![1u8; 9 * MIB]), Published::TooLarge);
        assert!(soon(|| p.sh.grow.get().unwrap().made.lock().is_some()));
        drop(p);
        drop(try_publisher(&n, 0, Growth::PowerOfTwo).expect("the name was still taken"));
        drop(out);
    }

    /// The filler makes one channel for a resize. A pass that comes while the publisher moves to
    /// it makes no second: nothing would take that one, and it would hold the publisher lock.
    #[test]
    fn a_filler_pass_during_the_move_makes_no_second_channel() {
        let n = name("one_made");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let big = vec![1u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(soon(|| p.sh.grow.get().unwrap().made.lock().is_some()));
        let old = Arc::clone(&p.sh);
        let grow = Arc::clone(old.grow.get().unwrap());
        // The filler is on the channel the publisher is about to leave, before its pass.
        let go = filler_on(&old);
        super::super::shared::RESIZE_TAKEN.set(Some(Box::new(move || {
            drop(go);
            // The move holds `made`, so the pass comes to wait for it. A move that did not would
            // let the pass through, and the limit then leaves it the time to make a channel.
            waited_for(&grow.made, std::time::Duration::from_millis(500));
        })));
        assert_eq!(p.publish(&big), Published::Ok);
        // That pass is over once the filler is back on the channel.
        drop(filler_on(&old));
        assert!(
            p.sh.grow.get().unwrap().made.lock().is_none(),
            "a second channel was made for the resize the publisher took"
        );
    }

    /// `n`'s subscriber, whose publisher moved to larger slots and went before the next take.
    fn left_after_a_resize(n: &str) -> Channel {
        let mut p = publisher(n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(n);
        assert_eq!(p.publish(&[1]), Published::Ok);
        assert!(s.take().is_some());
        let big = vec![7u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        s
    }

    /// The epoch the signpost names is the dead publisher's own, stored by its resize.
    #[test]
    fn a_publisher_gone_after_a_resize_leaves_its_subscriber_orphaned() {
        let n = name("gone_after");
        let mut s = left_after_a_resize(&n);
        assert!(s.take().is_none());
        assert!(s.orphaned());
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        assert_eq!(p.publish(&[2]), Published::Ok);
        assert_eq!(s.take().unwrap().data(), [2]);
        assert!(!s.orphaned());
    }

    /// A loan still out on the slots it left keeps that segment's publisher lock, not the new one's.
    #[test]
    fn a_publisher_gone_after_a_resize_is_seen_gone_with_a_loan_out_on_the_old_slots() {
        let n = name("gone_loan");
        let mut p = publisher(&n, 0, Growth::PowerOfTwo);
        let mut s = subscriber(&n);
        let out = p.loan().unwrap();
        let big = vec![7u8; 5 * MIB];
        assert_eq!(p.publish(&big), Published::TooLarge);
        assert!(publish_soon(&mut p, &big));
        drop(p);
        assert!(s.take().is_none());
        assert!(!segment_publisher_dead(s.sh.seg.name()));
        assert!(s.orphaned());
        drop(out);
    }

    /// One that starts while the take looks for the dead one is attached to by the next take.
    #[test]
    fn a_publisher_that_starts_during_the_probe_leaves_no_orphan() {
        let n = name("probe_start");
        let mut s = left_after_a_resize(&n);
        let started = Rc::new(Cell::new(None));
        let (slot, key) = (Rc::clone(&started), n.clone());
        super::super::shared::AFTER_PROBE.set(Some(Box::new(move || {
            slot.set(Some(publisher(&key, 0, Growth::PowerOfTwo)));
        })));
        assert!(s.take().is_none());
        let mut p = started.take().expect("the take did not probe");
        assert!(!s.orphaned(), "orphaned by a publisher that lives");
        assert_eq!(p.publish(&[2]), Published::Ok);
        assert_eq!(s.take().unwrap().data(), [2]);
    }

    fn try_publisher(name: &str, slot_size: u32, growth: Growth) -> crate::Result<Channel> {
        let config = PublisherConfig {
            alloc: Alloc::Slot,
            slot_size,
            slot_count: 4,
            growth,
            ..PublisherConfig::default()
        };
        let none = Stream::default();
        Channel::create_config(
            name,
            &config,
            NO_SCHEMA,
            MemoryPolicy::default(),
            none,
            -1,
            None,
        )
    }
}
