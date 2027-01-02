//! A subscription's life over its publishers: it attaches once one is up, again after that one
//! restarts, and is left out while the publisher there refuses it. The bindings hold no such state.

#![allow(
    clippy::disallowed_types,
    reason = "the counts and settings other threads read and write, Relaxed but for the guard"
)]

use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering, Ordering::Relaxed};
use std::time::Duration;

use crate::channel::{Channel, Frame, PublisherWatch, Refused, ReleaseMode};
use crate::error::{Error, Result};
use crate::gpu::{FenceWait, Stream};
use crate::manifest::read_channel_stats;
use crate::qos::{MemoryPolicy, QoS};
use crate::sys;

/// A blocking take asks its `stop` this often, as a futex wait sees no shutdown or signal. It is
/// also how often a signpost that could not be held is looked at again.
const SLICE_NS: u64 = 100_000_000;

/// Who takes: once an executor did, the caller's own takes are refused, as they would split the
/// frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Taker {
    Caller,
    Executor,
}

/// A call the caller must not make, unlike a refusal by the publisher.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Misuse {
    TwoThreads,
    Served,
    /// The frames are the parent's to borrow: a forked child would wait on them unbounded.
    Inherited,
}

impl fmt::Display for Misuse {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Misuse::TwoThreads => {
                "flux: two threads used one subscription at once; give each thread its own"
            }
            Misuse::Served => {
                "flux: an executor serves this subscription; take its frames in the callback"
            }
            Misuse::Inherited => {
                "flux: this subscription came across fork(); open a new one in the child"
            }
        })
    }
}

/// Over the subscription's life, but for `refused`, which is the attached channel's.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SubscriberStats {
    pub attached: bool,
    /// Changes on every re-attach; 0 while not attached.
    pub attach_generation: u32,
    pub lost: u64,
    pub resizes: u64,
    /// The attached publisher's slots; 0 while not attached.
    pub slot_size: u32,
    pub slot_count: u32,
    pub aux_size: u32,
    pub refused: Refused,
    /// This and `fence_wait` are as of the last take: releases happen outside any call.
    pub fence_failed: u64,
    pub fence_wait: FenceWait,
}

/// What any thread may use, kept apart from the `Subscriber`, which its taking thread borrows
/// mutably.
#[derive(Default)]
pub struct SubscriberShared {
    busy: AtomicBool,
    served: AtomicBool,
    attached: AtomicBool,
    generation: AtomicU32,
    lost: AtomicU64,
    resizes: AtomicU64,
    slots: [AtomicU32; 3],
    refused: [AtomicU64; 5],
    fence_failed: AtomicU64,
    waits: [AtomicU64; 6],
    fence_timeout_ns: AtomicU64,
    deferred: AtomicBool,
}

/// One thread's turn on a subscription, until dropped.
pub struct Turn<'a>(&'a AtomicBool);

impl Drop for Turn<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release); // order: subscriber_busy
    }
}

impl SubscriberShared {
    /// Before any call on the `Subscriber` that takes or attaches: a second thread's is refused,
    /// since a re-attach would free the mapping under the first.
    pub fn enter(&self) -> std::result::Result<Turn<'_>, Misuse> {
        // order: subscriber_busy
        if self.busy.swap(true, Ordering::Acquire) {
            return Err(Misuse::TwoThreads);
        }
        Ok(Turn(&self.busy))
    }

    /// As `enter`, for a take by `who`.
    pub fn enter_take(&self, who: Taker) -> std::result::Result<Turn<'_>, Misuse> {
        match who {
            Taker::Executor => self.served.store(true, Relaxed),
            Taker::Caller if self.served.load(Relaxed) => return Err(Misuse::Served),
            Taker::Caller => {}
        }
        self.enter()
    }

    pub fn stats(&self) -> SubscriberStats {
        let [slot_size, slot_count, aux_size] =
            [0, 1, 2].map(|i: usize| self.slots[i].load(Relaxed));
        let [max_borrow, no_reader, contended, bad_frame, fence] =
            [0, 1, 2, 3, 4].map(|i: usize| self.refused[i].load(Relaxed));
        let [
            commit_ns,
            commit_waits,
            commit_max_ns,
            release_ns,
            release_waits,
            release_max_ns,
        ] = [0, 1, 2, 3, 4, 5].map(|i: usize| self.waits[i].load(Relaxed));
        SubscriberStats {
            attached: self.attached.load(Relaxed),
            attach_generation: self.generation.load(Relaxed),
            lost: self.lost.load(Relaxed),
            resizes: self.resizes.load(Relaxed),
            slot_size,
            slot_count,
            aux_size,
            refused: Refused {
                max_borrow,
                no_reader,
                contended,
                bad_frame,
                fence,
            },
            fence_failed: self.fence_failed.load(Relaxed),
            fence_wait: FenceWait {
                commit_ns,
                commit_waits,
                commit_max_ns,
                release_ns,
                release_waits,
                release_max_ns,
            },
        }
    }

    /// The taking thread applies this and the release mode, to this channel and every one after.
    pub fn set_fence_timeout(&self, ns: u64) {
        self.fence_timeout_ns.store(ns, Relaxed);
    }

    pub fn set_release_mode(&self, mode: ReleaseMode) {
        self.deferred.store(mode == ReleaseMode::Deferred, Relaxed);
    }

    pub fn release_mode(&self) -> ReleaseMode {
        if self.deferred.load(Relaxed) {
            ReleaseMode::Deferred
        } else {
            ReleaseMode::Wait
        }
    }
}

/// The publisher that refused this subscription.
struct Refusal {
    why: String,
    /// Read before the refused attempt: a publisher that restarts after it is tried, not taken for
    /// the refused one.
    epoch: u32,
    /// When the signpost was last looked at, where no watch is held.
    checked_ns: u64,
}

/// What the channels before this one counted.
#[derive(Default)]
struct Before {
    lost: u64,
    resizes: u64,
    fence_failed: u64,
    waits: FenceWait,
}

fn sum(a: FenceWait, b: FenceWait) -> FenceWait {
    FenceWait {
        commit_ns: a.commit_ns.saturating_add(b.commit_ns),
        commit_waits: a.commit_waits.saturating_add(b.commit_waits),
        commit_max_ns: a.commit_max_ns.max(b.commit_max_ns),
        release_ns: a.release_ns.saturating_add(b.release_ns),
        release_waits: a.release_waits.saturating_add(b.release_waits),
        release_max_ns: a.release_max_ns.max(b.release_max_ns),
    }
}

type OnRefusal = dyn FnMut(Option<&str>);

/// `C` holds the channel, for a binding that hands out a handle on it. One thread at a time
/// (`SubscriberShared::enter`).
pub struct Subscriber<C = Channel> {
    signpost: String,
    fingerprint: u64,
    qos: QoS,
    mem: MemoryPolicy,
    stream: Stream,
    /// Asked at each attach: the type's code may register it after the subscription is made.
    stamp_offset: fn(u64) -> i32,
    ch: Option<C>,
    watch: Option<PublisherWatch>,
    min_slots: u32,
    refusal: Option<Refusal>,
    on_refusal: Box<OnRefusal>,
    before: Before,
    fence_timeout_applied: u64,
    release_mode_applied: ReleaseMode,
}

impl<C: From<Channel> + AsRef<Channel> + AsMut<Channel>> Subscriber<C> {
    /// Fails on a `QoS` or a stream the channel would refuse, before there is a publisher.
    /// `on_refusal` is told each refusal and, with None, its end, within the call that finds it: a
    /// binding keeps the text where only the thread in its turn writes it.
    pub fn new(
        signpost: &str,
        fingerprint: u64,
        qos: QoS,
        mem: MemoryPolicy,
        stream: Stream,
        stamp_offset: fn(u64) -> i32,
        on_refusal: impl FnMut(Option<&str>) + 'static,
    ) -> Result<Subscriber<C>> {
        qos.validate()?;
        stream.check_channel()?;
        Ok(Subscriber {
            signpost: signpost.to_owned(),
            fingerprint,
            qos,
            mem,
            stream,
            stamp_offset,
            ch: None,
            watch: None,
            min_slots: 0,
            refusal: None,
            on_refusal: Box::new(on_refusal),
            before: Before::default(),
            fence_timeout_applied: 0,
            release_mode_applied: ReleaseMode::Wait,
        })
    }

    /// False while no publisher is up. Unlike a take's or an executor's, a refusal is the error
    /// returned and is not remembered.
    pub fn attach(&mut self, shared: &SubscriberShared) -> Result<bool> {
        if self.ch.is_none() && !self.open(shared)? {
            return Ok(false);
        }
        self.apply_settings(shared);
        Ok(true)
    }

    /// As `attach`, for an executor, whose other sources keep running: a refusal is left in
    /// `refusal`, and the publisher is not asked again until it restarts.
    pub fn attach_or_leave_out(&mut self, shared: &SubscriberShared) -> bool {
        if self.left_out() {
            return false;
        }
        self.attach(shared).unwrap_or_else(|e| {
            self.refuse(e.to_string(), None);
            false
        })
    }

    /// Empty too while the publisher refuses this subscription, with `refusal` saying why.
    pub fn take(
        &mut self,
        shared: &SubscriberShared,
    ) -> std::result::Result<Option<Frame>, Misuse> {
        if !self.attach_or_leave_out(shared) {
            return Ok(None);
        }
        self.take_attached(shared, Channel::take)
    }

    /// With no publisher yet it also waits for one. `timeout_ns` < 0 waits forever. Empty at once
    /// while `max_borrow` frames are held. `stop` is asked every `SLICE_NS`; true ends it empty.
    pub fn take_blocking(
        &mut self,
        shared: &SubscriberShared,
        timeout_ns: i64,
        mut stop: impl FnMut() -> bool,
    ) -> std::result::Result<Option<Frame>, Misuse> {
        let deadline = u64::try_from(timeout_ns)
            .ok()
            .map(|t| sys::monotonic_ns().saturating_add(t));
        loop {
            let left = deadline.map_or(u64::MAX, |d| d.saturating_sub(sys::monotonic_ns()));
            let slice = left.min(SLICE_NS).cast_signed();
            let mut attached = self.attach_or_leave_out(shared);
            if attached {
                let v = self.take_attached(shared, |ch| ch.take_blocking(slice))?;
                if v.is_some() || self.channel().is_some_and(|ch| !ch.can_borrow()) {
                    return Ok(v);
                }
                // Not so for a dead publisher's channel let go: that take waited its slice.
                attached = self.refusal.is_none();
            }
            if !attached {
                // The publisher that comes up wakes the watch, which the failed attach armed.
                match &self.watch {
                    Some(w) => _ = w.wait(slice),
                    None => std::thread::sleep(Duration::from_nanos(slice.cast_unsigned())),
                }
            }
            if left <= SLICE_NS || stop() {
                return Ok(None);
            }
        }
    }

    /// A publisher of fewer slots is refused, now and at every attach: frames held in a queue
    /// would fill its ring and stall it for good.
    pub fn require_slots(&mut self, shared: &SubscriberShared, n: u32) -> Result<()> {
        self.min_slots = n;
        self.check_slots(shared)
    }

    /// Why the publisher refused this subscription; None when it did not, or has restarted.
    pub fn refusal(&self) -> Option<&str> {
        self.refusal.as_ref().map(|r| r.why.as_str())
    }

    /// `probe` also asks whether the attached publisher still runs, which costs syscalls: a dead
    /// one stays attached until a take notices.
    pub fn publisher_up(&self, probe: bool) -> bool {
        self.ch.is_some() && (!probe || self.publisher_epoch() != 0)
    }

    pub fn held(&self) -> Option<&C> {
        self.ch.as_ref()
    }

    pub fn channel(&self) -> Option<&Channel> {
        self.ch.as_ref().map(AsRef::as_ref)
    }

    /// While not attached, what an executor sleeps on until a publisher comes up.
    pub fn watch(&self) -> Option<&PublisherWatch> {
        self.watch.as_ref().filter(|_| self.ch.is_none())
    }

    fn open(&mut self, shared: &SubscriberShared) -> Result<bool> {
        let watch = match &mut self.watch {
            Some(w) => w,
            none => match PublisherWatch::open(&self.signpost) {
                Ok(w) => none.insert(w),
                Err(Error::NotReady(_)) => return Ok(false),
                Err(e) => return Err(e),
            },
        };
        let opened = Channel::open_watched_on(
            watch,
            self.fingerprint,
            self.qos,
            self.mem,
            self.stream.clone(),
            (self.stamp_offset)(self.fingerprint),
        );
        match opened {
            Ok(ch) => self.ch = Some(C::from(ch)),
            Err(Error::NotReady(_)) => return Ok(false),
            Err(e) => return Err(e),
        }
        self.fence_timeout_applied = 0;
        self.release_mode_applied = ReleaseMode::Wait;
        self.check_slots(shared)?;
        self.note(shared);
        Ok(true)
    }

    fn apply_settings(&mut self, shared: &SubscriberShared) {
        let Some(ch) = self.ch.as_ref().map(AsRef::as_ref) else {
            return;
        };
        let timeout = shared.fence_timeout_ns.load(Relaxed);
        if timeout != self.fence_timeout_applied {
            ch.set_fence_timeout(timeout);
            self.fence_timeout_applied = timeout;
        }
        let mode = shared.release_mode();
        if mode != self.release_mode_applied {
            ch.set_release_mode(mode);
            self.release_mode_applied = mode;
        }
    }

    fn take_attached(
        &mut self,
        shared: &SubscriberShared,
        take: impl FnOnce(&mut Channel) -> Option<Frame>,
    ) -> std::result::Result<Option<Frame>, Misuse> {
        let Some(ch) = self.ch.as_mut().map(AsMut::as_mut) else {
            return Ok(None);
        };
        if ch.inherited() {
            return Err(Misuse::Inherited);
        }
        let v = take(ch);
        self.note(shared);
        if v.is_none() {
            self.drop_if_gone(shared);
        }
        Ok(v)
    }

    /// A publisher that died leaves its mapping behind, and a restarted one that refused this
    /// subscription, or a slot that would not lock, leaves nothing to take: the mapping goes.
    fn drop_if_gone(&mut self, shared: &SubscriberShared) {
        let Some(ch) = self.channel() else {
            return;
        };
        let refused = ch
            .attach_error()
            .map(|e| (e.to_string(), ch.refused_epoch()));
        if ch.orphaned() {
            self.drop_channel(shared);
        } else if let Some((why, epoch)) = refused {
            self.drop_channel(shared);
            self.refuse(why, Some(epoch));
        }
    }

    fn check_slots(&mut self, shared: &SubscriberShared) -> Result<()> {
        let Some(have) = self.channel().map(Channel::slot_count) else {
            return Ok(());
        };
        if have >= self.min_slots {
            return Ok(());
        }
        self.drop_channel(shared);
        Err(Error::InvalidArgument(format!(
            "{} has {have} slots, and this subscription needs {}: the frames it may hold and one \
             to write into",
            self.signpost, self.min_slots
        )))
    }

    /// `by_take` is the epoch a take's own re-attach was refused at. Without a watch, holding the
    /// signpost itself failed, which no restart changes.
    fn refuse(&mut self, why: String, by_take: Option<u32>) {
        #[cfg(test)]
        tests::before_refusal();
        let epoch = match (&self.watch, by_take) {
            (None, _) => self.publisher_epoch(),
            (Some(w), Some(epoch)) => {
                w.arm();
                epoch
            }
            (Some(w), None) => w.armed(),
        };
        (self.on_refusal)(Some(&why));
        self.refusal = Some(Refusal {
            why,
            epoch,
            checked_ns: sys::monotonic_ns(),
        });
    }

    /// Until the publisher restarts, which the watch shows in one load. Without one the signpost
    /// is read, at most once per `SLICE_NS`.
    fn left_out(&mut self) -> bool {
        let Some(r) = &mut self.refusal else {
            return false;
        };
        let refused = r.epoch;
        let epoch = if let Some(w) = &self.watch {
            w.epoch()
        } else {
            let now = sys::monotonic_ns();
            if now.saturating_sub(r.checked_ns) < SLICE_NS {
                return true;
            }
            r.checked_ns = now;
            self.publisher_epoch()
        };
        if epoch == refused {
            return true;
        }
        self.refusal = None;
        (self.on_refusal)(None);
        false
    }

    /// 0 while no publisher is up.
    fn publisher_epoch(&self) -> u32 {
        let s = read_channel_stats(&self.signpost);
        if s.live { s.epoch } else { 0 }
    }

    fn drop_channel(&mut self, shared: &SubscriberShared) {
        if let Some(ch) = self.ch.take() {
            let (ch, b) = (ch.as_ref(), &mut self.before);
            b.lost = b.lost.saturating_add(ch.lost());
            b.resizes += ch.resizes();
            b.fence_failed += ch.fence_failed();
            b.waits = sum(b.waits, ch.fence_wait());
        }
        self.note(shared);
    }

    fn note(&self, shared: &SubscriberShared) {
        let b = &self.before;
        let ch = self.channel();
        let count = |f: fn(&Channel) -> u64| ch.map_or(0, f);
        shared.attached.store(ch.is_some(), Relaxed);
        shared
            .generation
            .store(ch.map_or(0, Channel::attach_generation), Relaxed);
        shared
            .lost
            .store(b.lost.saturating_add(count(Channel::lost)), Relaxed);
        shared
            .resizes
            .store(b.resizes + count(Channel::resizes), Relaxed);
        shared
            .fence_failed
            .store(b.fence_failed + count(Channel::fence_failed), Relaxed);
        let slots = ch.map_or([0; 3], |ch| {
            [ch.slot_size(), ch.slot_count(), ch.aux_size()]
        });
        for (to, n) in shared.slots.iter().zip(slots) {
            to.store(n, Relaxed);
        }
        let r = ch.map_or_else(Refused::default, |ch| *ch.refused());
        let refused = [r.max_borrow, r.no_reader, r.contended, r.bad_frame, r.fence];
        for (to, n) in shared.refused.iter().zip(refused) {
            to.store(n, Relaxed);
        }
        let w = sum(b.waits, ch.map(Channel::fence_wait).unwrap_or_default());
        let waits = [
            w.commit_ns,
            w.commit_waits,
            w.commit_max_ns,
            w.release_ns,
            w.release_waits,
            w.release_max_ns,
        ];
        for (to, n) in shared.waits.iter().zip(waits) {
            to.store(n, Relaxed);
        }
    }
}

impl AsRef<Channel> for Channel {
    fn as_ref(&self) -> &Channel {
        self
    }
}

impl AsMut<Channel> for Channel {
    fn as_mut(&mut self) -> &mut Channel {
        self
    }
}

#[cfg(test)]
mod tests;
