//! Which frames of a join by key go together, and when their set runs. The binding takes and holds
//! the frames, at most one per input; here is the key and publish time of each. Keys grow on every
//! input, so an input holding a larger key has no frame of a smaller one to come.

#![allow(
    clippy::disallowed_types,
    reason = "the join counters, one writer, each read alone"
)]

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

use crate::error::{Error, Result};

/// shortcut: a provisional cap, raise it once a join needs more; one executor waits on up to 127.
pub const MAX_JOIN_INPUTS: usize = 16;

#[derive(Clone, Default)]
struct Input {
    /// The key of the last frame taken, held or not.
    newest: u64,
    publish_ns: u64,
    held: bool,
    asked: bool,
    gone: bool,
}

/// What a join did, written by the thread that serves it and read by any. It is kept apart from the
/// `JoinSets`, which that thread borrows mutably.
#[derive(Default)]
pub struct JoinCounts {
    sets: AtomicU64,
    timed_out: AtomicU64,
    without_publisher: AtomicU64,
    late: AtomicU64,
    no_key: AtomicU64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct JoinStats {
    /// Sets run; for a join without a key, its runs.
    pub sets: u64,
    /// Sets run at the timeout while an input that had a publisher was missing.
    pub timed_out: u64,
    /// Inputs left out of a set for having no publisher, one per input per set.
    pub without_publisher: u64,
    /// Frames dropped as late.
    pub late: u64,
    /// Frames the binding's key gave no key for.
    pub no_key: u64,
}

impl JoinCounts {
    pub fn read(&self) -> JoinStats {
        JoinStats {
            sets: self.sets.load(Relaxed),
            timed_out: self.timed_out.load(Relaxed),
            without_publisher: self.without_publisher.load(Relaxed),
            late: self.late.load(Relaxed),
            no_key: self.no_key.load(Relaxed),
        }
    }

    /// The binding's key gave no key for a frame.
    pub fn no_key(&self) {
        add(&self.no_key, 1);
    }
}

/// One writer: a load and a store, no read-modify-write.
fn add(word: &AtomicU64, n: u64) {
    word.store(word.load(Relaxed) + n, Relaxed);
}

pub struct JoinSets {
    inputs: Vec<Input>,
    tolerance: u64,
    /// `None` waits without a limit.
    timeout_ns: Option<u64>,
    /// The first key of the set `ready` found.
    next: u64,
    /// The first key of the set `asked` and `gone` are about.
    asked_for: u64,
    /// The first key of the last set run.
    ran: Option<u64>,
    due: i64,
    /// The set `ready` found runs because its timeout is over.
    timed_out: bool,
    /// A late frame's key was below the one before it on its input, since `ready` last asked.
    went_back: bool,
}

impl JoinSets {
    /// For the checks every join shares, by key or not. A negative timeout is none.
    pub fn new(
        each: usize,
        latest: usize,
        by_key: bool,
        tolerance_ns: i64,
        timeout_ns: i64,
    ) -> Result<JoinSets> {
        let refuse = |why: String| Err(Error::InvalidArgument(why));
        if each == 0 {
            return refuse("a join needs an input that is not latest: those start no run".into());
        }
        if !(2..=MAX_JOIN_INPUTS).contains(&(each + latest)) {
            return refuse(format!("a join has 2 to {MAX_JOIN_INPUTS} inputs"));
        }
        let tolerance = u64::try_from(tolerance_ns);
        let timeout_ns = u64::try_from(timeout_ns).ok();
        let (Ok(tolerance), true) = (
            tolerance,
            by_key || (tolerance_ns <= 0 && timeout_ns.is_none()),
        ) else {
            return refuse(
                "a join's tolerance and timeout need a key, and the tolerance is zero or more"
                    .into(),
            );
        };
        if by_key && latest > 0 {
            return refuse("a join by key has no latest input".into());
        }
        Ok(JoinSets {
            inputs: vec![Input::default(); each],
            tolerance,
            timeout_ns,
            next: 0,
            asked_for: 0,
            ran: None,
            due: -1,
            timed_out: false,
            went_back: false,
        })
    }

    /// Whether to take a frame of input `i`: it holds none.
    pub fn wants(&self, i: usize) -> bool {
        !self.inputs[i].held
    }

    /// False for a late frame, to be dropped: its set, or a later one, has run.
    pub fn offer(&mut self, counts: &JoinCounts, i: usize, key: u64, publish_ns: u64) -> bool {
        let back = key < self.inputs[i].newest;
        self.inputs[i].newest = key;
        self.forget_a_set_all_are_behind();
        if self.ran.is_some_and(|ran| self.within(key, ran)) {
            add(&counts.late, 1);
            // Keys grow on an input, so its numbers started over: with a new publisher, while
            // those ahead of the last set may have none left. `ready` asks.
            self.went_back |= back;
            return false;
        }
        let input = &mut self.inputs[i];
        input.held = true;
        input.publish_ns = publish_ns;
        true
    }

    /// True when the set is to run that starts at the smallest key held and reaches the tolerance
    /// past it: each input has a frame in it, has passed it or has no publisher, or the timeout
    /// since the set's first publish is over. `up(i, probe)` says whether input `i` has a
    /// publisher; `probe` once per set, as asking costs syscalls.
    pub fn ready(&mut self, now_ns: u64, mut up: impl FnMut(usize, bool) -> bool) -> bool {
        self.due = -1;
        self.timed_out = false;
        if std::mem::take(&mut self.went_back) {
            self.forget_the_gone(&mut up);
        }
        let held = self.inputs.iter().filter(|x| x.held);
        let Some(next) = held.map(|x| x.newest).min() else {
            return false;
        };
        self.next = next;
        // A smaller key than the last call's makes another set: who had no publisher may be back.
        if next != self.asked_for {
            self.asked_for = next;
            self.forget_answers();
        }
        let mut waiting = false;
        for (i, input) in self.inputs.iter_mut().enumerate() {
            if input.held || input.gone {
                continue;
            }
            input.gone = !up(i, !input.asked);
            input.asked = true;
            if input.gone {
                input.newest = 0;
            } else {
                waiting = true;
            }
        }
        if !waiting {
            return true;
        }
        let Some(timeout) = self.timeout_ns else {
            return false;
        };
        let first = (0..self.inputs.len())
            .filter(|&i| self.in_set(i))
            .map(|i| self.inputs[i].publish_ns)
            .min();
        let end = first.unwrap_or(now_ns).saturating_add(timeout);
        self.due = i64::try_from(end).unwrap_or(i64::MAX);
        self.timed_out = now_ns >= end;
        self.timed_out
    }

    /// Input `i`'s frame is in the set `ready` found.
    pub fn in_set(&self, i: usize) -> bool {
        self.inputs[i].held && self.within(self.inputs[i].newest, self.next)
    }

    /// The set's frames were moved out, or a join without a key ran. The next set may be complete
    /// with no frame to wake for.
    pub fn ran(&mut self, counts: &JoinCounts) {
        let gone = self.inputs.iter().filter(|x| x.gone && !x.held).count();
        add(&counts.sets, 1);
        add(&counts.timed_out, u64::from(self.timed_out));
        add(&counts.without_publisher, gone as u64);
        for i in 0..self.inputs.len() {
            self.inputs[i].held &= !self.in_set(i);
        }
        self.forget_answers();
        self.ran = Some(self.next);
        self.due = 0;
    }

    /// As `Source::due`.
    pub fn due(&self) -> i64 {
        self.due
    }

    /// Every input is behind the last set: the numbers started over, as a replayed bag's do.
    fn forget_a_set_all_are_behind(&mut self) {
        self.ran = self
            .ran
            .filter(|&ran| self.inputs.iter().any(|x| x.newest >= ran));
    }

    /// An input ahead of the last set that has no publisher holds no numbers back: the ones that
    /// started over on another input are not late for it. Asked as `ready` asks, once per set.
    fn forget_the_gone(&mut self, up: &mut impl FnMut(usize, bool) -> bool) {
        let Some(ran) = self.ran else {
            return;
        };
        for (i, input) in self.inputs.iter_mut().enumerate() {
            if input.held || input.newest < ran {
                continue;
            }
            input.gone = !up(i, !input.asked);
            input.asked = true;
            if input.gone {
                input.newest = 0;
            }
        }
        self.forget_a_set_all_are_behind();
    }

    fn forget_answers(&mut self) {
        for input in &mut self.inputs {
            input.asked = false;
            input.gone = false;
        }
    }

    /// `key` is in the set that starts at `first`, or before it.
    fn within(&self, key: u64, first: u64) -> bool {
        key.saturating_sub(first) <= self.tolerance
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NONE: i64 = -1;

    fn by_key(n: usize, tolerance_ns: i64, timeout_ns: i64) -> JoinSets {
        JoinSets::new(n, 0, true, tolerance_ns, timeout_ns).unwrap()
    }

    fn up(_: usize, _: bool) -> bool {
        true
    }

    fn in_set(j: &JoinSets) -> Vec<bool> {
        (0..j.inputs.len()).map(|i| j.in_set(i)).collect()
    }

    #[test]
    fn new_refuses_what_no_join_can_serve() {
        let max = MAX_JOIN_INPUTS;
        for (each, latest, key, tolerance, timeout) in [
            (0, 2, false, 0, NONE),
            (1, 0, false, 0, NONE),
            (1, 0, true, 0, NONE),
            (max + 1, 0, false, 0, NONE),
            (max, 1, false, 0, NONE),
            (2, 0, false, 1, NONE),
            (2, 0, false, 0, 0),
            (2, 0, true, -1, NONE),
            (1, 1, true, 0, NONE),
        ] {
            let made = JoinSets::new(each, latest, key, tolerance, timeout);
            assert!(
                matches!(made, Err(Error::InvalidArgument(_))),
                "{each} {latest} {key} {tolerance} {timeout}"
            );
        }
        for (each, latest, key, tolerance, timeout) in [
            (2, 0, false, 0, NONE),
            (1, 1, false, 0, NONE),
            (max, 0, false, 0, NONE),
            (1, max - 1, false, 0, NONE),
            (2, 0, true, 0, NONE),
            (2, 0, true, 5, 0),
            (2, 0, true, 0, -5),
        ] {
            assert!(
                JoinSets::new(each, latest, key, tolerance, timeout).is_ok(),
                "{each} {latest} {key} {tolerance} {timeout}"
            );
        }
    }

    /// Both publishers ended after set 3 and only input 0's came back, its numbers from 1 again.
    /// The first of them is late for set 3; then the join finds input 1 without a publisher.
    #[test]
    fn numbers_one_input_starts_over_run_when_the_other_has_no_publisher() {
        let c = JoinCounts::default();
        let mut j = by_key(2, 0, NONE);
        for key in 1..=3 {
            assert!(j.offer(&c, 0, key, key) && j.offer(&c, 1, key, key));
            assert!(j.ready(key, up));
            j.ran(&c);
        }
        let only_0 = |i: usize, _: bool| i == 0;
        assert!(!j.offer(&c, 0, 1, 10), "behind the last set, until asked");
        assert!(!j.ready(10, only_0));
        for key in 2..=3 {
            assert!(j.offer(&c, 0, key, 10 + key));
            assert!(j.ready(10 + key, only_0));
            assert_eq!(in_set(&j), [true, false]);
            j.ran(&c);
        }
        assert_eq!(c.late.load(Relaxed), 1);
    }

    /// A frame that is late, its key above the one before it on its input, is its publisher's
    /// own delayed frame: the set it is late for is not forgotten, whoever has no publisher.
    #[test]
    fn a_delayed_frame_stays_late_while_another_input_has_no_publisher() {
        let c = JoinCounts::default();
        let mut j = by_key(2, 0, 0);
        assert!(j.offer(&c, 0, 1, 1) && j.offer(&c, 1, 1, 1));
        assert!(j.ready(1, up));
        j.ran(&c);
        // Set 3 runs at its timeout with input 0 alone; input 1's frame 2 then comes late.
        assert!(j.offer(&c, 0, 3, 3));
        assert!(j.ready(3, up));
        j.ran(&c);
        let only_1 = |i: usize, _: bool| i == 1;
        assert!(!j.offer(&c, 1, 2, 4));
        assert!(!j.ready(4, only_1));
        assert!(!j.offer(&c, 1, 3, 5), "set 3 ran");
        assert_eq!(c.late.load(Relaxed), 2);
    }

    #[test]
    fn frames_within_the_tolerance_run_together_and_a_later_one_waits() {
        let c = JoinCounts::default();
        let mut j = by_key(3, 10, NONE);
        assert!(j.offer(&c, 0, 100, 1));
        assert!(j.offer(&c, 1, 110, 2));
        assert!(!j.ready(3, up), "input 2 may still come");
        assert!(j.offer(&c, 2, 111, 3));
        assert!(j.ready(4, up));
        assert_eq!(in_set(&j), [true, true, false]);
        j.ran(&c);
        assert!(j.wants(0) && j.wants(1) && !j.wants(2));
        assert!(!j.offer(&c, 0, 105, 5), "its set ran");
        assert!(j.wants(0));
    }

    #[test]
    fn a_set_runs_without_an_input_that_passed_it_or_has_no_publisher() {
        let c = JoinCounts::default();
        let mut j = by_key(3, 0, NONE);
        assert!(j.offer(&c, 0, 1, 1));
        assert!(j.offer(&c, 1, 2, 2));
        let mut probes = vec![];
        let gone = |i: usize, probe: bool| {
            probes.push((i, probe));
            i != 2
        };
        assert!(j.ready(3, gone));
        assert_eq!(probes, [(2, true)]);
        assert_eq!(in_set(&j), [true, false, false]);
    }

    #[test]
    fn the_timeout_counts_from_the_sets_first_publish() {
        let c = JoinCounts::default();
        let mut j = by_key(2, 0, 50);
        assert!(j.offer(&c, 0, 7, 1_000));
        assert!(!j.ready(1_020, up));
        assert_eq!(j.due(), 1_050);
        assert!(j.ready(1_050, up));
        assert_eq!(in_set(&j), [true, false]);
        j.ran(&c);
        assert_eq!(j.due(), 0);
        assert!(!j.ready(1_060, up), "nothing is held");
        assert_eq!(j.due(), -1);
    }

    fn stats(sets: u64, timed_out: u64, without_publisher: u64, late: u64) -> JoinStats {
        JoinStats {
            sets,
            timed_out,
            without_publisher,
            late,
            no_key: 0,
        }
    }

    #[test]
    fn a_join_without_a_key_counts_its_runs_only() {
        let c = JoinCounts::default();
        let mut j = JoinSets::new(1, 1, false, 0, NONE).unwrap();
        j.ran(&c);
        j.ran(&c);
        assert_eq!(c.read(), stats(2, 0, 0, 0));
    }

    #[test]
    fn a_set_counts_as_timed_out_only_when_the_timeout_ran_it() {
        let c = JoinCounts::default();
        let mut j = by_key(2, 0, 50);
        assert!(j.offer(&c, 0, 1, 1_000));
        assert!(!j.ready(1_020, up));
        assert!(j.ready(1_050, up));
        j.ran(&c);
        assert_eq!(c.read(), stats(1, 1, 0, 0));
        assert!(j.offer(&c, 0, 2, 2_000));
        assert!(j.offer(&c, 1, 3, 2_000));
        assert!(j.ready(2_100, up), "input 1 passed it, past the timeout");
        j.ran(&c);
        assert_eq!(c.read(), stats(2, 1, 0, 0));
    }

    #[test]
    fn an_input_without_a_publisher_counts_once_per_set_it_is_left_out_of() {
        let c = JoinCounts::default();
        let mut j = by_key(3, 0, 50);
        assert!(j.offer(&c, 0, 1, 1_000));
        assert!(!j.ready(1_010, |i, _| i != 2), "input 1 may still come");
        assert!(!j.ready(1_020, |i, _| i != 2));
        assert!(j.ready(1_050, |i, _| i != 2));
        j.ran(&c);
        assert_eq!(c.read(), stats(1, 1, 1, 0));
        // Found gone, then back with a frame of the set: it is in it.
        assert!(j.offer(&c, 0, 2, 2_000));
        assert!(!j.ready(2_010, |i, _| i != 2));
        assert!(j.offer(&c, 1, 2, 2_000));
        assert!(j.offer(&c, 2, 2, 2_000));
        assert!(j.ready(2_020, |i, _| i != 2));
        j.ran(&c);
        assert_eq!(c.read(), stats(2, 1, 1, 0));
        assert!(j.offer(&c, 0, 3, 3_000));
        assert!(j.ready(3_010, |i, _| i == 0));
        j.ran(&c);
        assert_eq!(c.read(), stats(3, 1, 3, 0));
    }

    #[test]
    fn a_frame_of_a_set_that_ran_counts_as_late() {
        let c = JoinCounts::default();
        let mut j = by_key(2, 5, NONE);
        assert!(j.offer(&c, 0, 10, 1));
        assert!(j.offer(&c, 1, 20, 2));
        assert!(j.ready(3, up));
        j.ran(&c);
        assert!(!j.offer(&c, 1, 15, 4));
        assert!(!j.offer(&c, 0, 12, 4));
        assert!(j.offer(&c, 0, 20, 5));
        assert_eq!(c.read(), stats(1, 0, 0, 2));
    }

    #[test]
    fn a_frame_with_no_key_counts_as_the_binding_says() {
        let c = JoinCounts::default();
        c.no_key();
        c.no_key();
        assert_eq!(c.read().no_key, 2);
        assert_eq!(c.read().sets, 0);
    }
}
