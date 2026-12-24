//! Which frames of a join by key go together, and when their set runs. The binding takes and holds
//! the frames, at most one per input; here is the key and publish time of each. Keys grow on every
//! input, so an input holding a larger key has no frame of a smaller one to come.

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
        })
    }

    /// Whether to take a frame of input `i`: it holds none.
    pub fn wants(&self, i: usize) -> bool {
        !self.inputs[i].held
    }

    /// False for a late frame, to be dropped: its set, or a later one, has run.
    pub fn offer(&mut self, i: usize, key: u64, publish_ns: u64) -> bool {
        self.inputs[i].newest = key;
        // Every input is behind the last set: the numbers started over, as a replayed bag's do.
        self.ran = self
            .ran
            .filter(|&ran| self.inputs.iter().any(|x| x.newest >= ran));
        if self.ran.is_some_and(|ran| self.within(key, ran)) {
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
        now_ns >= end
    }

    /// Input `i`'s frame is in the set `ready` found.
    pub fn in_set(&self, i: usize) -> bool {
        self.inputs[i].held && self.within(self.inputs[i].newest, self.next)
    }

    /// The set's frames were moved out. The next set may be complete with no frame to wake for.
    pub fn ran(&mut self) {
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

    #[test]
    fn frames_within_the_tolerance_run_together_and_a_later_one_waits() {
        let mut j = by_key(3, 10, NONE);
        assert!(j.offer(0, 100, 1));
        assert!(j.offer(1, 110, 2));
        assert!(!j.ready(3, up), "input 2 may still come");
        assert!(j.offer(2, 111, 3));
        assert!(j.ready(4, up));
        assert_eq!(in_set(&j), [true, true, false]);
        j.ran();
        assert!(j.wants(0) && j.wants(1) && !j.wants(2));
        assert!(!j.offer(0, 105, 5), "its set ran");
        assert!(j.wants(0));
    }

    #[test]
    fn a_set_runs_without_an_input_that_passed_it_or_has_no_publisher() {
        let mut j = by_key(3, 0, NONE);
        assert!(j.offer(0, 1, 1));
        assert!(j.offer(1, 2, 2));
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
        let mut j = by_key(2, 0, 50);
        assert!(j.offer(0, 7, 1_000));
        assert!(!j.ready(1_020, up));
        assert_eq!(j.due(), 1_050);
        assert!(j.ready(1_050, up));
        assert_eq!(in_set(&j), [true, false]);
        j.ran();
        assert_eq!(j.due(), 0);
        assert!(!j.ready(1_060, up), "nothing is held");
        assert_eq!(j.due(), -1);
    }
}
