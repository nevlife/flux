//! Development mode, `FLUX_DEV=1`: a process that sees a state the protocol cannot produce says
//! so and aborts there, and a failure told only through a return value or a counter is printed
//! each time. Off, a refusal costs the load that finds it off.

use std::fmt::Arguments;
use std::io::Write;
use std::sync::OnceLock;

use crate::sys;

pub const ENV: &str = "FLUX_DEV";

static ON: OnceLock<bool> = OnceLock::new();

fn on() -> bool {
    *sys::once_unforked(&ON, || {
        std::env::var_os(ENV).is_some_and(|v| !v.is_empty() && v != "0")
    })
}

/// Reads the variable where a channel is made, so that no refusal is the first to read it.
pub(crate) fn prime() {
    on();
}

/// One write, so the lines of processes that share a stderr stay whole; a stderr that takes
/// none stops nothing.
fn say(what: Arguments, end: &str) {
    let line = format!("flux: {ENV}: {what}{end}\n");
    let _ = std::io::stderr().write_all(line.as_bytes());
}

/// A state the protocol cannot produce: this process's bug, or a peer's.
#[cold]
pub(crate) fn impossible(what: Arguments) {
    if on() {
        say(what, ". Aborting");
        std::process::abort();
    }
}

/// A failure the caller is told only through a return value or a counter.
#[cold]
pub(crate) fn failed(what: Arguments) {
    if on() {
        say(what, "");
    }
}

#[cfg(test)]
mod tests {
    use std::os::unix::process::{CommandExt, ExitStatusExt};
    use std::process::{Command, Output};

    use super::ENV;
    use crate::{Channel, Published};

    const CHILD: &str = "FLUX_TEST_DEV_CHILD";

    /// Runs `test` of this binary alone in a process of its own, with `ENV` set to `dev` or unset.
    fn rerun(test: &str, dev: Option<&str>, vars: &[(&str, &str)]) -> (Output, String, String) {
        let mut cmd = Command::new(std::env::current_exe().unwrap());
        cmd.args([test, "--exact", "--nocapture", "--test-threads=1"])
            .env(CHILD, "1")
            .env_remove(ENV)
            .envs(vars.iter().copied());
        if let Some(v) = dev {
            cmd.env(ENV, v);
        }
        let no_core = || {
            let none = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            // SAFETY: plain data in, and async-signal-safe.
            unsafe { libc::setrlimit(libc::RLIMIT_CORE, &raw const none) };
            Ok(())
        };
        // SAFETY: the closure only calls setrlimit. A child that aborts on purpose leaves no
        // core file and runs no core handler.
        unsafe { cmd.pre_exec(no_core) };
        let out = crate::sys::test_output(&mut cmd);
        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
        (out, stdout, stderr)
    }

    /// `test` passes with the mode off and, with it on, ends on SIGABRT after a line with `line`.
    fn aborts(test: &str, line: &str, vars: &[(&str, &str)]) {
        let (off, stdout, stderr) = rerun(test, None, vars);
        assert!(
            off.status.success() && stdout.contains("1 passed") && !stderr.contains(ENV),
            "off: {stdout}{stderr}"
        );
        let (on, stdout, stderr) = rerun(test, Some("1"), vars);
        assert_eq!(
            on.status.signal(),
            Some(libc::SIGABRT),
            "on: {stdout}{stderr}"
        );
        let said = stderr
            .lines()
            .any(|l| l.starts_with("flux: FLUX_DEV: ") && l.contains(line));
        assert!(said, "{stderr}");
    }

    #[test]
    fn a_release_of_a_slot_that_holds_another_frame_aborts_in_development_mode() {
        aborts(
            "channel::release_twice::a_release_of_a_rewritten_slot_leaves_the_new_borrow_standing",
            "the slot holds another frame",
            &[],
        );
    }

    #[test]
    fn a_release_that_finds_its_count_at_zero_aborts_in_development_mode() {
        aborts(
            "channel::release_twice::a_count_found_at_zero_is_refused_and_its_slot_held",
            "was not above 0",
            &[],
        );
    }

    #[test]
    fn a_frame_whose_header_is_refused_aborts_in_development_mode() {
        aborts(
            "channel::header::a_bad_frame_is_passed_over_once",
            "is refused: its size, shape or dtype",
            &[],
        );
    }

    #[test]
    fn a_sticky_gpu_error_aborts_in_development_mode() {
        aborts(
            "gpu::tests::stand_in::a_sticky_error_wedges_every_gpu_channel_at_once",
            "the GPU of this process is wedged",
            &[(crate::gpu::fake::ENV, "1")],
        );
    }

    #[test]
    fn child_publishes_a_frame_too_large() {
        if std::env::var_os(CHILD).is_none() {
            return;
        }
        let mut ch = Channel::new(64, 4).unwrap();
        assert_eq!(ch.publish(&[0; 65]), Published::TooLarge);
        assert_eq!(ch.loan().unwrap().commit_len(65), Published::TooLarge);
    }

    #[test]
    fn a_refused_publish_is_printed_only_in_development_mode() {
        let test = "dev::tests::child_publishes_a_frame_too_large";
        for off in [None, Some("0"), Some("")] {
            let (out, stdout, stderr) = rerun(test, off, &[]);
            assert!(
                out.status.success() && stdout.contains("1 passed"),
                "{stdout}{stderr}"
            );
            assert!(!stderr.contains(ENV), "{off:?}: {stderr}");
        }
        let (out, stdout, stderr) = rerun(test, Some("1"), &[]);
        assert!(
            out.status.success() && stdout.contains("1 passed"),
            "{stdout}{stderr}"
        );
        let lines = stderr
            .lines()
            .filter(|l| l.starts_with("flux: FLUX_DEV: ") && l.ends_with("gave TooLarge"))
            .count();
        assert_eq!(lines, 2, "{stderr}");
    }

    /// `test` passes with the mode on, and says a line that ends with `end`.
    fn says(test: &str, end: &str, vars: &[(&str, &str)]) {
        let (out, stdout, stderr) = rerun(test, Some("1"), vars);
        assert!(
            out.status.success() && stdout.contains("1 passed"),
            "{stdout}{stderr}"
        );
        // The harness's own "test ... " may come first on the line.
        let said = stderr
            .lines()
            .any(|l| l.contains("flux: FLUX_DEV: ") && l.ends_with(end));
        assert!(said, "{stderr}");
    }

    #[test]
    fn a_failed_commit_fence_is_printed_in_development_mode() {
        says(
            "gpu::tests::stand_in::a_failed_launch_fails_its_fence_and_wedges_nothing",
            "gave FenceFailed",
            &[(crate::gpu::fake::ENV, "1")],
        );
    }

    #[test]
    fn a_failed_release_fence_is_printed_in_development_mode() {
        says(
            "gpu::tests::stand_in::a_failed_deferred_release_outliving_its_subscription_keeps_its_slot",
            "its release fence failed",
            &[(crate::gpu::fake::ENV, "1")],
        );
    }

    #[test]
    fn a_commit_a_later_one_finished_before_is_printed_in_development_mode() {
        says(
            "channel::race::a_commit_overtaken_at_the_sweep_gate_leaves_the_gate_where_it_was_put",
            "which needs its concurrent publish option",
            &[],
        );
    }

    #[test]
    fn a_forked_childs_commit_is_printed_in_development_mode() {
        says(
            "channel::trailer::a_forked_childs_commit_writes_no_list_into_its_parents_slot",
            "gave NotPublisher",
            &[],
        );
    }
}
