use std::ffi::c_void;

use flux_core::{JoinCounts, JoinSets};

use crate::status::{flux_status, status};

/// Which frames of a join go together; the caller holds them. One thread, but for `read_stats`.
pub struct flux_join {
    j: JoinSets,
    // Every call borrows a field, never the whole handle, so a reader's `&counts` on another
    // thread overlaps no `&mut j`. One thread writes the counts and nothing is ordered by them:
    // Relaxed is enough.
    counts: JoinCounts,
}

#[repr(C)]
pub struct flux_join_stats {
    pub sets: u64,
    pub timed_out: u64,
    pub without_publisher: u64,
    pub late: u64,
    pub no_key: u64,
}

/// Every join's arguments are checked here; only one by key calls the rest. A negative timeout is
/// none.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_create(
    each: usize,
    latest: usize,
    by_key: bool,
    tolerance_ns: i64,
    timeout_ns: i64,
    out: *mut *mut flux_join,
) -> flux_status {
    let r = JoinSets::new(each, latest, by_key, tolerance_ns, timeout_ns);
    status(r.map(|j| {
        let counts = JoinCounts::default();
        // SAFETY: out is valid for a write.
        unsafe { out.write(Box::into_raw(Box::new(flux_join { j, counts }))) };
    }))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_free(j: *mut flux_join) {
    if !j.is_null() {
        // SAFETY: a handle from flux_join_create, freed once.
        drop(unsafe { Box::from_raw(j) });
    }
}

unsafe fn sets<'a>(j: *mut flux_join) -> (&'a mut JoinSets, &'a JoinCounts) {
    // SAFETY: the caller passes a live handle, used by one thread at a time but for the counts.
    let sets = unsafe { &mut (*j).j };
    // SAFETY: as above.
    (sets, unsafe { &(*j).counts })
}

unsafe fn counts<'a>(j: *const flux_join) -> &'a JoinCounts {
    // SAFETY: valid handle.
    unsafe { &(*j).counts }
}

/// Input `i` holds no frame, so its next one is to be taken and offered.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_wants(j: *const flux_join, i: usize) -> bool {
    // SAFETY: valid handle.
    unsafe { &(*j).j }.wants(i)
}

/// False for a late frame, to be dropped: its set, or a later one, has run.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_offer(
    j: *mut flux_join,
    i: usize,
    key: u64,
    publish_ns: u64,
) -> bool {
    // SAFETY: valid handle.
    let (j, counts) = unsafe { sets(j) };
    j.offer(counts, i, key, publish_ns)
}

/// Whether a set is to run now. `up` says whether input `i` has a publisher, `probe` asking anew;
/// it does not call back into the join.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_ready(
    j: *mut flux_join,
    now_ns: u64,
    up: unsafe extern "C" fn(ctx: *mut c_void, i: usize, probe: bool) -> bool,
    ctx: *mut c_void,
) -> bool {
    // SAFETY: valid handle.
    let (j, _) = unsafe { sets(j) };
    // SAFETY: a C function given for this ctx.
    j.ready(now_ns, |i, probe| unsafe { up(ctx, i, probe) })
}

/// Input `i`'s frame is in the set `flux_join_ready` found.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_in_set(j: *const flux_join, i: usize) -> bool {
    // SAFETY: valid handle.
    unsafe { &(*j).j }.in_set(i)
}

/// The set's frames were moved out, or a join without a key ran.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_ran(j: *mut flux_join) {
    // SAFETY: valid handle.
    let (j, counts) = unsafe { sets(j) };
    j.ran(counts);
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_no_key(j: *const flux_join) {
    // SAFETY: valid handle.
    unsafe { counts(j) }.no_key();
}

/// Any thread, also while another runs the join; each count is read alone.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_read_stats(j: *const flux_join, out: *mut flux_join_stats) {
    // SAFETY: valid handle.
    let s = unsafe { counts(j) }.read();
    // SAFETY: out is valid for a write.
    unsafe {
        out.write(flux_join_stats {
            sets: s.sets,
            timed_out: s.timed_out,
            without_publisher: s.without_publisher,
            late: s.late,
            no_key: s.no_key,
        });
    }
}

/// As `flux_source.due`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_due(j: *const flux_join) -> i64 {
    // SAFETY: valid handle.
    unsafe { &(*j).j }.due()
}
