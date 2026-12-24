use std::ffi::c_void;

use flux_core::JoinSets;

use crate::status::{flux_status, status};

/// Which frames of a join go together; the caller holds the frames. One thread.
pub struct flux_join {
    j: JoinSets,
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
        // SAFETY: out is valid for a write.
        unsafe { out.write(Box::into_raw(Box::new(flux_join { j }))) };
    }))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_free(j: *mut flux_join) {
    if !j.is_null() {
        // SAFETY: a handle from flux_join_create, freed once.
        drop(unsafe { Box::from_raw(j) });
    }
}

unsafe fn sets<'a>(j: *mut flux_join) -> &'a mut JoinSets {
    // SAFETY: the caller passes a live handle, used by one thread at a time.
    unsafe { &mut (*j).j }
}

/// Input `i` holds no frame, so its next one is to be taken and offered.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_wants(j: *const flux_join, i: usize) -> bool {
    // SAFETY: valid handle.
    unsafe { &*j }.j.wants(i)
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
    unsafe { sets(j) }.offer(i, key, publish_ns)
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
    // SAFETY: valid handle; a C function given for this ctx.
    unsafe { sets(j) }.ready(now_ns, |i, probe| unsafe { up(ctx, i, probe) })
}

/// Input `i`'s frame is in the set `flux_join_ready` found.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_in_set(j: *const flux_join, i: usize) -> bool {
    // SAFETY: valid handle.
    unsafe { &*j }.j.in_set(i)
}

/// The set's frames were moved out.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_ran(j: *mut flux_join) {
    // SAFETY: valid handle.
    unsafe { sets(j) }.ran();
}

/// As `flux_source.due`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn flux_join_due(j: *const flux_join) -> i64 {
    // SAFETY: valid handle.
    unsafe { &*j }.j.due()
}
