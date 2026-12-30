//! What C++ `Loan` does: `data()`, then `capacity()`, then a write through the first
//! pointer. Both accessors call `flux_loan_data`. Run under Miri to check the aliasing:
//! `cargo +nightly miri test -p flux_ffi --test loan_data`.

use flux_ffi::*;

#[test]
fn a_second_loan_data_keeps_the_first_pointer_valid() {
    let mut ch: *mut flux_channel = std::ptr::null_mut();
    let mut l = flux_loan { opaque: [0; 32] };
    let mut cap = 0usize;
    let (l, cap) = (&raw mut l, &raw mut cap);
    // SAFETY: every pointer is to a live local; the loan is ended before the channel is freed.
    let made = unsafe { flux_channel_new(64, 2, &raw mut ch) };
    assert_eq!(made, flux_status::FLUX_OK);
    // SAFETY: as above.
    let loaned = unsafe { flux_channel_loan(ch, l) };
    assert_eq!(loaned, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: as above.
    let p = unsafe { flux_loan_data(l, cap) };
    // SAFETY: the loan's capacity is 64 bytes.
    unsafe { p.write(1) };
    // SAFETY: as above.
    assert_eq!(unsafe { flux_loan_data(l, cap) }, p);
    // SAFETY: as above.
    let rest = unsafe { p.add(1) };
    // SAFETY: bytes 1..64 of the loan.
    unsafe { rest.write_bytes(7, 63) };
    // SAFETY: as above.
    let m = unsafe { flux_loan_memory(l) };
    assert_eq!((m.device_type, m.device_id, m.device_ptr), (1, 0, 0));
    assert_eq!((m.host_ptr, m.size), (p, 64));
    // SAFETY: the first byte of the loan.
    unsafe { m.host_ptr.write(2) };
    // SAFETY: as above.
    unsafe { p.write(1) };
    // SAFETY: as above.
    let sent = unsafe { flux_loan_commit(l) };
    assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: as above.
    assert!(unsafe { flux_loan_data(l, cap) }.is_null());
    // SAFETY: as above.
    let ended = unsafe { flux_loan_memory(l) };
    assert_eq!((ended.device_type, ended.size), (0, 0));
    assert!(ended.host_ptr.is_null());
    // SAFETY: as above.
    unsafe { flux_loan_abort(l) };
    // SAFETY: as above.
    unsafe { flux_channel_free(ch) };
}

fn publisher(name: &std::ffi::CStr) -> *mut flux_channel {
    let mut ch: *mut flux_channel = std::ptr::null_mut();
    let config = flux_publisher_config_default();
    // SAFETY: name is a C string, config and ch are live locals, and no stream is given.
    let made = unsafe {
        flux_channel_create(
            name.as_ptr(),
            &raw const config,
            flux_core::NO_SCHEMA,
            FLUX_MEMORY_DEFAULT,
            std::ptr::null(),
            &raw mut ch,
        )
    };
    assert_eq!(made, flux_status::FLUX_OK);
    ch
}

fn mapped(file: &str) -> bool {
    let maps = std::fs::read_to_string("/proc/self/maps").unwrap();
    maps.lines().any(|l| l.contains(file))
}

/// What a Python array over a committed loan relies on: the loan storage keeps the segment mapped
/// after the commit and after its publisher is freed, and a new publisher opens on the name.
#[test]
#[cfg_attr(miri, ignore = "shared memory")]
fn a_committed_loan_storage_keeps_the_mapping_past_its_publisher() {
    let key = format!("/ffi{}_loan_mapping", std::process::id());
    let name = flux_core::signpost_name(&key, flux_core::NO_SCHEMA).unwrap();
    let c_name = std::ffi::CString::new(name.clone()).unwrap();
    let ch = publisher(&c_name);
    let epoch = flux_core::read_channel_stats(&name).epoch;
    let file = format!("{}.e{epoch} ", &name[1..]);
    let mut l = flux_loan { opaque: [0; 32] };
    let mut cap = 0usize;
    let (l, cap) = (&raw mut l, &raw mut cap);
    // SAFETY: a live handle and zeroed loan storage.
    let loaned = unsafe { flux_channel_loan(ch, l) };
    assert_eq!(loaned, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: the storage holds a loan.
    let p = unsafe { flux_loan_data(l, cap) };
    // SAFETY: the first byte of the loan.
    unsafe { p.write(7) };
    // SAFETY: the storage holds a loan.
    let sent = unsafe { flux_loan_commit_len(l, 1) };
    assert_eq!(sent, flux_published::FLUX_PUBLISHED_OK);
    // SAFETY: a handle from flux_channel_create, freed once.
    unsafe { flux_channel_free(ch) };
    assert!(mapped(&file), "the storage let the mapping go");
    // SAFETY: the mapping is still there, as checked above.
    assert_eq!(unsafe { p.read() }, 7);
    let again = publisher(&c_name);
    // SAFETY: the storage of the committed loan.
    unsafe { flux_loan_abort(l) };
    assert!(!mapped(&file), "the mapping outlived the storage");
    // SAFETY: a handle from flux_channel_create, freed once.
    unsafe { flux_channel_free(again) };
}
