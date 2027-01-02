//! On the host GPU. Each test returns early where the host has no CUDA device. The GPU writes and
//! reads with `cuMemsetD8Async` and `cuMemcpyDtoH`, which need no compiled kernel.

#![allow(clippy::disallowed_types, reason = "a test")]

use std::ffi::{c_int, c_void};
use std::os::fd::AsRawFd;
use std::ptr::NonNull;

use super::driver::{
    ATTR_READ_ONLY_HOST_REGISTER_SUPPORTED, CuResult, DevicePtr, Driver, MEM_ACCESS_READ,
    MEM_ACCESS_READ_WRITE, MEM_LOCATION_TYPE_DEVICE, MemLocation, SUCCESS,
};
use super::{
    DeviceAlloc, DeviceImport, HostBuffer, HostRegistration, Platform, Route, Stream, probe,
};
use crate::sys;

type MemsetAsync = unsafe extern "C" fn(DevicePtr, u8, usize, *mut c_void) -> CuResult;
type CopyDtoH = unsafe extern "C" fn(*mut c_void, DevicePtr, usize) -> CuResult;
type GetAccess = unsafe extern "C" fn(*mut u64, *const MemLocation, DevicePtr) -> CuResult;

type CtxCreate = unsafe extern "C" fn(*mut *mut c_void, std::ffi::c_uint, c_int) -> CuResult;
type CtxDestroy = unsafe extern "C" fn(*mut c_void) -> CuResult;
type HostGetFlags = unsafe extern "C" fn(*mut std::ffi::c_uint, *mut c_void) -> CuResult;
type HostFn = unsafe extern "C" fn(*mut c_void);
type LaunchHostFunc = unsafe extern "C" fn(*mut c_void, HostFn, *mut c_void) -> CuResult;

/// Holds a stream until opened, as a hung kernel would; opened on drop so a failed test does not
/// leave the stream stuck. At most 5 s: another test's device-wide synchronizing call (a VMM
/// unmap, a host unregister) waits for this stream, and the gating test may wait on that call.
struct Gate(std::sync::Arc<std::sync::atomic::AtomicBool>);

impl Gate {
    fn on(stream: &Stream) -> Gate {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering};
        unsafe extern "C" fn hold(p: *mut c_void) {
            // SAFETY: the Arc that `on` leaked for this call.
            let open = unsafe { Arc::from_raw(p.cast_const().cast::<AtomicBool>()) };
            let until = std::time::Instant::now() + std::time::Duration::from_secs(5);
            while !open.load(Ordering::Acquire) && std::time::Instant::now() < until {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        }
        let open = Arc::new(AtomicBool::new(false));
        // SAFETY: cuLaunchHostFunc's C signature.
        let launch: LaunchHostFunc = unsafe { Driver::get().extra(c"cuLaunchHostFunc") }.unwrap();
        let arg = Arc::into_raw(Arc::clone(&open)).cast_mut().cast();
        // SAFETY: a live stream; hold takes back the Arc passed as its argument.
        assert_eq!(unsafe { launch(stream.native(), hold, arg) }, SUCCESS);
        Gate(open)
    }
}

impl Drop for Gate {
    fn drop(&mut self) {
        self.0.store(true, std::sync::atomic::Ordering::Release);
    }
}

fn gpu() -> Option<(MemsetAsync, CopyDtoH)> {
    let p = probe(0);
    eprintln!("{p:?}");
    if p.route == Route::None {
        return None;
    }
    let drv = Driver::get();
    // SAFETY: cuMemsetD8Async's C signature.
    let memset = unsafe { drv.extra(c"cuMemsetD8Async") }?;
    // SAFETY: cuMemcpyDtoH_v2's C signature.
    let copy = unsafe { drv.extra(c"cuMemcpyDtoH_v2") }?;
    Some((memset, copy))
}

fn fill(memset: MemsetAsync, at: DevicePtr, value: u8, n: usize, stream: &Stream) {
    // SAFETY: at..at+n is device memory the test holds.
    assert_eq!(unsafe { memset(at, value, n, stream.native()) }, SUCCESS);
}

fn read_back(copy: CopyDtoH, from: DevicePtr, n: usize) -> Vec<u8> {
    let mut out = vec![0u8; n];
    // SAFETY: out holds n bytes; from..from+n is device memory the test holds.
    assert_eq!(unsafe { copy(out.as_mut_ptr().cast(), from, n) }, SUCCESS);
    out
}

type ModuleLoadData = unsafe extern "C" fn(*mut *mut c_void, *const c_void) -> CuResult;
type ModuleGetFunction =
    unsafe extern "C" fn(*mut *mut c_void, *mut c_void, *const std::ffi::c_char) -> CuResult;
type LaunchKernel = unsafe extern "C" fn(
    *mut c_void,
    Dim,
    Dim,
    Dim,
    Dim,
    Dim,
    Dim,
    Dim,
    *mut c_void,
    *mut *mut c_void,
    *mut *mut c_void,
) -> CuResult;

type Dim = std::ffi::c_uint;

/// Queues one thread's 4-byte store to `at` on `stream`, through a kernel the driver compiles
/// from PTX: a memset into memory the device may not write is refused before it runs.
fn poke(at: DevicePtr, stream: &Stream) {
    const PTX: &std::ffi::CStr = c".version 7.0
.target sm_50
.address_size 64
.visible .entry poke(.param .u64 p) {
  .reg .b64 %rd<2>;
  .reg .b32 %r<2>;
  ld.param.u64 %rd1, [p];
  mov.u32 %r1, 255;
  st.global.u32 [%rd1], %r1;
  ret;
}
";
    let drv = Driver::get();
    // SAFETY: cuModuleLoadData's C signature.
    let load: ModuleLoadData = unsafe { drv.extra(c"cuModuleLoadData") }.unwrap();
    // SAFETY: cuModuleGetFunction's C signature.
    let get: ModuleGetFunction = unsafe { drv.extra(c"cuModuleGetFunction") }.unwrap();
    // SAFETY: cuLaunchKernel's C signature.
    let launch: LaunchKernel = unsafe { drv.extra(c"cuLaunchKernel") }.unwrap();
    let (mut module, mut f) = (std::ptr::null_mut(), std::ptr::null_mut());
    // SAFETY: a NUL-terminated PTX image; valid out-pointers.
    let rc = unsafe { load(&raw mut module, PTX.as_ptr().cast()) };
    assert_eq!(rc, SUCCESS);
    // SAFETY: a module just loaded; a NUL-terminated name.
    let rc = unsafe { get(&raw mut f, module, c"poke".as_ptr()) };
    assert_eq!(rc, SUCCESS);
    let mut arg = at;
    let mut params = [(&raw mut arg).cast::<c_void>()];
    // SAFETY: one block of one thread; params holds the kernel's one u64 parameter.
    let rc = unsafe {
        launch(
            f,
            1,
            1,
            1,
            1,
            1,
            1,
            0,
            stream.native(),
            params.as_mut_ptr(),
            std::ptr::null_mut(),
        )
    };
    assert_eq!(rc, SUCCESS);
}

/// Every test here returns early, and passes, where no CUDA device is found. A run that is meant
/// to have one says so with `FLUX_EXPECT_GPU=1`, and this fails where the device is not found.
#[test]
fn the_gpu_a_run_expects_is_found() {
    if std::env::var_os("FLUX_EXPECT_GPU").is_none_or(|v| v != "1") {
        return;
    }
    let p = probe(0);
    assert_ne!(p.route, Route::None, "FLUX_EXPECT_GPU=1: {}", p.reason);
}

/// Needs no device: the attributes are made up.
#[test]
fn the_route_follows_the_devices_attributes() {
    let route = |integrated, host_register, pageable_access, vmm, posix_fd_handle| {
        super::select(&Platform {
            integrated,
            pageable_access,
            host_register,
            vmm,
            posix_fd_handle,
            ..Platform::default()
        })
    };
    assert_eq!(route(true, true, true, true, true), Route::ShmRegistered);
    assert_eq!(route(true, false, true, true, true), Route::ShmDirect);
    // A discrete GPU registers host memory and reads pageable memory too, across PCIe.
    assert_eq!(route(false, true, false, true, true), Route::DeviceHandle);
    assert_eq!(route(false, false, true, true, true), Route::DeviceHandle);
    assert_eq!(route(false, true, true, true, false), Route::None);
    assert_eq!(route(false, true, true, false, true), Route::None);
}

#[test]
fn the_legacy_default_stream_is_refused() {
    // SAFETY: null is refused before it is used.
    assert!(unsafe { Stream::from_native(std::ptr::null_mut()) }.is_err());
}

/// It names each thread's own stream, so a fence on another thread would wait for the wrong work. A
/// consumer's stream may still be one, which only the thread that reads the frame waits for.
#[test]
fn a_channel_refuses_the_per_thread_stream() {
    use crate::{Channel, Error, MemoryPolicy, PublisherConfig, PublisherWatch, QoS};
    use crate::{signpost_name, trace};

    if gpu().is_none() {
        return;
    }
    let own = Stream::create().unwrap();
    // SAFETY: CU_STREAM_PER_THREAD is always a valid stream.
    let per_thread = unsafe { Stream::from_native(std::ptr::without_provenance_mut(2)) }.unwrap();
    assert!(per_thread.wait());
    let name = signpost_name(&format!("/g{}_per_thread", std::process::id()), 0).unwrap();
    let mem = MemoryPolicy::default();
    let create = |s: &Stream| {
        let config = PublisherConfig {
            slot_size: 4096,
            slot_count: 4,
            ..PublisherConfig::default()
        };
        Channel::create_config(&name, &config, 0, mem, s.clone(), trace::NO_STAMP, None)
    };
    let refused = |r: crate::Result<Channel>| matches!(r, Err(Error::InvalidArgument(_)));
    let watch = PublisherWatch::open(&name).unwrap();
    let open = |s: &Stream| {
        Channel::open_watched_on(&watch, 0, QoS::default(), mem, s.clone(), trace::NO_STAMP)
    };
    // Before a publisher is up too, when a subscriber would otherwise be told to retry.
    assert!(refused(open(&per_thread)));
    assert!(refused(create(&per_thread)));
    let _publisher = create(&own).unwrap();
    assert!(refused(open(&per_thread)));
    assert!(open(&own).is_ok());
}

#[test]
fn an_undeclared_stream_waits_for_nothing() {
    let s = Stream::default();
    assert!(!s.declared() && s.wait() && s.native().is_null());
}

#[test]
fn a_stream_is_waited_for_on_a_thread_without_a_context() {
    let Some((memset, _)) = gpu() else { return };
    let stream = Stream::create().unwrap();
    let alloc = DeviceAlloc::create(
        &format!("t{}.ctx", std::process::id()),
        1 << 20,
        1 << 20,
        1 << 20,
        0,
    )
    .unwrap();
    fill(memset, alloc.base(), 1, 1 << 20, &stream);
    let s = stream.clone();
    let waited = std::thread::spawn(move || {
        assert!(
            Driver::get()
                .core
                .as_ref()
                .unwrap()
                .current_context()
                .is_none()
        );
        s.wait()
    });
    assert!(waited.join().unwrap());
}

#[test]
fn a_registered_host_mapping_is_written_by_the_device() {
    let Some((memset, _)) = gpu() else { return };
    if probe(0).route != Route::ShmRegistered && !probe(0).host_register {
        return;
    }
    let n = 1 << 16;
    let fd = sys::shm_open(
        &format!("/flux.gputest.{}", std::process::id()),
        libc::O_CREAT | libc::O_RDWR,
    )
    .unwrap();
    sys::shm_unlink(&format!("/flux.gputest.{}", std::process::id()));
    sys::allocate(fd.as_raw_fd(), n).unwrap();
    let base: NonNull<u8> = sys::map_shared(fd.as_raw_fd(), n).unwrap();
    let stream = Stream::create().unwrap();
    {
        let reg = HostRegistration::new(base.as_ptr(), n, false, 0).unwrap();
        fill(memset, reg.device_base(), 0x5a, n, &stream);
        assert!(stream.wait());
        // SAFETY: n mapped bytes, written by the device and waited for.
        let host = unsafe { std::slice::from_raw_parts(base.as_ptr(), n) };
        assert!(host.iter().all(|&b| b == 0x5a));
    }
    // SAFETY: mapped above with n bytes; the registration is gone.
    unsafe { sys::munmap(base, n) };
}

/// A host copy registers a piece when a slot first reaches past the pieces before it, and the
/// piece is the bytes after them.
#[test]
fn a_host_copy_registers_each_piece_where_it_is() {
    use std::sync::atomic::Ordering;
    const PIECE: usize = super::HOST_PIECE;
    let Some((memset, _)) = gpu() else { return };
    if !probe(0).host_register {
        return;
    }
    let buf = HostBuffer::new(4 * PIECE, PIECE, 1, 0).unwrap();
    assert_eq!(buf.registered.load(Ordering::Acquire), PIECE);
    buf.back(PIECE).unwrap();
    assert_eq!(buf.regs.lock().len(), 1, "a piece already registered");
    buf.back(PIECE + 1).unwrap();
    let second = {
        let regs = buf.regs.lock();
        assert_eq!(regs.len(), 2);
        assert_eq!((regs[1].base, regs[1].bytes), (buf.base + PIECE, PIECE));
        regs[1].device_base()
    };
    assert_eq!(buf.registered.load(Ordering::Acquire), 2 * PIECE);
    let stream = Stream::create().unwrap();
    fill(memset, second, 0x5a, PIECE, &stream);
    assert!(stream.wait());
    // SAFETY: 4 * PIECE mapped bytes, the second piece written by the device and waited for.
    let host = unsafe { std::slice::from_raw_parts(buf.base(), 4 * PIECE) };
    assert!(host[..PIECE].iter().all(|&b| b == 0));
    assert!(host[PIECE..2 * PIECE].iter().all(|&b| b == 0x5a));
    buf.back(4 * PIECE).unwrap();
    assert_eq!(buf.registered.load(Ordering::Acquire), 4 * PIECE);
}

#[test]
fn a_read_only_mapping_registers_read_only() {
    if gpu().is_none() || !probe(0).host_register {
        return;
    }
    let core = super::core().unwrap();
    let mut dev = 0;
    // SAFETY: dev is a valid out-pointer.
    assert_eq!(unsafe { (core.device_get)(&raw mut dev, 0) }, SUCCESS);
    if !core.attribute(dev, ATTR_READ_ONLY_HOST_REGISTER_SUPPORTED) {
        return;
    }
    let n = 1 << 16;
    let name = format!("/flux.gputest.ro.{}", std::process::id());
    let fd = sys::shm_open(&name, libc::O_CREAT | libc::O_RDWR).unwrap();
    sys::shm_unlink(&name);
    sys::allocate(fd.as_raw_fd(), n).unwrap();
    let base = sys::map_readonly(fd.as_raw_fd(), n).unwrap();
    assert!(HostRegistration::new(base.as_ptr(), n, false, 0).is_err());
    let reg = HostRegistration::new(base.as_ptr(), n, true, 0);
    assert!(reg.is_ok());
    drop(reg);
    // SAFETY: mapped above with n bytes; the registration is gone.
    unsafe { sys::munmap(base, n) };
}

#[test]
fn an_exported_allocation_is_imported_through_its_endpoint() {
    let Some((memset, copy)) = gpu() else { return };
    let p = probe(0);
    if !(p.vmm && p.posix_fd_handle) {
        return;
    }
    let n = 3 << 20;
    let endpoint = format!("t{}.vmm", std::process::id());
    let alloc = DeviceAlloc::create(&endpoint, n, n, n, 0).unwrap();
    let stream = Stream::create().unwrap();
    fill(memset, alloc.base(), 0x33, n, &stream);
    assert!(stream.wait());
    let import = DeviceImport::open(&endpoint, n, n, n, 0).unwrap();
    assert_ne!(import.base(), alloc.base());
    assert!(read_back(copy, import.base(), n).iter().all(|&b| b == 0x33));
    // Read-only for the importer, asked rather than tried: a faulting write would poison the
    // context for every test after it.
    // SAFETY: cuMemGetAccess's C signature.
    let get_access: GetAccess = unsafe { Driver::get().extra(c"cuMemGetAccess") }.unwrap();
    let loc = MemLocation {
        kind: MEM_LOCATION_TYPE_DEVICE,
        id: 0,
    };
    let (mut theirs, mut ours) = (0u64, 0u64);
    // SAFETY: valid pointers into a mapped range.
    let rc = unsafe { get_access(&raw mut theirs, &raw const loc, import.base()) };
    assert_eq!(rc, SUCCESS);
    // SAFETY: as above.
    let rc = unsafe { get_access(&raw mut ours, &raw const loc, alloc.base()) };
    assert_eq!(rc, SUCCESS);
    assert_eq!(
        (theirs, ours),
        (MEM_ACCESS_READ as u64, MEM_ACCESS_READ_WRITE as u64)
    );
}

/// A subscriber that has the first chunks maps the ones the publisher adds after, each where the
/// publisher's is.
#[test]
fn chunks_added_after_an_import_are_mapped_where_the_publishers_are() {
    let Some((memset, copy)) = gpu() else { return };
    let p = probe(0);
    if !(p.vmm && p.posix_fd_handle) {
        return;
    }
    let (core, vmm) = super::vmm::vmm().unwrap();
    let device = super::vmm::device_handle(core, 0).unwrap();
    let chunk = super::vmm::slot_chunk(vmm, device, 1).unwrap();
    let endpoint = format!("t{}.vmmgrow", std::process::id());
    let alloc = DeviceAlloc::create(&endpoint, 4 * chunk, chunk, chunk, 0).unwrap();
    let import = DeviceImport::open(&endpoint, 4 * chunk, chunk, chunk, 0).unwrap();
    alloc.back(3 * chunk).unwrap();
    let stream = Stream::create().unwrap();
    for i in 0..3u8 {
        let at = alloc.base() + u64::from(i) * chunk as u64;
        fill(memset, at, 0x40 + i, 4096, &stream);
    }
    assert!(stream.wait());
    import.reach(3 * chunk).unwrap();
    for i in 0..3u8 {
        let at = import.base() + u64::from(i) * chunk as u64;
        assert_eq!(read_back(copy, at, 4096), vec![0x40 + i; 4096], "chunk {i}");
    }
}

/// A chunk the driver refused to map once comes again on a later reach, with those after it.
#[test]
fn chunks_of_a_reach_that_failed_come_again() {
    let Some((memset, copy)) = gpu() else { return };
    let p = probe(0);
    if !(p.vmm && p.posix_fd_handle) {
        return;
    }
    let (core, vmm) = super::vmm::vmm().unwrap();
    let device = super::vmm::device_handle(core, 0).unwrap();
    let chunk = super::vmm::slot_chunk(vmm, device, 1).unwrap();
    let endpoint = format!("t{}.vmmagain", std::process::id());
    let alloc = DeviceAlloc::create(&endpoint, 4 * chunk, chunk, chunk, 0).unwrap();
    let import = DeviceImport::open(&endpoint, 4 * chunk, chunk, chunk, 0).unwrap();
    alloc.back(3 * chunk).unwrap();
    let stream = Stream::create().unwrap();
    for i in 0..3u8 {
        let at = alloc.base() + u64::from(i) * chunk as u64;
        fill(memset, at, 0x40 + i, 4096, &stream);
    }
    assert!(stream.wait());
    FAIL_MAP_MINE.set(true);
    assert!(import.reach(3 * chunk).is_err(), "the map was refused once");
    assert!(
        crate::channel::soon(|| import.reach(3 * chunk).is_ok()),
        "the chunks never came again"
    );
    for i in 0..3u8 {
        let at = import.base() + u64::from(i) * chunk as u64;
        assert_eq!(read_back(copy, at, 4096), vec![0x40 + i; 4096], "chunk {i}");
    }
}

/// A call made in a context leaves the thread's own as it found it: here none.
#[test]
fn a_context_made_current_for_a_call_is_not_left_current() {
    if gpu().is_none() {
        return;
    }
    std::thread::spawn(|| {
        let core = super::core().unwrap();
        assert!(core.current_context().is_none());
        let ctx = core.primary_context(0).unwrap();
        let inside = core.with_context(ctx, || (core.current_context(), core.current_device()));
        assert_eq!(inside, (Some(ctx), Some(0)));
        assert!(core.current_context().is_none());
    })
    .join()
    .unwrap();
}

#[test]
fn an_allocation_comes_apart_after_the_context_current_at_its_making_is_destroyed() {
    const ENV: &str = "FLUX_TEST_CTX_ALLOC";
    if gpu().is_none() || !(probe(0).vmm && probe(0).posix_fd_handle) {
        return;
    }
    // The device memory this process uses, which the device's free memory is not: the other tests
    // of this process and other processes move that. So the test runs alone in a child. On an
    // integrated GPU the allocation does not lower free memory: nvidia-smi's figure is used where
    // it lists the process (Thor, whose anonymous pages do not hold the allocation), else the
    // anonymous pages, which hold it on Orin.
    let integrated = probe(0).integrated;
    if std::env::var_os(ENV).is_none() {
        let name = "gpu::tests::an_allocation_comes_apart_after_the_context_current_at_its_making_is_destroyed";
        let out = sys::test_output(
            std::process::Command::new(std::env::current_exe().unwrap())
                .args([name, "--exact", "--nocapture"])
                .env(ENV, "1"),
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success() && stdout.contains("1 passed"),
            "{stdout}{}",
            String::from_utf8_lossy(&out.stderr)
        );
        return;
    }
    let drv = Driver::get();
    // SAFETY: cuCtxCreate_v2's C signature.
    let create: CtxCreate = unsafe { drv.extra(c"cuCtxCreate_v2") }.unwrap();
    // SAFETY: cuCtxDestroy_v2's C signature.
    let destroy: CtxDestroy = unsafe { drv.extra(c"cuCtxDestroy_v2") }.unwrap();
    let pid = std::process::id().to_string();
    let smi = || {
        let out = std::process::Command::new("nvidia-smi")
            .args([
                "--query-compute-apps=pid,used_memory",
                "--format=csv,noheader,nounits",
            ])
            .output()
            .ok()?;
        let mib: Vec<usize> = String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|l| l.split_once(','))
            .filter(|(p, _)| p.trim() == pid)
            .map(|(_, m)| m.trim().parse::<usize>().unwrap())
            .collect();
        (!mib.is_empty()).then(|| mib.iter().sum::<usize>() << 20)
    };
    let rss_anon = || {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        let kib: usize = status
            .lines()
            .find_map(|l| l.strip_prefix("RssAnon:"))
            .and_then(|v| v.trim().trim_end_matches("kB").trim().parse().ok())
            .unwrap();
        kib << 10
    };
    let _primary = Stream::create().unwrap();
    let core = super::core().unwrap();
    let mut dev = 0;
    // SAFETY: dev is a valid out-pointer.
    assert_eq!(unsafe { (core.device_get)(&raw mut dev, 0) }, SUCCESS);
    let mut ctx = std::ptr::null_mut();
    // SAFETY: ctx is a valid out-pointer; the new context is pushed on this thread.
    assert_eq!(unsafe { create(&raw mut ctx, 0, dev) }, SUCCESS);
    let n = 512 << 20;
    let endpoint = format!("t{}.ctx", std::process::id());
    let alloc = DeviceAlloc::create(&endpoint, n, n, n, 0).unwrap();
    let import = DeviceImport::open(&endpoint, n, n, n, 0).unwrap();
    // SAFETY: created above; destroying it pops it and leaves the primary context current.
    assert_eq!(unsafe { destroy(ctx) }, SUCCESS);
    let by_smi = !integrated || smi().is_some();
    let used = || {
        if by_smi {
            smi().unwrap_or(0)
        } else {
            rss_anon()
        }
    };
    let held = used();
    drop(import);
    drop(alloc);
    let freed = held.saturating_sub(used());
    assert!(freed > n / 2, "only {freed} of {n} bytes given back");
}

#[test]
fn a_registration_comes_apart_after_the_context_current_at_its_making_is_destroyed() {
    if gpu().is_none() || !probe(0).host_register {
        return;
    }
    let drv = Driver::get();
    // SAFETY: cuCtxCreate_v2's C signature.
    let create: CtxCreate = unsafe { drv.extra(c"cuCtxCreate_v2") }.unwrap();
    // SAFETY: cuCtxDestroy_v2's C signature.
    let destroy: CtxDestroy = unsafe { drv.extra(c"cuCtxDestroy_v2") }.unwrap();
    let n = 1 << 16;
    let name = format!("/flux.gputest.ctx.{}", std::process::id());
    let fd = sys::shm_open(&name, libc::O_CREAT | libc::O_RDWR).unwrap();
    sys::shm_unlink(&name);
    sys::allocate(fd.as_raw_fd(), n).unwrap();
    let base = sys::map_shared(fd.as_raw_fd(), n).unwrap();
    let core = super::core().unwrap();
    let mut dev = 0;
    // SAFETY: dev is a valid out-pointer.
    assert_eq!(unsafe { (core.device_get)(&raw mut dev, 0) }, SUCCESS);
    let mut ctx = std::ptr::null_mut();
    // SAFETY: ctx is a valid out-pointer; the new context is pushed on this thread.
    assert_eq!(unsafe { create(&raw mut ctx, 0, dev) }, SUCCESS);
    let reg = HostRegistration::new(base.as_ptr(), n, false, 0).unwrap();
    // SAFETY: created above; destroying it pops it.
    assert_eq!(unsafe { destroy(ctx) }, SUCCESS);
    // SAFETY: cuMemHostGetFlags's C signature.
    let flags: HostGetFlags = unsafe { drv.extra(c"cuMemHostGetFlags") }.unwrap();
    let primary = core.primary_context(0).unwrap();
    let mut f = 0;
    // SAFETY: f is a valid out-pointer; base is mapped.
    let rc = core.with_context(primary, || unsafe {
        flags(&raw mut f, base.as_ptr().cast())
    });
    assert_eq!(
        rc, SUCCESS,
        "the registration went with the destroyed context"
    );
    drop(reg);
    let again = HostRegistration::new(base.as_ptr(), n, false, 0);
    assert!(again.is_ok(), "the first registration was never undone");
    drop(again);
    // SAFETY: mapped above with n bytes; the registrations are gone.
    unsafe { sys::munmap(base, n) };
}

#[test]
fn an_endpoint_nobody_serves_is_not_ready() {
    if gpu().is_none() {
        return;
    }
    let r = DeviceImport::open(
        &format!("t{}.nobody", std::process::id()),
        1 << 20,
        1 << 20,
        1 << 20,
        0,
    );
    assert!(
        matches!(r, Err(crate::error::Error::NotReady(_))),
        "{:?}",
        r.err()
    );
}

/// Unregistrations on this thread that found their memory already unmapped.
pub(super) fn note_unregister(base: usize) {
    let mut resident = 0u8;
    // SAFETY: base is page-aligned; mincore only reports, and fails with ENOMEM if unmapped.
    let r = unsafe { libc::mincore(base as *mut c_void, 1, &raw mut resident) };
    if r != 0 {
        UNMAPPED_UNREGISTERS.set(UNMAPPED_UNREGISTERS.get() + 1);
    }
}

/// True in a child of this test binary that runs only `test` with `env` set; the parent runs that
/// child and checks that it passed.
pub(super) fn child(test: &str, env: &str) -> bool {
    child_with(test, env, &[])
}

/// `child`, with `vars` set in the child as well.
fn child_with(test: &str, env: &str, vars: &[(&str, &str)]) -> bool {
    if std::env::var_os(env).is_some() {
        return true;
    }
    let out = crate::sys::test_output(
        std::process::Command::new(std::env::current_exe().unwrap())
            .args([test, "--exact", "--include-ignored"])
            .env(env, "1")
            .envs(vars.iter().copied()),
    );
    let log = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success() && log.contains("1 passed"),
        "{log}{}",
        String::from_utf8_lossy(&out.stderr)
    );
    false
}

mod image;
mod stand_in;

/// The next chunk `flux-filler` maps into a device range fails as `cuMemMap` would: a publisher's
/// slots are added there.
pub(super) static FAIL_MAP: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

pub(super) fn fail_map_here() -> bool {
    FAIL_MAP_MINE.replace(false)
        || std::thread::current().name() == Some("flux-filler")
            && FAIL_MAP.swap(false, std::sync::atomic::Ordering::Relaxed)
}

thread_local! {
    /// The next chunk this thread maps into a device range fails as `cuMemMap` would.
    static FAIL_MAP_MINE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    pub(super) static UNMAPPED_UNREGISTERS: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
    /// The route `probe` reports on this thread, in place of the host's.
    pub(super) static ROUTE: std::cell::Cell<Option<Route>> = const { std::cell::Cell::new(None) };
    /// Every stream wait on this thread fails.
    pub(super) static FAIL_FENCES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The ordinal `device_for_uuid` finds on this thread, in place of the host's.
    pub(super) static UUID_DEVICE: std::cell::Cell<Option<i32>> =
        const { std::cell::Cell::new(None) };
}

mod channel {
    use std::sync::atomic::{AtomicU32, Ordering};

    use super::{FAIL_FENCES, FAIL_MAP, Gate, ROUTE, UUID_DEVICE, fill, gpu, read_back};
    use crate::channel::{loan_soon, soon};
    use crate::gpu::{Stream, probe};
    use crate::layout::{DEFAULT_MAX_SUBSCRIBERS, NO_SCHEMA};
    use crate::qos::{MemoryPolicy, QoS};
    use crate::{Channel, Error, Frame, Memory, Published, signpost_name};

    pub(super) fn topic(what: &str) -> String {
        static N: AtomicU32 = AtomicU32::new(0);
        let key = format!(
            "/g{}_{}_{what}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        );
        signpost_name(&key, NO_SCHEMA).unwrap()
    }

    pub(super) fn publisher(name: &str, stream: Stream) -> Channel {
        let mem = MemoryPolicy::default();
        Channel::create_on(
            name,
            1 << 16,
            4,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            mem,
            stream,
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap()
    }

    pub(super) fn subscriber(name: &str, stream: Stream) -> crate::Result<Channel> {
        let mut s = Channel::open_on(
            name,
            NO_SCHEMA,
            MemoryPolicy::default(),
            stream,
            crate::trace::NO_STAMP,
        )?;
        s.set_qos(QoS::new(4).unwrap().transient_local(4)).unwrap();
        Ok(s)
    }

    struct Forced(Option<super::Route>);
    impl Forced {
        fn route(r: super::Route) -> Forced {
            Forced(ROUTE.replace(Some(r)))
        }
    }
    impl Drop for Forced {
        fn drop(&mut self) {
            ROUTE.set(self.0);
        }
    }

    #[test]
    fn a_registered_payload_is_written_by_the_device_and_read_by_both_kinds_of_subscriber() {
        let Some((memset, copy)) = gpu() else { return };
        if probe(0).route != super::Route::ShmRegistered {
            return;
        }
        let name = topic("reg");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert!(!p.device_backed());
        let w = p.loan().unwrap();
        assert_ne!(w.device_ptr(), 0);
        fill(memset, w.device_ptr(), 0x7e, 4096, &w.stream());
        let m = w.memory();
        assert_eq!((m.device_type, m.device_id), (Memory::CUDA_HOST, 0));
        assert_eq!((m.device_ptr, m.size), (w.device_ptr(), w.capacity()));
        assert!(!m.host_ptr.is_null());
        assert_eq!(w.commit_len(4096), Published::Ok);
        assert_eq!(p.fence_wait().commit_waits, 1);

        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        let v = cpu.take().unwrap();
        assert_eq!(v.device_ptr(), 0);
        assert!(v.data().iter().all(|&b| b == 0x7e));
        assert_eq!(v.memory(), memory_of(&v, Memory::CPU));
        drop(v);

        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let v = dev.take().unwrap();
        assert_ne!(v.device_ptr(), 0);
        assert_eq!(v.memory(), memory_of(&v, Memory::CUDA_HOST));
        assert!(
            read_back(copy, v.device_ptr(), 4096)
                .iter()
                .all(|&b| b == 0x7e)
        );
        assert!(v.data().iter().all(|&b| b == 0x7e));
        drop(v);
        assert_eq!(dev.fence_wait().release_waits, 1);
    }

    /// The order a channel comes apart in: the registration goes while its memory is mapped.
    #[test]
    fn a_registration_is_undone_before_its_mapping_goes() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmRegistered);
        let name = topic("unregister");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert!(!p.device_backed() && p.loan().unwrap().device_ptr() != 0);
        drop(p);
        assert_eq!(super::UNMAPPED_UNREGISTERS.get(), 0);
    }

    /// A host payload left at count 0 is registered only where it has memory; a slot the filler
    /// adds later is registered before the publisher sees it. The publisher's mapping is writable, so this
    /// registers on any device that registers host memory.
    #[test]
    fn a_registered_payload_registers_only_the_slots_with_memory() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmRegistered);
        let name = topic("regready");
        let mut p = Channel::create_on(
            &name,
            1 << 16,
            0,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
            Stream::create().unwrap(),
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap();
        let start = crate::sizing::SLOT_ALLOC_START_SLOTS;
        assert_eq!(p.registered_slots(), start as usize);
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        cpu.set_qos(QoS::new(20).unwrap()).unwrap();
        for i in 0..15u8 {
            let w = loan_soon(&mut p);
            assert_ne!(w.device_ptr(), 0);
            assert_eq!(w.commit_len(64), Published::Ok);
            assert!(cpu.take().is_some(), "frame {i}");
        }
        assert!(soon(
            || p.slots_ready() > start && p.registered_slots() == p.slots_ready() as usize
        ));
    }

    fn discrete() -> Option<Forced> {
        let p = probe(0);
        (p.vmm && p.posix_fd_handle).then(|| Forced::route(super::Route::DeviceHandle))
    }

    fn pattern() -> Vec<u8> {
        #[allow(clippy::cast_possible_truncation)]
        (0..4096u32).map(|i| (i * 7) as u8).collect()
    }

    /// What `memory` says of a host-readable frame of `device_type`.
    fn memory_of(v: &Frame, device_type: i32) -> Memory {
        Memory {
            device_type,
            device_id: 0,
            host_ptr: v.data().as_ptr().cast_mut(),
            device_ptr: v.device_ptr(),
            size: v.data().len(),
        }
    }

    #[test]
    fn a_device_payload_reaches_both_kinds_of_subscriber() {
        let Some((memset, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("dev");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert!(p.device_backed());
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let mut w = p.loan().unwrap();
        assert!(w.data_mut().is_empty());
        let m = w.memory();
        assert_eq!((m.device_type, m.device_id), (Memory::CUDA, 0));
        assert_eq!((m.device_ptr, m.size), (w.device_ptr(), w.capacity()));
        assert!(m.host_ptr.is_null());
        fill(memset, w.device_ptr(), 0x21, 4096, &w.stream());
        assert_eq!(w.commit_len(4096), Published::Ok);

        let v = dev.take().unwrap();
        assert!(v.data().is_empty() && !v.host_addressable());
        let m = v.memory();
        assert!(m.host_ptr.is_null());
        assert_eq!(
            (m.device_type, m.device_ptr),
            (Memory::CUDA, v.device_ptr())
        );
        assert_eq!((m.device_id, m.size), (0, 4096));
        assert_eq!(v.meta().nbytes, 4096);
        assert!(
            read_back(copy, v.device_ptr(), 4096)
                .iter()
                .all(|&b| b == 0x21)
        );
        drop(v);

        let v = cpu.take().unwrap();
        assert!(v.host_addressable());
        assert_eq!((v.device_ptr(), v.stream().declared()), (0, false));
        assert_eq!(v.memory(), memory_of(&v, Memory::CPU));
        assert_eq!(v.data().len(), 4096);
        assert!(v.data().iter().all(|&b| b == 0x21));
    }

    /// The aux bytes stay in the segment's host memory while the payload is on the device.
    #[test]
    fn a_device_payloads_aux_reaches_both_kinds_of_subscriber() {
        let Some((memset, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("dev_aux");
        let mut p = Channel::create_on(
            &name,
            1 << 16,
            4,
            DEFAULT_MAX_SUBSCRIBERS,
            256,
            NO_SCHEMA,
            MemoryPolicy::default(),
            Stream::create().unwrap(),
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap();
        assert!(p.device_backed());
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let header = b"stamp frame_id rgb8 step";
        let mut w = p.loan().unwrap();
        assert!(w.data_mut().is_empty());
        assert_eq!(w.aux_mut().len(), 256);
        w.aux_mut()[..header.len()].copy_from_slice(header);
        w.set_aux_len(header.len());
        fill(memset, w.device_ptr(), 0x33, 4096, &w.stream());
        assert_eq!(w.commit_len(4096), Published::Ok);

        let v = dev.take().unwrap();
        assert!(v.data().is_empty());
        assert_eq!(v.aux(), header);
        assert!(
            read_back(copy, v.device_ptr(), 4096)
                .iter()
                .all(|&b| b == 0x33)
        );
        drop(v);

        let v = cpu.take().unwrap();
        assert_eq!(v.aux(), header);
        assert!(v.data().iter().all(|&b| b == 0x33));
    }

    #[test]
    fn host_bytes_published_into_a_device_payload_reach_both_kinds_of_subscriber() {
        let Some((_, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("dev_publish");
        let mut p = publisher(&name, Stream::create().unwrap());
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let bytes = pattern();
        assert_eq!(p.publish(&bytes), Published::Ok);

        let v = dev.take().unwrap();
        assert_eq!(read_back(copy, v.device_ptr(), bytes.len()), bytes);
        drop(v);
        assert_eq!(cpu.take().unwrap().data(), &bytes[..]);
    }

    /// A loan of device memory takes host bytes at an offset, and a device subscriber copies a
    /// part of the frame back to the host; both refuse a range past the slot or the frame.
    #[test]
    fn host_bytes_copied_into_a_device_loan_are_copied_back_by_a_device_subscriber() {
        let Some(_) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("dev_copy");
        let mut p = publisher(&name, Stream::create().unwrap());
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let bytes = pattern();
        let mut w = p.loan().unwrap();
        let cap = w.capacity();
        assert!(!w.copy_from(cap - 1, &bytes[..2]));
        assert!(!w.copy_from(usize::MAX, &bytes[..1]));
        assert!(w.copy_from(0, &bytes[..1000]));
        assert!(w.copy_from(1000, &bytes[1000..]));
        assert_eq!(w.commit_len(bytes.len()), Published::Ok);

        let v = dev.take().unwrap();
        assert!(!v.host_addressable());
        let mut back = vec![0u8; bytes.len()];
        assert!(v.copy_to(0, &mut back));
        assert_eq!(back, bytes);
        let mut part = vec![0u8; 100];
        assert!(v.copy_to(500, &mut part));
        assert_eq!(part, &bytes[500..600]);
        assert!(!v.copy_to(bytes.len() - 50, &mut part));
    }

    /// On host memory the same calls are plain copies.
    #[test]
    fn host_bytes_copied_into_a_host_loan_are_copied_back_by_a_subscriber() {
        let name = topic("host_copy");
        let mut p = publisher(&name, Stream::default());
        let mut sub = subscriber(&name, Stream::default()).unwrap();
        let bytes = pattern();
        let mut w = p.loan().unwrap();
        assert!(w.copy_from(0, &bytes));
        assert!(!w.copy_from(w.capacity(), &bytes[..1]));
        assert_eq!(w.commit_len(bytes.len()), Published::Ok);
        let v = sub.take().unwrap();
        let mut back = vec![0u8; 16];
        assert!(!v.copy_to(4090, &mut back));
        assert!(v.copy_to(4080, &mut back));
        assert_eq!(back, &bytes[4080..]);
    }

    #[test]
    fn a_host_payload_is_copied_for_a_device_subscriber_on_a_discrete_gpu() {
        let Some((_, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("h2d");
        let mut p = publisher(&name, Stream::default());
        assert!(!p.device_backed());
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let bytes = pattern();
        let other: Vec<u8> = bytes.iter().map(|b| !b).collect();
        assert_eq!(p.publish(&bytes), Published::Ok);
        assert_eq!(p.publish(&other), Published::Ok);

        let qos = QoS::new(4).unwrap().transient_local(4).max_borrow(2);
        dev.set_qos(qos.unwrap()).unwrap();
        let first = dev.take().unwrap();
        let second = dev.take().unwrap();
        assert!(first.host_addressable() && first.data() == &bytes[..]);
        assert_eq!(first.memory(), memory_of(&first, Memory::CUDA));
        assert_ne!(first.device_ptr(), second.device_ptr());
        assert!(first.stream().wait());
        assert_eq!(read_back(copy, first.device_ptr(), bytes.len()), bytes);
        assert_eq!(read_back(copy, second.device_ptr(), other.len()), other);
    }

    /// A device payload left at count 0 has memory for its start slots and adds slots as a deeper
    /// subscriber needs them; a device and a host subscriber both fetch the chunks added later.
    #[test]
    fn a_device_payload_adds_slots_both_kinds_of_subscriber_reach() {
        let Some((memset, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("devgrow");
        let slot = 4 << 20;
        let mut p = Channel::create_on(
            &name,
            slot,
            0,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
            Stream::create().unwrap(),
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap();
        assert!(p.device_backed());
        assert_eq!(p.slot_count(), crate::sizing::SLOT_ALLOC_MAX_SLOTS);
        let start = crate::sizing::SLOT_ALLOC_START_SLOTS;
        assert_eq!(p.slots_ready(), start);
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        for s in [&mut dev, &mut cpu] {
            s.set_qos(QoS::new(20).unwrap()).unwrap();
        }
        for i in 0..15u8 {
            let w = loan_soon(&mut p);
            fill(memset, w.device_ptr(), i, 4096, &w.stream());
            assert_eq!(w.commit_len(4096), Published::Ok);
            let v = dev.take().unwrap();
            assert_eq!(
                read_back(copy, v.device_ptr(), 4096),
                vec![i; 4096],
                "frame {i}"
            );
            drop(v);
            let c = cpu.take().unwrap();
            assert!(c.data()[..4096].iter().all(|&b| b == i), "frame {i}");
        }
        assert!(soon(|| p.slots_ready() > start), "the filler added slots");
    }

    /// Slots of no whole number to a piece of the host copy: each slot added later is still
    /// registered as one, as the driver refuses a copy across two registrations.
    #[test]
    fn an_added_slot_is_copied_to_the_host_whatever_its_size() {
        let Some((memset, _)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("devodd");
        let slot = 640 * 480 * 3;
        let mut p = Channel::create_on(
            &name,
            slot,
            0,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
            Stream::create().unwrap(),
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap();
        let mut cpu = subscriber(&name, Stream::default()).unwrap();
        cpu.set_qos(QoS::new(20).unwrap()).unwrap();
        let mut i = 0u8;
        let mut frame = |p: &mut Channel| {
            let w = loan_soon(p);
            fill(memset, w.device_ptr(), i, slot as usize, &w.stream());
            assert_eq!(w.commit_len(slot as usize), Published::Ok);
            let v = cpu.take();
            let v = v.unwrap_or_else(|| panic!("frame {i}: {:?}", cpu.refused()));
            assert!(v.data().iter().all(|&b| b == i), "frame {i}");
            i = i.wrapping_add(1);
        };
        assert!(
            soon(|| {
                frame(&mut p);
                p.slots_ready() == p.slot_count()
            }),
            "the filler added every slot"
        );
        for _ in 0..2 * crate::sizing::SLOT_ALLOC_MAX_SLOTS {
            frame(&mut p);
        }
    }

    /// A chunk the publisher fails to map is not sent: the subscribers' chunks stay where the
    /// publisher's are, so a slot added after the failure is read as written.
    #[test]
    fn a_chunk_that_fails_to_map_does_not_shift_the_subscribers_chunks() {
        let Some((memset, copy)) = gpu() else { return };
        // Alone: the filler of this process maps every publisher's chunks.
        if !alone("a_chunk_that_fails_to_map_does_not_shift_the_subscribers_chunks") {
            return;
        }
        let Some(_route) = discrete() else { return };
        let name = topic("devfail");
        let mut p = Channel::create_on(
            &name,
            4 << 20,
            0,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
            Stream::create().unwrap(),
            crate::trace::NO_STAMP,
            None,
        )
        .unwrap();
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        dev.set_qos(QoS::new(20).unwrap()).unwrap();
        let start = p.slots_ready();
        FAIL_MAP.store(true, Ordering::Relaxed);
        let mut i = 0u8;
        let mut frame = |p: &mut Channel| {
            let w = loan_soon(p);
            fill(memset, w.device_ptr(), i, 4096, &w.stream());
            assert_eq!(w.commit_len(4096), Published::Ok);
            let v = dev.take().unwrap();
            let got = read_back(copy, v.device_ptr(), 4096);
            assert!(got.iter().all(|&b| b == i), "frame {i} reads {}", got[0]);
            i = i.wrapping_add(1);
        };
        // A claim only asks the filler, which lags behind it under load: publish until the filler
        // has tried the chunk that fails, then twice as many frames as there can be slots, so the
        // slots added after the failure are written and read too.
        assert!(
            soon(|| {
                frame(&mut p);
                !FAIL_MAP.load(Ordering::Relaxed)
            }),
            "the filler grew past a chunk"
        );
        for _ in 0..2 * crate::sizing::SLOT_ALLOC_MAX_SLOTS {
            frame(&mut p);
        }
        assert!(soon(|| p.slots_ready() > start));
    }

    /// The device copy of a host payload left at count 0 has memory for the slots with memory,
    /// and more as added slots are taken.
    #[test]
    fn a_device_copy_is_backed_only_as_far_as_the_slots_taken() {
        let Some((_, copy)) = gpu() else { return };
        let Some(_route) = discrete() else { return };
        let name = topic("h2dgrow");
        let slot = 4 << 20;
        let mut p = Channel::create(
            &name,
            slot,
            0,
            DEFAULT_MAX_SUBSCRIBERS,
            0,
            NO_SCHEMA,
            MemoryPolicy::default(),
        )
        .unwrap();
        assert_eq!(p.slot_count(), 64);
        let mut dev = subscriber(&name, Stream::create().unwrap()).unwrap();
        dev.set_qos(QoS::new(20).unwrap()).unwrap();
        let start = crate::sizing::START_SLOTS as usize * slot as usize;
        assert_eq!(dev.device_copy_backed(), start);
        for i in 0..15u8 {
            assert_eq!(p.publish(&[i; 4096]), Published::Ok);
            let v = dev.take().unwrap();
            assert!(v.stream().wait());
            assert_eq!(read_back(copy, v.device_ptr(), 4096), vec![i; 4096]);
        }
        assert_eq!(p.slots_ready(), 15);
        assert_eq!(dev.device_copy_backed(), 15 * slot as usize);
    }

    /// The endpoint of the publisher's segment, found by the segment file's inode.
    fn endpoint_of(signpost: &str) -> String {
        use std::os::unix::fs::MetadataExt;
        let seg = format!("{}.e", signpost.trim_start_matches('/'));
        let meta = std::fs::read_dir("/dev/shm")
            .unwrap()
            .flatten()
            .find(|e| e.file_name().to_str().is_some_and(|n| n.starts_with(&seg)))
            .unwrap()
            .metadata()
            .unwrap();
        crate::gpu::endpoint(crate::segment::SegmentId {
            dev: meta.dev(),
            ino: meta.ino(),
        })
    }

    #[test]
    fn the_endpoint_is_a_private_socket_file_that_goes_with_its_publisher() {
        use std::os::unix::fs::{FileTypeExt, PermissionsExt};
        if gpu().is_none() || !(probe(0).vmm && probe(0).posix_fd_handle) {
            return;
        }
        let _route = Forced::route(super::Route::DeviceHandle);
        let name = topic("ep");
        let p = publisher(&name, Stream::create().unwrap());
        let path = endpoint_of(&name);
        let meta = std::fs::symlink_metadata(&path).unwrap();
        assert!(meta.file_type().is_socket());
        assert_eq!(meta.permissions().mode() & 0o777, 0o600);
        drop(p);
        assert!(std::fs::symlink_metadata(&path).is_err());
    }

    #[test]
    fn a_sweep_removes_only_an_endpoint_nothing_listens_on() {
        use std::os::unix::net::UnixListener;
        // A child forked while `dead` listens would keep it accepting, and so alive.
        let _forks = crate::sys::TEST_FORKS
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let pid = std::process::id();
        let base = format!("/dev/shm/flux.gpu.{pid}");
        // Bound and not listening yet, as `bind_listening` leaves both kinds of endpoint between
        // its bind and its listen.
        let bindings = [
            crate::gpu::bind_name(&format!("{base}.3"), pid.cast_signed()),
            crate::gpu::bind_name(
                &format!("/dev/shm/flux.gpu.arena-{pid:016x}"),
                pid.cast_signed(),
            ),
        ];
        let (dead, live) = (format!("{base}.1"), format!("{base}.2"));
        drop(UnixListener::bind(&dead).unwrap());
        let _listening = UnixListener::bind(&live).unwrap();
        for b in &bindings {
            drop(UnixListener::bind(b).unwrap());
        }
        for path in [&dead, &live].into_iter().chain(&bindings) {
            crate::gpu::remove_dead_endpoint(path.trim_start_matches("/dev/shm/"));
        }
        assert!(std::fs::symlink_metadata(&dead).is_err());
        assert!(std::fs::symlink_metadata(&live).is_ok());
        for b in &bindings {
            assert!(
                std::fs::symlink_metadata(b).is_ok(),
                "{b}, bound seconds ago"
            );
        }
        let _ = std::fs::remove_file(&live);
        for b in &bindings {
            let _ = std::fs::remove_file(b);
        }
    }

    /// A bind name is renamed microseconds after its bind, so one left for longer than
    /// `STALE_BIND` is nobody's.
    #[test]
    fn a_sweep_removes_a_bind_name_left_over() {
        use std::os::unix::net::UnixListener;
        let pid = std::process::id();
        let left = crate::gpu::bind_name(&format!("/dev/shm/flux.gpu.{pid}.4"), pid.cast_signed());
        drop(UnixListener::bind(&left).unwrap());
        let path = std::ffi::CString::new(left.as_str()).unwrap();
        // SAFETY: timespec is plain data; all zeros is a valid value.
        let mut then: libc::timespec = unsafe { std::mem::zeroed() };
        // SAFETY: then is a valid out-pointer.
        unsafe { libc::clock_gettime(libc::CLOCK_REALTIME, &raw mut then) };
        then.tv_sec -= 11;
        let times = [then, then];
        // SAFETY: a valid C string and two timespecs; the name itself, not what it may link to.
        let rc = unsafe {
            libc::utimensat(
                libc::AT_FDCWD,
                path.as_ptr(),
                times.as_ptr(),
                libc::AT_SYMLINK_NOFOLLOW,
            )
        };
        assert_eq!(rc, 0);
        crate::gpu::remove_dead_endpoint(left.trim_start_matches("/dev/shm/"));
        assert!(std::fs::symlink_metadata(&left).is_err(), "{left}");
    }

    #[test]
    fn a_device_payload_refuses_a_stream_on_another_device() {
        if gpu().is_none() || !(probe(0).vmm && probe(0).posix_fd_handle) {
            return;
        }
        let _route = Forced::route(super::Route::DeviceHandle);
        let name = topic("other");
        let _p = publisher(&name, Stream::create().unwrap());
        UUID_DEVICE.set(Some(1));
        let r = subscriber(&name, Stream::create().unwrap());
        UUID_DEVICE.set(None);
        assert!(matches!(r, Err(Error::Mismatch(_))), "{:?}", r.err());
    }

    #[test]
    fn a_host_route_does_not_import_a_device_payload() {
        if gpu().is_none() || !probe(0).vmm {
            return;
        }
        let name = topic("mix");
        let _p = {
            let _route = Forced::route(super::Route::DeviceHandle);
            publisher(&name, Stream::create().unwrap())
        };
        let _route = Forced::route(super::Route::ShmRegistered);
        let r = subscriber(&name, Stream::create().unwrap());
        assert!(matches!(r, Err(Error::Mismatch(_))), "{:?}", r.err());
    }

    #[test]
    fn a_direct_payload_is_its_own_device_address() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("direct");
        let mut p = publisher(&name, Stream::create().unwrap());
        let mut w = p.loan().unwrap();
        assert_eq!(w.device_ptr(), w.data_mut().as_ptr() as u64);
        let m = w.memory();
        assert_eq!(m.device_type, Memory::CUDA_HOST);
        assert_eq!(m.host_ptr as u64, m.device_ptr);
    }

    /// A generated type's publisher keeps host slots on a discrete GPU, which does not read them;
    /// its GPU subscriber reads a copy on the device.
    #[test]
    fn host_slots_of_a_stream_publisher_are_cpu_memory_on_a_discrete_gpu() {
        const TYPED: u64 = 0x15;
        if gpu().is_none() {
            return;
        }
        let Some(_route) = discrete() else { return };
        let name = signpost_name(&format!("/hs{}", std::process::id()), TYPED).unwrap();
        let mem = MemoryPolicy::default();
        let (stream, no) = (Stream::create().unwrap(), crate::trace::NO_STAMP);
        let subs = DEFAULT_MAX_SUBSCRIBERS;
        let made = Channel::create_on(&name, 4096, 4, subs, 0, TYPED, mem, stream, no, Some(0));
        let mut p = made.unwrap();
        assert!(!p.device_backed());
        let mut dev = Channel::open_on(&name, TYPED, mem, Stream::create().unwrap(), no).unwrap();
        let mut w = p.loan().unwrap();
        let host_ptr = w.data_mut().as_mut_ptr();
        let want = Memory {
            device_type: Memory::CPU,
            device_id: 0,
            host_ptr,
            device_ptr: 0,
            size: w.capacity(),
        };
        assert_eq!(w.memory(), want);
        assert_eq!(w.commit_len(64), Published::Ok);
        let v = dev.take().unwrap();
        assert_ne!(v.device_ptr(), 0);
        assert_eq!(v.memory(), memory_of(&v, Memory::CUDA));
    }

    #[test]
    fn a_failed_commit_fence_keeps_the_slot_and_is_counted() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("fcommit");
        let mut p = publisher(&name, Stream::create().unwrap());
        let w = p.loan().unwrap();
        FAIL_FENCES.set(true);
        assert_eq!(w.commit_len(8), Published::FenceFailed);
        assert_eq!(p.publish(b"x"), Published::FenceFailed);
        FAIL_FENCES.set(false);
        assert_eq!(p.fence_failed(), 2);
        // Three slots left of four; the claimed one is never handed out again.
        for _ in 0..3 {
            assert!(p.loan().is_some_and(|w| w.commit_len(1) == Published::Ok));
        }
        let held: Vec<_> = (0..4).filter_map(|_| p.loan()).collect();
        assert_eq!(held.len(), 3, "the fenced slot came back");
    }

    #[test]
    fn failed_release_fences_leak_their_borrows_until_the_take_is_refused_for_it() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("frelease");
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..4 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let mut s = subscriber(&name, Stream::create().unwrap()).unwrap();
        s.set_qos(
            QoS::new(4)
                .unwrap()
                .transient_local(4)
                .max_borrow(2)
                .unwrap(),
        )
        .unwrap();
        FAIL_FENCES.set(true);
        drop(s.take().unwrap());
        drop(s.take().unwrap());
        FAIL_FENCES.set(false);
        assert_eq!(s.fence_failed(), 2);
        assert!(s.take().is_none());
        assert_eq!((s.refused().fence, s.refused().max_borrow), (1, 0));
    }

    /// True in a child of this test binary that runs only `test`. A gated stream stalls every
    /// device-wide synchronizing call the other tests make, and those hold driver locks the gated
    /// test then waits on, so it runs where nothing else does.
    fn alone(test: &str) -> bool {
        super::child(&format!("gpu::tests::channel::{test}"), "FLUX_GATED_TEST")
    }

    /// Slots a claim can take now, each held until all are counted.
    pub(super) fn claimable(p: &mut Channel) -> usize {
        let held: Vec<_> = (0..4).filter_map(|_| p.loan()).collect();
        held.len()
    }

    #[test]
    fn a_timed_out_release_keeps_its_slot_until_the_work_is_done() {
        if gpu().is_none() || !alone("a_timed_out_release_keeps_its_slot_until_the_work_is_done") {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rlate");
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..4 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        s.set_fence_timeout(20_000_000);
        let gate = Gate::on(&stream);
        let t0 = std::time::Instant::now();
        drop(s.take().unwrap());
        assert!(t0.elapsed() < std::time::Duration::from_secs(1));
        assert_eq!(s.fence_failed(), 1);
        assert_eq!(claimable(&mut p), 3, "held while the work runs");
        drop(gate);
        assert!(stream.wait());
        drop(s.take());
        assert_eq!(claimable(&mut p), 4, "given back once it is done");
    }

    #[test]
    fn a_timed_out_commit_publishes_nothing_and_frees_its_claim_once_the_work_is_done() {
        if gpu().is_none()
            || !alone(
                "a_timed_out_commit_publishes_nothing_and_frees_its_claim_once_the_work_is_done",
            )
        {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("clate");
        let stream = Stream::create().unwrap();
        let mut p = publisher(&name, stream.clone());
        p.set_fence_timeout(20_000_000);
        let gate = Gate::on(&stream);
        assert_eq!(p.loan().unwrap().commit(), Published::FenceFailed);
        assert_eq!(claimable(&mut p), 3, "claimed while the work runs");
        drop(gate);
        assert!(stream.wait());
        let mut s = subscriber(&name, Stream::default()).unwrap();
        assert!(s.take().is_none(), "nothing was published");
        assert_eq!(claimable(&mut p), 4, "freed once it is done");
    }

    #[test]
    fn a_deferred_release_returns_at_once_and_keeps_its_slot_until_the_work_is_done() {
        let me = "a_deferred_release_returns_at_once_and_keeps_its_slot_until_the_work_is_done";
        if gpu().is_none() || !alone(me) {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rdef");
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..4 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        s.set_release_mode(crate::ReleaseMode::Deferred);
        let gate = Gate::on(&stream);
        let t0 = std::time::Instant::now();
        drop(s.take().unwrap());
        assert!(
            t0.elapsed() < std::time::Duration::from_millis(100),
            "{:?}",
            t0.elapsed()
        );
        assert_eq!(s.fence_failed(), 0);
        assert_eq!(claimable(&mut p), 3, "held while the device reads it");
        drop(gate);
        assert!(stream.wait());
        drop(s.take());
        assert_eq!(claimable(&mut p), 4, "given back once the device is done");
    }

    /// Mappings of the segment behind `signpost`, from this process's maps.
    fn segment_mappings(signpost: &str) -> usize {
        let seg = format!("{}.e", signpost.trim_start_matches('/'));
        std::fs::read_to_string("/proc/self/maps")
            .unwrap()
            .lines()
            .filter(|l| l.contains(&seg))
            .count()
    }

    #[test]
    fn a_deferred_release_outliving_its_subscription_lets_the_mapping_go_once_done() {
        let me = "a_deferred_release_outliving_its_subscription_lets_the_mapping_go_once_done";
        if gpu().is_none() || !alone(me) {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rorph");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert_eq!(p.publish(b"frame"), Published::Ok);
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        s.set_release_mode(crate::ReleaseMode::Deferred);
        let gate = Gate::on(&stream);
        drop(s.take().unwrap());
        drop(s);
        drop(p);
        assert!(
            segment_mappings(&name) > 0,
            "kept while the device reads it"
        );
        drop(gate);
        assert!(stream.wait());
        let t0 = std::time::Instant::now();
        while segment_mappings(&name) > 0 && t0.elapsed() < std::time::Duration::from_secs(5) {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert_eq!(segment_mappings(&name), 0, "kept after the device was done");
    }

    /// A frame with arena blocks asks for larger slots as one without does, and arrives once the
    /// publisher is on them, with its list.
    #[test]
    fn a_frame_with_blocks_past_the_slot_grows_it() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("blockgrow");
        let config = crate::PublisherConfig::default();
        let stream = Stream::create().unwrap();
        let mem = MemoryPolicy::default();
        let mut publisher =
            Channel::create_config(&name, &config, NO_SCHEMA, mem, stream, -1, None).unwrap();
        let mut sub = subscriber(&name, Stream::default()).unwrap();
        let want = publisher.slot_size() as usize + 1;
        for _ in 0..500 {
            let loan = publisher.loan().unwrap();
            let heap = loan.heap().expect("the arena is on");
            // SAFETY: loan is live.
            assert!(unsafe { heap.alloc(64, 16) }.is_some());
            // SAFETY: as above.
            assert!(unsafe { heap.alloc_device(64, 16) }.is_some());
            if loan.commit_len(want) == Published::Ok {
                let v = sub.take().expect("the frame");
                assert_eq!((v.data().len(), v.block_list().len()), (want, 2));
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        panic!("the slot stayed at {}", publisher.slot_size());
    }

    /// An aborted loan of a slot with device blocks waits for its stream. The publisher dropped
    /// meanwhile still gives the blocks back once the stream passes: 48 MiB of a 64 MiB arena fits
    /// again only then.
    #[test]
    fn an_aborted_loan_outliving_its_publisher_frees_its_device_blocks_once_done() {
        const BLOCK: usize = 48 << 20;
        let me = "an_aborted_loan_outliving_its_publisher_frees_its_device_blocks_once_done";
        if gpu().is_none()
            || !super::child_with(
                &format!("gpu::tests::channel::{me}"),
                "FLUX_GATED_TEST",
                &[("FLUX_ARENA_BYTES", "67108864")],
            )
        {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let stream = Stream::create().unwrap();
        let mut p = publisher(&topic("abheld"), stream.clone());
        let gate = Gate::on(&stream);
        {
            let w = p.loan().unwrap();
            // SAFETY: w is live.
            assert!(unsafe { w.heap().unwrap().alloc_device(BLOCK, 256) }.is_some());
        }
        drop(p);
        drop(gate);
        assert!(stream.wait());
        let mut q = publisher(&topic("abnext"), Stream::create().unwrap());
        let fits = |q: &mut Channel| {
            let w = q.loan().unwrap();
            // SAFETY: w is live.
            unsafe { w.heap().unwrap().alloc_device(BLOCK, 256) }.is_some()
        };
        assert!(
            soon(|| fits(&mut q)),
            "the aborted loan's blocks never came back"
        );
    }

    struct Sub(Channel, std::sync::Arc<AtomicU32>);

    impl crate::executor::Source for Sub {
        fn attach(&mut self) -> crate::Result<bool> {
            Ok(true)
        }
        fn deliver_one(&mut self) -> crate::Result<bool> {
            let got = self.0.take().is_some();
            self.1.fetch_add(u32::from(got), Ordering::Relaxed);
            Ok(got)
        }
        fn channel(&self) -> Option<&Channel> {
            Some(&self.0)
        }
    }

    /// No frame: only the waiter's poke ends the wait the work finishes in. A look ends a wait every
    /// 100 ms, so the poke shows in how soon after the work the frame comes.
    #[test]
    fn the_executor_wakes_when_deferred_work_is_done() {
        let me = "the_executor_wakes_when_deferred_work_is_done";
        if gpu().is_none() || !alone(me) {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rwake");
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..2 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        let q = QoS::new(4)
            .unwrap()
            .transient_local(4)
            .max_borrow(1)
            .unwrap();
        s.set_qos(q).unwrap();
        s.set_release_mode(crate::ReleaseMode::Deferred);
        let got = std::sync::Arc::new(AtomicU32::new(0));
        let mut ex = crate::executor::Executor::new().unwrap();
        ex.add(Sub(s, std::sync::Arc::clone(&got)), 0).unwrap();
        let gate = Gate::on(&stream);
        ex.dispatch().unwrap();
        assert_eq!(
            got.load(Ordering::Relaxed),
            1,
            "the second waits for the first's slot"
        );
        let opener = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(150));
            let opened = std::time::Instant::now();
            drop(gate);
            opened
        });
        let t0 = std::time::Instant::now();
        while got.load(Ordering::Relaxed) < 2 && t0.elapsed() < std::time::Duration::from_secs(2) {
            ex.wait_for_work(10_000_000_000).unwrap();
            ex.dispatch().unwrap();
        }
        let came = std::time::Instant::now();
        let opened = opener.join().unwrap();
        assert_eq!(got.load(Ordering::Relaxed), 2);
        let late = came - opened;
        assert!(
            late < std::time::Duration::from_millis(40),
            "{late:?} after the work"
        );
    }

    /// As above, with the frame released deferred in the pass whose take re-attached: the channel
    /// that take made has had no pass yet to learn which executor to poke.
    #[test]
    fn the_executor_wakes_when_deferred_work_of_a_reattached_channel_is_done() {
        let me = "the_executor_wakes_when_deferred_work_of_a_reattached_channel_is_done";
        if gpu().is_none() || !alone(me) {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rwake_re");
        let p = publisher(&name, Stream::create().unwrap());
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        let q = QoS::new(4)
            .unwrap()
            .transient_local(4)
            .max_borrow(1)
            .unwrap();
        s.set_qos(q).unwrap();
        s.set_release_mode(crate::ReleaseMode::Deferred);
        let got = std::sync::Arc::new(AtomicU32::new(0));
        let mut ex = crate::executor::Executor::new().unwrap();
        ex.add(Sub(s, std::sync::Arc::clone(&got)), 0).unwrap();
        ex.dispatch().unwrap();
        assert_eq!(got.load(Ordering::Relaxed), 0);
        drop(p);
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..2 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let gate = Gate::on(&stream);
        ex.dispatch().unwrap();
        assert_eq!(
            got.load(Ordering::Relaxed),
            1,
            "the second waits for the first's slot"
        );
        let opener = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(150));
            let opened = std::time::Instant::now();
            drop(gate);
            opened
        });
        let t0 = std::time::Instant::now();
        while got.load(Ordering::Relaxed) < 2 && t0.elapsed() < std::time::Duration::from_secs(2) {
            ex.wait_for_work(5_000_000_000).unwrap();
            ex.dispatch().unwrap();
        }
        let came = std::time::Instant::now();
        let opened = opener.join().unwrap();
        assert_eq!(got.load(Ordering::Relaxed), 2);
        let late = came - opened;
        assert!(
            late < std::time::Duration::from_millis(40),
            "{late:?} after the work"
        );
    }

    const FLOOD_AT: &str = "FLUX_TEST_FLOOD_AT";
    const FLOOD_NAME: &str = "FLUX_TEST_FLOOD_NAME";
    const FLOOD_EXECUTOR: &str = "FLUX_TEST_FLOOD_EXECUTOR";

    fn env_or<T: std::str::FromStr>(var: &str, default: T) -> T {
        std::env::var(var)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(default)
    }

    /// Sleeps to 2 ms before `at`, then spins: the attaches of a flood start within microseconds.
    fn sleep_until(at: u64) {
        let now = crate::sys::monotonic_ns();
        if at > now + 2_000_000 {
            std::thread::sleep(std::time::Duration::from_nanos(at - now - 2_000_000));
        }
        while crate::sys::monotonic_ns() < at {
            std::hint::spin_loop();
        }
    }

    fn outcome(r: &crate::Result<Channel>) -> String {
        match r {
            Ok(_) => "ok".into(),
            // The endpoint's name differs per run; what follows it says why.
            Err(Error::NotReady(m)) => format!("not ready:{}", m.rsplit('\'').next().unwrap_or(m)),
            Err(e) => format!("error: {e}"),
        }
    }

    /// An executor's only source: a device-payload subscription through a watch, first asked at
    /// the flood's time.
    struct FloodSource {
        watch: crate::PublisherWatch,
        ch: Option<Channel>,
        stream: Stream,
        at: u64,
        first: std::sync::Arc<std::sync::Mutex<Option<String>>>,
        asked: std::sync::Arc<AtomicU32>,
        delivered: std::sync::Arc<AtomicU32>,
    }

    impl crate::executor::Source for FloodSource {
        fn attach(&mut self) -> crate::Result<bool> {
            let _route = Forced::route(super::Route::DeviceHandle);
            if self.asked.fetch_add(1, Ordering::Relaxed) == 0 {
                sleep_until(self.at);
            }
            let r = Channel::open_watched_on(
                &self.watch,
                NO_SCHEMA,
                QoS::new(4).unwrap(),
                MemoryPolicy::default(),
                self.stream.clone(),
                crate::trace::NO_STAMP,
            );
            self.first
                .lock()
                .unwrap()
                .get_or_insert_with(|| outcome(&r));
            match r {
                Ok(ch) => self.ch = Some(ch),
                Err(Error::NotReady(_)) => return Ok(false),
                Err(e) => return Err(e),
            }
            Ok(true)
        }
        fn deliver_one(&mut self) -> crate::Result<bool> {
            let got = self.ch.as_mut().and_then(Channel::take).is_some();
            self.delivered.fetch_add(u32::from(got), Ordering::Relaxed);
            Ok(got)
        }
        fn channel(&self) -> Option<&Channel> {
            self.ch.as_ref()
        }
        fn watch(&self) -> Option<&crate::PublisherWatch> {
            Some(&self.watch)
        }
    }

    /// A child of the flood: at the `CLOCK_MONOTONIC` time the parent names, opens a device-payload
    /// subscriber, or with `FLOOD_EXECUTOR` spins an executor whose only source is one, and prints
    /// how the attach went and, for the executor, when it first delivered.
    #[test]
    #[ignore = "a child of a_flood_of_attaches_can_find_a_live_publisher_not_ready"]
    fn flood_child() {
        let (Ok(at), Ok(name)) = (std::env::var(FLOOD_AT), std::env::var(FLOOD_NAME)) else {
            return;
        };
        let at: u64 = at.parse().unwrap();
        let _route = Forced::route(super::Route::DeviceHandle);
        let stream = Stream::create().unwrap();
        if std::env::var_os(FLOOD_EXECUTOR).is_none() {
            sleep_until(at);
            let r = subscriber(&name, stream);
            println!("flood attach: {}", outcome(&r));
            std::thread::sleep(std::time::Duration::from_millis(500));
            return;
        }
        let first = std::sync::Arc::new(std::sync::Mutex::new(None));
        let asked = std::sync::Arc::new(AtomicU32::new(0));
        let delivered = std::sync::Arc::new(AtomicU32::new(0));
        let mut ex = crate::executor::Executor::new().unwrap();
        ex.add(
            FloodSource {
                watch: crate::PublisherWatch::open(&name).unwrap(),
                ch: None,
                stream,
                at,
                first: std::sync::Arc::clone(&first),
                asked: std::sync::Arc::clone(&asked),
                delivered: std::sync::Arc::clone(&delivered),
            },
            0,
        )
        .unwrap();
        let handle = ex.handle();
        let came = std::thread::scope(|sc| {
            let spin = sc.spawn(|| ex.spin(-1));
            let end = at + 2_500_000_000;
            while delivered.load(Ordering::Relaxed) == 0 && crate::sys::monotonic_ns() < end {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            let came = crate::sys::monotonic_ns();
            handle.stop();
            spin.join().unwrap().unwrap();
            came
        });
        let delivered = if delivered.load(Ordering::Relaxed) == 0 {
            "never".to_owned()
        } else {
            format!("{} ms", came.saturating_sub(at) / 1_000_000)
        };
        println!(
            "flood executor: first {}, asked {}, delivered {delivered}",
            first.lock().unwrap().clone().unwrap_or_default(),
            asked.load(Ordering::Relaxed)
        );
    }

    /// Dozens of processes attach to one device-payload publisher at once. Its endpoint accepts one
    /// connection at a time behind a listen backlog of 16, so a connect can find the backlog full
    /// (EAGAIN) while the publisher is up at an unchanged epoch. Some of the children run an
    /// executor whose only source is such a subscription; each prints how its first attach went
    /// and when it delivered. `FLUX_TEST_FLOOD_{TRIALS,CHILDREN,EXECUTORS,LEAD_S}`.
    #[test]
    #[ignore = "starts dozens of CUDA processes; run by hand"]
    fn a_flood_of_attaches_can_find_a_live_publisher_not_ready() {
        if gpu().is_none() || !(probe(0).vmm && probe(0).posix_fd_handle) {
            return;
        }
        let _route = Forced::route(super::Route::DeviceHandle);
        let trials: usize = env_or("FLUX_TEST_FLOOD_TRIALS", 1);
        let plain: usize = env_or("FLUX_TEST_FLOOD_CHILDREN", 50);
        let executors: usize = env_or("FLUX_TEST_FLOOD_EXECUTORS", 10);
        let lead_s: u64 = env_or("FLUX_TEST_FLOOD_LEAD_S", 8);
        let mut tally = std::collections::BTreeMap::<String, usize>::new();
        for _ in 0..trials {
            let name = topic("flood");
            let mut p = Channel::create_on(
                &name,
                1 << 16,
                4,
                256,
                0,
                NO_SCHEMA,
                MemoryPolicy::default(),
                Stream::create().unwrap(),
                crate::trace::NO_STAMP,
                None,
            )
            .unwrap();
            let at = crate::sys::monotonic_ns() + lead_s * 1_000_000_000;
            let children: Vec<_> = (0..plain + executors)
                .map(|i| {
                    let mut c = std::process::Command::new(std::env::current_exe().unwrap());
                    c.args(["gpu::tests::channel::flood_child", "--exact", "--ignored"])
                        .args(["--nocapture"])
                        .env(FLOOD_AT, at.to_string())
                        .env(FLOOD_NAME, &name)
                        .stdout(std::process::Stdio::piped())
                        .stderr(std::process::Stdio::null());
                    // Spread among the plain children, so some connect inside the burst.
                    if i % (plain / executors.max(1) + 1) == 0 {
                        c.env(FLOOD_EXECUTOR, "1");
                    }
                    c.spawn().unwrap()
                })
                .collect();
            sleep_until(at);
            while crate::sys::monotonic_ns() < at + 3_000_000_000 {
                let w = loan_soon(&mut p);
                assert_eq!(w.commit_len(64), Published::Ok);
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
            for c in children {
                let out = c.wait_with_output().unwrap();
                for l in String::from_utf8_lossy(&out.stdout).lines() {
                    if let Some(r) = l.strip_prefix("flood attach: ") {
                        *tally.entry(format!("plain {r}")).or_default() += 1;
                    } else if let Some(r) = l.strip_prefix("flood executor: ") {
                        println!("{r}");
                        let first = r.split(", asked").next().unwrap_or(r);
                        let late = if r.ends_with("never") {
                            "never"
                        } else {
                            "delivered"
                        };
                        *tally
                            .entry(format!("executor {first}, {late}"))
                            .or_default() += 1;
                    }
                }
            }
        }
        for (what, n) in &tally {
            println!("{n:4} {what}");
        }
    }

    #[test]
    fn a_bounded_wait_ends_soon_after_the_work_does() {
        if gpu().is_none() || !alone("a_bounded_wait_ends_soon_after_the_work_does") {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("rsoon");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert_eq!(p.publish(b"frame"), Published::Ok);
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        s.set_fence_timeout(5_000_000_000);
        let gate = Gate::on(&stream);
        let v = s.take().unwrap();
        let opened = std::sync::Arc::new(std::sync::Mutex::new(None));
        let at = std::sync::Arc::clone(&opened);
        let opener = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(100));
            *at.lock().unwrap() = Some(std::time::Instant::now());
            drop(gate);
        });
        drop(v);
        let done = std::time::Instant::now();
        opener.join().unwrap();
        let lag = done - opened.lock().unwrap().unwrap();
        assert!(lag < std::time::Duration::from_millis(5), "{lag:?}");
        assert_eq!(s.fence_failed(), 0);
    }

    /// A real sticky error: a kernel writes through a subscriber's read-only import.
    #[test]
    #[ignore = "faults the GPU on purpose, which the kernel logs as an Xid"]
    fn a_write_through_a_read_only_import_wedges_every_gpu_channel() {
        let me = "a_write_through_a_read_only_import_wedges_every_gpu_channel";
        if gpu().is_none() || !(probe(0).vmm && probe(0).posix_fd_handle) || !alone(me) {
            return;
        }
        let _route = Forced::route(super::Route::DeviceHandle);
        let name = topic("ro");
        let mut p = publisher(&name, Stream::create().unwrap());
        assert_eq!(p.loan().unwrap().commit_len(4096), Published::Ok);
        let stream = Stream::create().unwrap();
        let mut s = subscriber(&name, stream.clone()).unwrap();
        let v = s.take().unwrap();
        super::poke(v.device_ptr(), &stream);
        drop(v);
        assert!(
            crate::gpu::wedged().is_some(),
            "an illegal address (700) here"
        );
        assert!(s.take().is_none());
        assert_eq!(s.refused().fence, 1);
        assert!(p.loan().is_none());
        assert!(Stream::create().is_err());
    }

    #[test]
    fn a_failed_release_fence_keeps_its_slot_after_the_channel_is_gone() {
        if gpu().is_none() {
            return;
        }
        let _route = Forced::route(super::Route::ShmDirect);
        let name = topic("fgone");
        let mut p = publisher(&name, Stream::create().unwrap());
        for _ in 0..4 {
            assert_eq!(p.publish(b"frame"), Published::Ok);
        }
        let mut s = subscriber(&name, Stream::create().unwrap()).unwrap();
        FAIL_FENCES.set(true);
        drop(s.take().unwrap());
        FAIL_FENCES.set(false);
        drop(s);
        let _next = subscriber(&name, Stream::create().unwrap()).unwrap();
        let held: Vec<_> = (0..4).filter_map(|_| p.loan()).collect();
        assert_eq!(held.len(), 3, "the fenced slot came back");
    }
}
