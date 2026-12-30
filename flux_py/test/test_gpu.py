"""On the host GPU with torch; skipped where either is missing.

The device-handle route runs in a child process under a stand-in libcuda.so.1 that reports the
GPU as discrete. It is still an integrated GPU underneath, so that route is emulated, not measured.
"""

import os
import subprocess
import sys
import textwrap
import threading
import time
import warnings
from pathlib import Path

import numpy as np
import pytest
import rclpy
from rclpy.node import Node

import flux
from flux.wire import WireError

try:
    import torch
except ImportError:
    torch = None
# Skipped test by test: a module skip collects nothing, which pytest reports as exit code 5.
pytestmark = pytest.mark.skipif(
    torch is None or not torch.cuda.is_available() or flux.probe().route == flux.Route.NONE,
    reason="needs torch and a CUDA device",
)

SMALL = {"slot_size": 1 << 16, "slot_count": 4}


def topic(name):
    return f"/g{os.getpid()}_{name}"


KERNEL_LOG = Path(__file__).resolve().parents[2] / "scripts" / "kernel_log.sh"


@pytest.fixture(scope="module", autouse=True)
def kernel_log():
    """Fails the module on a GPU or IOMMU fault in the kernel log, which may leave no CUDA error."""
    mark = subprocess.run([KERNEL_LOG, "mark"], capture_output=True, text=True)
    yield
    if mark.returncode != 0:
        warnings.warn(
            "the kernel log is not readable without root; the GPU tests are not judged by it"
        )
        return
    check = subprocess.run(
        [KERNEL_LOG, "check", mark.stdout.strip()], capture_output=True, text=True
    )
    assert check.returncode == 0, check.stderr


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = Node("flux_gpu_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def write_on_device(loan, value):
    with torch.cuda.stream(torch.cuda.ExternalStream(loan.stream)):
        torch.as_tensor(loan, device="cuda").fill_(value)


def test_the_probe_names_the_route_and_its_attributes():
    p = flux.probe()
    assert p.route != flux.Route.NONE and p.reason == ""
    assert flux.gpu_wedged() == 0 and flux.Published.GPU_WEDGED.value == 20
    print(p.route, p.integrated, p.pageable_access, p.host_register, p.vmm, p.posix_fd_handle)


def test_a_frame_written_on_the_device_reaches_host_and_device_subscribers(node):
    pub = flux.Publisher(node, topic("rt"), device="cuda", **SMALL)
    cpu = flux.Subscription(node, topic("rt"), qos=flux.QoS(depth=4))
    dev = flux.Subscription(node, topic("rt"), qos=flux.QoS(depth=4), device="cuda")
    loan = pub.loan((256,), "float32")
    write_on_device(loan, 3.5)
    assert loan.commit() == flux.Published.OK
    assert pub.fence_wait.commit_waits == 1

    np.testing.assert_array_equal(cpu.take(), np.full(256, 3.5, np.float32))

    frame = dev.take()
    assert frame.shape == (256,) and frame.dtype == np.float32 and frame.nbytes == 1024
    with pytest.raises(RuntimeError, match="with frame"):
        _ = frame.__cuda_array_interface__
    with frame as f:
        with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            t = torch.from_dlpack(f)
            assert t.device.type == "cuda" and float(t.sum()) == 3.5 * 256
        # Read-only, as the subscriber's mapping is on the device; torch takes no such CAI.
        cai = f.__cuda_array_interface__
        assert cai["data"][1] is True and cai["data"][0] != 0 and cai["typestr"] == "<f4"
    # Its CUDA array interface's consumers hold the frame itself, so it goes with the frame.
    assert frame.valid
    with pytest.raises(RuntimeError, match="with frame"):
        _ = frame.__cuda_array_interface__
    del t, f, frame
    assert dev.take() is None  # refreshes the counters, which are as of the last take
    assert dev.fence_wait.release_waits == 1 and dev.fence_failed == 0


def test_a_cuda_loan_and_frame_give_their_memory_in_one_call(node):
    """As C++'s ACudaLoanAndFrameGiveTheirMemoryInOneCall; a frame's only in its scope."""
    pub = flux.Publisher(node, topic("memory"), device="cuda", **SMALL)
    cpu = flux.Subscription(node, topic("memory"), qos=flux.QoS(depth=4))
    dev = flux.Subscription(node, topic("memory"), qos=flux.QoS(depth=4), device="cuda")
    kind = 2 if pub.device_backed else 3
    loan = pub.loan((256,), "float32")
    m = loan.memory
    assert (m.device_type, m.device_id, m.size) == (kind, 0, loan.capacity)
    assert m.device_ptr == loan.__cuda_array_interface__["data"][0] != 0
    assert (m.host_ptr == 0) == pub.device_backed
    write_on_device(loan, 1.5)
    assert loan.commit() == flux.Published.OK

    m = cpu.take().memory
    assert (m.device_type, m.device_ptr, m.size) == (1, 0, 1024) and m.host_ptr != 0
    frame = dev.take()
    with pytest.raises(flux.UsageError, match="with frame"):
        _ = frame.memory
    with frame as f:
        m = f.memory
        assert (m.device_type, m.device_id, m.size) == (kind, 0, 1024)
        assert m.device_ptr == f.__cuda_array_interface__["data"][0]
        assert (m.host_ptr == 0) == pub.device_backed


def test_host_bytes_copied_into_a_loan_are_copied_back_to_the_host(node):
    """Into a slot of device or host memory alike; the frame's copy keeps its dtype and shape and
    needs no `with` block, as does its copy into a host buffer from a byte offset."""
    pub = flux.Publisher(node, topic("copy"), device="cuda", **SMALL)
    dev = flux.Subscription(node, topic("copy"), qos=flux.QoS(depth=4), device="cuda")
    want = np.arange(256, dtype=np.float32).reshape(16, 16)
    loan = pub.loan((16, 16), "float32")
    assert not loan.copy_from(want, at=loan.capacity)
    assert loan.copy_from(want[:8])
    assert loan.copy_from(bytes(want[8:]), at=want[:8].nbytes)
    assert loan.commit() == flux.Published.OK
    with pytest.raises(RuntimeError, match="already committed"):
        loan.copy_from(want)

    frame = dev.take()
    got = frame.copy_to_host()
    assert got.dtype == np.float32 and got.shape == (16, 16)
    np.testing.assert_array_equal(got, want)
    rows = np.empty((8, 16), np.float32)
    assert frame.copy_to(rows, at=want[:8].nbytes)
    np.testing.assert_array_equal(rows, want[8:])
    assert not frame.copy_to(rows, at=want[:9].nbytes)


def test_a_callback_is_a_frames_scope(node):
    pub = flux.Publisher(node, topic("cb"), device="cuda", **SMALL)
    seen = []
    ex = flux.Executor()

    def cb(frame):
        with torch.cuda.stream(torch.cuda.ExternalStream(frame.stream)):
            seen.append(float(torch.from_dlpack(frame).max()))
        seen.append(frame)
        ex.cancel()

    sub = flux.Subscription(node, topic("cb"), cb, device="cuda")
    ex.add(sub)
    loan = pub.loan((64,), "int32")
    write_on_device(loan, 9)
    assert loan.commit() == flux.Published.OK
    ex.spin()
    assert seen[0] == 9 and not seen[1].valid


def test_frames_held_in_a_scope_reach_the_device_once_it_ends(node):
    pub = flux.Publisher(node, topic("held"), device="cuda", commit_after_callback=True, **SMALL)
    sub = flux.Subscription(node, topic("held"), qos=flux.QoS(depth=4), device="cuda")

    def publish(value):
        loan = pub.loan((256,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK

    with pytest.raises(KeyError), flux.callback_scope():
        publish(9)
        raise KeyError("callback")
    with flux.callback_scope():
        for value in range(1, 7):
            publish(value)
        assert sub.take() is None
    got = []
    while (frame := sub.take()) is not None:
        with frame, torch.cuda.stream(torch.cuda.ExternalStream(frame.stream)):
            got.append(float(torch.from_dlpack(frame).max()))
    assert got == [3, 4, 5, 6]


def test_a_joins_latest_device_frame_is_valid_through_the_runs(node):
    image = flux.Publisher(node, topic("join_i"), device="cuda", **SMALL)
    pose = flux.Publisher(node, topic("join_p"), device="cuda", **SMALL)
    images = flux.Subscription(node, topic("join_i"), qos=flux.QoS(depth=4), device="cuda")
    poses = flux.Subscription(node, topic("join_p"), qos=flux.QoS(depth=4), device="cuda")
    ex = flux.Executor()
    runs, frames = [], []

    def publish(pub, value):
        loan = pub.loan((64,), "int32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK

    def read(frame):
        with torch.cuda.stream(torch.cuda.ExternalStream(frame.stream)):
            return int(torch.from_dlpack(frame).max())

    def cb(given):
        i, p = given
        runs.append((read(i), read(p)))
        frames.append((i, p))
        if len(runs) == 6:
            ex.cancel()
            return
        if len(runs) == 3:
            publish(pose, 52)
        publish(image, len(runs) + 1)

    ex.add(flux.Join([images], cb, latest=[poses]))
    publish(pose, 51)
    publish(image, 1)
    ex.spin()
    assert runs == [(1, 51), (2, 51), (3, 51), (4, 52), (5, 52), (6, 52)]
    assert not any(i.valid for i, _ in frames)
    assert frames[-1][1].valid and frames[-1][1] is frames[3][1]


def test_a_tensor_keeps_its_frame_past_the_scope(node):
    pub = flux.Publisher(node, topic("keep"), device="cuda", slot_size=1 << 16, slot_count=2)
    sub = flux.Subscription(node, topic("keep"), qos=flux.QoS(depth=2), device="cuda")
    for value in range(1, 5):
        loan = pub.loan((256,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
        if value == 1:
            with sub.take() as f:
                t = torch.from_dlpack(f)
            assert not f.valid
    assert float(t.sum()) == 256.0


def test_a_tensor_on_its_own_stream_is_waited_for_before_the_release(node):
    pub = flux.Publisher(node, topic("own"), device="cuda", slot_size=1 << 22, slot_count=2)
    sub = flux.Subscription(node, topic("own"), qos=flux.QoS(depth=2), device="cuda")
    loan = pub.loan((1 << 20,), "float32")
    write_on_device(loan, 1)
    assert loan.commit() == flux.Published.OK
    mine = torch.cuda.Stream()
    with sub.take() as f, torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        out = torch.from_dlpack(f).clone()
    for value in range(2, 5):
        loan = pub.loan((1 << 20,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
    mine.synchronize()
    assert out.unique().tolist() == [1.0]


def test_a_deferred_release_returns_at_once_and_keeps_the_slot_until_the_device_is_done(node):
    pub = flux.Publisher(node, topic("dfr"), device="cuda", slot_size=1 << 22, slot_count=2)
    sub = flux.Subscription(
        node, topic("dfr"), qos=flux.QoS(depth=2), device="cuda", release="deferred"
    )
    torch.empty(1, device="cuda").clone()  # loads the kernel, which would wait for the sleep
    torch.cuda.synchronize()
    loan = pub.loan((1 << 20,), "float32")
    write_on_device(loan, 1)
    assert loan.commit() == flux.Published.OK
    mine = torch.cuda.Stream()
    t0 = time.perf_counter()
    with sub.take() as f, torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        out = torch.from_dlpack(f).clone()
    left = time.perf_counter() - t0
    for value in range(2, 5):
        loan = pub.loan((1 << 20,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
    mine.synchronize()
    assert out.unique().tolist() == [1.0]
    assert left < 0.04, left
    assert sub.fence_wait.release_waits == 0


def test_a_loan_written_on_its_own_stream_is_waited_for_before_the_commit(node):
    pub = flux.Publisher(node, topic("lown"), device="cuda", slot_size=1 << 22, slot_count=2)
    sub = flux.Subscription(node, topic("lown"), qos=flux.QoS(depth=2), device="cuda")
    loan = pub.loan((1 << 20,), "float32")
    mine = torch.cuda.Stream()
    with torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        torch.from_dlpack(loan).fill_(7)
    assert loan.commit() == flux.Published.OK
    with sub.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        assert torch.from_dlpack(f).unique().tolist() == [7.0]


def test_a_loan_dropped_unfinished_waits_for_its_stream_before_the_slot_goes_back(node):
    pub = flux.Publisher(node, topic("ldrop"), device="cuda", slot_size=1 << 22, slot_count=2)
    sub = flux.Subscription(node, topic("ldrop"), qos=flux.QoS(depth=2), device="cuda")
    torch.empty(1, device="cuda").fill_(0)  # loads the kernel, which would wait for the sleep
    torch.cuda.synchronize()
    loan = pub.loan((1 << 20,), "float32")
    mine = torch.cuda.Stream()
    with torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        torch.from_dlpack(loan).fill_(9)
    del loan
    for value in range(1, 5):
        loan = pub.loan((1 << 20,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
    mine.synchronize()
    for value in (3, 4):
        with sub.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            assert torch.from_dlpack(f).unique().tolist() == [float(value)]


# The stream's next work is a host callback that needs the GIL: a release or commit that waited
# for it with the GIL held would never return.
GIL_WAIT = textwrap.dedent(
    """
    import ctypes, os, sys, rclpy, torch, flux
    from rclpy.node import Node
    cuda = ctypes.CDLL("libcuda.so.1")
    ran = []
    callback = ctypes.CFUNCTYPE(None, ctypes.c_void_p)(lambda _: ran.append(1))
    def gil_work_on(stream):
        assert cuda.cuLaunchHostFunc(ctypes.c_void_p(stream.cuda_stream), callback, None) == 0
    rclpy.init()
    node = Node("flux_gpu_gil")
    t = f"/gil{os.getpid()}"
    pub = flux.Publisher(node, t, device="cuda", slot_size=1 << 16, slot_count=4)
    sub = flux.Subscription(node, t, qos=flux.QoS(depth=4), device="cuda")
    mine = torch.cuda.Stream()
    loan = pub.loan((256,), "float32")
    if sys.argv[1] == "commit":
        with torch.cuda.stream(mine):
            torch.from_dlpack(loan).fill_(1)
            torch.cuda._sleep(50_000_000)
            gil_work_on(mine)
    assert loan.commit() == flux.Published.OK
    if sys.argv[1] == "tensor":
        with sub.take() as f, torch.cuda.stream(mine):
            x = torch.from_dlpack(f)
            torch.cuda._sleep(50_000_000)
            gil_work_on(mine)
        del x, f
    torch.cuda.synchronize()
    print(len(ran))
    """
)


@pytest.mark.parametrize("case", ["tensor", "commit"])
def test_a_stream_wait_lets_go_of_the_gil(case):
    try:
        r = subprocess.run(
            [sys.executable, "-c", GIL_WAIT, case], capture_output=True, text=True, timeout=60
        )
    except subprocess.TimeoutExpired:
        pytest.fail(f"the {case} wait held the GIL its stream's host callback needed")
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.split() == ["1"]


def test_a_bounded_fence_waits_for_work_that_ends_in_time(node):
    pub = flux.Publisher(node, topic("bound"), device="cuda", fence_timeout=5.0, **SMALL)
    sub = flux.Subscription(
        node, topic("bound"), qos=flux.QoS(depth=4), device="cuda", fence_timeout=5.0
    )
    loan = pub.loan((256,), "float32")
    write_on_device(loan, 2)
    assert loan.commit() == flux.Published.OK
    with sub.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        assert torch.from_dlpack(f).unique().tolist() == [2.0]
    assert sub.take() is None
    assert pub.fence_failed == 0 and sub.fence_failed == 0
    with pytest.raises(ValueError, match="positive"):
        flux.Publisher(node, topic("bound0"), device="cuda", fence_timeout=0, **SMALL)


def test_bfloat16_goes_through_dlpack_only(node):
    pub = flux.Publisher(node, topic("bf16"), device="cuda", **SMALL)
    loan = pub.loan((8,), "bfloat16") if hasattr(np, "bfloat16") else None
    if loan is None:
        try:
            import ml_dtypes  # noqa: F401
        except ImportError:
            pytest.skip("no bfloat16 dtype for numpy")
        loan = pub.loan((8,), "bfloat16")
    with pytest.raises(TypeError, match="__dlpack__"):
        _ = loan.__cuda_array_interface__
    t = torch.from_dlpack(loan)
    assert t.dtype == torch.bfloat16 and t.shape == (8,)
    loan.abort()


@pytest.fixture(scope="module")
def tensor_msg(tmp_path_factory):
    from test_emit import MSG_DIR, generate

    out = tmp_path_factory.mktemp("tensor")
    generate(os.path.join(MSG_DIR, "DlTensor.msg"), "test", py=str(out))
    sys.path.insert(0, str(out))
    import test_flux.dl_tensor as m

    yield m
    sys.path.remove(str(out))


def host_pointer_of(device_ptr):
    """The host address CUDA has for a device address of registered host memory, else None."""
    import ctypes

    cuda = ctypes.CDLL("libcuda.so.1")
    out = ctypes.c_void_p()
    host_pointer = 4  # CU_POINTER_ATTRIBUTE_HOST_POINTER
    rc = cuda.cuPointerGetAttribute(ctypes.byref(out), host_pointer, ctypes.c_uint64(device_ptr))
    return out.value if rc == 0 else None


def file_offset_of(addr):
    """The mapped file and offset in it that `addr` reads, from /proc/self/maps."""
    if addr is None:
        return None
    with open("/proc/self/maps") as maps:
        for line in maps:
            f = line.split()
            lo, hi = (int(x, 16) for x in f[0].split("-"))
            if lo <= addr < hi:
                return f[3], int(f[4]), int(f[2], 16) + addr - lo
    return None


def tensor_channel(node, m, name):
    """A host publisher and a CUDA subscription of a tensor message."""
    pub = flux.Publisher(node, topic(name), fingerprint=m.FINGERPRINT__, **SMALL)
    qos = flux.QoS(depth=4, max_borrow=1)
    sub = flux.Subscription(node, topic(name), fingerprint=m.FINGERPRINT__, qos=qos, device="cuda")
    return pub, sub


def test_a_tensor_message_hands_out_its_data_on_the_device(node, tensor_msg):
    pub, sub = tensor_channel(node, tensor_msg, "tensor")
    values = np.arange(48, dtype=np.float32).reshape(6, 8)
    b = tensor_msg.build__(pub)
    b.alloc_tensor__(np.float32, (6, 8))[...] = values
    assert b.commit__() == flux.Published.OK
    with sub.take() as f:
        v = tensor_msg.View(f)
        assert v.__dlpack_device__() == f.__dlpack_device__() and v.dtype_bits == 32
        host = v.as_tensor__()
        with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            t = torch.from_dlpack(v)
            np.testing.assert_array_equal(t.cpu().numpy(), values)
        # `data` is in the publisher's arena. An integrated GPU reads it in place: the tensor's
        # address is a registered mapping of the same file bytes the View reads. A discrete one
        # copies it.
        if flux.probe().integrated:
            mapped = file_offset_of(host_pointer_of(t.data_ptr()))
            assert mapped is not None and mapped == file_offset_of(host.ctypes.data)
        assert t.device.type == "cuda" and t.shape == (6, 8)
        np.testing.assert_array_equal(host, values)
    with pytest.raises(RuntimeError, match="already released"):
        tensor_msg.View(f)
    # Past the scope the tensor and the View's host view still hold the slot: max_borrow is 1.
    b = tensor_msg.build__(pub)
    b.alloc_tensor__(np.float32, (1,))
    assert b.commit__() == flux.Published.OK
    assert sub.take() is None
    np.testing.assert_array_equal(t.cpu().numpy(), values)
    del t, v, host
    with sub.take() as g:
        assert g.valid and sub.fence_failed == 0


def test_a_tensor_messages_strides_and_bfloat16_reach_the_device(node, tensor_msg):
    pub, sub = tensor_channel(node, tensor_msg, "tensor_bf16")
    m = torch.arange(24, dtype=torch.bfloat16).reshape(4, 6)
    b = tensor_msg.build__(pub)
    b.dtype_code, b.dtype_bits, b.dtype_lanes, b.byte_offset = 4, 16, 1, 2 * 7
    b.alloc__shape(2)[:] = (2, 3)
    b.alloc__strides(2)[:] = (12, 2)
    b.alloc__data(48).view(np.uint16)[:] = m.view(torch.uint16).flatten().numpy()
    assert b.commit__() == flux.Published.OK
    with sub.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        t = torch.from_dlpack(tensor_msg.View(f))
        assert t.device.type == "cuda" and t.dtype == torch.bfloat16 and t.stride() == (12, 2)
        assert torch.equal(t.cpu(), m[1::2, 1::2])


def test_a_tensor_message_the_frame_cannot_hold_raises_on_the_device_too(node, tensor_msg):
    pub, sub = tensor_channel(node, tensor_msg, "tensor_bad")
    b = tensor_msg.build__(pub)
    b.dtype_code, b.dtype_bits, b.dtype_lanes = 2, 32, 1
    b.alloc__shape(1)[:] = (5,)
    b.alloc__data(16)
    assert b.commit__() == flux.Published.OK
    with sub.take() as f:
        with pytest.raises(WireError, match="past the data"):
            torch.from_dlpack(tensor_msg.View(f))


@pytest.fixture(scope="module")
def blob(tmp_path_factory):
    from test_arena import MSG_DIR
    from test_emit import GEN

    out = tmp_path_factory.mktemp("blob")
    cmd = [GEN, "--pkg", "flux_test", "--out-py", str(out)]
    for m in ("Item", "Blob"):
        cmd += ["--msg", os.path.join(MSG_DIR, f"{m}.msg")]
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    sys.path.insert(0, str(out))
    import flux_test_flux.blob as m

    yield m
    sys.path.remove(str(out))


def test_a_device_field_goes_through_the_gpu_arena(node, blob):
    t, fp = topic("arena"), blob.FINGERPRINT__
    pub = flux.Publisher(node, t, fingerprint=fp, device="cuda", **SMALL)
    qos = flux.QoS(depth=4)
    dev = flux.Subscription(node, t, fingerprint=fp, qos=qos, device="cuda")
    cpu = flux.Subscription(node, t, fingerprint=fp, qos=qos)
    n = 3 << 20
    loan = pub.loan(dtype="uint8")
    b = blob.Builder(loan.array, loan)
    b.name = "frame"
    with torch.cuda.stream(torch.cuda.ExternalStream(loan.stream)):
        span = b.alloc_device__data(n)
        assert span.__cuda_array_interface__["data"][1] is False and span.nbytes == n
        assert span.size == len(span) == n, "elements, as C++ DeviceSpan::size()"
        torch.from_dlpack(span).fill_(0x41)
    items = b.alloc__items(2)
    with torch.cuda.stream(torch.cuda.ExternalStream(loan.stream)):
        torch.from_dlpack(items[1].alloc_device__ids(300)).fill_(7)
    assert b.commit__() == flux.Published.OK

    with dev.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        v = blob.View(f)
        assert v.name == "frame"
        got = torch.from_dlpack(v.data__device)
        assert got.shape == (n,) and bool((got == 0x41).all())
        assert torch.from_dlpack(v.items[1].ids__device).cpu().numpy().tolist() == [7] * 300
    # A CPU subscriber reads its own copy of the device blocks.
    h = blob.View(cpu.take())
    assert h.data__device is None and len(h.data) == n
    assert h.data[0] == 0x41 and h.data[-1] == 0x41
    np.testing.assert_array_equal(h.items[1].ids, np.full(300, 7, np.uint16))


def test_a_device_field_written_on_its_own_stream_is_waited_for_before_the_commit(node, blob):
    """A Builder's device field hands its tensor's stream to the loan, as the Loan itself does."""
    t, fp = topic("arena_own"), blob.FINGERPRINT__
    pub = flux.Publisher(node, t, fingerprint=fp, device="cuda", **SMALL)
    sub = flux.Subscription(node, t, fingerprint=fp, qos=flux.QoS(depth=4), device="cuda")
    # Loads the kernels, whose first use would wait for the sleep.
    warm = torch.zeros(1, device="cuda", dtype=torch.uint8).mul_(0).add_(1)
    assert bool((warm == 1).all())
    n = 1 << 20
    b = blob.build__(pub)
    b.name = "late"
    span = b.alloc_device__data(n)  # before the sleep: growing the arena waits for the device
    mine = torch.cuda.Stream()
    with torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        # A kernel, not fill_: on Orin a memset holds back the other streams too.
        torch.from_dlpack(span).mul_(0).add_(0x5A)
    assert b.commit__() == flux.Published.OK
    with sub.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        got = torch.from_dlpack(blob.View(f).data__device)
        assert bool((got == 0x5A).all())


def test_a_builder_without_a_device_refuses_a_device_field(node, blob):
    pub = flux.Publisher(node, topic("arena_cpu"), fingerprint=blob.FINGERPRINT__, **SMALL)
    b = blob.build__(pub)
    with pytest.raises(WireError, match="declared no device"):
        b.alloc_device__data(16)
    assert not b and b.commit__() == flux.Published.TOO_LARGE


def _cpu_fields_reach_a_gpu_reader(node, blob, name, **publisher):
    t, fp = topic(name), blob.FINGERPRINT__
    pub = flux.Publisher(node, t, fingerprint=fp, **publisher)
    dev = flux.Subscription(node, t, fingerprint=fp, qos=flux.QoS(depth=4), device="cuda")
    b = blob.build__(pub)
    b.alloc__data(3 << 20)[:] = 0x5A
    items = b.alloc__items(3)
    for i, n in enumerate((10, 100_000, 20)):
        items[i].alloc__ids(n)[:] = 0x100 + i
    assert b.commit__() == flux.Published.OK

    with dev.take() as f, torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
        v = blob.View(f)
        span = v.data__device
        assert isinstance(span, flux.wire.DeviceSpan) and len(span) == span.nbytes == 3 << 20
        assert span.size == len(span) and bool(span)
        cai = span.__cuda_array_interface__
        assert cai["data"][0] != 0 and cai["data"][1] is True and cai["typestr"] == "|u1"
        d = torch.from_dlpack(span)
        assert d.shape == (3 << 20,) and bool((d == 0x5A).all())
        for i, n in enumerate((10, 100_000, 20)):
            ids = torch.from_dlpack(v.items[i].ids__device).cpu().numpy()
            np.testing.assert_array_equal(ids, np.full(n, 0x100 + i, np.uint16))


def test_every_cpu_field_of_a_frame_reaches_a_gpu_reader(node, blob):
    _cpu_fields_reach_a_gpu_reader(node, blob, "cpu_fields", **SMALL)


def test_every_cpu_field_of_a_slot_frame_reaches_a_gpu_reader(node, blob):
    """alloc="slot" keeps every field in the slot, which an integrated GPU reads in place."""
    _cpu_fields_reach_a_gpu_reader(
        node, blob, "cpu_slot_fields", slot_size=4 << 20, slot_count=4, alloc="slot"
    )


def test_a_device_field_on_its_own_stream_is_waited_for_before_the_release(node, blob):
    """A field's DLPack tensor names its stream, as a Frame's does: the slot goes back after it."""
    t, fp = topic("span_own"), blob.FINGERPRINT__
    pub = flux.Publisher(node, t, fingerprint=fp, slot_size=4 << 20, slot_count=2, alloc="slot")
    dev = flux.Subscription(node, t, fingerprint=fp, qos=flux.QoS(depth=2), device="cuda")
    n = 1 << 20

    def publish(value):
        b = blob.build__(pub)
        b.alloc__data(n)[:] = value
        assert b.commit__() == flux.Published.OK

    torch.empty(1, device="cuda").clone()  # loads the kernel, which would wait for the sleep
    torch.cuda.synchronize()
    publish(1)
    mine = torch.cuda.Stream()
    with dev.take() as f, torch.cuda.stream(mine):
        torch.cuda._sleep(200_000_000)
        out = torch.from_dlpack(blob.View(f).data__device).clone()
    for value in range(2, 5):
        publish(value)
    mine.synchronize()
    assert out.unique().tolist() == [1]


def test_a_frame_released_while_another_thread_copies_it_is_kept_until_the_copy_ends(node):
    """The copy holds the frame: a release from another thread meanwhile takes effect after it."""
    pub = flux.Publisher(node, topic("race"), device="cuda", slot_size=16 << 20, slot_count=2)
    sub = flux.Subscription(node, topic("race"), qos=flux.QoS(depth=1), device="cuda")
    copied = 0
    for value in range(1, 41):
        loan = pub.loan((4 << 20,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
        f = sub.take()
        got = []

        def copy(f=f, got=got):
            try:
                got.append(f.copy_to_host())
            except flux.UsageError:  # released before the copy began
                got.append(None)

        t = threading.Thread(target=copy)
        t.start()
        f.release()
        t.join()
        if got[0] is not None:
            copied += 1
            assert np.unique(got[0]).tolist() == [value]
    assert copied > 0


def test_a_loan_ended_by_two_threads_at_once_is_ended_once(node):
    """A second thread's commit or abort while one runs is refused, not run on the same loan."""
    pub = flux.Publisher(node, topic("lrace"), device="cuda", slot_size=1 << 22, slot_count=2)
    sub = flux.Subscription(node, topic("lrace"), qos=flux.QoS(depth=2), device="cuda")
    for _ in range(40):
        loan = pub.loan((1 << 20,), "float32")
        write_on_device(loan, 1)
        results = []

        def end(how, loan=loan, results=results):
            try:
                results.append(loan.commit() if how == "commit" else loan.abort())
            except flux.UsageError:
                results.append("refused")

        threads = [threading.Thread(target=end, args=(h,)) for h in ("commit", "abort")]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        assert len(results) == 2
        f = sub.take()
        assert results.count(flux.Published.OK) == (0 if f is None else 1)
        if f is not None:
            f.release()


def test_a_slot_publisher_takes_the_slot_defaults(node):
    assert flux.Publisher(node, topic("slot_defaults"), alloc="slot").slot_size == 4 << 20
    with pytest.raises(Exception, match="max_slot_size"):
        flux.Publisher(node, topic("slot_past_max"), alloc="slot", slot_size=32 << 20)


def _until(done, what):
    until = time.monotonic() + 2
    while not done():
        assert time.monotonic() < until, what
        time.sleep(0.001)


def test_a_slot_left_to_flux_grows_past_a_frame_and_the_subscription_follows(node):
    """The frame past the slot is refused; the frames after it go to larger slots."""
    t = topic("grow")
    pub = flux.Publisher(node, t, alloc="slot", slot_count=4)
    sub = flux.Subscription(node, t)
    slot = pub.slot_size
    frame = np.full(slot + 1, 7, dtype=np.uint8)
    assert pub.publish(frame) == flux.Published.TOO_LARGE
    _until(lambda: pub.publish(frame) == flux.Published.OK, "the slot did not grow")
    assert pub.slot_size == 2 * slot
    got = []
    _until(lambda: got.append(sub.take()) or got[-1] is not None, "no frame after the resize")
    np.testing.assert_array_equal(got[-1], frame)
    assert sub.resizes == 1


def test_a_gpu_memory_channel_grows_past_a_frame_for_host_and_device_subscribers(node):
    """A device="cuda" slot left to flux grows as an alloc="slot" one does."""
    t = topic("grow_dev")
    pub = flux.Publisher(node, t, device="cuda", slot_count=2)
    cpu = flux.Subscription(node, t)
    dev = flux.Subscription(node, t, device="cuda")
    slot = pub.slot_size
    frame = np.full(slot + 1, 7, dtype=np.uint8)
    assert pub.publish(frame) == flux.Published.TOO_LARGE
    _until(lambda: pub.publish(frame) == flux.Published.OK, "the slot did not grow")
    assert pub.slot_size == 2 * slot
    got = []
    _until(lambda: got.append(cpu.take()) or got[-1] is not None, "no host frame after the resize")
    np.testing.assert_array_equal(got[-1], frame)
    seen = []
    _until(lambda: seen.append(dev.take()) or seen[-1] is not None, "no device frame")
    with seen[-1] as f:
        with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            d = torch.from_dlpack(f)
            assert d.numel() == slot + 1 and int(d.sum()) == 7 * (slot + 1)
    assert cpu.resizes == 1 and dev.resizes == 1


def test_growth_best_fit_static_and_a_given_size(node):
    best = flux.Publisher(node, topic("best"), alloc="slot", slot_count=4, growth="best_fit")
    fixed = flux.Publisher(node, topic("static"), alloc="slot", slot_count=4, growth="static")
    given = flux.Publisher(node, topic("given"), alloc="slot", slot_count=4, slot_size=4 << 20)
    frame = np.zeros((4 << 20) + 1, dtype=np.uint8)
    for p in (best, fixed, given):
        assert p.publish(frame) == flux.Published.TOO_LARGE
    _until(lambda: best.publish(frame) == flux.Published.OK, "best_fit did not grow")
    assert best.slot_size == (4 << 20) + 4096
    time.sleep(0.05)
    assert fixed.publish(frame) == flux.Published.TOO_LARGE
    assert given.publish(frame) == flux.Published.TOO_LARGE
    with pytest.raises(Exception, match="growth"):
        flux.Publisher(node, topic("bad_growth"), alloc="slot", growth="double")


def test_a_generated_frame_past_its_slot_asks_for_larger_slots(node):
    """The write that does not fit raises; the frame's builder after it fits."""
    from flux.wire import WireError
    from sensor_msgs_flux.image import Image

    t = topic("grow_gen")
    pub = flux.Publisher(node, t, fingerprint=Image.FINGERPRINT__, alloc="slot", slot_count=4)
    slot = pub.slot_size

    def build():
        b = Image.build__(pub)
        b.alloc__data(slot)[:] = 7
        return b.commit__()

    def fits():
        try:
            return build() == flux.Published.OK
        except WireError:
            return False

    with pytest.raises(WireError):
        build()
    _until(fits, "the slot did not grow")
    assert pub.slot_size == 2 * slot


def test_a_slot_publisher_that_allocs_on_subscriber_publishes_once_one_attaches(node):
    pub = flux.Publisher(node, topic("on_sub"), alloc="slot", alloc_on_subscriber=True)
    frame = np.arange(8, dtype=np.uint8)
    assert pub.publish(frame) != flux.Published.OK
    sub = flux.Subscription(node, topic("on_sub"))
    until = time.monotonic() + 2
    while pub.publish(frame) != flux.Published.OK:
        assert time.monotonic() < until, "no slot came after the subscriber"
        time.sleep(0.001)
    np.testing.assert_array_equal(sub.take(), frame)


def test_an_image_slot_publisher_reaches_a_subscriber(node):
    if not flux.probe().integrated:
        pytest.skip("image slots need an integrated GPU")
    pub = flux.Publisher(node, topic("image"), alloc="slot", slot_size=3 << 20, image_slots="on")
    sub = flux.Subscription(node, topic("image"))
    frame = np.arange(4096, dtype=np.uint16)
    assert pub.publish(frame) == flux.Published.OK
    np.testing.assert_array_equal(sub.take().array.view(np.uint16), frame)
    with pytest.raises(flux.Error):
        flux.Publisher(node, topic("image_arena"), image_slots="on")
    small = flux.Publisher(
        node,
        topic("image_fmt"),
        alloc="slot",
        slot_size=2 << 20,
        slot_count=4,
        image_slots="on",
        image_encoding="bgra8",
        image_width=848,
        image_height=480,
    )
    assert small.publish(np.zeros(3584 * 480, np.uint8)) == flux.Published.OK
    with pytest.raises(flux.Error):
        flux.Publisher(
            node,
            topic("image_small"),
            alloc="slot",
            slot_size=1 << 20,
            image_slots="on",
            image_encoding="bgra8",
            image_width=1920,
            image_height=1200,
        )
    with pytest.raises(ValueError, match="image_encoding"):
        flux.Publisher(node, topic("image_bad"), alloc="slot", image_encoding="rgb8")
    for mode in ("auto", "off"):
        with pytest.raises(flux.Error):
            flux.Publisher(
                node,
                topic("image_" + mode),
                alloc="slot",
                image_slots=mode,
                image_encoding="bgra8",
                image_width=848,
                image_height=480,
            )
    with pytest.raises(ValueError, match="image_slots"):
        flux.Publisher(node, topic("image_yes"), alloc="slot", image_slots=True)


def test_a_stream_of_the_callers_is_declared(node):
    """As C++'s AStreamOfTheCallersIsDeclared."""
    t = topic("own_stream")
    writes, reads = torch.cuda.Stream(), torch.cuda.Stream()
    pub = flux.Publisher(node, t, stream=flux.Stream.from_native(writes.cuda_stream), **SMALL)
    assert pub.stream == writes.cuda_stream
    sub = flux.Subscription(
        node, t, qos=flux.QoS(depth=4), stream=flux.Stream.from_native(reads.cuda_stream)
    )
    assert sub.stream == reads.cuda_stream

    loan = pub.loan((16,), "int32")
    assert loan.stream == writes.cuda_stream
    write_on_device(loan, 7)
    assert loan.commit() == flux.Published.OK
    assert pub.fence_wait.commit_waits == 1
    with sub.take_blocking(1.0) as f:
        assert f.on_device and f.stream == reads.cuda_stream
        with torch.cuda.stream(reads):
            assert torch.from_dlpack(f).tolist() == [7] * 16

    assert flux.Publisher(node, topic("own_host"), **SMALL).stream == 0


def test_a_channel_refuses_the_per_thread_stream(node):
    """As C++'s AChannelRefusesThePerThreadStream. A consumer of a frame may still name it."""
    t = topic("per_thread")
    per_thread = flux.Stream.from_native(2)
    with pytest.raises(flux.InvalidArgument, match="CU_STREAM_PER_THREAD"):
        flux.Publisher(node, t, stream=per_thread, **SMALL)
    # With no publisher up: at once, not when one appears.
    with pytest.raises(flux.InvalidArgument, match="CU_STREAM_PER_THREAD"):
        flux.Subscription(node, t, stream=per_thread)

    pub = flux.Publisher(node, t, device="cuda", **SMALL)
    sub = flux.Subscription(node, t, qos=flux.QoS(depth=4), device="cuda")
    assert pub.publish(np.full(4, 5, np.int32)) == flux.Published.OK
    with sub.take_blocking(1.0) as f:
        assert f.__dlpack__(stream=2) is not None
    assert sub.fence_failed == 0


def test_a_stream_of_flux_reports_its_device_and_waits(node):
    s = flux.Stream.create()
    assert s.native != 0 and s.device == 0 and s.wait()
    with pytest.raises(flux.InvalidArgument):
        flux.Stream.from_native(0)
    # A bare handle is not taken for a flux.Stream.
    with pytest.raises(TypeError, match="from_native"):
        flux.Publisher(node, topic("handle"), stream=s.native, **SMALL)


def test_an_alloc_other_than_arena_or_slot_is_refused(node):
    with pytest.raises(ValueError, match="alloc"):
        flux.Publisher(node, topic("bad_alloc"), alloc="heap", **SMALL)


def test_a_device_array_is_refused_by_publish(node):
    pub = flux.Publisher(node, topic("refuse"), device="cuda", **SMALL)
    with pytest.raises(TypeError, match="loan"):
        pub.publish(torch.zeros(4, device="cuda"))
    assert pub.publish(np.zeros(4, np.float32)) == flux.Published.OK


def test_a_device_name_other_than_cpu_or_cuda_is_refused(node):
    with pytest.raises(ValueError):
        flux.Publisher(node, topic("name"), device="gpu", **SMALL)


PEER = textwrap.dedent(
    """
    import sys, rclpy, torch, flux
    from rclpy.node import Node
    rclpy.init()
    node = Node("flux_gpu_peer")
    sub = flux.Subscription(node, sys.argv[1], qos=flux.QoS(depth=4, replay=4), device="cuda")
    for _ in range(4):
        with sub.take_blocking(5.0) as f:
            with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
                print(float(torch.from_dlpack(f).sum()))
    """
)


def test_a_frame_written_on_the_device_reaches_a_device_subscriber_in_another_process(node):
    t = topic("peer")
    pub = flux.Publisher(node, t, device="cuda", **SMALL)
    for value in range(1, 5):
        loan = pub.loan((256,), "float32")
        write_on_device(loan, value)
        assert loan.commit() == flux.Published.OK
    assert pub.fence_wait.commit_waits == 4
    r = subprocess.run(
        [sys.executable, "-c", PEER, node.resolve_topic_name(t)],
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert r.returncode == 0, r.stdout + r.stderr
    assert [float(x) for x in r.stdout.split()] == [256.0 * v for v in range(1, 5)]


SHIM = r"""
#include <dlfcn.h>
typedef int (*attr_fn)(int *, int, int);
int cuDeviceGetAttribute(int * v, int attrib, int dev)
{
  static attr_fn real;
  if (!real) real = (attr_fn)dlsym(dlopen(REAL, RTLD_LAZY | RTLD_NOLOAD), "cuDeviceGetAttribute");
  int r = real(v, attrib, dev);
  if (r == 0 && (attrib == 18 || attrib == 88)) *v = 0;
  return r;
}
"""

CHILD = textwrap.dedent(
    """
    import os, numpy as np, rclpy, torch, flux
    from rclpy.node import Node
    assert flux.probe().route == flux.Route.DEVICE_HANDLE, flux.probe().route
    rclpy.init()
    node = Node("flux_dgpu")
    t = f"/d{os.getpid()}"
    pub = flux.Publisher(node, t, slot_size=1 << 16, slot_count=4, device="cuda")
    assert pub.device_backed
    cpu = flux.Subscription(node, t, qos=flux.QoS(depth=4))
    sub = flux.Subscription(node, t, qos=flux.QoS(depth=4), device="cuda")
    loan = pub.loan((128,), "float32")
    try:
        loan.array
        raise SystemExit("a device loan handed out a host array")
    except RuntimeError:
        pass
    m = loan.memory
    assert (m.device_type, m.host_ptr) == (2, 0) and m.device_ptr != 0
    with torch.cuda.stream(torch.cuda.ExternalStream(loan.stream)):
        torch.as_tensor(loan, device="cuda").fill_(1.25)
    assert loan.commit() == flux.Published.OK
    assert pub.publish(np.full(4, 2.0, np.float32)) == flux.Published.OK
    with sub.take() as f:
        with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            assert float(torch.from_dlpack(f).sum()) == 1.25 * 128
    with sub.take() as f:
        with torch.cuda.stream(torch.cuda.ExternalStream(f.stream)):
            assert float(torch.from_dlpack(f).sum()) == 8.0
    assert float(cpu.take().array.sum()) == 1.25 * 128
    assert cpu.take().array.tolist() == [2.0] * 4
    print("ok")
    """
)


def real_libcuda():
    out = subprocess.run(["ldconfig", "-p"], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if "libcuda.so.1 " in line:
            return os.path.realpath(line.rsplit(" ", 1)[1])
    return None


def test_the_device_handle_route_under_a_discrete_stand_in(tmp_path):
    real = real_libcuda()
    if real is None:
        pytest.skip("libcuda.so.1 not in the loader cache")
    # The stand-in carries DT_NEEDED on the real driver by absolute path: a stub with that soname
    # gives the link one. flux dlopens libcuda.so.1 and finds every other symbol through it.
    (tmp_path / "stub.c").write_text("void cuInit(void) {}\n")
    (tmp_path / "shim.c").write_text(SHIM)
    lib = tmp_path / "lib"
    lib.mkdir()
    cc = ["cc", "-shared", "-fPIC"]
    try:
        subprocess.run(
            cc + [f"-Wl,-soname,{real}", "-o", str(tmp_path / "stub.so"), str(tmp_path / "stub.c")],
            check=True,
        )
        subprocess.run(
            cc
            + [f'-DREAL="{real}"', "-o", str(lib / "libcuda.so.1"), str(tmp_path / "shim.c")]
            + ["-Wl,--no-as-needed", str(tmp_path / "stub.so"), "-ldl"],
            check=True,
        )
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("no C compiler for the stand-in")
    env = dict(os.environ, LD_LIBRARY_PATH=f"{lib}:{os.environ.get('LD_LIBRARY_PATH', '')}")
    r = subprocess.run(
        [sys.executable, "-c", CHILD], env=env, capture_output=True, text=True, timeout=120
    )
    assert r.returncode == 0 and r.stdout.strip().endswith("ok"), r.stdout + r.stderr
