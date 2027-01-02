import ctypes
import gc
import glob
import itertools
import os
import struct
import subprocess
import sys
import threading
import time
import tracemalloc

from flux_wrapper_test_msgs.msg import Bar
from flux_wrapper_test_msgs.msg import Blob
from flux_wrapper_test_msgs.msg import Foo
from flux_wrapper_test_msgs.msg import One
from flux_wrapper_test_msgs.msg import OneItem
from flux_wrapper_test_msgs.msg import OnePart
from geometry_msgs.msg import Point
import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import qos_profile_system_default
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rclpy.task import Future
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField
from std_msgs.msg import Header
from std_msgs.msg import String

import flux_wrapper

EXPECT_FLUX = os.environ.get("FLUX_WRAPPER_EXPECT_FLUX") == "1"


def _cudart():
    for name in ["libcudart.so", *sorted(glob.glob("/usr/local/cuda*/lib64/libcudart.so*"))]:
        try:
            return ctypes.CDLL(name)
        except OSError:
            pass
    return None


CUDART = _cudart()


def _no_cuda():
    """Empty when device="cuda" can be had here, else why not."""
    if not EXPECT_FLUX:
        try:
            import cuda.bindings.runtime  # noqa: F401
        except ImportError:
            return "the Python ROS path reaches device memory with CUDA Python, not installed"
        if flux_wrapper._Staging.create() is None:
            return "no CUDA stream can be created here"
        return "" if CUDART is not None else "no libcudart to reach device memory with"
    import flux

    p = flux.probe()
    if p.route == flux.Route.NONE:
        return f"no flux GPU route: {p.reason}"
    if CUDART is None:
        return "no libcudart to reach device memory with"
    return ""


NO_CUDA = _no_cuda()
needs_cuda = pytest.mark.skipif(NO_CUDA != "", reason=NO_CUDA)


def to_device(obj, data):
    """Writes bytes to what obj's __cuda_array_interface__ points at. Waits: the copy is on the
    default stream, may return before it is done, and a publish waits for obj's stream only."""
    ptr = obj.__cuda_array_interface__["data"][0]
    assert CUDART.cudaMemcpy(ctypes.c_void_p(ptr), data, ctypes.c_size_t(len(data)), 1) == 0
    assert CUDART.cudaStreamSynchronize(None) == 0


def from_device(frame):
    """The bytes of a flux.Frame on the device, once its stream is done."""
    assert CUDART.cudaStreamSynchronize(ctypes.c_void_p(frame.stream)) == 0
    out = ctypes.create_string_buffer(frame.nbytes)
    ptr = frame.__cuda_array_interface__["data"][0]
    assert CUDART.cudaMemcpy(out, ctypes.c_void_p(ptr), ctypes.c_size_t(frame.nbytes), 2) == 0
    return out.raw


@pytest.fixture
def node():
    context = rclpy.Context()
    rclpy.init(context=context)
    n = Node("wrapper", namespace=f"/flux_wrapper_py_{os.getpid()}", context=context)
    yield n
    n.destroy_node()
    rclpy.try_shutdown(context=context)


def run_until(node, sub, done, publish_once, ex=None):
    """Spins `node` while `publish_once` runs every 10 ms, until `done` is set or 10 s."""
    ex = ex or flux_wrapper.Executor()
    if sub is not None:
        ex.add(sub)
    ex.add_node(node)
    spinner = threading.Thread(target=ex.spin)
    spinner.start()
    deadline = time.monotonic() + 10
    while not done.is_set() and time.monotonic() < deadline:
        publish_once()
        time.sleep(0.01)
    ex.cancel()
    spinner.join()


def header(sec, frame):
    h = Header(frame_id=frame)
    h.stamp.sec, h.stamp.nanosec = sec, 7
    return h


def test_run_switch_picks_the_path(node):
    assert flux_wrapper.use_flux() == EXPECT_FLUX
    pub = flux_wrapper.Publisher(node, Image, "switch", 1)
    assert pub.uses_flux == EXPECT_FLUX


def eventually(done, limit=5.0):
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.005)
    return done()


class Spinning:
    """ex.spin() on a thread; ended() waits up to 5 s for it and reraises what it raised."""

    def __init__(self, ex):
        self.error = None
        self.thread = threading.Thread(target=self._run, args=(ex,))
        self.thread.start()

    def _run(self, ex):
        try:
            ex.spin()
        except BaseException as e:  # noqa: B036 reraised by ended()
            self.error = e

    def ended(self):
        self.thread.join(5)
        if self.error is not None:
            raise self.error
        return not self.thread.is_alive()


def test_cancel_ends_a_spin_and_the_executor_spins_again(node):
    """On both paths, as flux.Executor and C++: cancel() from another thread ends this spin only."""
    ticks = []
    node.create_timer(0.005, lambda: ticks.append(1))
    ex = flux_wrapper.Executor()
    ex.add_node(node)
    for spin in range(2):
        seen = len(ticks)
        s = Spinning(ex)
        ran = eventually(lambda: len(ticks) > seen)
        ex.cancel()
        assert s.ended(), f"spin {spin}: cancel() did not end it"
        assert ran, f"spin {spin} ran no callback"


@pytest.mark.parametrize("with_node", [False, True])
def test_a_cancel_before_spin_ends_the_next_spin_only(node, with_node):
    ticks = []
    ex = flux_wrapper.Executor()
    if with_node:
        node.create_timer(0.005, lambda: ticks.append(1))
        ex.add_node(node)
    ex.cancel()
    s = Spinning(ex)
    held = s.ended()
    if not held:
        ex.cancel()
        s.ended()
    assert held, "the cancel() before spin() was dropped"
    if not with_node:
        return
    seen = len(ticks)
    s = Spinning(ex)
    ran = eventually(lambda: len(ticks) > seen)
    ex.cancel()
    assert s.ended() and ran, "the spin after the one it ended did not run until cancel()"


def test_remove_node_stops_its_callbacks_on_both_paths(node):
    """As flux_wrapper::Executor::remove_node in C++, but for rclpy: the callbacks rclpy's last
    wait found ready before the removal may still run once, which rclcpp does not."""
    ticks = []
    node.create_timer(0.005, lambda: ticks.append(1))
    ex = flux_wrapper.Executor()
    ex.remove_node(node)  # never added: left as it is, as rclpy's; C++ throws as rclcpp's
    ex.add_node(node)
    s = Spinning(ex)
    ran = eventually(lambda: ticks)
    ex.cancel()
    assert s.ended() and ran
    ex.remove_node(node)
    for most in (1, 0):
        seen = len(ticks)
        s = Spinning(ex)
        time.sleep(0.1)
        ex.cancel()
        assert s.ended() and len(ticks) - seen <= most, "a removed node's timer ran"


def test_spin_until_future_complete_ends_at_the_future_the_timeout_or_a_cancel(node):
    """As C++ on both paths: the future a callback completes ends it, one done already returns at
    once, a timeout ends it, and so does a cancel() sent before it."""
    ex = flux_wrapper.Executor()
    ex.add_node(node)
    done = Future()
    node.create_timer(0.005, lambda: None if done.done() else done.set_result(True))
    start = time.monotonic()
    ex.spin_until_future_complete(done, timeout_sec=5.0)
    assert done.done() and time.monotonic() - start < 4
    ex.spin_until_future_complete(done)
    never = Future()
    start = time.monotonic()
    ex.spin_until_future_complete(never, timeout_sec=0.05)
    assert not never.done() and time.monotonic() - start < 4
    ex.cancel()
    ex.spin_until_future_complete(never)
    assert not never.done()


def test_on_callback_wraps_each_flux_callback_and_no_ros_one(node):
    """As C++ flux::Executor::on_callback, which flux_wrapper::Executor is in a build with flux:
    the hook runs each callback of a flux subscription, given its frames; a ROS callback, which is
    every callback on the ROS path, runs without it."""
    got, hooked, done = [], [], threading.Event()

    def on_image(v):
        got.append(bytes(v.data))
        done.set()

    def hook(frames, latest, run):
        hooked.append((len(frames), latest))
        run()

    sub = flux_wrapper.Subscription(node, Image, "hooked", on_image, 4)
    pub = flux_wrapper.Publisher(node, Image, "hooked", 4)
    ex = flux_wrapper.Executor()
    with pytest.raises(ValueError):
        ex.on_callback(None)
    ex.on_callback(hook)
    msg = Image(height=1, width=2, step=2, encoding="mono8", data=[5, 6])
    run_until(node, sub, done, lambda: pub.publish(msg), ex)
    assert got and got[0] == bytes([5, 6])
    assert hooked if EXPECT_FLUX else not hooked
    assert all(h == (1, 0) for h in hooked)


def test_create_functions_take_the_cpp_order(node):
    got, done = [], threading.Event()

    def on_image(v):
        got.append(bytes(v.data))
        done.set()

    sub = flux_wrapper.create_subscription(node, Image, "create", on_image, 4)
    pub = flux_wrapper.create_publisher(node, Image, "create", 4)
    assert isinstance(pub, flux_wrapper.Publisher)
    assert isinstance(sub, flux_wrapper.Subscription)
    assert (pub.uses_flux, sub.uses_flux) == (EXPECT_FLUX, EXPECT_FLUX)
    msg = Image(height=1, width=2, step=2, encoding="mono8", data=[5, 6])
    run_until(node, sub, done, lambda: pub.publish(msg))
    assert got[0] == bytes([5, 6])


def test_image_through_a_loan(node):
    got, done = {}, threading.Event()

    def on_image(v):
        got.update(
            sec=v.header.stamp.sec,
            frame=v.header.frame_id,
            encoding=v.encoding,
            size=(v.height, v.width, v.step),
            data=bytes(v.data),
        )
        done.set()

    sub = flux_wrapper.Subscription(node, Image, "image", on_image, 4)
    assert sub.uses_flux == EXPECT_FLUX
    pub = flux_wrapper.Publisher(node, Image, "image", 4)

    def publish_once():
        loan = pub.loan()
        assert loan
        loan.header = header(42, "camera")
        loan.height, loan.width, loan.step = 2, 3, 3
        loan.encoding = "mono8"
        loan.alloc_data(6)[:] = np.arange(1, 7, dtype=np.uint8)
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    assert got == {
        "sec": 42,
        "frame": "camera",
        "encoding": "mono8",
        "size": (2, 3, 3),
        "data": bytes([1, 2, 3, 4, 5, 6]),
    }


def test_two_threads_publish_on_one_publisher(node):
    """As C++ TwoThreadsPublishOnOnePublisher, on both paths: two threads loan and publish on
    one publisher at once and every message goes out, as on an rclpy publisher."""
    each = 300
    pub = flux_wrapper.Publisher(node, Image, "two_threads", 4)
    start = threading.Barrier(2)
    failed = []

    def send(thread):
        msg = Image(height=1, width=2, step=2, encoding="mono8", data=[thread, 0])
        start.wait()
        for n in range(each):
            if n % 2 == 0:
                sent = pub.publish(msg)
            else:
                loan = pub.loan()
                if not loan:
                    failed.append((thread, n, "loan"))
                    continue
                loan.height, loan.width, loan.step = 1, 2, 2
                loan.encoding = "mono8"
                loan.alloc_data(2)[:] = (thread, 0)
                sent = pub.publish(loan)
            if not sent:
                failed.append((thread, n, sent))

    threads = [threading.Thread(target=send, args=(t,)) for t in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert not failed


def test_point_cloud_from_a_ros_message(node):
    got, done = [], threading.Event()

    def on_cloud(v):
        assert [f.name for f in v.fields] == ["x", "y"]
        got.append(v.to_msg())
        done.set()

    sub = flux_wrapper.Subscription(node, PointCloud2, "points", on_cloud, 4)
    pub = flux_wrapper.Publisher(node, PointCloud2, "points", 4)
    cloud = PointCloud2(header=header(5, "lidar"), height=1, width=2, point_step=8, row_step=16)
    cloud.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xy")
    ]
    cloud.data = bytes([9] * 16)
    cloud.is_dense = True

    run_until(node, sub, done, lambda: pub.publish(cloud))
    assert got and got[0] == cloud


def image(sec):
    m = Image(header=header(sec, "camera"), height=2, width=3, encoding="mono8", step=3)
    m.is_bigendian = 1
    m.data = bytes(range(sec, sec + 6))
    return m


def cloud(sec, n=3, name=lambda i: f"f{i}"):
    c = PointCloud2(header=header(sec, "lidar"), height=1, width=2, point_step=4 * n)
    c.fields = [
        PointField(name=name(i), offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i in range(n)
    ]
    c.row_step = 2 * c.point_step
    c.data = bytes((sec * 16 + i) % 256 for i in range(c.row_step))
    c.is_bigendian, c.is_dense = True, True
    return c


def fields(v, msg_type):
    """What the accessors of a View read, as a message without data."""
    m = msg_type(header=v.header)
    for name in flux_wrapper._SCALARS[msg_type]:
        setattr(m, name, getattr(v, name))
    if msg_type is PointCloud2:
        m.fields = v.fields
    return m


def without_data(m):
    out = type(m)()
    for name in out.get_fields_and_field_types():
        if name != "data":
            setattr(out, name, getattr(m, name))
    return out


def pack(msg_type, m):
    """The aux bytes a device="cuda" publisher's loan writes for m: m without data, as a frame of
    the type."""
    adapter, bridge = flux_wrapper._adapter(msg_type)
    buf = np.zeros(flux_wrapper._GPU_AUX_BYTES, np.uint8)
    b = adapter.Builder(buf)
    bridge.msg_to_frame_without_data(m, b)
    return bytes(buf[: b.size__])


@pytest.mark.skipif(flux_wrapper._flux is None, reason="a build without flux")
def test_gpu_aux_is_a_frame_of_the_type_without_data():
    """The fingerprint is flux.gpu_fingerprint of the type's; the aux a frame of the type."""
    import flux
    from sensor_msgs_flux import image, point_cloud2

    assert flux_wrapper._gpu_fingerprint(Image) == flux.gpu_fingerprint(image.FINGERPRINT__)
    assert flux_wrapper._gpu_fingerprint(PointCloud2) == flux.gpu_fingerprint(
        point_cloud2.FINGERPRINT__
    )
    aux = pack(Image, Image(header=header(1, "ok"), encoding="rgb8"))
    assert image.View(aux).encoding == "rgb8"
    m = cloud(3)
    assert flux_wrapper._unpack(PointCloud2, pack(PointCloud2, m)) == without_data(m)


def gpu_round_trip(node, msg_type, topic, want, write):
    """A device="cuda" publisher's message, written by write(loan) or, with write None, published
    as the ROS message itself, read by a "cuda" and a "cpu" subscription: what each got."""
    got, done = {}, threading.Event()

    def on_device(v):
        if v.header.stamp.sec == want.header.stamp.sec:
            got["device"] = (v.on_device, v.data, from_device(v.device_data), fields(v, msg_type))
            got["device_msg"] = v.to_msg()
            if "host" in got:
                done.set()

    def on_host(v):
        if v.header.stamp.sec == want.header.stamp.sec:
            got["host"] = (v.on_device, bytes(v.data), v.to_msg())
            if "device" in got:
                done.set()

    device_sub = flux_wrapper.Subscription(node, msg_type, topic, on_device, 4, device="cuda")
    host_sub = flux_wrapper.Subscription(node, msg_type, topic, on_host, 4)
    pub = flux_wrapper.Publisher(node, msg_type, topic, 4, device="cuda")
    assert pub.uses_device
    assert device_sub.uses_device and not host_sub.uses_device

    def publish_once():
        if write is None:
            assert pub.publish(want)
            return
        loan = pub.loan()
        loan.header = want.header
        for name in flux_wrapper._SCALARS[msg_type]:
            setattr(loan, name, getattr(want, name))
        if msg_type is PointCloud2:
            loan.fields = want.fields
        assert loan
        write(loan)
        assert pub.publish(loan)

    ex = flux_wrapper.Executor()
    ex.add(device_sub)
    run_until(node, host_sub, done, publish_once, ex)
    return pub, got


def write_on_device(want):
    def write(loan):
        buf = loan.alloc_buffer(len(want.data))
        assert buf is not None
        assert buf.__cuda_array_interface__["shape"] == (len(want.data),)
        to_device(buf, bytes(want.data))

    return write


@needs_cuda
@pytest.mark.parametrize("msg_type", [Image, PointCloud2])
def test_cuda_publisher_reaches_cuda_and_cpu_subscriptions(node, msg_type):
    want = image(1) if msg_type is Image else cloud(1)
    _, got = gpu_round_trip(node, msg_type, f"gpu_{msg_type.__name__}", want, write_on_device(want))
    on_device, data, device_bytes, got_fields = got["device"]
    # On the ROS path the message keeps its data in host memory beside the device copy.
    assert on_device and (data is None if EXPECT_FLUX else bytes(data) == bytes(want.data))
    assert device_bytes == bytes(want.data)
    assert got_fields == without_data(want)
    assert got["device_msg"] == want
    assert got["host"] == (False, bytes(want.data), want)


def from_view(v):
    """The bytes of a View's device_data, once its stream is done."""
    assert CUDART.cudaStreamSynchronize(ctypes.c_void_p(v.stream)) == 0
    d = v.device_data
    out = ctypes.create_string_buffer(d.nbytes)
    ptr = d.__cuda_array_interface__["data"][0]
    assert CUDART.cudaMemcpy(out, ctypes.c_void_p(ptr), ctypes.c_size_t(d.nbytes), 2) == 0
    return out.raw


@needs_cuda
def test_cuda_subscription_gets_a_cpu_publishers_data_on_the_device(node):
    """In the slot or past it in the publisher's arena, the data comes on the device, and the host
    fields with it. On the ROS path it is copied to one of the subscription's device buffers."""
    small, big = image(3), image(4)
    big.data = bytes(i * 7 % 256 for i in range(64 * 1024))
    got, done = {}, threading.Event()

    def on_image(v):
        sec = v.header.stamp.sec
        if sec in (3, 4) and sec not in got:
            got[sec] = (v.on_device, v.stream is not None, from_view(v), bytes(v.data), v.to_msg())
            if len(got) == 2:
                done.set()

    sub = flux_wrapper.Subscription(node, Image, "cpu_to_cuda", on_image, 4, device="cuda")
    pub = flux_wrapper.Publisher(node, Image, "cpu_to_cuda", 4)
    run_until(node, sub, done, lambda: pub.publish(small) and pub.publish(big))
    for m in (small, big):
        assert got[m.header.stamp.sec] == (True, True, bytes(m.data), bytes(m.data), m)


def test_a_slot_publisher_that_allocs_on_subscriber_publishes_once_one_attaches(node):
    """On the flux path it sends nothing before a subscriber attaches."""
    pub = flux_wrapper.Publisher(node, Image, "on_sub", 4, alloc="slot", alloc_on_subscriber=True)
    want = image(6)
    if EXPECT_FLUX:
        assert not pub.publish(want)
    done = threading.Event()
    sub = flux_wrapper.Subscription(node, Image, "on_sub", lambda v: done.set(), 4)
    run_until(node, sub, done, lambda: pub.publish(want))
    assert done.is_set()


@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_an_image_format_on_a_host_publisher_is_refused(node):
    """A host message starts with its header, so the image is not at the start of the slot."""
    with pytest.raises(ValueError, match="cuda"):
        flux_wrapper.Publisher(
            node,
            Image,
            "image_host",
            4,
            alloc="slot",
            image_encoding="mono8",
            image_width=256,
            image_height=2,
        )


def test_a_slot_publisher_grows_past_an_image_that_did_not_fit(node):
    """On the flux path alloc="slot" at the default slot refuses an image past it, then grows: past
    it in the data, and in a field set_from() wrote."""
    big = image(4)
    big.height, big.step = 5 << 20, 1
    big.width = 1
    big.data = bytes(5 << 20)
    got, done = {}, threading.Event()

    def on_image(v):
        got["n"] = len(v.to_msg().data)
        done.set()

    sub = flux_wrapper.Subscription(node, Image, "grow", on_image, 4)
    pub = flux_wrapper.Publisher(node, Image, "grow", 4, alloc="slot")
    if EXPECT_FLUX:
        assert not pub.publish(big)
    run_until(node, sub, done, lambda: pub.publish(big))
    assert got["n"] == 5 << 20

    named = image(5)
    named.header.frame_id = "f" * (9 << 20)
    done.clear()
    if EXPECT_FLUX:
        assert not pub.publish(named)
    run_until(node, sub, done, lambda: pub.publish(named))
    assert got["n"] == len(named.data)


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_a_cuda_image_whose_step_is_not_the_slots_pitch_is_refused(node):
    import flux

    if not flux.probe().integrated:
        pytest.skip("image slots need an integrated GPU")
    pub = flux_wrapper.Publisher(
        node,
        Image,
        "image_step",
        4,
        device="cuda",
        image_slots="on",
        image_encoding="mono8",
        image_width=200,
        image_height=2,
    )
    msg = Image(height=2, width=200, step=256, encoding="mono8", data=bytes(512))
    assert pub.publish(msg)
    msg.step, msg.data = 200, bytes(400)
    assert not pub.publish(msg)


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_cuda_subscription_gets_a_slot_publishers_data_on_the_device(node):
    """alloc="slot" keeps the data in the slot, which an integrated GPU reads in place."""
    want = image(5)
    got, done = {}, threading.Event()

    def on_image(v):
        if v.header.stamp.sec == 5 and not got:
            got["v"] = (v.on_device, from_view(v), v.to_msg())
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "slot_to_cuda", on_image, 4, device="cuda")
    pub = flux_wrapper.Publisher(node, Image, "slot_to_cuda", 4, alloc="slot")
    run_until(node, sub, done, lambda: pub.publish(want))
    assert got["v"] == (True, bytes(want.data), want)


@needs_cuda
@pytest.mark.parametrize("second_size", [4096, 1 << 20])
def test_cuda_loans_held_at_once_keep_their_own_bytes(node, second_size):
    """As C++ CudaLoansHeldAtOnceKeepTheirOwnBytes: two loans of one publisher held at once, the
    second no larger than the first or larger, each send the bytes written through their own
    buffer."""
    got, done = {}, threading.Event()

    def on_image(v):
        got[v.header.stamp.sec] = bytes(v.data)
        if len(got) == 2:
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "cuda_two_loans", on_image, 4)
    pub = flux_wrapper.Publisher(node, Image, "cuda_two_loans", 4, device="cuda")
    want = {1: b"\xa1" * 4096, 2: b"\xb2" * second_size}

    def send():
        loans = {sec: pub.loan() for sec in want}
        for sec, loan in loans.items():
            loan.header = header(sec, "f")
            assert loan.alloc_buffer(len(want[sec])).copy_from(want[sec])
        for loan in loans.values():
            assert pub.publish(loan)

    run_until(node, sub, done, send)
    assert {sec: (len(d), d[:1]) for sec, d in got.items()} == {
        sec: (len(d), d[:1]) for sec, d in want.items()
    }
    assert got == want


@needs_cuda
def test_two_threads_publish_cuda_loans_on_one_publisher(node):
    """As C++ TwoThreadsPublishCudaLoansOnOnePublisher: no message has the other thread's bytes."""
    got, done = set(), threading.Event()

    def on_image(v):
        got.add((v.header.stamp.sec, bytes(v.data)))
        if len({sec for sec, _ in got}) == 2:
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "two_cuda_threads", on_image, 4)
    pub = flux_wrapper.Publisher(node, Image, "two_cuda_threads", 4, device="cuda")
    failed = []

    def send(thread):
        for n in range(100):
            loan = pub.loan()
            loan.header = header(thread, "f")
            buf = loan.alloc_buffer(4096)
            if not buf.copy_from(bytes([thread + 1]) * 4096) or not pub.publish(loan):
                failed.append((thread, n))

    def both():
        threads = [threading.Thread(target=send, args=(t,)) for t in range(2)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

    run_until(node, sub, done, both)
    assert not failed
    assert got == {(t, bytes([t + 1]) * 4096) for t in range(2)}


@needs_cuda
def test_a_cuda_loan_outlives_its_publisher(node):
    """As C++ ACudaLoanOutlivesItsPublisher; its buffer outlives the loan too."""
    pub = flux_wrapper.Publisher(node, Image, "cuda_outlived", 4, device="cuda")
    loan = pub.loan()
    buf = loan.alloc_buffer(4096)
    del pub
    gc.collect()
    assert buf.copy_from(b"\xc3" * 4096)
    if not EXPECT_FLUX:
        del loan
        gc.collect()
        assert bytes(buf.copy_to_host()) == b"\xc3" * 4096


@needs_cuda
@pytest.mark.skipif(EXPECT_FLUX, reason="the slots are flux's")
def test_cuda_loans_one_at_a_time_reuse_one_buffer(node):
    """As C++ CudaLoansOneAtATimeReuseOneBuffer. What alloc_buffer() gave is not valid once its
    loan is published: the next loan writes there."""
    pub = flux_wrapper.Publisher(node, Image, "cuda_reuse", 4, device="cuda")
    addresses, published = set(), []
    for n in range(6):
        loan = pub.loan()
        buf = loan.alloc_buffer(4096)
        addresses.add(buf.__cuda_array_interface__["data"][0])
        if n % 2 == 0:
            assert buf.copy_from(b"\x01" * 4096)
            assert pub.publish(loan)
            assert not buf.valid
            assert not buf.copy_from(b"\x02" * 4096)
            published.append((loan, buf))
        del loan, buf
    assert len(addresses) == 1


@needs_cuda
@pytest.mark.parametrize("msg_type", [Image, PointCloud2])
def test_cuda_publish_of_a_ros_message(node, msg_type):
    """The message's data is copied into the slot, in device memory or host memory alike."""
    want = image(2) if msg_type is Image else cloud(2)
    _, got = gpu_round_trip(node, msg_type, f"gpu_message_{msg_type.__name__}", want, None)
    on_device, data, device_bytes, got_fields = got["device"]
    # On the ROS path the message keeps its data in host memory beside the device copy.
    assert on_device and (data is None if EXPECT_FLUX else bytes(data) == bytes(want.data))
    assert device_bytes == bytes(want.data)
    assert got_fields == without_data(want)
    assert got["device_msg"] == want
    assert got["host"] == (False, bytes(want.data), want)


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_cuda_fields_over_the_aux_fail_the_loan(node):
    pub = flux_wrapper.Publisher(node, Image, "capped", 4, device="cuda")
    loan = pub.loan()
    loan.header = header(1, "f" * 5000)
    assert not loan
    assert not pub.publish(loan)

    # Past the old caps (32 fields, 32-byte names, a 256-byte frame_id) a cloud goes out whole.
    want = cloud(1, 40, name=lambda i: "n" * 40 + str(10 + i))
    want.header.frame_id = "f" * 300
    _, got = gpu_round_trip(node, PointCloud2, "past_caps", want, write_on_device(want))
    assert got["host"] == (False, bytes(want.data), want)


class _Warnings:
    """A logger that keeps what was warned."""

    def __init__(self, logger):
        self._logger = logger
        self.lines = []

    def warning(self, text):
        self.lines.append(text)

    def __getattr__(self, name):
        return getattr(self._logger, name)


class _Errors(_Warnings):
    """A logger that keeps what was warned and what was logged as an error."""

    def error(self, text):
        self.lines.append(text)


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_a_header_past_the_aux_is_logged_once_with_its_field(node, monkeypatch):
    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    pub = flux_wrapper.Publisher(node, Image, "over_logged", 4, device="cuda")
    for _ in range(3):
        loan = pub.loan()
        loan.header = header(5, "f" * 5000)
        assert not pub.publish(loan)
    clouds = flux_wrapper.Publisher(node, PointCloud2, "over_logged_cloud", 4, device="cuda")
    loan = clouds.loan()
    loan.fields = cloud(1, 200, name=lambda i: "n" * 40 + str(i)).fields
    assert not clouds.publish(loan)
    want = (
        'over_logged: a message did not go out on device="cuda": header.frame_id (5000 B) did '
        "not fit the aux (4096 B, 60 B used before it); header.stamp 5.000000007"
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    want = (
        'over_logged_cloud: a message did not go out on device="cuda": fields (200 entries, '
        "names 8490 B)"
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_cuda_data_past_the_slot_is_logged_as_too_large(node, monkeypatch):
    """Once, and not as fields over the aux."""
    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    pub = flux_wrapper.Publisher(node, Image, "data_over_logged", 4, device="cuda", slot_size=4096)
    for _ in range(2):
        loan = pub.loan()
        assert loan.alloc_buffer(8192) is None
        assert not pub.publish(loan)
    big = image(1)
    big.data = bytes(8192)
    assert not pub.publish(big)
    # The C++ line: flux::to_string() of the result and the slot size.
    want = "data_over_logged failed: too large (slot 4096 bytes); later failures are not logged"
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    assert not any("over the aux" in line for line in logs.lines), logs.lines


@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_a_string_past_the_slot_is_logged_once_with_its_field(node, monkeypatch):
    """On "cpu" the message's own strings go after its fixed fields in the slot. One past the slot
    fails the message, set by hand or copied from a ROS message, and is logged once."""
    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    pub = flux_wrapper.Publisher(node, Image, "slot_over_logged", 4)
    for _ in range(2):
        loan = pub.loan()
        loan.header = header(5, "f" * 9000)
        assert not loan
        assert not pub.publish(loan)
    m = image(5)
    m.header = header(5, "f" * 9000)
    assert not pub.publish(m)
    want = (
        "slot_over_logged: a message did not go out: header.frame_id (9000 B) did not fit the slot "
        "(8192 B, 60 B used before it); header.stamp 5.000000007"
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    m.header = header(5, "f" * 4096)
    assert pub.publish(m)


@pytest.mark.skipif(NO_CUDA == "", reason="device=cuda is had here")
def test_every_cuda_fallback_is_logged_with_its_topic(node, monkeypatch):
    logs = _Warnings(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    flux_wrapper.Publisher(node, Image, "fallback_first", 1, device="cuda")
    flux_wrapper.Publisher(node, Image, "fallback_second", 1, device="cuda")
    flux_wrapper.Subscription(node, Image, "fallback_sub", lambda v: None, 1, device="cuda")
    for topic in ("fallback_first", "fallback_second", "fallback_sub"):
        assert sum(topic in line for line in logs.lines) == 1, logs.lines


@pytest.mark.skipif(NO_CUDA == "", reason="device=cuda is had here")
def test_cuda_that_cannot_be_had_is_cpu(node):
    got, done = [], threading.Event()

    def on_cloud(v):
        got.append((v.on_device, v.to_msg()))
        done.set()

    sub = flux_wrapper.Subscription(node, PointCloud2, "fallback", on_cloud, 4, device="cuda")
    pub = flux_wrapper.Publisher(node, PointCloud2, "fallback", 4, device="cuda")
    assert not pub.uses_device and not sub.uses_device
    want = cloud(1)

    def publish_once():
        loan = pub.loan()
        loan.header, loan.fields = want.header, want.fields
        for name in flux_wrapper._SCALARS[PointCloud2]:
            setattr(loan, name, getattr(want, name))
        loan.alloc_buffer(len(want.data))[:] = np.frombuffer(want.data, np.uint8)
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    assert got and got[0] == (False, want)


@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_gpu_frame_with_a_bad_aux_is_skipped(node, monkeypatch):
    import flux

    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    delivered = []
    sub = flux_wrapper.Subscription(
        node, Image, "bad_aux", lambda v: delivered.append(v.header.frame_id), 4
    )
    fingerprint, size = flux_wrapper._gpu_fingerprint(Image), flux_wrapper._GPU_AUX_BYTES
    raw = flux.Publisher(node, "bad_aux", fingerprint=fingerprint, slot_size=4096, aux_size=size)
    good = bytearray(pack(Image, Image(header=header(1, "ok"))))
    # frame_id's descriptor (at 8) pointed past the aux.
    far = bytearray(good)
    struct.pack_into("=Q", far, 8, 1 << 20)

    def send(aux):
        loan = raw.loan((0,))
        if loan is not None:
            loan.aux[: len(aux)] = np.frombuffer(bytes(aux), np.uint8)
            loan.aux_len = len(aux)
            loan.commit()

    for aux in (good[:10], far):
        before, done = sub.rejected, threading.Event()

        def publish_once(aux=aux, before=before, done=done):
            send(aux)
            if sub.rejected > before:
                done.set()

        run_until(node, sub, done, publish_once)
        assert sub.rejected > before and not delivered
    want = (
        "bad_aux: skipped a GPU frame with a bad aux header (10 bytes); later ones are counted in "
        "rejected, not logged"
    )
    assert logs.lines == [want], logs.lines

    done = threading.Event()
    run_until(node, sub, done, lambda: (send(good), delivered and done.set()))
    assert delivered and delivered[0] == "ok"


def foo(sec, data):
    """A custom type with every kind of field the wrapper carries besides its root data."""
    m = Foo(header=header(sec, "foo_frame"), width=3, scale=0.5, valid=True, label="label")
    m.tags = ["a", "bc"]
    m.values = [1.5, -2.0]
    m.origin = Point(x=1.0, y=2.0, z=3.0)
    m.corners = [Point(), Point(x=4.0)]
    m.data = bytes(data)
    return m


def bar(sec):
    return Bar(header=header(sec, "bar_frame"), value=-4, name="bar", samples=[0.25, 0.5])


def test_any_type_through_a_loan_with_its_data_in_place(node):
    """A type without accessors of its own is set from its ROS message and read by its field
    names, and its root data is written and read in place, on either path."""
    got, done = {}, threading.Event()

    def on_foo(v):
        got.update(
            sec=v.header.stamp.sec,
            label=v.label,
            fields=v.without_data(),
            data=bytes(v.data),
            msg=v.to_msg(),
        )
        done.set()

    sub = flux_wrapper.Subscription(node, Foo, "foo", on_foo, 4)
    pub = flux_wrapper.Publisher(node, Foo, "foo", 4)
    assert pub.uses_flux == EXPECT_FLUX
    fields = foo(8, [1, 2, 3])

    def publish_once():
        loan = pub.loan()
        assert loan
        loan.alloc_data(4)[:] = 9
        loan.set_from(fields)  # leaves data alone: what alloc_data() wrote goes out
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    whole = foo(8, [9, 9, 9, 9])
    assert got == {
        "sec": 8,
        "label": "label",
        "fields": without_data(fields),
        "data": bytes([9, 9, 9, 9]),
        "msg": whole,
    }


def test_any_type_from_a_ros_message(node):
    got, done = [], threading.Event()

    def on_foo(v):
        got.append(v.to_msg())
        done.set()

    sub = flux_wrapper.Subscription(node, Foo, "foo_message", on_foo, 4)
    pub = flux_wrapper.Publisher(node, Foo, "foo_message", 4)
    want = foo(1, [4, 5, 6])
    run_until(node, sub, done, lambda: pub.publish(want))
    assert got and got[0] == want


def one_elements():
    """A one-element array of each kind, as C++'s one_elements()."""
    m = One(scalar=0.5, value=[1.5], pair=[2.5, 3.5], flag=[True], raw=[b"\x07"])
    m.letter, m.big, m.label = [ord("a")], [-9], ["one"]
    m.part = OnePart(v=[4.5], k=-2)
    m.part_one = [OnePart(v=[5.5], k=3)]
    m.parts = [OnePart(v=[6.5]), OnePart(v=[7.5], k=5)]
    m.items = [OneItem(name="a", code=[9])]
    m.item_seq = [OneItem(name="b"), OneItem(code=[11])]
    m.seq = [8.5]
    return m


def test_one_element_arrays_are_carried_as_arrays(node):
    """T[1] reaches the subscriber as the array of one it was sent as, on either path. As C++'s
    OneElementArraysAreCarriedAsArrays."""
    got, done = [], threading.Event()

    def on_one(v):
        got.append(v.to_msg())
        done.set()

    sub = flux_wrapper.Subscription(node, One, "one", on_one, 4)
    pub = flux_wrapper.Publisher(node, One, "one", 4)
    want = one_elements()
    run_until(node, sub, done, lambda: pub.publish(want))
    assert got and got[0] == want
    assert got[0].value.shape == (1,) and got[0].parts[1].v.shape == (1,)
    assert deserialize_message(serialize_message(got[0]), One) == want


@pytest.mark.skipif(flux_wrapper._flux is None, reason="a build without flux")
def test_one_element_arrays_are_spans_of_one():
    """The generated adapter reads and writes T[1] as an array of one, and its bridge copies it to
    and from the rosidl array. As C++'s OneElementArraysAreSpansOfOne."""
    from flux_wrapper_test_msgs_flux import one, one_ros

    want = one_elements()
    buf = np.zeros(4096, np.uint8)
    b = one.Builder(buf)
    one_ros.msg_to_frame(want, b)
    assert b.ok__
    v = one.View(buf[: b.size__])
    assert isinstance(v.scalar, float)
    assert v.value.shape == (1,) and v.value[0] == 1.5
    assert b.value.shape == (1,)
    assert v.big[0] == -9
    assert v.part_one__0__v[0] == 5.5
    assert v.parts[1].v[0] == 7.5
    assert v.item_seq[1].code[0] == 11
    back = one_ros.frame_to_msg(v)
    assert back == want
    assert deserialize_message(serialize_message(back), One) == want


def test_a_type_without_data_is_set_and_read_whole(node):
    """Without a root data the loan sets and the View reads every field."""
    got, done = [], threading.Event()

    def on_bar(v):
        if v.header.stamp.sec == 9:
            got.append((v.to_msg(), v.without_data(), v.name, list(v.samples)))
            done.set()

    sub = flux_wrapper.Subscription(node, Bar, "bar", on_bar, 4)
    pub = flux_wrapper.Publisher(node, Bar, "bar", 4)
    want = bar(3)

    def publish_once():
        loan = pub.loan()
        assert loan
        loan.set_from(want)
        loan.header = header(9, "late")
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    want.header = header(9, "late")
    assert got and got[0] == (want, want, "bar", [0.25, 0.5])


@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_a_loan_starts_from_an_empty_message(node, device):
    """A field the loan does not set is the type's default, not the last loan's, as in C++."""
    topic = f"foo_fresh_{device}"
    got, done = [], threading.Event()

    def on_foo(v):
        if v.header.stamp.sec == 2:
            got.append(v.without_data())
            done.set()

    sub = flux_wrapper.Subscription(node, Foo, topic, on_foo, 4)
    pub = flux_wrapper.Publisher(node, Foo, topic, 4, device=device)

    def publish_once():
        loan = pub.loan()
        loan.set_from(foo(1, []))
        assert pub.publish(loan)
        loan = pub.loan()
        loan.header = header(2, "only_header")
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    assert got and got[0] == Foo(header=header(2, "only_header"))


@pytest.mark.skipif(not EXPECT_FLUX, reason="the slots are flux's")
@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_a_loan_with_no_free_slot_is_false_at_once(node, device):
    """loan() takes the slot, on device="cuda" too, as in C++: with none free the Loan is false
    before alloc_buffer(), and filling it anyway is harmless."""
    for msg_type, msg in ((Image, image(1)), (Foo, foo(1, [1]))):
        topic = f"full_{msg_type.__name__}_{device}"
        pub = flux_wrapper.Publisher(node, msg_type, topic, 1, slot_count=2, device=device)
        held = [pub.loan() for _ in range(2)]
        assert all(held)
        loan = pub.loan()
        assert not loan
        loan.set_from(msg)
        assert loan.alloc_buffer(1) is None
        assert not loan
        assert not pub.publish(loan)
        del held


@pytest.mark.skipif(not EXPECT_FLUX, reason="the slots are flux's")
@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_a_false_loan_hands_out_no_data(node, device):
    """After a field past the slot ("cpu") or the aux ("cuda"), or data past where it goes, the
    Loan is false and the data asked of it after is None, as in C++."""
    # Past the 8192-byte slot of a "cpu" publisher and the 4096-byte aux of a "cuda" one.
    over = 9000

    def expect_no_data(loan, what):
        assert not loan, what
        assert loan.alloc_data(64) is None, what
        assert loan.alloc_buffer(64) is None, what
        assert not loan, what

    pubs = {
        t: flux_wrapper.Publisher(node, t, f"false_{t.__name__}_{device}", 1, device=device)
        for t in (Image, PointCloud2, Foo)
    }
    assert pubs[Image].uses_device == (device == "cuda" and NO_CUDA == "")
    loan = pubs[Image].loan()
    loan.header = header(1, "f" * over)
    expect_no_data(loan, "Image header")
    assert not pubs[Image].publish(loan)

    loan = pubs[PointCloud2].loan()
    loan.header = header(1, "f" * over)
    expect_no_data(loan, "PointCloud2 header")
    assert not pubs[PointCloud2].publish(loan)

    m = foo(1, [1])
    m.label = "l" * over
    loan = pubs[Foo].loan()
    loan.set_from(m)
    expect_no_data(loan, "Foo set_from")
    assert not pubs[Foo].publish(loan)

    # Data past the arena ("cpu") or the slot ("cuda") fails the Loan; smaller data after is None.
    loan = pubs[Image].loan()
    assert loan.alloc_buffer(1 << 40) is None
    expect_no_data(loan, "Image data")
    assert not pubs[Image].publish(loan)


@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_a_loan_sets_only_the_fields_cpp_sets(node, device):
    """Image and PointCloud2 have a setter per field but data, on either path; another name,
    data among them, raises the same error on every path."""
    for msg_type in (Image, PointCloud2):
        topic = f"setters_{msg_type.__name__}_{device}"
        loan = flux_wrapper.Publisher(node, msg_type, topic, 4, device=device).loan()
        names = ["widht", "data"] + (["fields"] if msg_type is Image else [])
        for name in names:
            with pytest.raises(AttributeError, match=f"{msg_type.__name__}: no setter for {name}"):
                setattr(loan, name, 3)


def test_any_type_has_the_writers_cpp_has(node):
    """set_from(), header (C++ set_header()) with a root header, and the data. Another field set
    alone raises, on either path."""
    loan = flux_wrapper.Publisher(node, Foo, "foo_writers", 4).loan()
    with pytest.raises(AttributeError):
        loan.width = 3
    blob = flux_wrapper.Publisher(node, Blob, "blob_writers", 4).loan()
    with pytest.raises(AttributeError):
        blob.header = header(1, "blob")


def test_a_standard_type_is_carried(node):
    got, done = [], threading.Event()

    def on_imu(v):
        got.append(v.to_msg())
        done.set()

    sub = flux_wrapper.Subscription(node, Imu, "imu", on_imu, 4)
    pub = flux_wrapper.Publisher(node, Imu, "imu", 4)
    want = Imu(header=header(4, "imu"))
    want.orientation.w = 1.0
    want.linear_acceleration_covariance[4] = 2.0
    run_until(node, sub, done, lambda: pub.publish(want))
    assert got and got[0] == want


def test_a_byte_data_without_a_header(node):
    """A root data of byte[] is written in place as uint8[] is. rclpy holds a byte[] as a list of
    one-byte bytes, so the View's data is a copy on the ROS path."""
    got, done = [], threading.Event()

    def on_blob(v):
        got.append((bytes(v.data), v.to_msg()))
        done.set()

    sub = flux_wrapper.Subscription(node, Blob, "blob", on_blob, 4)
    pub = flux_wrapper.Publisher(node, Blob, "blob", 4)

    def publish_once():
        loan = pub.loan()
        assert loan
        loan.set_from(Blob(seq=11))
        loan.alloc_data(3)[:] = [1, 2, 3]
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    want = Blob(seq=11, data=[bytes((x,)) for x in (1, 2, 3)])
    assert got and got[0] == (bytes([1, 2, 3]), want)


def test_without_data_and_set_from_do_not_copy_the_payload(node):
    """They copy or share the other fields and never the payload: no allocation the size of data,
    on either path, where to_msg() on the flux path makes one."""
    payload = 4 << 20
    big = foo(6, bytes([7]) * payload)
    pub = flux_wrapper.Publisher(node, Foo, "foo_big", 4)
    loan = pub.loan()
    tracemalloc.start()
    loan.set_from(big)
    set_from_peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    assert set_from_peak < payload // 4
    del loan

    got, done = [], threading.Event()

    def on_foo(v):
        tracemalloc.start()
        fields = v.without_data()
        fields_peak = tracemalloc.get_traced_memory()[1]
        tracemalloc.reset_peak()
        msg = v.to_msg()
        msg_peak = tracemalloc.get_traced_memory()[1]
        tracemalloc.stop()
        got.append((fields, fields_peak, msg, msg_peak))
        done.set()

    sub = flux_wrapper.Subscription(node, Foo, "foo_big", on_foo, 4)
    run_until(node, sub, done, lambda: pub.publish(big))
    fields, fields_peak, msg, msg_peak = got[0]
    assert fields == without_data(big)
    assert fields_peak < payload // 4
    assert msg == big
    if EXPECT_FLUX:  # the ROS path's to_msg() is the received message itself
        assert msg_peak >= payload


def test_cuda_on_a_type_without_data_is_cpu(node, monkeypatch):
    """device="cuda" needs a root data: without one the publisher and the subscription are "cpu",
    each saying so with its topic."""
    logs = _Warnings(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    got, done = [], threading.Event()

    def on_bar(v):
        got.append((v.on_device, v.to_msg()))
        done.set()

    sub = flux_wrapper.Subscription(node, Bar, "bar_cuda", on_bar, 4, device="cuda")
    pub = flux_wrapper.Publisher(node, Bar, "bar_cuda", 4, device="cuda")
    assert not pub.uses_device and not sub.uses_device
    want = bar(2)
    run_until(node, sub, done, lambda: pub.publish(want))
    assert got and got[0] == (False, want)
    warned = 'bar_cuda: device="cuda", but the type has no root uint8[] data'
    assert sum(warned in line for line in logs.lines) == 2, logs.lines


@needs_cuda
@pytest.mark.parametrize("pub_device", ["cpu", "cuda"])
@pytest.mark.parametrize("sub_device", ["cpu", "cuda"])
def test_cuda_any_type_in_every_device_pairing(node, pub_device, sub_device):
    """A "cuda" subscription has the data in device memory, a "cpu" one in host memory (of a
    "cuda" publisher on a discrete GPU, the copy flux makes at take)."""
    want = foo(3, [3, 1, 4, 1, 5, 9])
    topic = f"foo_pair_{pub_device}_{sub_device}"
    got, done = [], threading.Event()

    def on_foo(v):
        data = from_view(v) if v.on_device else bytes(v.data)
        got.append((v.on_device, data, v.without_data(), v.to_msg()))
        done.set()

    sub = flux_wrapper.Subscription(node, Foo, topic, on_foo, 4, device=sub_device)
    pub = flux_wrapper.Publisher(node, Foo, topic, 4, device=pub_device)
    assert pub.uses_device == (pub_device == "cuda")
    assert sub.uses_device == (sub_device == "cuda")

    def publish_once():
        loan = pub.loan()
        loan.set_from(want)
        if pub_device == "cuda":
            buf = loan.alloc_buffer(len(want.data))
            assert buf is not None
            to_device(buf, bytes(want.data))
        else:
            loan.alloc_data(len(want.data))[:] = np.frombuffer(bytes(want.data), np.uint8)
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    assert got and got[0] == (sub_device == "cuda", bytes(want.data), without_data(want), want)


@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_any_type_past_the_slot_is_logged_once_with_its_size(node, monkeypatch):
    """Of a type without accessors the log cannot name the field that did not fit, only the size."""
    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    pub = flux_wrapper.Publisher(node, Foo, "foo_over_logged", 4)
    m = foo(5, [1])
    m.label = "l" * 9000
    for _ in range(2):
        loan = pub.loan()
        assert loan
        loan.set_from(m)
        assert not loan  # at once, as in C++
        assert not pub.publish(loan)
    assert not pub.publish(m)
    want = (
        "foo_over_logged: a message did not go out: the fields set from it did not fit the slot ("
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    want = "B used before them); header.stamp 5.000000007. Later ones"
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    loan = pub.loan()
    loan.header = header(5, "f" * 9000)
    assert not loan
    assert not pub.publish(loan)
    if NO_CUDA:
        return
    gpu = flux_wrapper.Publisher(node, Foo, "foo_over_aux", 4, device="cuda")
    m.label = "l" * 5000
    loan = gpu.loan()
    loan.set_from(m)
    assert not loan
    assert not gpu.publish(loan)
    assert not gpu.publish(m)
    want = (
        'foo_over_aux: a message did not go out on device="cuda": the fields set from it did not '
        "fit the aux (4096 B, "
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines
    # The header set alone is named, as by C++ set_header().
    gpu = flux_wrapper.Publisher(node, Foo, "foo_header_aux", 4, device="cuda")
    loan = gpu.loan()
    loan.header = header(5, "f" * 5000)
    assert not loan
    assert not gpu.publish(loan)
    used = flux_wrapper._adapter(Foo)[0].SCALAR_BYTES__
    want = (
        'foo_header_aux: a message did not go out on device="cuda": header.frame_id (5000 B) did '
        f"not fit the aux (4096 B, {used} B used before it); header.stamp 5.000000007. Later ones "
        "are not logged"
    )
    assert sum(want in line for line in logs.lines) == 1, logs.lines


@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_a_type_without_an_adapter_names_the_module_looked_for(node):
    with pytest.raises(TypeError, match=r"std_msgs_flux\.string_ros does not import"):
        flux_wrapper.Publisher(node, String, "no_adapter", 1)


def echo(type_name, topic_in, topic_out):
    """Republishes each frame of a device="cuda" topic on another, device to device, until SIGINT
    or 30 s. A C++ test runs it, so that its frames go through the Python aux layout both ways."""
    msg_type = {"Image": Image, "PointCloud2": PointCloud2, "Foo": Foo}[type_name]
    rclpy.init()
    node = Node("gpu_echo")
    pub = flux_wrapper.Publisher(node, msg_type, topic_out, 4, device="cuda")

    def on_frame(v):
        loan = pub.loan()
        loan.set_from(v.without_data())
        frame = v.device_data
        buf = loan.alloc_buffer(frame.nbytes)
        if buf is not None and CUDART.cudaStreamSynchronize(ctypes.c_void_p(frame.stream)) == 0:
            dst = ctypes.c_void_p(buf.__cuda_array_interface__["data"][0])
            src = ctypes.c_void_p(frame.__cuda_array_interface__["data"][0])
            if CUDART.cudaMemcpy(dst, src, ctypes.c_size_t(frame.nbytes), 3) == 0:
                pub.publish(loan)

    sub = flux_wrapper.Subscription(node, msg_type, topic_in, on_frame, 4, device="cuda")
    ex = flux_wrapper.Executor()
    ex.add(sub)
    ex.add_node(node)
    stop = threading.Timer(30, ex.cancel)
    stop.daemon = True
    stop.start()
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass  # the C++ test's SIGINT


if __name__ == "__main__":
    echo(*sys.argv[1:])


def test_a_message_filters_synchronizer_pairs_two_topics_by_stamp(node):
    """The same code pairs two topics by stamp over flux and over ROS: each pair's Views read the
    frames they came from, and a View the synchronizer queued still reads after its callback."""
    import message_filters

    from flux_wrapper.message_filters import Subscriber

    lpub = flux_wrapper.Publisher(node, Image, "sync_left", 10)
    rpub = flux_wrapper.Publisher(node, Image, "sync_right", 10)
    left = Subscriber(node, Image, "sync_left", 10, 10)
    right = Subscriber(node, Image, "sync_right", 10, 10)
    sync = message_filters.ApproximateTimeSynchronizer([left, right], 10, 0.01)
    got, done = [], threading.Event()

    def on_pair(lm, rm):
        assert lm.header.stamp == rm.header.stamp and lm.header.frame_id == "camera"
        assert lm.view.data[0] + 100 == rm.view.data[0]
        got.append((lm.header.stamp.sec, int(lm.view.data[0])))
        if len(got) >= 3:
            done.set()

    sync.registerCallback(on_pair)
    ex = flux_wrapper.Executor()
    ex.add(left)
    ex.add(right)
    sec = [0]

    def publish_once():
        sec[0] += 1
        m = image(sec[0])
        lpub.publish(m)
        m.data = bytes(b + 100 for b in m.data)
        rpub.publish(m)

    run_until(node, None, done, publish_once, ex)
    assert len(got) >= 3 and all(s == v for s, v in got)
    assert left.subscription.uses_flux == EXPECT_FLUX
    assert left.forwarded >= 3 and left.unreadable == 0


def test_a_message_filters_input_drops_a_negative_stamp(node):
    from flux_wrapper.message_filters import Subscriber

    pub = flux_wrapper.Publisher(node, Image, "sync_negative", 10)
    sub = Subscriber(node, Image, "sync_negative", 4, 10)
    done = threading.Event()
    m = image(1)
    m.header.stamp.sec = -1

    def publish_once():
        pub.publish(m)
        if sub.unreadable:
            done.set()

    run_until(node, sub, done, publish_once)
    assert sub.unreadable > 0 and sub.forwarded == 0


def test_a_message_filters_input_needs_a_header(node):
    from flux_wrapper.message_filters import Subscriber

    with pytest.raises(TypeError, match="header"):
        Subscriber(node, String, "sync_none", 4, 10)


JPEG_W, JPEG_H = 64, 48


def gradient_rgb():
    """A smooth RGB gradient, which JPEG at quality 95 keeps within a few levels (as in C++)."""
    x = np.arange(JPEG_W) * 255 // (JPEG_W - 1)
    y = np.arange(JPEG_H) * 255 // (JPEG_H - 1)
    rgb = np.empty((JPEG_H, JPEG_W, 3), np.uint8)
    rgb[..., 0] = x[None, :]
    rgb[..., 1] = y[:, None]
    rgb[..., 2] = 128
    return rgb


def gradient_image(encoding, sec=5):
    rgb = gradient_rgb()
    if encoding == "mono8":
        px = rgb[..., :1]
    elif encoding.startswith("bgr"):
        px = rgb[..., ::-1]
    else:
        px = rgb
    if encoding in ("rgba8", "bgra8"):
        px = np.concatenate([px, np.full((JPEG_H, JPEG_W, 1), 255, np.uint8)], axis=2)
    px = np.ascontiguousarray(px)
    return Image(
        header=header(sec, "camera"),
        height=JPEG_H,
        width=JPEG_W,
        encoding=encoding,
        step=JPEG_W * px.shape[2],
        data=px.tobytes(),
    )


def jpeg_error(data, encoding, step):
    """The largest difference from the gradient (its red channel for gray)."""
    c = 1 if encoding == "mono8" else 4 if encoding in ("rgba8", "bgra8") else 3
    px = np.frombuffer(bytes(data), np.uint8).reshape(JPEG_H, step)[:, : JPEG_W * c]
    px = px.reshape(JPEG_H, JPEG_W, c)[..., :3]
    if encoding.startswith("bgr"):
        px = px[..., ::-1]
    want = gradient_rgb()[..., : px.shape[2]]
    return int(np.abs(px.astype(int) - want.astype(int)).max())


def test_a_compressed_image_decodes_to_what_was_published(node):
    got, done = [], threading.Event()

    def on_image(v):
        if not done.is_set():
            got.append(v.to_msg())
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "py_jpeg", on_image, 4, transport="compressed")
    assert sub.uses_flux == EXPECT_FLUX
    pub = flux_wrapper.Publisher(node, Image, "py_jpeg", 4, compressed="always", jpeg_backend="cpu")
    m = gradient_image("bgra8")
    run_until(node, sub, done, lambda: pub.publish(m))
    assert got
    out = got[0]
    assert (out.encoding, out.width, out.height, out.step) == ("bgra8", JPEG_W, JPEG_H, JPEG_W * 4)
    assert (out.header.stamp.sec, out.header.frame_id) == (5, "camera")
    assert jpeg_error(out.data, "bgra8", out.step) <= 8
    assert sub.rejected == 0
    assert pub.compressor.encoded > 0
    pub.set_compressed("off")
    assert pub.compressor is None
    with pytest.raises(ValueError):
        pub.set_jpeg_quality(0)


def test_the_python_compressor_writes_what_the_cpp_decoder_reads(node):
    """Each encoding through the Python compressor, read back by a decoding subscription."""
    for enc in ("rgb8", "bgr8", "rgba8", "mono8"):
        got, done = [], threading.Event()

        def on_image(v, got=got, done=done):
            if not done.is_set():
                got.append((v.encoding, v.step, bytes(v.data)))
                done.set()

        topic = f"py_jpeg_{enc}"
        sub = flux_wrapper.Subscription(node, Image, topic, on_image, 4, transport="compressed")
        pub = flux_wrapper.Publisher(node, Image, topic, 4, compressed="always")
        m = gradient_image(enc)
        run_until(node, sub, done, lambda pub=pub, m=m: pub.publish(m))
        assert got, enc
        encoding, step, data = got[0]
        assert encoding == enc
        assert jpeg_error(data, enc, step) <= 8, enc
        pub.set_compressed("off")


def test_compressed_refuses_an_image_without_all_its_rows(node):
    """As C++: too few bytes for height x step, or a step too small for the width."""
    pub = flux_wrapper.Publisher(
        node, Image, "py_short_image", 4, compressed="always", jpeg_backend="cpu"
    )
    stamps, done = [], threading.Event()

    def on_jpeg(v):
        stamps.append(v.header.stamp.sec)
        if len(stamps) >= 10:
            done.set()

    sub = flux_wrapper.Subscription(node, CompressedImage, "py_short_image/compressed", on_jpeg, 4)
    few_rows, narrow = gradient_image("rgb8"), gradient_image("rgb8")
    few_rows.height, narrow.step = 8000, 1
    few_rows.header.stamp.sec = narrow.header.stamp.sec = 6
    good = gradient_image("rgb8")
    images = itertools.cycle([few_rows, good, narrow, good])
    run_until(node, sub, done, lambda: pub.publish(next(images)))
    assert len(stamps) >= 10
    assert set(stamps) == {5}


def test_on_demand_encodes_only_while_the_compressed_topic_has_a_subscriber(node):
    pub = flux_wrapper.Publisher(node, Image, "py_on_demand", 4)
    compressor = flux_wrapper.ImageCompressor(
        node, "py_on_demand", mode="on_demand", jpeg_backend="cpu"
    )
    m = gradient_image("mono8")
    never, sent = threading.Event(), [0]

    def send():
        pub.publish(m)
        sent[0] += 1
        if sent[0] >= 30:
            never.set()

    run_until(node, None, never, send)
    assert compressor.encoded == 0
    assert not compressor.encoding
    done = threading.Event()
    sub = flux_wrapper.Subscription(
        node, Image, "py_on_demand", lambda v: done.set(), 4, transport="compressed"
    )
    run_until(node, sub, done, lambda: pub.publish(m))
    assert done.is_set()
    assert compressor.encoded > 0
    compressor.close()


def test_four_decoding_subscriptions_share_one_encode(node):
    pub = flux_wrapper.Publisher(node, Image, "py_shared", 4)
    compressor = flux_wrapper.ImageCompressor(node, "py_shared", jpeg_backend="cpu")
    counts = [0, 0, 0, 0]
    done = threading.Event()
    ex = flux_wrapper.Executor()
    subs = []
    for i in range(4):

        def on_image(v, i=i):
            assert v.encoding == "mono8"
            counts[i] += 1
            if min(counts) >= 3:
                done.set()

        subs.append(
            flux_wrapper.Subscription(node, Image, "py_shared", on_image, 4, transport="compressed")
        )
        if i:
            ex.add(subs[i])
    m = gradient_image("mono8")
    sent = [0]

    def send():
        pub.publish(m)
        sent[0] += 1

    run_until(node, subs[0], done, send, ex=ex)
    assert done.is_set()
    assert 3 <= compressor.encoded <= sent[0]
    compressor.close()


def test_held_views_outlive_their_subscription(node):
    # Kept Views still read their frame once their executor and subscription are gone, and give
    # its slot back when let go. Another subscription of this process keeps the subscriber number,
    # so a borrow left behind would leave the four slots too few for three more kept Views.
    pub = flux_wrapper.Publisher(node, Image, "py_outlive", 4, slot_count=4)
    # Given to no executor: it takes nothing, so the four slots are the other's.
    keeper = flux_wrapper.Subscription(node, Image, "py_outlive", lambda v: None, 4, max_borrow=1)
    kept, seen, refused, done = [], [], [], threading.Event()
    sec = [0]

    def hold(v):
        if len(kept) < 3:
            kept.append(v)
            seen.append((v.header.stamp.sec, bytes(v.data)))
        if len(kept) == 3:
            done.set()

    def publish():
        sec[0] += 1
        # image() takes up to 250.
        if not pub.publish(image(sec[0] % 250)):
            refused.append(sec[0])

    sub = flux_wrapper.Subscription(node, Image, "py_outlive", hold, 4, max_borrow=3)
    run_until(node, sub, done, publish)
    del sub
    gc.collect()
    assert done.is_set()
    for _ in range(8):
        publish()
    assert [(v.header.stamp.sec, bytes(v.data)) for v in kept] == seen
    kept.clear()
    gc.collect()
    done.clear()
    again = flux_wrapper.Subscription(node, Image, "py_outlive", hold, 4, max_borrow=3)
    run_until(node, again, done, publish)
    assert done.is_set(), "three Views could not be kept again"
    publish()
    assert refused == []
    del keeper


def test_a_subscription_of_depth_0_is_refused_over_flux(node):
    # flux has no keep-all; rclpy's system default profile has depth 0, which ROS takes.
    qos = qos_profile_system_default
    assert qos.depth == 0
    if EXPECT_FLUX:
        with pytest.raises(ValueError):
            flux_wrapper.Subscription(node, Image, "py_depth0", lambda v: None, qos)
    else:
        sub = flux_wrapper.Subscription(node, Image, "py_depth0", lambda v: None, qos)
        assert not sub.uses_flux


@needs_cuda
@pytest.mark.skipif(not EXPECT_FLUX, reason="flux path only")
def test_a_cuda_publisher_with_no_more_slots_than_max_borrow_is_refused(node):
    # As C++'s ACudaPublisherWithNoMoreSlotsThanMaxBorrowIsRefused: a device="cuda" publisher's
    # frames come on a channel of their own, whose subscription refuses it as well.
    import flux

    pub = flux_wrapper.Publisher(node, Image, "py_few_gpu_slots", 4, slot_count=4, device="cuda")
    assert pub.uses_device
    with pytest.raises(flux.InvalidArgument):
        flux_wrapper.Subscription(node, Image, "py_few_gpu_slots", lambda v: None, 4, max_borrow=4)
    sub = flux_wrapper.Subscription(
        node, Image, "py_few_gpu_slots", lambda v: None, 4, max_borrow=3
    )
    assert sub.uses_flux


def test_a_keep_all_subscription_is_refused_over_flux(node):
    # As C++'s AKeepAllSubscriptionIsRefusedOverFlux: flux has no keep-all, and ROS takes it.
    # rclpy gives KEEP_ALL a depth of 10 where rclcpp gives it 0.
    import flux

    qos = QoSProfile(history=HistoryPolicy.KEEP_ALL)
    assert qos.depth == 10
    if EXPECT_FLUX:
        with pytest.raises(flux.InvalidArgument, match="depth must be >= 1"):
            flux_wrapper.Subscription(node, Image, "py_keep_all", lambda v: None, qos)
    else:
        sub = flux_wrapper.Subscription(node, Image, "py_keep_all", lambda v: None, qos)
        assert not sub.uses_flux


def test_a_transient_local_subscription_gets_the_frames_already_published(node):
    # As C++'s ATransientLocalSubscriptionGetsTheFramesAlreadyPublished, on both paths: made after
    # five publishes, a TRANSIENT_LOCAL subscription of depth 3 gets the last three first, and a
    # VOLATILE one made at the same point gets only frames published after it.
    latched = QoSProfile(depth=3, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    # Over ROS the publisher's history of 3 is what a late subscriber gets; over flux the ring of
    # 8 keeps all five and the subscription's depth picks the last three.
    pub = flux_wrapper.Publisher(node, Image, "py_latched", latched, slot_count=8)
    for sec in range(1, 6):
        assert pub.publish(image(sec))
    late, fresh = [], []
    late_sub = flux_wrapper.Subscription(
        node, Image, "py_latched", lambda v: late.append(v.header.stamp.sec), latched
    )
    fresh_sub = flux_wrapper.Subscription(
        node, Image, "py_latched", lambda v: fresh.append(v.header.stamp.sec), QoSProfile(depth=3)
    )
    ex = flux_wrapper.Executor()
    ex.add(late_sub)
    ex.add(fresh_sub)
    ex.add_node(node)
    s = Spinning(ex)
    eventually(lambda: len(late) >= 3, limit=10)
    replayed = list(late)
    # A frame published once both are matched is the event after which the VOLATILE one has had
    # the chance to get an earlier frame.
    sec = 5
    deadline = time.monotonic() + 10
    while not fresh and time.monotonic() < deadline:
        sec += 1
        assert pub.publish(image(sec))
        time.sleep(0.01)
    ex.cancel()
    assert s.ended()
    assert replayed == [3, 4, 5], f"the TRANSIENT_LOCAL subscription got {replayed} first"
    assert all(t > 5 for t in late[3:]), late
    assert fresh, "the VOLATILE subscription got none of the later frames"
    assert min(fresh) > 5, f"the VOLATILE subscription got {fresh}"


def test_a_held_decoded_view_is_not_written_over(node):
    held, done = [], threading.Event()

    def on_image(v):
        if len(held) < 2:
            held.append(v)
        if len(held) == 2:
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "py_held", on_image, 4, transport="compressed")
    pub = flux_wrapper.Publisher(node, Image, "py_held", 4, compressed="always")
    sec = [0]

    def send():
        sec[0] += 1
        pub.publish(gradient_image("rgb8", sec[0]))

    run_until(node, sub, done, send)
    assert done.is_set()
    assert held[0].header.stamp.sec < held[1].header.stamp.sec
    assert held[0].data.ctypes.data != held[1].data.ctypes.data
    assert jpeg_error(held[0].data, "rgb8", held[0].step) <= 8
    pub.set_compressed("off")


def test_compressed_takes_only_images(node):
    with pytest.raises(ValueError):
        flux_wrapper.Publisher(node, Imu, "py_not_an_image", 1, compressed="always")
    with pytest.raises(ValueError):
        flux_wrapper.Subscription(
            node, Imu, "py_not_an_image", lambda v: None, 1, transport="compressed"
        )
    with pytest.raises(ValueError):
        flux_wrapper.Publisher(node, Image, "py_bad_mode", 1, compressed="sometimes")


def lattice(rows=7):
    """As C++: a 10 x 10 x 10 lattice 0.05 m apart, x y z intensity FLOAT32, intensity the point's
    index, in `rows` padded rows, then a point of NaN x."""
    i = np.arange(1000)
    pts = np.stack(
        [0.05 * (i % 10) + 0.01, 0.05 * (i // 10 % 10) + 0.01, 0.05 * (i // 100) + 0.01, i], axis=1
    ).astype(np.float32)
    pts = np.concatenate([pts, np.array([[np.nan, 0, 0, -1]], np.float32)])
    width = len(pts) // rows
    row_step = width * 16 + 8
    data = np.zeros(row_step * rows, np.uint8)
    for r in range(rows):
        data[r * row_step : r * row_step + width * 16] = (
            pts[r * width : (r + 1) * width].view(np.uint8).ravel()
        )
    fields = [
        PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
        for k, n in enumerate(("x", "y", "z", "intensity"))
    ]
    return PointCloud2(
        header=header(9, "lidar"),
        height=rows,
        width=width,
        fields=fields,
        point_step=16,
        row_step=row_step,
        data=data.tobytes(),
        is_dense=False,
    )


@pytest.mark.parametrize("method,want", [("voxel", 125), ("stride", 100)])
def test_decimated_publishes_fewer_points_on_its_own_topic(node, method, want):
    got, done = [], threading.Event()

    def on_cloud(v):
        if not done.is_set():
            got.append(v.to_msg())
            done.set()

    topic = f"py_{method}_cloud"
    sub = flux_wrapper.Subscription(node, PointCloud2, topic + "/decimated", on_cloud, 4)
    pub = flux_wrapper.Publisher(
        node, PointCloud2, topic, 4, decimated="always", decimation=method, voxel_size=0.1
    )
    m = lattice()
    run_until(node, sub, done, lambda: pub.publish(m))
    assert got
    out = got[0]
    assert (out.width, out.height, out.point_step, out.row_step) == (want, 1, 16, want * 16)
    assert out.is_dense
    assert [f.name for f in out.fields] == ["x", "y", "z", "intensity"]
    assert (out.header.stamp.sec, out.header.frame_id) == (9, "lidar")
    idx = np.frombuffer(bytes(out.data), np.float32).reshape(-1, 4)[:, 3].astype(int)
    if method == "stride":
        assert list(idx) == list(range(0, 1000, 10))
    else:
        assert all(k % 2 == 0 and k // 10 % 2 == 0 and k // 100 % 2 == 0 for k in idx)
    assert pub.decimator.decimated > 0
    pub.set_decimated("off")
    assert pub.decimator is None


def test_on_demand_decimates_only_while_the_decimated_topic_has_a_subscriber(node):
    pub = flux_wrapper.Publisher(node, PointCloud2, "py_dec_on_demand", 4)
    decimator = flux_wrapper.CloudDecimator(node, "py_dec_on_demand", mode="on_demand")
    m = lattice(1)
    never, sent = threading.Event(), [0]

    def send():
        pub.publish(m)
        sent[0] += 1
        if sent[0] >= 30:
            never.set()

    run_until(node, None, never, send)
    assert decimator.decimated == 0
    assert not decimator.decimating
    done = threading.Event()
    sub = flux_wrapper.Subscription(
        node,
        PointCloud2,
        "py_dec_on_demand/decimated",
        lambda v: v.width == 125 and done.set(),
        4,
    )
    run_until(node, sub, done, lambda: pub.publish(m))
    assert done.is_set()
    decimator.close()


def test_decimated_refuses_an_offset_that_wraps(node):
    """As C++: an offset whose end wraps past 32 bits is outside the point."""
    pub = flux_wrapper.Publisher(node, PointCloud2, "py_wrapped_offset", 4, decimated="always")
    offsets, done = [], threading.Event()

    def on_cloud(v):
        offsets.append(v.fields[2].offset)
        if len(offsets) >= 10:
            done.set()

    sub = flux_wrapper.Subscription(node, PointCloud2, "py_wrapped_offset/decimated", on_cloud, 4)
    clouds = [lattice(1), lattice(1)]
    clouds[0].fields[2].offset = 2**32 - 4

    def send():
        pub.publish(clouds[0])
        clouds.reverse()

    run_until(node, sub, done, send)
    assert len(offsets) >= 10
    assert set(offsets) == {8}


def test_decimated_takes_only_point_clouds(node):
    with pytest.raises(ValueError):
        flux_wrapper.Publisher(node, Image, "py_not_a_cloud", 1, decimated="always")
    with pytest.raises(ValueError):
        flux_wrapper.Publisher(
            node, PointCloud2, "py_bad_voxel", 1, decimated="always", voxel_size=0
        )
    with pytest.raises(ValueError):
        flux_wrapper.Publisher(node, PointCloud2, "py_bad_method", 1, decimation="random")


def _has_nvjpeg():
    lib = flux_wrapper._jpeg()
    d = lib.flux_wrapper_jpeg_gpu_decoder_new()
    if d:
        lib.flux_wrapper_jpeg_gpu_decoder_free(d)
    return bool(d)


@pytest.mark.skipif(not _has_nvjpeg(), reason="no nvJPEG")
def test_a_gpu_decoding_subscription_gives_the_image(node):
    for enc in ("bgr8", "rgba8"):
        got, done = [], threading.Event()

        def on_image(v, got=got, done=done):
            if not done.is_set():
                got.append((v.encoding, v.step, bytes(v.data)))
                done.set()

        topic = f"py_gpu_decoded_{enc}"
        sub = flux_wrapper.Subscription(
            node, Image, topic, on_image, 4, transport="compressed", jpeg_backend="gpu"
        )
        assert sub.decodes_on_gpu
        pub = flux_wrapper.Publisher(node, Image, topic, 4, compressed="always", jpeg_backend="cpu")
        m = gradient_image(enc)
        run_until(node, sub, done, lambda pub=pub, m=m: pub.publish(m))
        assert got, enc
        encoding, step, data = got[0]
        assert encoding == enc
        assert jpeg_error(data, enc, step) <= 8, enc
        assert sub.rejected == 0
        pub.set_compressed("off")


def test_a_message_filters_input_takes_the_subscription_options(node):
    """As C++'s AMessageFiltersInputTakesTheSubscriptionOptions: a message_filters input takes
    max_borrow, transport and jpeg_backend as flux_wrapper.Subscription does, max_borrow raised
    to queue_size + 1."""
    from flux_wrapper.message_filters import Subscriber

    with pytest.raises(ValueError):
        Subscriber(node, PointCloud2, "py_mf_cloud", 2, 4, transport="compressed")
    decoded = Subscriber(
        node, Image, "py_mf_decoded", 2, 4, transport="compressed", jpeg_backend="cpu"
    )
    assert not decoded.subscription.decodes_on_gpu
    got, done = [], threading.Event()

    def on_image(m):
        if not done.is_set():
            got.append(m.view.encoding)
            done.set()

    decoded.registerCallback(on_image)
    pub = flux_wrapper.Publisher(
        node, Image, "py_mf_decoded", 4, compressed="always", jpeg_backend="cpu"
    )
    m = gradient_image("rgb8")
    run_until(node, decoded, done, lambda: pub.publish(m))
    assert got == ["rgb8"]
    assert decoded.forwarded >= 1
    pub.set_compressed("off")
    if EXPECT_FLUX:
        import flux

        slots = flux_wrapper.Publisher(node, Image, "py_mf_slots", 4, slot_count=5)
        assert slots.uses_flux
        with pytest.raises(flux.InvalidArgument):
            Subscriber(node, Image, "py_mf_slots", 2, 4, max_borrow=5)
        with pytest.raises(flux.InvalidArgument):
            Subscriber(node, Image, "py_mf_slots", 5, 4, max_borrow=1)
        assert Subscriber(node, Image, "py_mf_slots", 2, 4, max_borrow=4).subscription.uses_flux


def test_a_compressor_works_on_a_node_nobody_spins(node):
    """A publishing loop that never spins its node still gets <topic>/compressed: the compressor
    takes the images on a thread, and on the ROS path a node, of its own."""
    viewer = Node("viewer", namespace=node.get_namespace(), context=node.context)
    got, done = [], threading.Event()

    def on_image(v):
        if not done.is_set():
            got.append(v.encoding)
            done.set()

    sub = flux_wrapper.Subscription(viewer, Image, "py_unspun", on_image, 4, transport="compressed")
    pub = flux_wrapper.Publisher(node, Image, "py_unspun", 4, compressed="always")
    m = gradient_image("rgb8")
    run_until(viewer, sub, done, lambda: pub.publish(m))
    assert got == ["rgb8"]
    pub.set_compressed("off")
    viewer.destroy_node()


@needs_cuda
@pytest.mark.skipif(EXPECT_FLUX, reason="ROS path only")
def test_a_ros_path_cuda_subscription_skips_messages_while_its_buffers_are_held(node, monkeypatch):
    """As C++'s: max_borrow device buffers, one a View alive; a message that finds them all held
    is skipped and logged once, and the next one after the View went comes on the device."""
    logs = _Errors(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    kept, seen, done = [], [], threading.Event()

    def on_image(v):
        seen.append(v.header.stamp.sec)
        if v.header.stamp.sec == 1 and len(seen) == 1:
            kept.append(v)
        elif v.header.stamp.sec == 9:
            after.append((v.on_device, from_view(v)))
            done.set()

    after = []
    sub = flux_wrapper.Subscription(node, Image, "held", on_image, 4, device="cuda", max_borrow=1)
    pub = flux_wrapper.Publisher(node, Image, "held", 4)
    assert sub.uses_device
    while_held, later = [], [0]

    def publish_once():
        if not seen:
            pub.publish(image(1))
        elif later[0] < 20:
            later[0] += 1
            pub.publish(image(2))
        elif kept:
            while_held.extend([list(seen), from_view(kept[0])])
            kept.clear()
            gc.collect()
        else:
            pub.publish(image(9))

    run_until(node, sub, done, publish_once)
    assert done.is_set()
    assert while_held == [[1], bytes(image(1).data)]
    assert after[0] == (True, bytes(image(9).data))
    skipped = [line for line in logs.lines if "held: device" in line and "skipped" in line]
    assert len(skipped) == 1, logs.lines


@pytest.mark.skipif(EXPECT_FLUX, reason="ROS path only")
def test_a_ros_path_without_cuda_python_is_cpu_and_says_so_once_a_topic(node, monkeypatch):
    logs = _Warnings(node.get_logger())
    monkeypatch.setattr(node, "get_logger", lambda: logs)
    monkeypatch.setattr(flux_wrapper, "_RUNTIME", [None])
    pub = flux_wrapper.Publisher(node, Image, "no_bindings", 4, device="cuda")
    sub = flux_wrapper.Subscription(
        node, Image, "no_bindings_sub", lambda v: None, 4, device="cuda"
    )
    assert not pub.uses_device and not sub.uses_device
    for topic in ("no_bindings:", "no_bindings_sub:"):
        lines = [line for line in logs.lines if line.startswith(topic)]
        assert len(lines) == 1 and "cuda.bindings" in lines[0], logs.lines
    loan = pub.loan()
    loan.alloc_buffer(4)[:] = 7
    assert pub.publish(loan)


@needs_cuda
@pytest.mark.skipif(EXPECT_FLUX, reason="ROS path only")
def test_a_ros_path_cuda_loan_takes_host_bytes_and_alloc_data_after_a_buffer(node):
    """copy_from() as flux.Loan's, and as in C++ an alloc_data() after alloc_buffer() is what
    goes out."""
    got, done = [], threading.Event()

    def on_image(v):
        got.append(bytes(v.data))
        if len({*got}) == 2:
            done.set()

    sub = flux_wrapper.Subscription(node, Image, "host_bytes", on_image, 4)
    pub = flux_wrapper.Publisher(node, Image, "host_bytes", 4, device="cuda")

    def publish_once():
        loan = pub.loan()
        buf = loan.alloc_buffer(4)
        assert buf.on_device and buf.nbytes == 4 and len(buf) == 4
        assert buf.copy_from(np.array([1, 2, 3, 4], np.uint8))
        assert not buf.copy_from(np.zeros(5, np.uint8))
        assert pub.publish(loan)
        loan = pub.loan()
        loan.alloc_buffer(4)
        loan.alloc_data(2)[:] = 9
        assert pub.publish(loan)

    run_until(node, sub, done, publish_once)
    assert {*got} == {bytes([1, 2, 3, 4]), bytes([9, 9])}


@needs_cuda
@pytest.mark.skipif(EXPECT_FLUX, reason="ROS path only")
def test_a_ros_path_cuda_buffer_is_refused_once_a_larger_one_moved_it(node):
    """A larger alloc_buffer() of the same loan frees the address an earlier one gave, which then
    refuses instead of reaching freed memory. Another loan's buffer stays."""
    pub = flux_wrapper.Publisher(node, Image, "moved", 4, device="cuda")
    loan, other = pub.loan(), pub.loan()
    small = loan.alloc_buffer(16)
    kept = other.alloc_buffer(16)
    assert small.valid and small.copy_from(bytes(16))
    again = loan.alloc_buffer(8)
    assert small.valid and again.valid, "no larger: the buffer stays"
    large = loan.alloc_buffer(8 << 20)
    assert large.valid and not small.valid and not again.valid
    assert kept.valid and kept.copy_from(bytes(16))
    assert not small.copy_from(bytes(16))
    with pytest.raises(RuntimeError, match="moved"):
        small.__cuda_array_interface__
    assert pub.publish(loan) and pub.publish(other)


_COLLECTED_IN_UPLOAD = """
import gc
import numpy as np
import flux_wrapper


class Fake:
    stream = 0
    generation = 0

    def upload(self, host):
        return 1


pool = flux_wrapper._StagingPool([Fake(), Fake()])
host = np.zeros(4, np.uint8)
gc.set_threshold(1)
for _ in range(2000):
    cycle = [pool.upload(host)]
    cycle.append(cycle)
print("done")
"""


def test_a_lease_let_go_by_the_collector_inside_an_upload_does_not_hang():
    """A View left in a reference cycle is finalized by the collector, which may run on the thread
    that is in upload() with the pool's lock. In a child: a hang is its timeout."""
    out = subprocess.run(
        [sys.executable, "-c", _COLLECTED_IN_UPLOAD], capture_output=True, text=True, timeout=30
    )
    assert out.stdout.strip() == "done", out.stderr
