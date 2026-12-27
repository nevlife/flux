"""The bridge executable against real flux publishers and rclpy subscribers."""

import argparse
import ctypes
import gc
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage
from sensor_msgs.msg import Imu
from sensor_msgs_flux import image, imu, imu_ros

import flux
from flux import _flux
from flux_bridge.activate import add_arguments, find_channel, run_with_bridge

SMALL = {"slot_size": 4096, "slot_count": 4}
SMALL_GPU = {"slot_size": 8192, "slot_count": 4}
BRIDGE = os.path.join(get_package_prefix("flux_bridge"), "lib", "flux_bridge", "bridge")
BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
# rclpy's default for a subscription: reliable, volatile.
RELIABLE = QoSProfile(depth=10)
# The DDS rmws do not connect a reliable subscriber to a best-effort publisher; rmw_zenoh does,
# whatever the reliability of either.
MATCHES_RELIABILITY = rclpy.get_rmw_implementation_identifier() != "rmw_zenoh_cpp"


def device_fill(span, value, nbytes, stream):
    """Fills `nbytes` of the device memory `span` names with `value`, on `stream`, without torch."""
    cuda = ctypes.CDLL("libcuda.so.1")
    ctx = ctypes.c_void_p()
    assert cuda.cuInit(0) == 0
    assert cuda.cuDevicePrimaryCtxRetain(ctypes.byref(ctx), 0) == 0
    assert cuda.cuCtxPushCurrent_v2(ctx) == 0
    ptr = span.__cuda_array_interface__["data"][0]
    rc = cuda.cuMemsetD8Async(
        ctypes.c_uint64(ptr),
        ctypes.c_ubyte(value),
        ctypes.c_size_t(nbytes),
        ctypes.c_void_p(stream),
    )
    cuda.cuCtxPopCurrent_v2(ctypes.byref(ctypes.c_void_p()))
    assert rc == 0, rc


def publish_device_image(pub, value, n):
    """An Image whose `n` bytes of data are in the GPU arena, all `value`."""
    from sensor_msgs_flux.image import Image

    loan = pub.loan(dtype="uint8")
    b = Image.Builder(loan.array, loan)
    b.height, b.width, b.encoding, b.step = 1, n, "mono8", n
    device_fill(b.alloc_device__data(n), value, n, loan.stream)
    assert b.commit__() == flux.Published.OK


NO_GPU = flux.probe().route == flux.Route.NONE


def topic(name):
    return f"/b{os.getpid()}_{name}"


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = rclpy.create_node("flux_bridge_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def start_bridge(tmp_path):
    started = []

    def start(poll="0.05", extra=()):
        log = open(tmp_path / f"bridge{len(started)}.log", "w+")
        args = [BRIDGE, "--poll", poll, *extra]
        p = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        started.append((p, log))
        return p, log

    yield start
    for p, log in started:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            p.wait(timeout=10)
        log.close()


@pytest.fixture
def bridge(start_bridge):
    return start_bridge()


def output(log):
    log.flush()
    log.seek(0)
    return log.read()


def eventually(done, limit=10.0, each=None):
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        if each is not None:
            each()
        time.sleep(0.01)
    return done()


# Holds the one subscriber place of a publisher made with max_subscribers=1.
HOLD = (
    "import sys\n"
    "from flux import _flux as f\n"
    "s = f._Subscription(sys.argv[1], sys.argv[2], '', int(sys.argv[3]), f.QoS(), f.MemoryPolicy.DEFAULT)\n"
    "print('ready', flush=True)\n"
    "sys.stdin.read()\n"
)


def hold_the_only_place(pub, fingerprint=0):
    args = [sys.executable, "-c", HOLD, pub.signpost_name, pub.topic_name, str(fingerprint)]
    p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    assert "ready\n" in iter(p.stdout.readline, "")  # the middleware may log to stdout first
    return p


# A channel whose publisher is gone is still enumerated. Returning it made `ros2 topic hz_flux`
# wait on a relay that never starts.
def test_find_channel_takes_only_a_live_exact_key(node):
    pub = flux.Publisher(node, topic("gone"), **SMALL)
    assert find_channel(pub.topic_name).key == pub.topic_name
    assert find_channel(pub.topic_name + "x") is None
    del pub
    gc.collect()
    assert find_channel(topic("gone")) is None


# The bridge relays the typed one of two channels under one name; echo_flux must ask for it.
def test_find_channel_prefers_the_channel_the_bridge_relays(node):
    raw = flux.Publisher(node, topic("twins"), **SMALL)
    typed = flux.Publisher(node, topic("twins"), fingerprint=imu.FINGERPRINT__, **SMALL)
    assert find_channel(typed.topic_name).fingerprint == imu.FINGERPRINT__
    del typed
    gc.collect()
    assert find_channel(raw.topic_name).fingerprint == flux.NO_SCHEMA


def test_a_fingerprint_names_its_installed_message_type():
    assert flux.ros_type_of(imu.FINGERPRINT__) == "sensor_msgs/msg/Imu"
    assert flux.ros_type_of(0xB21D6E) is None


def test_a_watched_channel_is_relayed_and_a_bad_frame_is_skipped(node, bridge):
    proc, log = bridge
    pub = flux.Publisher(node, topic("imu"), fingerprint=imu.FINGERPRINT__, **SMALL)
    got = []
    sub = node.create_subscription(Imu, pub.topic_name, got.append, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying as sensor_msgs/msg/Imu" in output(log))
    assert eventually(lambda: node.count_publishers(pub.topic_name) > 0)

    def send(z):
        m = Imu()
        m.header.frame_id = "imu"
        m.linear_acceleration.z = z
        b = imu.build__(pub)
        imu_ros.msg_to_frame(m, b)
        b.commit__()
        rclpy.spin_once(node, timeout_sec=0.01)

    def relayed(z):
        return eventually(lambda: z in {m.linear_acceleration.z for m in got}, each=lambda: send(z))

    assert relayed(9.8) and relayed(1.5)
    assert got[0].header.frame_id == "imu"

    # Last, so nothing overwrites it in the relay's depth-1 queue, and kept up for longer than the
    # relay's 200 ms take wait. A frame cut short of its own descriptors is a wrong message, not
    # the end of the channel.
    pub.publish(np.zeros(8, dtype=np.uint8))
    time.sleep(0.3)
    node.destroy_subscription(sub)
    assert eventually(lambda: f"{pub.topic_name}: stopped after" in output(log))
    stopped = next(l for l in output(log).splitlines() if f"{pub.topic_name}: stopped" in l)
    assert stopped.endswith(" 1 unreadable"), stopped
    proc.send_signal(signal.SIGINT)
    assert proc.wait(timeout=10) == 0


def send_image(node, pub, value, n=8192):
    """An Image of `n` bytes all `value`: past a 4096-byte slot, so its data is in the arena."""
    b = image.build__(pub)
    b.height, b.width, b.encoding, b.step = 1, n, "mono8", n
    b.alloc__data(n)[:] = value
    assert b.commit__() == flux.Published.OK
    rclpy.spin_once(node, timeout_sec=0.01)


def images(node, pub, got, value):
    return eventually(
        lambda: any(m.width == 8192 and m.data[-1] == value for m in got),
        each=lambda: send_image(node, pub, value),
    )


def test_a_frame_with_fields_in_the_arena_is_relayed_whole(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("arena"), fingerprint=image.FINGERPRINT__, **SMALL)
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying as sensor_msgs/msg/Image" in output(log))
    assert images(node, pub, got, 7) and images(node, pub, got, 9)
    assert all(len(m.data) == 8192 for m in got)
    node.destroy_subscription(sub)


def test_a_mirror_sends_a_frame_with_fields_in_the_arena_whole(node):
    pub = flux.Publisher(
        node, topic("arena_mirror"), fingerprint=image.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert images(node, pub, got, 3) and images(node, pub, got, 4)
    assert all(len(m.data) == 8192 for m in got)
    node.destroy_subscription(sub)


def device_images(node, pub, got, value):
    def send():
        publish_device_image(pub, value, 8192)
        rclpy.spin_once(node, timeout_sec=0.01)

    return eventually(lambda: any(m.width == 8192 and m.data[-1] == value for m in got), each=send)


@pytest.mark.skipif(NO_GPU, reason="needs a CUDA device")
def test_a_frame_with_fields_in_the_gpu_arena_is_relayed_whole(node, bridge):
    _, log = bridge
    pub = flux.Publisher(
        node, topic("gpu_arena"), fingerprint=image.FINGERPRINT__, device="cuda", **SMALL
    )
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying as sensor_msgs/msg/Image" in output(log))
    assert device_images(node, pub, got, 7) and device_images(node, pub, got, 9)
    assert all(len(m.data) == 8192 and m.data[0] == m.data[-1] for m in got)
    node.destroy_subscription(sub)


@pytest.mark.skipif(NO_GPU, reason="needs a CUDA device")
def test_a_mirror_sends_a_frame_with_fields_in_the_gpu_arena_whole(node):
    pub = flux.Publisher(
        node,
        topic("gpu_arena_mirror"),
        fingerprint=image.FINGERPRINT__,
        device="cuda",
        mirror_to_ros=True,
        **SMALL,
    )
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert device_images(node, pub, got, 3) and device_images(node, pub, got, 4)
    assert all(len(m.data) == 8192 and m.data[0] == m.data[-1] for m in got)
    node.destroy_subscription(sub)


# flux_wrapper's Device::Cuda Image channel: the payload is the data field in GPU memory, the aux
# an Image frame with data empty.
GPU_IMAGE = {"fingerprint": flux.gpu_fingerprint(image.FINGERPRINT__), "aux_size": 4096}


def gpu_channel_images(node, pub, got, value, n=8192):
    def send():
        loan = pub.loan((n,), "u1")
        if loan is not None:
            device_fill(loan, value, n, loan.stream)
            buf = np.zeros(4096, np.uint8)
            b = image.Builder(buf)
            b.height, b.width, b.encoding, b.step = 1, n, "mono8", n
            b.header__frame_id = "gpu"
            loan.aux[: b.size__] = buf[: b.size__]
            loan.aux_len = b.size__
            assert loan.commit() == flux.Published.OK
        rclpy.spin_once(node, timeout_sec=0.01)

    return eventually(lambda: any(m.width == n and m.data[-1] == value for m in got), each=send)


@pytest.mark.skipif(NO_GPU, reason="needs a CUDA device")
def test_a_gpu_memory_channel_is_relayed_as_its_type(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("gpu_channel"), device="cuda", **GPU_IMAGE, **SMALL_GPU)
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying as sensor_msgs/msg/Image" in output(log))
    assert gpu_channel_images(node, pub, got, 7) and gpu_channel_images(node, pub, got, 9)
    assert all(len(m.data) == 8192 and m.header.frame_id == "gpu" for m in got)
    node.destroy_subscription(sub)


@pytest.mark.skipif(NO_GPU, reason="needs a CUDA device")
def test_a_mirror_sends_a_gpu_memory_channel_as_its_type(node):
    pub = flux.Publisher(
        node,
        topic("gpu_channel_mirror"),
        device="cuda",
        mirror_to_ros=True,
        **GPU_IMAGE,
        **SMALL_GPU,
    )
    got = []
    sub = node.create_subscription(RosImage, pub.topic_name, got.append, BEST_EFFORT)
    assert gpu_channel_images(node, pub, got, 3) and gpu_channel_images(node, pub, got, 4)
    assert all(len(m.data) == 8192 and m.header.frame_id == "gpu" for m in got)
    node.destroy_subscription(sub)


def test_a_channel_back_under_another_type_within_one_poll_is_relayed_as_that(node, start_bridge):
    _, log = start_bridge(poll="1")
    name = topic("swap")
    pub = flux.Publisher(node, name, fingerprint=imu.FINGERPRINT__, **SMALL)
    sub = node.create_subscription(Imu, name, lambda _m: None, BEST_EFFORT)
    assert eventually(lambda: f"{name}: relaying as sensor_msgs/msg/Imu" in output(log))
    del pub
    gc.collect()
    pub = flux.Publisher(node, name, fingerprint=image.FINGERPRINT__, **SMALL)
    assert eventually(lambda: f"{name}: relaying as sensor_msgs/msg/Image" in output(log))
    node.destroy_subscription(sub)
    del pub


# A key from another process need not be a ROS name, and rclcpp throws on one that is not.
def test_a_key_that_is_not_a_ros_name_is_skipped_not_fatal(node, bridge):
    proc, log = bridge
    key = f"/b{os.getpid()} bad \x1b[31m"
    # signpost_name refuses such a key, so the peer names the object as the flattening would.
    signpost = _flux.signpost_name(re.sub(r"[^A-Za-z0-9_/]", "/", key), image.FINGERPRINT__)
    peer = _flux._Publisher(
        signpost, key, "", image.FINGERPRINT__, 4096, 4, _flux.MemoryPolicy.DEFAULT
    )
    assert eventually(lambda: "key is not a ROS topic name" in output(log))
    time.sleep(0.3)
    assert proc.poll() is None
    assert "\x1b" not in output(log)
    del peer
    proc.send_signal(signal.SIGINT)
    assert proc.wait(timeout=10) == 0


# A channel that refuses the bridge's subscription is left out until its publisher restarts; the
# others go on relaying.
def test_a_channel_that_refuses_the_relay_is_left_out_until_it_restarts(node, bridge):
    proc, log = bridge
    full = flux.Publisher(
        node, topic("full"), fingerprint=imu.FINGERPRINT__, max_subscribers=1, **SMALL
    )
    holder = hold_the_only_place(full, imu.FINGERPRINT__)
    ok = flux.Publisher(node, topic("ok"), fingerprint=imu.FINGERPRINT__, **SMALL)
    subs = [
        node.create_subscription(Imu, p.topic_name, lambda m: None, BEST_EFFORT) for p in (full, ok)
    ]
    assert eventually(lambda: f"{full.topic_name}: not relayed" in output(log))
    assert eventually(lambda: f"{ok.topic_name}: relaying as" in output(log))
    time.sleep(0.3)
    assert proc.poll() is None
    assert output(log).count(f"{full.topic_name}: not relayed") == 1
    del full
    gc.collect()
    full = flux.Publisher(
        node, topic("full"), fingerprint=imu.FINGERPRINT__, max_subscribers=2, **SMALL
    )
    assert eventually(lambda: f"{full.topic_name}: relaying as" in output(log))
    for s in subs:
        node.destroy_subscription(s)
    holder.stdin.close()
    holder.wait()


def test_a_channel_nobody_watches_is_not_relayed(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("idle"), fingerprint=imu.FINGERPRINT__, **SMALL)
    time.sleep(0.5)
    assert pub.topic_name not in output(log)
    assert node.count_publishers(pub.topic_name) == 0


def test_a_channel_of_no_installed_type_is_reported_once(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("unknown"), fingerprint=0xB21D6E, **SMALL)
    assert eventually(lambda: f"{pub.topic_name}: no installed message type" in output(log))
    time.sleep(0.3)
    assert output(log).count(f"{pub.topic_name}: no installed message type") == 1


def test_echo_and_hz_resolve_a_relative_name_as_the_stock_verbs_do(node, bridge):
    pub = flux.Publisher(node, topic("rel"), fingerprint=imu.FINGERPRINT__, **SMALL)
    args = argparse.Namespace(bridge_timeout=10.0)
    assert run_with_bridge(args, pub.topic_name.lstrip("/"), lambda _a: 0) == 0


@pytest.mark.parametrize("value", ["nan", "inf", "-1", "abc"])
def test_a_bridge_timeout_that_is_no_wait_is_refused(value):
    parser = argparse.ArgumentParser()
    add_arguments(parser)
    with pytest.raises(SystemExit):
        parser.parse_args(["--bridge-timeout", value])


def send_imu(node, pub, z):
    m = Imu()
    m.header.frame_id = "imu"
    m.linear_acceleration.z = z
    b = imu.build__(pub)
    imu_ros.msg_to_frame(m, b)
    b.commit__()
    rclpy.spin_once(node, timeout_sec=0.01)


def mirrored(node, pub, got, z):
    return eventually(
        lambda: z in {m.linear_acceleration.z for m in got}, each=lambda: send_imu(node, pub, z)
    )


def test_a_mirrored_publisher_reaches_a_ros_subscriber_without_the_bridge(node):
    pub = flux.Publisher(
        node, topic("mirror"), fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    assert node.count_publishers(pub.topic_name) == 1
    got = []
    sub = node.create_subscription(Imu, pub.topic_name, got.append, BEST_EFFORT)
    assert mirrored(node, pub, got, 9.8) and mirrored(node, pub, got, 1.5)
    assert got[0].header.frame_id == "imu"
    node.destroy_subscription(sub)


def test_the_bridge_leaves_a_mirrored_topic_alone(node, bridge):
    _, log = bridge
    pub = flux.Publisher(
        node, topic("mirror_br"), fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    got = []
    sub = node.create_subscription(Imu, pub.topic_name, got.append, BEST_EFFORT)
    assert mirrored(node, pub, got, 2.5)
    time.sleep(0.3)
    assert f"{pub.topic_name}: relaying" not in output(log)
    assert node.count_publishers(pub.topic_name) == 1
    node.destroy_subscription(sub)


# The only subscriber place stays free while no ROS 2 subscriber wants the mirror.
def test_an_unwatched_mirror_holds_no_reader(node):
    pub = flux.Publisher(
        node,
        topic("mirror_idle"),
        fingerprint=imu.FINGERPRINT__,
        mirror_to_ros=True,
        max_subscribers=1,
        **SMALL,
    )
    time.sleep(0.3)
    hold = hold_the_only_place(pub, imu.FINGERPRINT__)
    hold.stdin.close()
    assert hold.wait(timeout=10) == 0


def test_dropping_a_mirrored_publisher_stops_its_thread(node):
    pub = flux.Publisher(
        node, topic("mirror_drop"), fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    name = f"flux mirror {pub.topic_name}"
    assert any(t.name == name for t in threading.enumerate())
    del pub
    gc.collect()
    assert eventually(lambda: all(t.name != name for t in threading.enumerate()), limit=2.0)


def test_a_keep_all_mirror_keeps_ten_frames(node, monkeypatch):
    """As C++'s MirrorDepth.AKeepAllMirrorKeepsTenFrames: the frames a mirror keeps waiting for a
    conversion are 10, ROS 2's default depth, for KEEP_ALL whatever its depth."""
    made = []
    real = flux._Mirror

    def kept(*args):
        made.append(real(*args))
        return made[-1]

    monkeypatch.setattr(flux, "_Mirror", kept)
    pubs = [
        flux.Publisher(
            node,
            topic(f"mirror_depth{i}"),
            fingerprint=imu.FINGERPRINT__,
            mirror_to_ros=True,
            mirror_qos=qos,
            **SMALL,
        )
        for i, qos in enumerate(
            [
                QoSProfile(history=HistoryPolicy.KEEP_ALL),
                QoSProfile(history=HistoryPolicy.KEEP_ALL, depth=3),
                QoSProfile(depth=3),
            ]
        )
    ]
    assert [m.relay.depth for m in made] == [10, 10, 3]
    del pubs


def test_an_untyped_publisher_has_no_mirror(node):
    with pytest.raises(flux.Error):
        flux.Publisher(node, topic("mirror_raw"), mirror_to_ros=True, **SMALL)


# A generated type registers itself, so its CUDA publisher keeps host slots, which a mirror reads.
@pytest.mark.skipif(flux.probe().route == flux.Route.NONE, reason="needs a GPU route")
def test_a_cuda_publisher_of_a_generated_type_mirrors_its_host_slots(node):
    pub = flux.Publisher(
        node,
        topic("mirror_cuda"),
        fingerprint=imu.FINGERPRINT__,
        device="cuda",
        mirror_to_ros=True,
        **SMALL,
    )
    assert not pub.device_backed


def test_a_mirror_serves_ros_subscribers_that_come_and_go(node):
    pub = flux.Publisher(
        node, topic("mirror_churn"), fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    for i in range(5):
        got = []
        sub = node.create_subscription(Imu, pub.topic_name, got.append, BEST_EFFORT)
        assert mirrored(node, pub, got, float(i))
        node.destroy_subscription(sub)
        # Long enough for the mirror to see no subscriber and let its flux reader go.
        time.sleep(0.3)


# A ROS 2 publisher that turns up while a relay runs ends the relay: two would deliver twice.
def test_a_relay_stops_once_another_ros_publisher_appears(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("late_pub"), fingerprint=imu.FINGERPRINT__, **SMALL)
    sub = node.create_subscription(Imu, pub.topic_name, lambda _m: None, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    other = node.create_publisher(Imu, pub.topic_name, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: stopped after" in output(log))
    node.destroy_publisher(other)
    node.destroy_subscription(sub)


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


# A relay told to be best-effort reaches a reliable subscriber only on an rmw that does not match
# reliability: DDS does not connect the two, rmw_zenoh does.
def test_a_best_effort_relay_reaches_a_reliable_subscriber_only_on_rmw_zenoh(node, start_bridge):
    _, log = start_bridge(extra=("--qos-reliability", "best_effort"))
    pub = flux.Publisher(node, topic("qos_default"), fingerprint=imu.FINGERPRINT__, **SMALL)
    reliable, best_effort = [], []
    subs = [
        node.create_subscription(Imu, pub.topic_name, reliable.append, RELIABLE),
        node.create_subscription(Imu, pub.topic_name, best_effort.append, BEST_EFFORT),
    ]
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    assert mirrored(node, pub, best_effort, 1.0) and mirrored(node, pub, best_effort, 2.0)
    for z in range(3, 13):
        send_imu(node, pub, float(z))
    spin_for(node, 0.5)
    assert len(best_effort) >= 3
    if MATCHES_RELIABILITY:
        assert reliable == []
    else:
        assert mirrored(node, pub, reliable, 13.0)
    for s in subs:
        node.destroy_subscription(s)


def test_a_reliable_relay_reaches_a_reliable_subscriber(node, start_bridge):
    _, log = start_bridge(extra=("--qos-reliability", "reliable"))
    pub = flux.Publisher(node, topic("qos_reliable"), fingerprint=imu.FINGERPRINT__, **SMALL)
    reliable, best_effort = [], []
    subs = [
        node.create_subscription(Imu, pub.topic_name, reliable.append, RELIABLE),
        node.create_subscription(Imu, pub.topic_name, best_effort.append, BEST_EFFORT),
    ]
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    assert mirrored(node, pub, reliable, 1.0) and mirrored(node, pub, reliable, 2.0)
    assert mirrored(node, pub, best_effort, 3.0)
    for s in subs:
        node.destroy_subscription(s)


# The relay's DDS history holds the last --qos-depth messages it relayed, and a transient_local
# subscriber that joins later gets those.
def test_a_transient_local_relay_gives_a_late_subscriber_its_last_depth_messages(
    node, start_bridge
):
    qos = ("--qos-reliability=reliable", "--qos-durability", "transient_local", "--qos-depth=3")
    _, log = start_bridge(extra=qos)
    pub = flux.Publisher(node, topic("qos_latched"), fingerprint=imu.FINGERPRINT__, **SMALL)
    first = []
    sub = node.create_subscription(Imu, pub.topic_name, first.append, RELIABLE)
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    assert mirrored(node, pub, first, 0.0)
    for z in range(1, 6):
        send_imu(node, pub, float(z))
        zs = float(z)
        assert eventually(
            lambda: zs in {m.linear_acceleration.z for m in first},
            each=lambda: rclpy.spin_once(node, timeout_sec=0.01),
        )
    late = []
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    late_sub = node.create_subscription(Imu, pub.topic_name, late.append, latched)
    assert eventually(lambda: len(late) >= 3, each=lambda: rclpy.spin_once(node, timeout_sec=0.01))
    spin_for(node, 0.3)
    assert [m.linear_acceleration.z for m in late] == [3.0, 4.0, 5.0]
    node.destroy_subscription(late_sub)
    node.destroy_subscription(sub)


def latest_zs(got):
    return [m.linear_acceleration.z for m in got]


def sending(node, pub, start, seconds, rate=100):
    """Sends a numbered Imu every 1/rate s for `seconds`, spinning in between; the last number."""
    z = start
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        send_imu(node, pub, float(z))
        spin_for(node, 1.0 / rate)
        z += 1
    return z


# With no options the relay offers what its subscribers ask for, so an ordinary ROS 2 node (reliable,
# the rclcpp and rclpy default) receives as well as a best-effort one.
def test_by_default_a_reliable_and_a_best_effort_subscriber_both_receive(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("qos_auto"), fingerprint=imu.FINGERPRINT__, **SMALL)
    reliable, best_effort = [], []
    subs = [
        node.create_subscription(Imu, pub.topic_name, reliable.append, RELIABLE),
        node.create_subscription(Imu, pub.topic_name, best_effort.append, BEST_EFFORT),
    ]
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    assert mirrored(node, pub, reliable, 1.0) and mirrored(node, pub, best_effort, 2.0)
    for s in subs:
        node.destroy_subscription(s)


# A relay that started best-effort is made anew as reliable once a reliable subscriber turns up,
# and is not made best-effort again when that subscriber leaves while another stays.
def test_a_relay_becomes_reliable_when_a_reliable_subscriber_appears(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("qos_upgrade"), fingerprint=imu.FINGERPRINT__, **SMALL)
    best_effort = []
    be_sub = node.create_subscription(Imu, pub.topic_name, best_effort.append, BEST_EFFORT)
    assert eventually(lambda: f"{pub.topic_name}: relaying as sensor_msgs/msg/Imu" in output(log))
    assert mirrored(node, pub, best_effort, 0.0)
    assert "best_effort" in output(log)
    reliable = []
    rel_sub = node.create_subscription(Imu, pub.topic_name, reliable.append, RELIABLE)
    z = sending(node, pub, 1000, 0.2)
    assert eventually(lambda: f"{pub.topic_name}: made anew as reliable" in output(log))
    z = sending(node, pub, z, 1.0)
    assert reliable, "the reliable subscriber got nothing"
    late_be = [v for v in latest_zs(best_effort) if v >= z - 50]
    assert late_be, "the best-effort subscriber stopped receiving"
    node.destroy_subscription(rel_sub)
    sending(node, pub, z, 0.3)
    assert output(log).count(f"{pub.topic_name}: made anew") == 1
    node.destroy_subscription(be_sub)


# A transient_local subscriber makes the relay keep its last --qos-depth messages, and a later
# transient_local subscriber gets those.
def test_a_transient_local_subscriber_makes_the_relay_keep_the_last_depth_messages(
    node, start_bridge
):
    _, log = start_bridge(extra=("--qos-depth", "3"))
    pub = flux.Publisher(node, topic("qos_auto_tl"), fingerprint=imu.FINGERPRINT__, **SMALL)
    first = []
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(Imu, pub.topic_name, first.append, latched)
    assert eventually(lambda: f"{pub.topic_name}: relaying" in output(log))
    assert mirrored(node, pub, first, 0.0)
    for z in range(1, 6):
        send_imu(node, pub, float(z))
        zs = float(z)
        assert eventually(
            lambda: zs in latest_zs(first), each=lambda: rclpy.spin_once(node, timeout_sec=0.01)
        )
    late = []
    late_sub = node.create_subscription(Imu, pub.topic_name, late.append, latched)
    assert eventually(lambda: len(late) >= 3, each=lambda: rclpy.spin_once(node, timeout_sec=0.01))
    spin_for(node, 0.3)
    assert latest_zs(late) == [3.0, 4.0, 5.0]
    node.destroy_subscription(late_sub)
    node.destroy_subscription(sub)


# A frame published once, before any ROS 2 subscriber existed, is still in the flux publisher's
# ring; a transient_local relay starts from it, so subscribers that come later get it.
def test_a_frame_published_before_any_subscriber_reaches_a_later_transient_local_one(node, bridge):
    _, log = bridge
    pub = flux.Publisher(node, topic("qos_once"), fingerprint=imu.FINGERPRINT__, **SMALL)
    m = Imu()
    m.linear_acceleration.z = 42.0
    b = imu.build__(pub)
    imu_ros.msg_to_frame(m, b)
    b.commit__()
    time.sleep(0.3)
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    first, second = [], []
    sub = node.create_subscription(Imu, pub.topic_name, first.append, latched)
    assert eventually(
        lambda: latest_zs(first) == [42.0], each=lambda: rclpy.spin_once(node, timeout_sec=0.01)
    )
    later = node.create_subscription(Imu, pub.topic_name, second.append, latched)
    assert eventually(
        lambda: latest_zs(second) == [42.0], each=lambda: rclpy.spin_once(node, timeout_sec=0.01)
    )
    spin_for(node, 0.3)
    assert latest_zs(first) == [42.0] and latest_zs(second) == [42.0]
    node.destroy_subscription(later)
    node.destroy_subscription(sub)


def offers(node, name):
    """The reliability of each publisher of `name`: two for a moment while one is made again."""
    return [i.qos_profile.reliability for i in node.get_publishers_info_by_topic(name)]


def offered(node, name):
    infos = node.get_publishers_info_by_topic(name)
    assert len(infos) == 1, infos
    return infos[0].qos_profile


# With no mirror_qos the mirror offers what its subscribers ask for, as flux_bridge's relay does.
def test_by_default_a_mirror_reaches_a_reliable_and_a_best_effort_subscriber(node):
    name = topic("mirror_auto")
    reliable, best_effort = [], []
    subs = [
        node.create_subscription(Imu, name, reliable.append, RELIABLE),
        node.create_subscription(Imu, name, best_effort.append, BEST_EFFORT),
    ]
    pub = flux.Publisher(node, name, fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL)
    assert mirrored(node, pub, reliable, 1.0) and mirrored(node, pub, best_effort, 2.0)
    for s in subs:
        node.destroy_subscription(s)


# A mirror made while only a best-effort subscriber exists is made again as reliable once a
# reliable one appears, and stays reliable when that one leaves. It waits for the offer: rmw_zenoh
# hands the reliable subscriber the best-effort mirror's messages before the next look remakes it.
def test_a_reliable_subscriber_makes_the_mirror_reliable(node):
    name = topic("mirror_upgrade")
    best_effort = []
    be_sub = node.create_subscription(Imu, name, best_effort.append, BEST_EFFORT)
    pub = flux.Publisher(node, name, fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL)
    assert mirrored(node, pub, best_effort, 1.0)
    assert offered(node, name).reliability == ReliabilityPolicy.BEST_EFFORT
    reliable = []
    rel_sub = node.create_subscription(Imu, name, reliable.append, RELIABLE)
    assert eventually(
        lambda: offers(node, name) == [ReliabilityPolicy.RELIABLE],
        each=lambda: send_imu(node, pub, 2.0),
    )
    assert mirrored(node, pub, reliable, 2.5)
    node.destroy_subscription(rel_sub)
    assert mirrored(node, pub, best_effort, 3.0)
    spin_for(node, 0.3)
    assert offered(node, name).reliability == ReliabilityPolicy.RELIABLE
    node.destroy_subscription(be_sub)


# A frame published once before any ROS 2 subscriber existed is still in the ring; a
# transient_local mirror starts from it, so subscribers that come later get it.
def test_a_frame_published_before_any_subscriber_reaches_later_transient_local_ones_by_mirror(
    node,
):
    pub = flux.Publisher(
        node, topic("mirror_once"), fingerprint=imu.FINGERPRINT__, mirror_to_ros=True, **SMALL
    )
    m = Imu()
    m.linear_acceleration.z = 42.0
    b = imu.build__(pub)
    imu_ros.msg_to_frame(m, b)
    b.commit__()
    time.sleep(0.3)
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    first, second = [], []
    sub = node.create_subscription(Imu, pub.topic_name, first.append, latched)
    assert eventually(
        lambda: latest_zs(first) == [42.0], each=lambda: rclpy.spin_once(node, timeout_sec=0.01)
    )
    later = node.create_subscription(Imu, pub.topic_name, second.append, latched)
    assert eventually(
        lambda: latest_zs(second) == [42.0], each=lambda: rclpy.spin_once(node, timeout_sec=0.01)
    )
    spin_for(node, 0.3)
    assert latest_zs(first) == [42.0] and latest_zs(second) == [42.0]
    node.destroy_subscription(later)
    node.destroy_subscription(sub)


# A mirror_qos is the QoS offered, whatever the subscribers ask. A reliable subscriber then gets
# nothing on the DDS rmws and the messages on rmw_zenoh.
def test_an_explicit_mirror_qos_still_wins(node):
    name = topic("mirror_explicit")
    reliable, best_effort = [], []
    subs = [
        node.create_subscription(Imu, name, reliable.append, RELIABLE),
        node.create_subscription(Imu, name, best_effort.append, BEST_EFFORT),
    ]
    explicit = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    pub = flux.Publisher(
        node,
        name,
        fingerprint=imu.FINGERPRINT__,
        mirror_to_ros=True,
        mirror_qos=explicit,
        **SMALL,
    )
    assert mirrored(node, pub, best_effort, 1.0)
    spin_for(node, 0.3)
    assert offered(node, name).reliability == ReliabilityPolicy.BEST_EFFORT
    if MATCHES_RELIABILITY:
        assert reliable == []
    else:
        assert mirrored(node, pub, reliable, 1.0)
    for s in subs:
        node.destroy_subscription(s)
