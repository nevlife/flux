"""play's pause, resume and rate move the flux channels, the ROS topics and /clock together, and
large frames are read ahead of the time they are due."""

import contextlib
from datetime import timedelta
import os
import signal
import statistics
import struct
import subprocess
import threading
import time

import pytest
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosbag2_interfaces.srv import Pause, PlayNext, Resume, Seek, SetRate
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32

import flux
from verb_command import command
from flux_msgs.msg import FluxFrame

# rclpy's MultiThreadedExecutor on Fast DDS keeps the GIL for up to a second at a time, so the
# flux reader thread here misses frames while the player sends on time.
pytestmark = pytest.mark.skipif(
    rclpy.get_rmw_implementation_identifier() == "rmw_fastrtps_cpp",
    reason="rclpy MultiThreadedExecutor on Fast DDS starves this test's other threads",
)

FINGERPRINT = 0xBA6
FRAME_TYPE = "flux_msgs/msg/FluxFrame"


def program(name):
    return os.path.join(get_package_prefix("flux_bag"), "lib", "flux_bag", name)


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = rclpy.create_node("flux_bag_control_test")
    executor = MultiThreadedExecutor()
    executor.add_node(n)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    yield n
    executor.shutdown()
    n.destroy_node()
    rclpy.shutdown()


def key(name):
    return f"/bag{os.getpid()}/{name}"


def write_bag(path, topic, n, step_ns, nbytes=16, ros_topic=None, ros_n=None):
    """n raw uint8 FluxFrames on `topic` whose first byte is their index; with `ros_topic`, an
    Int32 of the same index at the same time, for the first `ros_n` frames or all."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("cdr", "cdr"))
    name = topic + "/flux"
    writer.create_topic(
        rosbag2_py.TopicMetadata(id=0, name=name, type=FRAME_TYPE, serialization_format="cdr")
    )
    if ros_topic:
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                id=1, name=ros_topic, type="std_msgs/msg/Int32", serialization_format="cdr"
            )
        )
    f = FluxFrame(format_version=1)
    f.flux_topic = topic
    f.fingerprint = FINGERPRINT
    f.codec = "raw"
    f.meta = struct.pack("<IIBB", max(nbytes, 4096), 4, 0, 1) + struct.pack("<Q", nbytes)
    data = bytearray(nbytes)
    for i in range(n):
        at = 1_000_000_000 + i * step_ns
        data[0] = i
        f.data = bytes(data)
        writer.write(name, serialize_message(f), at)
        if ros_topic and (ros_n is None or i < ros_n):
            writer.write(ros_topic, serialize_message(Int32(data=i)), at)
    del writer


class Arrivals:
    """(arrival time, index) of each frame on a flux channel and each Int32 on a ROS topic."""

    def __init__(self, node, topic, ros_topic=None):
        self.flux, self.ros = [], []
        self._sub = flux.Subscription(node, topic, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
        self._ros_sub = None
        if ros_topic:
            self._ros_sub = node.create_subscription(
                Int32, ros_topic, lambda m: self.ros.append((time.monotonic(), m.data)), 100
            )
        self._node = node
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._take)
        self._thread.start()

    def _take(self):
        while True:
            frame = self._sub.take_blocking(timedelta(milliseconds=20))
            if frame is not None:
                self.flux.append((time.monotonic(), int(frame.array[0])))
                del frame
            elif self._done.is_set():
                break

    def wait_for(self, count, timeout=10.0):
        end = time.monotonic() + timeout
        while len(self.flux) < count:
            assert time.monotonic() < end, f"{len(self.flux)} of {count} frames"
            time.sleep(0.01)

    def close(self):
        self._done.set()
        self._thread.join()
        if self._ros_sub is not None:
            self._node.destroy_subscription(self._ros_sub)


def play(bag, *args):
    """play under a node name of its own, so its services are this test's alone."""
    name = f"play{os.getpid()}"
    proc = subprocess.Popen(
        [*command("play", bag, *args), "--ros-args", "-r", f"__node:={name}"],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return proc, f"/{name}"


def call(node, srv_type, name, **fields):
    client = node.create_client(srv_type, name)
    assert client.wait_for_service(timeout_sec=10.0)
    response = client.call(srv_type.Request(**fields))
    node.destroy_client(client)
    return response


def in_step(arrivals, skip=(0.0, 0.0), tolerance=0.05):
    """For every index both sides delivered, outside the `skip` interval of arrival times, the ROS
    message and the frame arrive together."""
    ros = {i: t for t, i in arrivals.ros}
    pairs = [(t, ros[i]) for t, i in arrivals.flux if i in ros and not skip[0] <= t <= skip[1]]
    assert len(pairs) >= len(arrivals.flux) // 2
    return max(abs(a - b) for a, b in pairs) < tolerance


def test_pause_and_resume_hold_flux_and_ros_together(node, tmp_path):
    k, chatter = key("paused"), key("paused_chatter")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 30, 100_000_000, ros_topic=chatter)
    got = Arrivals(node, k, chatter)
    proc, name = play(bag)
    try:
        got.wait_for(8)
        call(node, Pause, name + "/pause")
        time.sleep(0.2)
        held = (len(got.flux), len(got.ros))
        time.sleep(1.0)
        assert (len(got.flux), len(got.ros)) == held
        call(node, Resume, name + "/resume")
        assert proc.wait(timeout=20) == 0
    finally:
        proc.kill()
        got.close()
    assert [i for _, i in got.flux] == list(range(30))
    gaps = [b[0] - a[0] for a, b in zip(got.flux, got.flux[1:])]
    assert max(gaps) > 1.0
    assert statistics.median(gaps) == pytest.approx(0.1, abs=0.02)
    assert in_step(got)


def test_set_rate_changes_the_pace_of_flux_frames(node, tmp_path):
    k, chatter = key("rate"), key("rate_chatter")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 40, 100_000_000, ros_topic=chatter)
    got = Arrivals(node, k, chatter)
    proc, name = play(bag)
    try:
        got.wait_for(8)
        assert call(node, SetRate, name + "/set_rate", rate=4.0).success
        at = time.monotonic()
        assert proc.wait(timeout=20) == 0
    finally:
        proc.kill()
        got.close()
    assert [i for _, i in got.flux] == list(range(40))
    before = [t for t, _ in got.flux if t < at]
    after = [t for t, _ in got.flux if t > at + 0.1]
    assert statistics.median(b - a for a, b in zip(before, before[1:])) == pytest.approx(
        0.1, abs=0.02
    )
    assert statistics.median(b - a for a, b in zip(after, after[1:])) == pytest.approx(
        0.025, abs=0.01
    )
    # The stock player sleeps out the wait it was in at the old rate, one message at most.
    assert in_step(got, skip=(at, at + 0.15))


# 8 MiB frames at 30 Hz: the loader reads them ahead, so each goes out when it is due.
def test_large_frames_play_at_their_recorded_spacing(node, tmp_path):
    k = key("large")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 30, 1_000_000_000 // 30, nbytes=8 << 20)
    got = Arrivals(node, k)
    proc, _ = play(bag)
    try:
        assert proc.wait(timeout=30) == 0
    finally:
        proc.kill()
        got.close()
    assert [i for _, i in got.flux] == list(range(30))
    t0 = got.flux[0][0]
    late = [abs(t - t0 - i / 30) for t, i in got.flux]
    assert max(late) < 0.015, late


@contextlib.contextmanager
def played_with_clock(node, bag, k, *args):
    """play with --clock 50, onto a topic of this test's own: (process, node name, Arrivals, ticks),
    the ticks being (arrival time, bag time) in seconds."""
    ticks, clock = [], k + "_clock"
    sub = node.create_subscription(
        Clock,
        clock,
        lambda m: ticks.append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)),
        qos_profile_sensor_data,
    )
    got = Arrivals(node, k)
    proc, name = play(bag, "--clock", "50", "--remap", f"/clock:={clock}", "-d", "0.5", *args)
    try:
        yield proc, name, got, ticks
    finally:
        # Stopped, not killed: the next test's player has the same node name, and after a kill its
        # service calls went wrong while the dead one's services were still in the graph.
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=20)
        got.close()
        node.destroy_subscription(sub)


def clock_is_on_the_frames(arrived, ticks):
    """The last tick before each frame is about that frame's bag time."""
    for t, i in arrived:
        before = [bag_time for at, bag_time in ticks if at <= t]
        assert before and abs(before[-1] - (1.0 + 0.1 * i)) < 0.06, (i, before[-1:])


# rosbag2's player ends once its last ROS message has played, the flux frames still to come.
def test_the_clock_goes_on_after_the_last_ros_message(node, tmp_path):
    k = key("clock_mixed")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 20, 100_000_000, ros_topic=key("clock_mixed_ros"), ros_n=5)
    with played_with_clock(node, bag, k) as (proc, _, got, ticks):
        assert proc.wait(timeout=20) == 0
    assert [i for _, i in got.flux] == list(range(20))
    clock_is_on_the_frames(got.flux[2:], ticks)
    gaps = [b[0] - a[0] for a, b in zip(ticks, ticks[1:])]
    assert max(gaps) < 0.1 and statistics.median(gaps) == pytest.approx(0.02, abs=0.005)


# As ros2 bag play: the ticks go on at their rate while paused, the time standing still.
@pytest.mark.parametrize("ros_n", [0, 5], ids=["flux_only", "after_the_ros_part"])
def test_the_clock_stands_still_while_paused(node, tmp_path, ros_n):
    k = key(f"clock_paused{ros_n}")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 15, 100_000_000, ros_topic=k + "_ros" if ros_n else None, ros_n=ros_n)
    with played_with_clock(node, bag, k) as (proc, name, got, ticks):
        got.wait_for(8)
        call(node, Pause, name + "/pause")
        begin = time.monotonic() + 0.1
        time.sleep(0.6)
        held = [bag_time for t, bag_time in list(ticks) if t > begin]
        # A step sends its frame, then /clock is at that frame's time and goes on from there.
        step = len(got.flux)
        assert call(node, PlayNext, name + "/play_next").success
        got.wait_for(step + 1)
        time.sleep(0.1)
        assert ticks[-1][1] == pytest.approx(1.0 + 0.1 * step, abs=1e-6)
        call(node, Resume, name + "/resume")
        assert proc.wait(timeout=20) == 0
    assert 15 <= len(held) <= 30 and len(set(held)) == 1, held
    assert [i for _, i in got.flux] == list(range(15))
    clock_is_on_the_frames(got.flux[2:step] + got.flux[step + 1 :], ticks)


def test_the_clock_runs_at_the_rate(node, tmp_path):
    k = key("clock_rate")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 40, 100_000_000)
    with played_with_clock(node, bag, k, "-r", "2") as (proc, name, got, ticks):
        got.wait_for(16)
        before = list(ticks)
        assert call(node, SetRate, name + "/set_rate", rate=0.5).success
        begin = time.monotonic() + 0.1
        time.sleep(0.8)
        after = [tick for tick in list(ticks) if tick[0] > begin]
    for part, rate in ((before, 2.0), (after, 0.5)):
        (t0, bag0), (t1, bag1) = part[0], part[-1]
        assert (bag1 - bag0) / (t1 - t0) == pytest.approx(rate, rel=0.1)
        # Ticks come at --clock's rate in real time, whatever the playback rate.
        assert len(part) / (t1 - t0) == pytest.approx(50, rel=0.2)


# seek moves the ROS topics and their /clock, the flux channels staying on their own time.
def test_the_clock_follows_a_seek(node, tmp_path):
    k = key("clock_seek")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 60, 100_000_000, ros_topic=k + "_ros")
    with played_with_clock(node, bag, k) as (proc, name, got, ticks):
        got.wait_for(5)
        for to in (5.0, 1.5):
            call(node, Seek, name + "/seek", time=Time(nanoseconds=int(to * 1e9)).to_msg())
            time.sleep(0.2)
            assert to <= ticks[-1][1] < to + 0.4


# Every loop starts /clock again at --start-offset, once, and --playback-duration ends it.
def test_the_clock_restarts_with_each_loop(node, tmp_path):
    k = key("clock_loop")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, 10, 100_000_000)
    args = ["-l", "--start-offset", "0.25", "--playback-duration", "0.4"]
    with played_with_clock(node, bag, k, *args) as (proc, _, got, ticks):
        got.wait_for(12)
    assert [i for _, i in got.flux[:12]] == [3, 4, 5, 6] * 3
    starts = [b for a, b in zip([(0.0, 9.0), *ticks], ticks) if b[1] < a[1]]
    assert 3 <= len(starts) <= 4
    assert all(1.25 <= bag_time < 1.35 for _, bag_time in starts), starts
    # The last frame before 1.65 s is at 1.6 s; playback's end is seen within 0.2 s.
    assert max(bag_time for _, bag_time in ticks) < 1.9
