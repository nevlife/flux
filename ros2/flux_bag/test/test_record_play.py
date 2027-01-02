"""record then play: a flux channel goes into a bag and comes back with its fingerprint, dtype,
shape and bytes."""

import contextlib
import ctypes
import ctypes.util
import gc
import os
import re
import signal
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import pytest
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message, serialize_message

import flux
from verb_command import command
from flux import _flux
from flux_msgs.msg import FluxFrame

FINGERPRINT = 0xBA6
FRAME_TYPE = "flux_msgs/msg/FluxFrame"
FORMAT = 2


def program(name):
    return os.path.join(get_package_prefix("flux_bag"), "lib", "flux_bag", name)


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = rclpy.create_node("flux_bag_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def key(name):
    return f"/bag{os.getpid()}/{name}"


def record(bag, *args):
    return subprocess.Popen(
        command("record", *args, "-o", bag, "--poll", "0.1"),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )


def stop(proc):
    proc.send_signal(signal.SIGINT)
    _, err = proc.communicate(timeout=30)
    assert proc.returncode == 0, err
    return err


def frames(bag):
    """(recv_timestamp, FluxFrame) of every frame in the bag, in order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("cdr", "cdr"))
    out = []
    while reader.has_next():
        topic, data, recv = reader.read_next()
        if topic.endswith("/flux"):
            out.append((recv, deserialize_message(data, FluxFrame)))
    return out


def taken(pub, limit=10):
    """Waits until the recorder subscribes to `pub`'s channel: what it publishes next is recorded."""
    deadline = time.monotonic() + limit
    while pub.subscriber_count == 0:
        assert time.monotonic() < deadline, f"the recorder had not taken {pub.topic_name}"
        time.sleep(0.02)


def play_into(sub, *args):
    """Every frame `play` puts on the channel `sub` is waiting on."""
    play = subprocess.Popen(
        command("play", *args), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    got = []
    while True:
        frame = sub.take_blocking(0.05)
        if frame is not None:
            got.append((frame.dtype, frame.shape, frame.array.copy()))
        elif play.poll() is not None:
            break
    assert play.returncode == 0
    return got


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


def write_bag(path, topic, frame_list, step_ns=100_000_000):
    """A bag of hand-made raw FluxFrames on `topic`: (slot_size, slot_count, dtype, shape, data)."""
    write_bag_channels(path, {topic: frame_list}, step_ns)


def write_bag_channels(path, channels, step_ns=100_000_000):
    """write_bag for several topics, {topic: frames}, the frames of each at the same times."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("cdr", "cdr"))
    for n, (topic, frame_list) in enumerate(channels.items()):
        name = topic + "/flux"
        writer.create_topic(
            rosbag2_py.TopicMetadata(id=n, name=name, type=FRAME_TYPE, serialization_format="cdr")
        )
        # A sixth item is the aux tail after the raw meta.
        for i, (slot_size, slot_count, dtype, shape, data, *tail) in enumerate(frame_list):
            f = FluxFrame(format_version=FORMAT)
            f.flux_topic = topic
            f.fingerprint = FINGERPRINT
            f.codec = "raw"
            meta = struct.pack("<IIBB", slot_size, slot_count, dtype, len(shape))
            f.meta = meta + b"".join(struct.pack("<Q", d) for d in shape) + b"".join(tail)
            f.data = data
            writer.write(name, serialize_message(f), 1_000_000_000 + i * step_ns)
    del writer


def test_a_recorded_channel_plays_back_as_it_was(node, tmp_path):
    k = key("typed")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, fingerprint=FINGERPRINT, slot_size=4096, slot_count=4)
    rec = record(bag, "--topics", k)
    taken(pub)
    for i in range(100):
        assert pub.publish(np.full((2, 3), i, dtype=np.float32))
        time.sleep(0.02)
    stop(rec)
    del pub
    gc.collect()
    recorded = [int(np.frombuffer(bytes(f.data), np.float32)[0]) for _, f in frames(bag)]
    assert len(recorded) > 50

    # Waiting before play starts, so the first frame is played into an attached subscription.
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = play_into(sub, bag)
    assert [int(a[0, 0]) for _, _, a in got] == recorded
    for dtype, shape, a in got:
        assert (dtype, shape) == (np.float32, (2, 3))
        assert (a == a[0, 0]).all()


# Each frame carries the geometry of the segment it came from; the player restarts the
# publisher with it rather than drop frames that do not fit the first one.
def test_slots_changed_mid_recording_play_back_whole(node, tmp_path):
    k = key("geometry")
    bag = str(tmp_path / "bag")
    rec = record(bag, "--topics", k)
    for slot_size, n in ((4096, 1000), (1 << 20, 100_000)):
        pub = flux.Publisher(node, k, slot_size=slot_size, slot_count=4)
        taken(pub)
        for i in range(20):
            assert pub.publish(np.full(n, i, dtype=np.uint8))
            time.sleep(0.02)
        del pub
        gc.collect()
    stop(rec)
    sizes = [len(f.data) for _, f in frames(bag)]
    assert {1000, 100_000} <= set(sizes)

    sub = flux.Subscription(node, k, qos=flux.QoS(depth=16))
    got = [a.size for _, _, a in play_into(sub, bag)]
    # The restarted publisher's first frames go by before the subscriber re-attaches, as live.
    small = sizes.count(1000)
    assert got[:small] == sizes[:small] and got.count(100_000) >= 10


# A publisher whose slot was left to flux moves to larger slots for a frame past them: the frames
# after it carry the larger slot, and the player makes its publisher with it.
def test_a_publisher_that_grew_its_slots_plays_back_whole(node, tmp_path):
    k = key("grow")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, alloc="slot")
    rec = record(bag, "--topics", k)
    taken(pub)
    big = 5 << 20
    for i in range(10):
        assert pub.publish(np.full(1000, i, dtype=np.uint8))
        time.sleep(0.02)
    assert not pub.publish(np.zeros(big, dtype=np.uint8))
    deadline = time.monotonic() + 5
    while not pub.publish(np.full(big, 0, dtype=np.uint8)):
        assert time.monotonic() < deadline
        time.sleep(0.01)
    for i in range(1, 10):
        assert pub.publish(np.full(big, i, dtype=np.uint8))
        time.sleep(0.05)
    stop(rec)
    del pub
    gc.collect()
    recorded = [(struct.unpack_from("<I", bytes(f.meta))[0], len(f.data)) for _, f in frames(bag)]
    assert {(4 << 20, 1000), (8 << 20, big)} <= set(recorded)

    sub = flux.Subscription(node, k, qos=flux.QoS(depth=16))
    got = [a.size for _, _, a in play_into(sub, bag)]
    small = [n for _, n in recorded].count(1000)
    assert got[:small] == [1000] * small and got.count(big) >= 5


# A channel that refuses the recorder's subscription is left out until its publisher restarts;
# the bag goes on.
def test_a_channel_that_refuses_the_recorder_is_left_out_until_it_restarts(node, tmp_path):
    bag = str(tmp_path / "bag")
    full = flux.Publisher(node, key("full"), slot_size=4096, slot_count=4, max_subscribers=1)
    holder = hold_the_only_place(full)
    ok = flux.Publisher(node, key("ok"), slot_size=4096, slot_count=4)
    rec = record(bag, "--topics", full.topic_name, ok.topic_name)
    taken(ok)
    for _ in range(10):
        assert ok.publish(np.zeros(4, dtype=np.uint8))
        assert full.publish(np.zeros(4, dtype=np.uint8))
        time.sleep(0.02)
    name = full.topic_name
    del full
    gc.collect()
    full = flux.Publisher(node, name, slot_size=4096, slot_count=4, max_subscribers=2)
    taken(full)
    for _ in range(10):
        assert full.publish(np.ones(4, dtype=np.uint8))
        time.sleep(0.02)
    err = stop(rec)
    holder.stdin.close()
    holder.wait()
    assert err.count(f"flux channel {name} not recorded") == 1, err
    recorded = [(f.flux_topic, bytes(f.data)) for _, f in frames(bag)]
    assert {t for t, _ in recorded} == {ok.topic_name, name}
    assert all(d == bytes([1] * 4) for t, d in recorded if t == name)


def test_a_publisher_back_under_another_fingerprint_is_recorded(node, tmp_path):
    k = key("retyped")
    bag = str(tmp_path / "bag")
    rec = record(bag, "--topics", k)
    for fp in (FINGERPRINT, FINGERPRINT + 1):
        pub = flux.Publisher(node, k, fingerprint=fp, slot_size=4096, slot_count=4)
        taken(pub)
        for _ in range(10):
            assert pub.publish(np.zeros(4, dtype=np.uint8))
            time.sleep(0.02)
        del pub
        gc.collect()
    stop(rec)
    assert {f.fingerprint for _, f in frames(bag)} == {FINGERPRINT, FINGERPRINT + 1}


def test_a_channel_gone_for_good_takes_its_recording_thread_with_it(node, tmp_path):
    rec = record(str(tmp_path / "bag"), "-e", f"^/bag{os.getpid()}/churn")
    tasks = f"/proc/{rec.pid}/task"

    def names():
        """{tid: name} of the recorder's threads."""
        out = {}
        for t in os.listdir(tasks):
            with contextlib.suppress(OSError):  # the thread ended after the listing
                out[t] = open(f"{tasks}/{t}/comm").read().strip()
        return out

    # Up once it records a channel; that channel's thread is in the count it starts from.
    warm = flux.Publisher(node, key("churn_warm"), slot_size=4096, slot_count=4)
    taken(warm)
    before = names()
    unnamed = before[str(rec.pid)]
    for i in range(10):
        pub = flux.Publisher(node, key(f"churn{i}"), slot_size=4096, slot_count=4)
        taken(pub)
        del pub
        gc.collect()
    del warm
    gc.collect()
    # A channel's thread has the recorder's name; the RMW's and flux's have their own.
    made = {t for t, n in names().items() if t not in before and n == unnamed}
    assert made, f"no thread recorded the channels: {before} then {names()}"
    # Past the recorder's 10 s hold on a channel that is down.
    deadline = time.monotonic() + 30
    while made & names().keys():
        assert time.monotonic() < deadline, f"{made & names().keys()} of {made} are left: {names()}"
        time.sleep(0.1)
    stop(rec)


def test_a_frame_is_stamped_when_it_was_published(node, tmp_path):
    k = key("stamped")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, slot_size=4096, slot_count=4)
    rec = record(bag, "--topics", k)
    taken(pub)
    for _ in range(20):
        assert pub.publish(np.zeros(4, dtype=np.uint8))
        time.sleep(0.02)
    stop(rec)
    got = frames(bag)
    assert got
    # Received after it was sent: how long after depends on the host's load.
    for recv, f in got:
        sent = f.header.stamp.sec * 1_000_000_000 + f.header.stamp.nanosec
        assert 0 < recv - sent


# A key from another process need not be a ROS name, and rclcpp throws on one that is not.
def test_a_key_that_is_not_a_ros_name_is_skipped_not_fatal(node, tmp_path):
    bad = f"/bag{os.getpid()} bad \x1b[31m"
    # signpost_name refuses such a key, so the peer names the object as the flattening would.
    signpost = _flux.signpost_name(re.sub(r"[^A-Za-z0-9_/]", "/", bad), FINGERPRINT)
    peer = _flux._Publisher(signpost, bad, "", FINGERPRINT, 4096, 4, _flux.MemoryPolicy.DEFAULT)
    good = flux.Publisher(node, key("good"), slot_size=4096, slot_count=4)
    rec = record(str(tmp_path / "bag"), "-a")
    # The listing that subscribes to it has gone past the bad key.
    taken(good)
    assert rec.poll() is None
    err = stop(rec)
    assert "not a ROS topic name" in err and "\x1b" not in err
    assert f"recording flux channel {good.topic_name}" in err
    del peer


def test_a_rate_too_slow_for_int64_nanoseconds_plays_slowly(node, tmp_path):
    k = key("slow")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, [(4096, 4, 0, [16], bytes(16))] * 3)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    play = subprocess.Popen(
        command("play", bag, "-r", "1e-12"), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    got = 0
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        got += sub.take_blocking(0.05) is not None
    play.send_signal(signal.SIGINT)
    assert play.wait(timeout=10) == 0
    assert got == 1


def test_waiting_for_the_next_frame_takes_no_cpu(node, tmp_path):
    bag = str(tmp_path / "bag")
    write_bag(bag, key("idle"), [(4096, 4, 0, [16], bytes(16))] * 2, step_ns=3_000_000_000)
    play = subprocess.Popen(
        command("play", bag), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    time.sleep(1.0)

    def cpu_ticks():
        with open(f"/proc/{play.pid}/stat") as f:
            fields = f.read().rsplit(")", 1)[1].split()
        return int(fields[11]) + int(fields[12])

    t0 = cpu_ticks()
    time.sleep(1.0)
    used = (cpu_ticks() - t0) / os.sysconf("SC_CLK_TCK")
    assert play.wait(timeout=10) == 0
    assert used < 0.2


def test_a_frame_whose_data_does_not_fill_its_shape_is_skipped(node, tmp_path):
    k = key("shape")
    bag = str(tmp_path / "bag")
    good, bad = (4096, 4, 0, [16], bytes(16)), (4096, 4, 0, [4000], bytes(16))
    write_bag(bag, k, [good, bad, good])
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    assert [a.size for _, _, a in play_into(sub, bag)] == [16, 16]


# record_flux writes codec "raw" only: play skips a frame of any other codec and says so once.
def test_a_frame_of_another_codec_is_skipped(node, tmp_path):
    k = key("codec")
    bag = str(tmp_path / "bag")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("cdr", "cdr"))
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0, name=k + "/flux", type=FRAME_TYPE, serialization_format="cdr"
        )
    )
    for i, codec in enumerate(["raw", "jpeg", "raw"]):
        f = FluxFrame(format_version=FORMAT)
        f.flux_topic, f.fingerprint, f.codec = k, FINGERPRINT, codec
        f.meta = struct.pack("<IIBBQ", 4096, 4, 0, 1, 16)
        f.data = bytes([i]) * 16
        writer.write(k + "/flux", serialize_message(f), 1_000_000_000 + i * 100_000_000)
    del writer
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = []
    out = play_taking([taker(sub, got)], bag)
    assert [a.tobytes() for a, _ in got] == [bytes([0]) * 16, bytes([2]) * 16]
    assert out.count("not a raw FluxFrame, skipped") == 1


# A channel whose publisher cannot be made, at the start or on a later geometry, is skipped as
# rosbag2's player skips a topic; the other channels play on.
@pytest.mark.parametrize("bad_at", [0, 1])
def test_a_channel_that_cannot_be_recreated_is_skipped(node, tmp_path, bad_at):
    bag = str(tmp_path / "bag")
    good = (4096, 4, 0, [16], bytes(16))
    rows = [good] * 2
    rows[bad_at] = (0, 0, 0, [16], bytes(16))
    ok = key(f"ok{bad_at}")
    write_bag_channels(bag, {key(f"zero{bad_at}"): rows, ok: [good] * 3})
    sub = flux.Subscription(node, ok, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    assert len(play_into(sub, bag)) == 3
    play = subprocess.run(command("play", bag), capture_output=True, text=True, timeout=30)
    assert play.returncode == 0, play.stderr
    assert "Ignoring a flux channel" in play.stderr + play.stdout


def convert(bag, out):
    run = subprocess.run([program("convert"), bag, "-o", out], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    return run.stdout


def messages(bag):
    """{topic: (type, [(recv_timestamp, serialized)])} of a bag."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("cdr", "cdr"))
    out = {t.name: (t.type, []) for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, data, recv = reader.read_next()
        out[topic][1].append((recv, data))
    return out


def decoded(bag, types):
    """messages(bag), each deserialized as types[topic]: CDR leaves its padding bytes unspecified,
    and rclpy leaves them as its buffer held them."""
    return {
        topic: (type_name, [(t, deserialize_message(d, types[topic])) for t, d in got])
        for topic, (type_name, got) in messages(bag).items()
    }


# A typed channel comes out as its ROS message on the channel's own topic, at the recorded times;
# a ROS topic of the same bag is copied as it is.
def test_a_typed_channel_converts_to_its_ros_message(node, tmp_path):
    from sensor_msgs.msg import Imu
    from sensor_msgs_flux.imu import Imu as FluxImu
    from std_msgs.msg import String

    k = key("imu")
    bag, out = str(tmp_path / "bag"), str(tmp_path / "ros")
    pub = flux.Publisher(node, k, fingerprint=FluxImu.FINGERPRINT__, slot_size=4096, slot_count=4)
    rec = record(bag, "--topics", k, "/bag_chatter")
    chatter = node.create_publisher(String, "/bag_chatter", 10)
    # Until the recorder takes both: a fixed wait lost the ROS topic to a slow discovery once.
    deadline = time.monotonic() + 10
    while chatter.get_subscription_count() == 0 or pub.subscriber_count == 0:
        assert time.monotonic() < deadline, "the recorder did not take both topics within 10 s"
        time.sleep(0.05)
    for i in range(20):
        b = FluxImu.build__(pub)
        b.header__frame_id = "imu"
        b.orientation__w = float(i)
        b.linear_acceleration__z = 9.8
        assert b.commit__() == flux.Published.OK
        chatter.publish(String(data=f"hi {i}"))
        time.sleep(0.02)
    stop(rec)
    recorded = [recv for recv, _ in frames(bag)]

    convert(bag, out)
    got = messages(out)
    assert got[k][0] == "sensor_msgs/msg/Imu"
    assert [recv for recv, _ in got[k][1]] == recorded
    imus = [deserialize_message(data, Imu) for _, data in got[k][1]]
    assert [m.orientation.w for m in imus] == [float(i) for i in range(20)][-len(imus) :]
    assert all(m.header.frame_id == "imu" and m.linear_acceleration.z == 9.8 for m in imus)
    assert got["/bag_chatter"][0] == "std_msgs/msg/String"
    assert got["/bag_chatter"][1]
    assert not any(t.endswith("/flux") for t in got)


# A frame whose type is not installed has no ROS form: it stays a FluxFrame, under its old topic.
def test_a_channel_of_no_installed_type_stays_a_flux_frame(tmp_path):
    bag, out = str(tmp_path / "bag"), str(tmp_path / "ros")
    write_bag(bag, "/raw", [(4096, 4, 1, (4,), bytes(4))] * 3)
    assert "3 kept as FluxFrame" in convert(bag, out)
    got = messages(out)
    assert got["/raw/flux"][0] == FRAME_TYPE
    assert len(got["/raw/flux"][1]) == 3


def test_a_bag_recorded_with_zstd_reads_back_whole_and_smaller(node, tmp_path):
    k = key("zstd")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, slot_size=1 << 20, slot_count=4)
    rec = record(bag, "--topics", k, "-s", "mcap", "--storage-preset-profile", "zstd_fast")
    taken(pub)
    for i in range(20):
        assert pub.publish(np.full(1 << 19, i, dtype=np.uint8))
        time.sleep(0.02)
    stop(rec)
    recorded = frames(bag)
    assert len(recorded) > 10
    assert [bytes(f.data) for _, f in recorded] == [
        bytes(np.full(1 << 19, int(f.data[0]), np.uint8)) for _, f in recorded
    ]
    size = sum(os.path.getsize(os.path.join(bag, n)) for n in os.listdir(bag))
    assert size < len(recorded) * (1 << 19) / 10


def aux_tail(aux_size, aux, version=1, aux_len=None):
    """The meta tail of a frame of a channel made with aux_size."""
    return struct.pack("<III", version, aux_size, len(aux) if aux_len is None else aux_len) + aux


def split_meta(meta):
    """(aux_size, aux) of a raw FluxFrame's meta: (0, b"") without a tail."""
    meta = bytes(meta)
    end = 10 + 8 * meta[9]
    if len(meta) == end:
        return 0, b""
    version, aux_size, aux_len = struct.unpack_from("<III", meta, end)
    assert version == 1 and len(meta) == end + 12 + aux_len
    return aux_size, meta[end + 12 :]


def play_taking(takers, *args):
    """Runs play on the bag until it exits and no taker gets a frame. A taker takes one frame and
    says whether it got one. play's output."""
    play = subprocess.Popen(
        command("play", *args), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    while True:
        got = [take() for take in takers]
        if not any(got) and play.poll() is not None:
            break
    out = play.stdout.read()
    assert play.returncode == 0, out
    return out


def taker(sub, into):
    def take():
        frame = sub.take_blocking(0.05)
        if frame is None:
            return False
        into.append((frame.array.copy(), bytes(flux.aux(frame))))
        return True

    return take


# The aux bytes of each frame and the channel's aux_size go into the bag and come back.
def test_aux_bytes_are_recorded_and_played_back(node, tmp_path):
    k = key("aux")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(
        node, k, fingerprint=FINGERPRINT, slot_size=4096, slot_count=4, aux_size=32
    )
    rec = record(bag, "--topics", k)
    taken(pub)
    sent = []
    for i in range(30):
        aux = bytes([i]) * (i % 33)
        loan = pub.loan((4,), "u1")
        loan.array[:] = i
        loan.aux[: len(aux)] = np.frombuffer(aux, np.uint8)
        loan.aux_len = len(aux)
        assert loan.commit() == flux.Published.OK
        sent.append((bytes([i]) * 4, aux))
        time.sleep(0.02)
    stop(rec)
    del pub
    gc.collect()
    recorded = [(bytes(f.data), split_meta(f.meta)) for _, f in frames(bag)]
    assert len(recorded) > 20
    assert all(aux_size == 32 for _, (aux_size, _) in recorded)
    first = len(sent) - len(recorded)
    assert [(d, aux) for d, (_, aux) in recorded] == sent[first:]

    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = []
    out = play_taking([taker(sub, got)], bag)
    assert "32 aux bytes" in out
    assert [(a.tobytes(), aux) for a, aux in got] == sent[first:]


# A bag recorded before the tail has meta of the codec's size only: its frames carry no aux.
def test_a_frame_without_a_tail_plays_with_no_aux(node, tmp_path):
    k = key("notail")
    bag = str(tmp_path / "bag")
    write_bag(bag, k, [(4096, 4, 0, [4], bytes(4))] * 3)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = []
    out = play_taking([taker(sub, got)], bag)
    assert "0 aux bytes" in out
    assert [aux for _, aux in got] == [b""] * 3


# A tail of the wrong version or length is refused as bad meta is: play skips the frame, convert
# stops with exit code 1. A good one is kept as it is by convert when the type is not installed.
def test_a_frame_with_a_bad_aux_tail_is_refused(node, tmp_path):
    k = key("badtail")
    bag, out = str(tmp_path / "bag"), str(tmp_path / "ros")
    row = (4096, 4, 0, [4], bytes(4))
    bad = [
        aux_tail(8, b"xy", version=2),
        aux_tail(8, b"xy", aux_len=3),
        aux_tail(8, b"x" * 9),
        aux_tail(0, b""),
        aux_tail(8, b"xy")[:11],
    ]
    write_bag(
        bag, k, [(*row, aux_tail(8, b"a"))] + [(*row, t) for t in bad] + [(*row, aux_tail(8, b"b"))]
    )
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = []
    play_taking([taker(sub, got)], bag)
    assert [aux for _, aux in got] == [b"a", b"b"]
    run = subprocess.run([program("convert"), bag, "-o", out], capture_output=True, text=True)
    assert run.returncode == 1 and "does not parse" in run.stderr

    good = str(tmp_path / "good")
    write_bag(good, k, [(*row, aux_tail(8, b"a"))])
    convert(good, str(tmp_path / "good_ros"))
    ((_, kept),) = messages(str(tmp_path / "good_ros"))[k + "/flux"][1]
    assert split_meta(deserialize_message(kept, FluxFrame).meta) == (8, b"a")


def gpu_image():
    """flux_wrapper's Device::Cuda Image channel: its fingerprint and aux size."""
    from sensor_msgs_flux import image

    return flux.gpu_fingerprint(image.FINGERPRINT__), 4096


GPU_IMAGE, GPU_IMAGE_AUX = gpu_image()


def load_cudart():
    name = ctypes.util.find_library("cudart")
    try:
        return ctypes.CDLL(name or "libcudart.so")
    except OSError:
        return None


CUDART = load_cudart()


def gpu_image_aux(i):
    """The aux of flux_wrapper's Image channel for a 64 x 64 mono8 frame: an Image frame with data
    empty."""
    from sensor_msgs_flux import image

    buf = np.zeros(GPU_IMAGE_AUX, np.uint8)
    b = image.Builder(buf)
    b.set__header__stamp(100 + i, 7)
    b.header__frame_id = "cam%d" % i
    b.height, b.width, b.step = 64, 64, 64
    b.encoding = "mono8"
    assert b
    return bytes(buf[: b.size__])


def cuda_copy(dst, src, n, kind):
    assert (
        CUDART.cudaMemcpy(ctypes.c_void_p(dst), ctypes.c_void_p(src), ctypes.c_size_t(n), kind) == 0
    )


# The channel of a flux_wrapper Image publisher with Device::Cuda: the recorder's CPU subscription
# gets a host copy of each device frame; play publishes into host memory, which a CPU and a CUDA
# subscription both take, the aux header with each frame.
@pytest.mark.skipif(
    CUDART is None or flux.probe().route == flux.Route.NONE, reason="needs CUDA and a GPU route"
)
def test_a_gpu_image_channel_is_recorded_and_played_to_cpu_and_cuda(node, tmp_path):
    k = key("gpu_image")
    bag = str(tmp_path / "bag")
    n = 64 * 64
    pub = flux.Publisher(
        node,
        k,
        fingerprint=GPU_IMAGE,
        slot_size=1 << 16,
        slot_count=4,
        device="cuda",
        aux_size=GPU_IMAGE_AUX,
    )
    # On a discrete GPU the slots are device memory: the recorder reads its own host copy.
    assert pub.device_backed or flux.probe().integrated
    rec = record(bag, "--topics", k)
    taken(pub)
    sent = []
    for i in range(20):
        pixels = ((np.arange(n) + i) % 251).astype(np.uint8)
        aux = gpu_image_aux(i)
        loan = pub.loan((n,), "u1")
        cuda_copy(loan.__cuda_array_interface__["data"][0], pixels.ctypes.data, n, 1)
        assert CUDART.cudaDeviceSynchronize() == 0
        loan.aux[: len(aux)] = np.frombuffer(aux, np.uint8)
        loan.aux_len = len(aux)
        assert loan.commit() == flux.Published.OK
        sent.append((pixels.tobytes(), aux))
        time.sleep(0.02)
    stop(rec)
    del pub
    gc.collect()
    recorded = [(f.fingerprint, bytes(f.data), split_meta(f.meta)) for _, f in frames(bag)]
    assert len(recorded) > 10
    first = len(sent) - len(recorded)
    assert [(d, aux) for _, d, (_, aux) in recorded] == sent[first:]
    assert {(fp, aux_size) for fp, _, (aux_size, _) in recorded} == {(GPU_IMAGE, GPU_IMAGE_AUX)}

    cpu = flux.Subscription(node, k, fingerprint=GPU_IMAGE, qos=flux.QoS(depth=16))
    gpu = flux.Subscription(node, k, fingerprint=GPU_IMAGE, qos=flux.QoS(depth=16), device="cuda")
    on_cpu, on_gpu = [], []

    def take_gpu():
        frame = gpu.take_blocking(0.05)
        if frame is None:
            return False
        with frame:
            ptr = frame.__cuda_array_interface__["data"][0]
            assert ptr != 0
            out = np.empty(frame.nbytes, np.uint8)
            assert CUDART.cudaStreamSynchronize(ctypes.c_void_p(frame.stream)) == 0
            cuda_copy(out.ctypes.data, ptr, out.nbytes, 2)
            on_gpu.append((out.tobytes(), bytes(flux.aux(frame))))
        return True

    play_taking([taker(cpu, on_cpu), take_gpu], bag)
    assert [(a.tobytes(), aux) for a, aux in on_cpu] == sent[first:]
    assert on_gpu == sent[first:]

    # convert_flux makes each frame, aux and payload, one Image.
    from sensor_msgs.msg import Image as RosImage

    convert(bag, str(tmp_path / "ros"))
    ros_type, rows = messages(str(tmp_path / "ros"))[k]
    assert ros_type == "sensor_msgs/msg/Image"
    images = [deserialize_message(m, RosImage) for _, m in rows]
    assert [(bytes(m.data), m.header.frame_id) for m in images] == [
        (d, "cam%d" % i) for i, (d, _) in enumerate(sent)
    ][first:]


# rosbag2's own options: ros2 bag record and play take them, and they apply to the flux channels
# as well.


def publish_values(pub, count, period=0.02):
    for i in range(count):
        assert pub.publish(np.full(16, i, dtype=np.uint8))
        time.sleep(period)


def bag_files(bag):
    return sorted(n for n in os.listdir(bag) if n != "metadata.yaml")


def test_a_bag_split_by_duration_holds_every_frame(node, tmp_path):
    k = key("split")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, fingerprint=FINGERPRINT, slot_size=4096, slot_count=4)
    rec = record(bag, "--topics", k, "-d", "1")
    taken(pub)
    publish_values(pub, 100)
    stop(rec)
    assert len(bag_files(bag)) >= 2
    recorded = [int(f.data[0]) for _, f in frames(bag)]
    assert recorded == list(range(recorded[0], 100)) and len(recorded) > 50


def compressed_values(bag):
    reader = rosbag2_py.SequentialCompressionReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("cdr", "cdr"))
    out = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic.endswith("/flux"):
            out.append(bytes(deserialize_message(data, FluxFrame).data))
    return out


# rosbag2's writer keeps a message after write() returns, in its cache and its compression queue:
# each frame's bytes must still be its own when it reaches the file. A burst of large frames keeps
# them there long enough for a reused buffer to show. A slot per frame: with fewer, a recorder thread
# scheduled after the burst found only the last slots' frames.
@pytest.mark.parametrize("mode", ["file", "message"])
def test_a_compressed_bag_holds_every_frame_and_plays_back(node, tmp_path, mode):
    k = key(f"compressed_{mode}")
    bag = str(tmp_path / "bag")
    size = 1 << 18
    pub = flux.Publisher(node, k, fingerprint=FINGERPRINT, slot_size=size + 4096, slot_count=40)
    # A queue for the whole burst: rosbag2 drops what its compression queue (1 by default) cannot
    # hold, and how many that is depends on the CPU the compressor gets.
    rec = record(
        bag,
        "--topics",
        k,
        "--compression-mode",
        mode,
        "--compression-format",
        "zstd",
        "--compression-queue-size",
        "40",
    )
    deadline = time.monotonic() + 10
    while pub.subscriber_count == 0:
        assert time.monotonic() < deadline, "the recorder did not take the channel within 10 s"
        time.sleep(0.05)
    for i in range(40):
        assert pub.publish(np.full(size, i, dtype=np.uint8))
    time.sleep(0.5)
    err = stop(rec)
    if mode == "file":
        assert all(n.endswith(".zstd") for n in bag_files(bag))
    recorded = compressed_values(bag)
    # A recorder that gets no CPU during the burst loses the oldest frames in the channel, as a
    # rosbag2 subscription keeps its last ones; it counts them. None goes missing uncounted.
    counts = re.search(r"(\d+) frames handed to rosbag2, (\d+) lost in the channel", err)
    assert counts, err
    handed, lost = int(counts.group(1)), int(counts.group(2))
    assert handed + lost == 40 and len(recorded) == handed >= 1, err
    firsts = [r[0] for r in recorded]
    assert firsts == sorted(set(firsts)), firsts
    assert all(r == bytes([r[0]]) * size for r in recorded)
    del pub
    gc.collect()
    # Played back at the pace it was recorded, a burst overruns the subscriber here too.
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=64))
    played = [a.tobytes() for _, _, a in play_into(sub, bag)]
    left = iter(recorded)
    assert played and all(p in left for p in played)


@pytest.mark.parametrize("version", [0, 1])
def test_a_bag_of_an_older_format_is_refused_by_name(tmp_path, version):
    k = key("older")
    bag = str(tmp_path / "bag")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("cdr", "cdr"))
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0, name=k + "/flux", type=FRAME_TYPE, serialization_format="cdr"
        )
    )
    f = FluxFrame(format_version=version)
    f.flux_topic, f.fingerprint, f.codec = k, FINGERPRINT, "raw"
    f.meta = struct.pack("<IIBBQ", 4096, 4, 0, 1, 16)
    f.data = bytes(16)
    writer.write(k + "/flux", serialize_message(f), 1_000_000_000)
    del writer
    why = f"recorded in FluxFrame format {version}, and this flux_bag reads format {FORMAT} only"
    play = subprocess.run(command("play", bag), capture_output=True, text=True, timeout=60)
    assert why in play.stdout + play.stderr
    convert = subprocess.run(
        [program("convert"), bag, "-o", str(tmp_path / "out")],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert convert.returncode != 0 and why in convert.stdout + convert.stderr


def frame_bag(path, k, count=10):
    """A bag of `count` frames on `k`, the i-th of byte i, 100 ms apart."""
    write_bag(path, k, [(4096, 4, 0, [16], bytes([i]) * 16) for i in range(count)])


def test_play_loops_the_flux_frames(node, tmp_path):
    k = key("loop")
    bag = str(tmp_path / "bag")
    frame_bag(bag, k, 5)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    play = subprocess.Popen(command("play", bag, "-l"), stdout=subprocess.DEVNULL)
    got = []
    end = time.monotonic() + 10
    while len(got) < 12 and time.monotonic() < end:
        frame = sub.take_blocking(0.05)
        if frame is not None:
            got.append(int(frame.array.copy()[0]))
    play.send_signal(signal.SIGINT)
    assert play.wait(timeout=30) == 0
    assert got == [0, 1, 2, 3, 4, 0, 1, 2, 3, 4, 0, 1]


@contextlib.contextmanager
def spun_node():
    """A node of its own, spun on a thread while the block runs, for ROS callbacks."""
    from rclpy.executors import SingleThreadedExecutor

    n = rclpy.create_node(f"flux_bag_spun{os.getpid()}")
    executor = SingleThreadedExecutor()
    executor.add_node(n)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        yield n
    finally:
        executor.shutdown()
        spin.join()
        n.destroy_node()


@contextlib.contextmanager
def listening(topic, msg_type, qos=10):
    """(arrival, message) of every message on `topic` while the block runs."""
    with spun_node() as n:
        got = []
        n.create_subscription(msg_type, topic, lambda m: got.append((time.monotonic(), m)), qos)
        yield got


def write_bag_with_ros(path, k, topic, count, frame_after_ns=0):
    """`count` frames on `k` and Int32 messages on `topic`, the i-th of each holding i: the
    messages 100 ms apart from 1 s, each frame `frame_after_ns` after its message."""
    from std_msgs.msg import Int32

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("cdr", "cdr"))
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0, name=k + "/flux", type=FRAME_TYPE, serialization_format="cdr"
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=1, name=topic, type="std_msgs/msg/Int32", serialization_format="cdr"
        )
    )
    for i in range(count):
        at = 1_000_000_000 + i * 100_000_000
        writer.write(topic, serialize_message(Int32(data=i)), at)
        f = FluxFrame(format_version=FORMAT)
        f.flux_topic, f.fingerprint, f.codec = k, FINGERPRINT, "raw"
        f.meta = struct.pack("<IIBBQ", 4096, 4, 0, 1, 16)
        f.data = bytes([i]) * 16
        writer.write(k + "/flux", serialize_message(f), at + frame_after_ns)
    del writer


# Each loop starts the ROS topics and the flux channels from the bag's start at once, so every
# frame keeps its place between the ROS messages on every loop. The stock player takes up to
# 100 ms to fill its queue at each loop's start.
def test_play_loops_the_ros_topics_and_the_flux_channels_together(node, tmp_path):
    from std_msgs.msg import Int32

    k, topic = key("loop_both"), key("loop_both_ros")
    bag = str(tmp_path / "bag")
    write_bag_with_ros(bag, k, topic, 4, frame_after_ns=50_000_000)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    with listening(topic, Int32) as msgs:
        # -d: the ROS subscription is matched before the first message.
        play = subprocess.Popen(
            command("play", bag, "-l", "-d", "0.5"),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        events = []
        end = time.monotonic() + 15
        while len(events) < 12 and time.monotonic() < end:
            frame = sub.take_blocking(0.02)
            if frame is not None:
                events.append((time.monotonic(), f"F{int(frame.array.copy()[0])}"))
        play.send_signal(signal.SIGINT)
        assert play.wait(timeout=30) == 0
        events += [(t, f"R{m.data}") for t, m in list(msgs)]
    order = [name for _, name in sorted(events)]
    want = [f"{kind}{i}" for _ in range(3) for i in range(4) for kind in "RF"]
    assert order[: len(want)] == want, order


# --clock: the player's /clock runs on the bag's time while the flux frames play, at the rate
# asked. Remapped so that no other /clock on the network reaches the test.
def test_play_publishes_the_clock_while_the_flux_frames_play(node, tmp_path):
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    k, clock = key("clock"), key("clock_topic")
    bag = str(tmp_path / "bag")
    frame_bag(bag, k, 10)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    with listening(clock, Clock, qos_profile_sensor_data) as clocks:
        play = subprocess.Popen(
            command("play", bag, "--clock", "20", "-d", "0.5", "--remap", f"/clock:={clock}"),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        arrivals = []
        while True:
            frame = sub.take_blocking(0.02)
            if frame is not None:
                arrivals.append((time.monotonic(), int(frame.array.copy()[0])))
            elif play.poll() is not None:
                break
        assert play.returncode == 0
        ticks = [(t, c.clock.sec + c.clock.nanosec * 1e-9) for t, c in list(clocks)]
    assert [i for _, i in arrivals] == list(range(10))
    first, last = arrivals[0][0], arrivals[-1][0]
    during = [bag_time for t, bag_time in ticks if first <= t <= last]
    # 0.9 s of frames at 20 Hz.
    assert 12 <= len(during) <= 24, len(during)
    # The last tick before each frame, one period or less behind it; the first frame can come
    # before the first tick.
    for t, i in arrivals[1:]:
        before = [bag_time for at, bag_time in ticks if at <= t]
        assert before and abs(before[-1] - (1.0 + 0.1 * i)) < 0.1, (i, before[-1:])


# Services are ROS only: record_flux records a service's calls next to a flux channel, and
# play_flux --publish-service-requests sends them to the service again, as ros2 bag does.
def test_a_recorded_service_call_is_sent_to_the_service_again(node, tmp_path):
    from rclpy.qos import qos_profile_system_default
    from rclpy.service_introspection import ServiceIntrospectionState
    from rosbag2_interfaces.srv import SetRate

    k, service = key("service_channel"), key("service")
    bag = str(tmp_path / "bag")
    pub = flux.Publisher(node, k, fingerprint=FINGERPRINT, slot_size=4096, slot_count=4)
    with spun_node() as n:
        served = []

        def serve(request, response):
            served.append(request.rate)
            response.success = True
            return response

        server = n.create_service(SetRate, service, serve)
        client = n.create_client(SetRate, service)
        for endpoint in (server, client):
            endpoint.configure_introspection(
                n.get_clock(), qos_profile_system_default, ServiceIntrospectionState.CONTENTS
            )
        rec = record(bag, "--topics", k, "--services", service)
        deadline = time.monotonic() + 10
        while pub.subscriber_count == 0 or not n.count_subscribers(service + "/_service_event"):
            assert time.monotonic() < deadline, "the recorder did not take both within 10 s"
            time.sleep(0.05)
        for i in range(3):
            assert client.call_async(SetRate.Request(rate=float(i + 1)))
            assert pub.publish(np.full(16, i, dtype=np.uint8))
            time.sleep(0.1)
        time.sleep(0.3)
        stop(rec)
        got = messages(bag)
        assert len(got[k + "/flux"][1]) == 3
        assert served == [1.0, 2.0, 3.0]
        served.clear()
        del pub
        gc.collect()
        play = subprocess.run(
            command("play", bag, "--publish-service-requests", "-d", "0.5"),
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert play.returncode == 0, play.stderr
        deadline = time.monotonic() + 5
        while len(served) < 3 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert served == [1.0, 2.0, 3.0]


# rosbag2's message compression holds the flux frames as it holds the ROS messages: what
# record_flux writes plays back and converts.
def test_a_message_compressed_bag_records_plays_and_converts(node, tmp_path):
    from sensor_msgs.msg import Imu
    from sensor_msgs_flux.imu import Imu as FluxImu
    from std_msgs.msg import Int32

    k, topic = key("round_zstd"), key("round_zstd_ros")
    bag, out = str(tmp_path / "bag"), str(tmp_path / "ros")
    pub = flux.Publisher(node, k, fingerprint=FluxImu.FINGERPRINT__, slot_size=4096, slot_count=4)
    ros_pub = node.create_publisher(Int32, topic, 10)
    rec = record(
        bag, "--topics", k, topic, "--compression-mode", "message", "--compression-format", "zstd"
    )
    deadline = time.monotonic() + 10
    while ros_pub.get_subscription_count() == 0 or pub.subscriber_count == 0:
        assert time.monotonic() < deadline, "the recorder did not take both topics within 10 s"
        time.sleep(0.05)
    for i in range(10):
        b = FluxImu.build__(pub)
        b.orientation__w = float(i)
        assert b.commit__() == flux.Published.OK
        ros_pub.publish(Int32(data=i))
        time.sleep(0.02)
    time.sleep(0.2)
    stop(rec)
    node.destroy_publisher(ros_pub)
    del pub
    gc.collect()
    info = rosbag2_py.Info().read_metadata(bag, "")
    assert (info.compression_mode, info.compression_format) == ("MESSAGE", "zstd")

    sub = flux.Subscription(node, k, fingerprint=FluxImu.FINGERPRINT__, qos=flux.QoS(depth=16))
    with listening(topic, Int32) as msgs:
        played = play_into(sub, bag, "-d", "0.5")
        time.sleep(0.2)
        ros_played = [m.data for _, m in list(msgs)]
    assert [FluxImu.View(a).orientation__w for _, _, a in played] == [float(i) for i in range(10)]
    assert ros_played == list(range(10))

    convert(bag, out)
    got = messages(out)
    assert got[k][0] == "sensor_msgs/msg/Imu"
    imus = [deserialize_message(data, Imu) for _, data in got[k][1]]
    assert [m.orientation.w for m in imus] == [float(i) for i in range(10)]
    assert [deserialize_message(data, Int32).data for _, data in got[topic][1]] == list(range(10))


def test_play_remaps_a_flux_channel(node, tmp_path):
    k = key("remap")
    bag = str(tmp_path / "bag")
    frame_bag(bag, k, 3)
    sub = flux.Subscription(node, k + "_moved", fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = play_into(sub, bag, "--remap", f"{k}:={k}_moved")
    assert [int(a[0]) for _, _, a in got] == [0, 1, 2]


def test_play_starts_at_the_offset_and_stops_at_the_duration(node, tmp_path):
    k = key("window")
    bag = str(tmp_path / "bag")
    frame_bag(bag, k, 10)
    sub = flux.Subscription(node, k, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
    got = play_into(sub, bag, "--start-offset", "0.35", "--playback-duration", "0.3")
    # From 0.35 s to 0.65 s into the bag: the frames at 0.4, 0.5 and 0.6 s.
    assert [int(a[0]) for _, _, a in got] == [4, 5, 6]


@pytest.mark.parametrize(
    "args, played",
    [
        (["--topics", "{a}"], "a"),
        (["-e", ".*/sel_b"], "b"),
        (["-x", ".*/sel_a"], "b"),
        (["--exclude-topics", "{a}"], "b"),
        (["--topics", "{a}", "--exclude-topics", "{a}"], ""),
    ],
)
def test_play_selects_flux_channels_by_name(node, tmp_path, args, played):
    a, b = key("sel_a"), key("sel_b")
    bag = str(tmp_path / "bag")
    frame = (4096, 4, 0, [16], bytes(16))
    write_bag_channels(bag, {a: [frame] * 3, b: [frame] * 3})
    subs = {
        n: flux.Subscription(node, c, fingerprint=FINGERPRINT, qos=flux.QoS(depth=16))
        for n, c in (("a", a), ("b", b))
    }
    got = {n: [] for n in subs}
    play_taking([taker(s, got[n]) for n, s in subs.items()], bag, *[x.format(a=a) for x in args])
    assert {n for n, frames_got in got.items() if frames_got} == set(played)


def ros_bag(path, topics):
    """A bag of ROS messages, {topic: (type name, [message])}, 0.1 s apart from 1 s."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("cdr", "cdr"))
    for n, (topic, (type_name, msgs)) in enumerate(topics.items()):
        writer.create_topic(
            rosbag2_py.TopicMetadata(id=n, name=topic, type=type_name, serialization_format="cdr")
        )
        for i, m in enumerate(msgs):
            data = m if isinstance(m, bytes) else serialize_message(m)
            writer.write(topic, data, 1_000_000_000 + i * 100_000_000)
    del writer


def sensor_topics():
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
    from std_msgs.msg import String

    def cloud(i):
        m = PointCloud2(height=1, width=1000, point_step=16, row_step=16000, is_dense=True)
        m.header.frame_id = "velodyne"
        m.header.stamp.sec = 100 + i
        m.fields = [
            PointField(name=n, offset=4 * k, datatype=7, count=1) for k, n in enumerate("xyzi")
        ]
        m.data = bytes((i + b) % 256 for b in range(16000))
        return m

    def image(i):
        m = Image(height=4, width=6, encoding="rgb8", step=18)
        m.header.frame_id = "cam"
        m.data = bytes([i] * 72)
        return m

    def jpeg(i):
        m = CompressedImage(format="jpeg")
        m.header.frame_id = "cam"
        m.data = bytes([0xFF, 0xD8, i, 0xFF, 0xD9])
        return m

    return {
        "/points": ("sensor_msgs/msg/PointCloud2", [cloud(i) for i in range(3)]),
        "/image": ("sensor_msgs/msg/Image", [image(i) for i in range(3)]),
        "/image/compressed": ("sensor_msgs/msg/CompressedImage", [jpeg(i) for i in range(3)]),
        "/chatter": ("std_msgs/msg/String", [String(data=f"hi {i}") for i in range(3)]),
    }


def convert_to_flux(bag, out, *topics):
    """`ros2 bag convert_to_flux`, the verb and the program it becomes."""
    return subprocess.run(
        ["ros2", "bag", "convert_to_flux", bag, "-o", out, "--topics", *topics],
        capture_output=True,
        text=True,
    )


# The named ROS topics become flux channels at the same times and convert back to the same
# messages; the other topics are copied.
def test_ros_topics_convert_to_flux_channels_and_back(tmp_path):
    from sensor_msgs_flux.compressed_image import CompressedImage as FluxJpeg
    from sensor_msgs_flux.image import Image as FluxImage
    from sensor_msgs_flux.point_cloud2 import PointCloud2 as FluxCloud

    bag, out, back = (str(tmp_path / n) for n in ("bag", "flux", "back"))
    topics = sensor_topics()
    ros_bag(bag, topics)
    converted = ["/points", "/image", "/image/compressed"]
    run = convert_to_flux(bag, out, *converted)
    assert run.returncode == 0, run.stderr
    got = messages(out)
    assert set(got) == {"/points/flux", "/image/flux", "/image/compressed/flux", "/chatter"}
    fingerprints = {
        "/points": FluxCloud.FINGERPRINT__,
        "/image": FluxImage.FINGERPRINT__,
        "/image/compressed": FluxJpeg.FINGERPRINT__,
    }
    for topic in converted:
        assert got[topic + "/flux"][0] == FRAME_TYPE
        assert [t for t, _ in got[topic + "/flux"][1]] == [t for t, _ in messages(bag)[topic][1]]
        f = deserialize_message(got[topic + "/flux"][1][0][1], FluxFrame)
        assert (f.flux_topic, f.fingerprint, f.codec) == (topic, fingerprints[topic], "raw")
        slot_size, slot_count = struct.unpack_from("<II", bytes(f.meta))
        assert slot_size >= len(f.data) and slot_count == 12
    convert(out, back)
    types = {topic: type(msgs[0]) for topic, (_, msgs) in topics.items()}
    assert decoded(back, types) == decoded(bag, types)


def test_a_converted_cloud_plays_to_a_flux_subscription(node, tmp_path):
    from sensor_msgs_flux.point_cloud2 import PointCloud2 as FluxCloud

    bag, out = str(tmp_path / "bag"), str(tmp_path / "flux")
    k = key("points")
    ros_bag(bag, {k: sensor_topics()["/points"]})
    assert convert_to_flux(bag, out, k).returncode == 0
    sub = flux.Subscription(node, k, fingerprint=FluxCloud.FINGERPRINT__, qos=flux.QoS(depth=16))
    assert len(play_into(sub, out)) == 3


@pytest.mark.parametrize(
    "topic, error",
    [
        ("/nothing", "/nothing is not in the bag"),
        ("/chatter", "/chatter: no flux frame for std_msgs/msg/String"),
        ("/broken", "/broken: "),
    ],
)
def test_convert_to_flux_refuses(tmp_path, topic, error):
    bag, out = str(tmp_path / "bag"), str(tmp_path / "flux")
    topics = sensor_topics()
    # A PointCloud2 cut short: rmw cannot read it back.
    topics["/broken"] = (
        "sensor_msgs/msg/PointCloud2",
        [serialize_message(topics["/points"][1][0])[:40]],
    )
    ros_bag(bag, topics)
    run = convert_to_flux(bag, out, topic)
    assert run.returncode == 1
    assert error in run.stderr
