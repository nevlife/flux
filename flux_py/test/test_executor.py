import asyncio
import gc
import os
import select
import signal
import subprocess
import sys
import threading
import time
import weakref

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rclpy.experimental import EventsExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import String

import flux

SMALL = {"slot_size": 4096, "slot_count": 4}

ROS_EXECUTORS = [SingleThreadedExecutor, EventsExecutor]


def topic(name):
    return f"/t{os.getpid()}_{name}"


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = Node("flux_exec_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def spin_until(ex, done, limit=3.0):
    """Spins on a thread until `done()` or `limit` seconds, then stops."""
    t = threading.Thread(target=ex.spin)
    t.start()
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.005)
    ex.cancel()
    t.join()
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


def parker_threads():
    count = 0
    for t in os.listdir("/proc/self/task"):
        try:
            with open(f"/proc/self/task/{t}/comm") as comm:
                count += comm.read().strip() == "flux-parker"
        except OSError:  # the thread ended after the listing
            pass
    return count


# Whether flux_ffi was built with the parker threads reopened (FLUX_PARKER_FALLBACK).
REOPENED = os.environ.get("FLUX_TEST_PARKER_FALLBACK") == "ON"


# test_executor_parked runs this file again with FLUX_DISABLE_FUTEX_WAITV set: the fallback a
# kernel below 5.16 takes.
def test_the_wait_takes_the_path_the_environment_chose(node):
    pub = flux.Publisher(node, topic("path"), **SMALL)
    got = []
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("path"), callback=lambda v: got.append(bytes(v))))
    pub.publish(b"x")
    assert spin_until(ex, lambda: got == [b"x"])
    assert (parker_threads() > 0) == ("FLUX_DISABLE_FUTEX_WAITV" in os.environ and REOPENED)


# Filters the main thread before any other starts: futex_waitv answers ENOSYS as on a kernel below
# 5.16. 449 is its number on x86_64 and arm64 alike.
NO_FUTEX_WAITV = """
import ctypes, errno, struct
import flux
code = [(0x20, 0, 0, 0), (0x15, 0, 1, 449), (0x06, 0, 0, 0x00050000 | errno.ENOSYS),
        (0x06, 0, 0, 0x7FFF0000)]
filt = ctypes.create_string_buffer(b"".join(struct.pack("HBBI", *c) for c in code))
prog = struct.pack("HxxxxxxP", len(code), ctypes.addressof(filt))
libc = ctypes.CDLL(None, use_errno=True)
assert libc.prctl(38, 1, 0, 0, 0) == 0  # PR_SET_NO_NEW_PRIVS
assert libc.prctl(22, 2, ctypes.c_char_p(prog), 0, 0) == 0  # PR_SET_SECCOMP, FILTER
try:
    flux.Executor()
except flux.Error as e:
    print(e.status == flux.Status.UNSUPPORTED, e)
"""


@pytest.mark.skipif(REOPENED, reason="flux_ffi has the parker threads reopened")
def test_a_kernel_without_futex_waitv_is_refused_by_its_requirement():
    out = subprocess.run(
        [sys.executable, "-c", NO_FUTEX_WAITV], capture_output=True, text=True, timeout=30
    )
    assert out.returncode == 0, out.stderr
    assert out.stdout.startswith("True ") and "Linux 5.16" in out.stdout


def test_frames_reach_the_callback_without_ros(node):
    pub = flux.Publisher(node, topic("plain"), **SMALL)
    got = []
    ex = flux.Executor()
    sub = flux.Subscription(node, topic("plain"), callback=lambda v: got.append(bytes(v)))
    ex.add(sub)
    pub.publish(b"x")
    assert spin_until(ex, lambda: got == [b"x"])


# Its publisher came up after it, with no place left: only it is left out, logged once, until a
# publisher with room replaces that one.
def test_a_subscription_refused_at_attach_is_left_out_until_its_publisher_restarts(node):
    why, got, got_full = [], [], []
    full = flux.Subscription(node, topic("full"), callback=lambda v: got_full.append(bytes(v)))
    full._left_out = why.append
    pub_ok = flux.Publisher(node, topic("ok"), **SMALL)
    ok = flux.Subscription(node, topic("ok"), callback=lambda v: got.append(bytes(v)))
    pub_full = flux.Publisher(node, topic("full"), max_subscribers=1, **SMALL)
    holder = hold_the_only_place(pub_full)
    ex = flux.Executor()
    ex.add(full)
    ex.add(ok)
    pub_ok.publish(b"x")
    assert spin_until(ex, lambda: got == [b"x"] and why)
    assert len(why) == 1 and not full.attached

    del pub_full
    gc.collect()
    pub_full = flux.Publisher(node, topic("full"), max_subscribers=2, **SMALL)

    def sent():
        pub_full.publish(b"y")
        return got_full

    assert spin_until(ex, sent)
    assert len(why) == 1
    holder.stdin.close()
    holder.wait()


def test_a_subscription_an_executor_serves_refuses_take(node):
    pub = flux.Publisher(node, topic("served"), **SMALL)
    got = []
    ex = flux.Executor()
    sub = flux.Subscription(node, topic("served"), callback=lambda v: got.append(bytes(v)))
    ex.add(sub)
    pub.publish(b"x")
    assert spin_until(ex, lambda: got == [b"x"])
    with pytest.raises(flux.UsageError, match="executor serves"):
        sub.take()


@pytest.mark.parametrize("ros_executor", ROS_EXECUTORS)
def test_flux_and_ros_callbacks_share_the_spin_thread(node, ros_executor):
    pub = flux.Publisher(node, topic(f"mixed_{ros_executor.__name__}"), **SMALL)
    threads = {"frame": set(), "msg": set()}
    sub = flux.Subscription(
        node,
        pub.topic_name,
        callback=lambda v: threads["frame"].add(threading.get_ident()),
    )
    ros_node = Node(f"ros_side_{ros_executor.__name__}")
    ros_node.create_subscription(
        String, topic("ros"), lambda m: threads["msg"].add(threading.get_ident()), 10
    )
    ros_pub = ros_node.create_publisher(String, topic("ros"), 10)
    ex = flux.Executor(ros_executor())
    ex.add(sub)
    ex.add_node(ros_node)
    spinner = []

    def spin():
        spinner.append(threading.get_ident())
        ex.spin()

    t = threading.Thread(target=spin)
    t.start()
    end = time.monotonic() + 3
    while not (threads["frame"] and threads["msg"]) and time.monotonic() < end:
        pub.publish(b"f")
        ros_pub.publish(String())
        time.sleep(0.02)
    ex.cancel()
    t.join()
    ros_node.destroy_node()
    assert threads["frame"] == set(spinner) and threads["msg"] == set(spinner)


# Not MultiThreadedExecutor: its pool runs the timer beside the frames whatever the turn does.
@pytest.mark.parametrize("ros_executor", ROS_EXECUTORS)
def test_frames_that_keep_coming_do_not_starve_ros(node, ros_executor):
    name = ros_executor.__name__
    pub = flux.Publisher(node, topic(f"busy_{name}"), **SMALL)
    frames = []

    def slow(v):
        frames.append(1)
        time.sleep(0.005)

    # Always behind: 5 ms per frame against a frame every 2 ms.
    sub = flux.Subscription(node, pub.topic_name, callback=slow)
    ros_node = Node(f"busy_ros_{name}")
    ticks = []
    ros_node.create_timer(0.01, lambda: ticks.append(1))
    ex = flux.Executor(ros_executor())
    ex.add(sub)
    ex.add_node(ros_node)
    t = threading.Thread(target=ex.spin)
    t.start()
    end = time.monotonic() + 10.0
    while len(frames) < 100 and time.monotonic() < end:
        pub.publish(b"f")
        time.sleep(0.002)
    ex.cancel()
    t.join()
    ros_node.destroy_node()
    # Counted in frame callbacks, not time: a 10 ms timer waits out at most one 5 ms callback, so
    # it runs once per two or three of them.
    assert len(frames) >= 100, f"{len(frames)} frames in 10 s"
    assert len(ticks) >= len(frames) / 4, (len(ticks), len(frames))


def test_a_dispatch_cut_short_finishes_before_the_next_frame(node):
    pub = flux.Publisher(node, topic("cut"), **SMALL)
    got = [[], [], []]
    # 0.8 ms each: the 1 ms turn ends after two of the three, and the third must not wait for
    # the next frame, which would replace its own.
    subs = [
        flux.Subscription(
            node, pub.topic_name, callback=lambda v, g=g: (time.sleep(0.0008), g.append(1))
        )
        for g in got
    ]
    ros_node = Node("cut_ros")
    ex = flux.Executor()
    for sub in subs:
        ex.add(sub)
    ex.add_node(ros_node)
    t = threading.Thread(target=ex.spin)
    t.start()
    while not all(s.attached for s in subs):
        pub.publish(b"f")
        time.sleep(0.01)
    time.sleep(0.05)
    for g in got:
        g.clear()
    for _ in range(30):
        pub.publish(b"f")
        time.sleep(0.02)
    assert eventually_true(lambda: all(len(g) >= 30 for g in got)), [len(g) for g in got]
    ex.cancel()
    t.join()
    ros_node.destroy_node()
    assert [len(g) for g in got] == [30, 30, 30]


def test_a_callback_error_leaves_spin_and_the_next_spin_delivers(node):
    pub = flux.Publisher(node, topic("raise"), **SMALL)
    seen = []

    def cb(v):
        seen.append(bytes(v))
        if len(seen) == 1:
            raise KeyError("first")

    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=cb))
    pub.publish(b"a")
    with pytest.raises(KeyError):
        ex.spin()
    pub.publish(b"b")
    assert spin_until(ex, lambda: seen == [b"a", b"b"])


# cancel() ends spin() at the next callback boundary: the frames behind the callback that called
# it stay for the next spin.
def test_a_cancel_from_a_callback_ends_the_spin_after_that_callback(node):
    pub = flux.Publisher(node, topic("cancel_mid"), **SMALL)
    got = []
    ex = flux.Executor()

    def cb(v):
        got.append(bytes(v))
        if len(got) == 1:
            ex.cancel()

    sub = flux.Subscription(node, pub.topic_name, callback=cb, qos=flux.QoS(depth=4, max_borrow=4))
    ex.add(sub)
    for b in (b"a", b"b", b"c"):
        pub.publish(b)
    # The time limit ends the spin if no callback does.
    ex.spin_until_future_complete(Future(), timeout_sec=10)
    assert got == [b"a"]
    assert spin_until(ex, lambda: got == [b"a", b"b", b"c"])


# The same when the rclpy executor drives the flux passes.
def test_a_cancel_from_a_callback_ends_a_spin_that_has_a_node(node):
    pub = flux.Publisher(node, topic("cancel_node"), **SMALL)
    got = []
    ex = flux.Executor()

    def cb(v):
        got.append(bytes(v))
        if len(got) == 1:
            ex.cancel()

    sub = flux.Subscription(node, pub.topic_name, callback=cb, qos=flux.QoS(depth=4, max_borrow=4))
    ex.add(sub)
    ros_node = Node("cancel_node_ros")
    ex.add_node(ros_node)
    try:
        for b in (b"a", b"b", b"c"):
            pub.publish(b)
        ex.spin_until_future_complete(Future(), timeout_sec=10)
        assert got == [b"a"]
        assert spin_until(ex, lambda: got == [b"a", b"b", b"c"])
    finally:
        ros_node.destroy_node()


def test_a_stop_before_spin_is_held(node):
    ex = flux.Executor()
    ex.cancel()
    ex.spin()

    pub = flux.Publisher(node, topic("held"), **SMALL)
    got = []
    sub = flux.Subscription(
        node, pub.topic_name, callback=got.append, qos=flux.QoS(depth=4, max_borrow=4)
    )
    ros = flux.Executor()
    ros.add(sub)
    ros_node = Node("held_ros")
    ros.add_node(ros_node)
    assert spin_until(ros, lambda: sub.attached)
    for _ in range(3):
        pub.publish(b"f")
    ros.cancel()
    ros.spin()
    ros_node.destroy_node()
    assert got == []


def test_misuse_is_refused(node):
    ex = flux.Executor()
    with pytest.raises(ValueError):
        ex.add(flux.Subscription(node, topic("nocb")))
    ex.add(flux.Subscription(node, topic("cb"), callback=lambda v: ex.cancel()))
    assert len(ex) == 1
    t = threading.Thread(target=ex.spin)
    t.start()
    assert eventually_true(lambda: ex._spinning), "spin() had not started after 3 s"
    with pytest.raises(flux.UsageError):
        ex.add(flux.Subscription(node, topic("late"), callback=print))
    ex.cancel()
    t.join()


def test_an_executor_its_callback_closes_over_is_collected(node):
    def cycle():
        ex = flux.Executor()
        ex.add(flux.Subscription(node, topic("cycle"), callback=lambda v: ex.cancel()))
        return weakref.ref(ex)

    dead = cycle()
    gc.collect()
    assert dead() is None


def test_a_flux_only_spin_ends_when_its_context_shuts_down():
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("flux_only_ctx", context=ctx)
    ex = flux.Executor()
    ex.add(flux.Subscription(other, topic("ctx"), callback=print))
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    time.sleep(0.05)
    rclpy.shutdown(context=ctx)
    t.join(timeout=3)
    assert not t.is_alive()


SPIN = """
import sys
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import flux
rclpy.init()
node = rclpy.create_node("flux_spin_child")
sub = flux.Subscription(node, sys.argv[2], callback=print)
if sys.argv[1].startswith("partitioned"):
    ex = flux.PartitionedExecutor()
    ex.add(sub, MutuallyExclusiveCallbackGroup())
else:
    ex = flux.Executor()
    ex.add(sub)
if sys.argv[1].endswith("node"):
    ex.add_node(node)
"""


@pytest.mark.parametrize("kind", ["executor", "partitioned", "executor_node", "partitioned_node"])
def test_sigterm_ends_a_spin(kind):
    # rclpy's SIGTERM handler shuts the context down without running its on_shutdown callbacks.
    code = SPIN + 'print("ready", flush=True)\nex.spin()\nprint("returned", flush=True)\n'
    p = subprocess.Popen(
        [sys.executable, "-c", code, kind, topic(f"term_{kind}")],
        stdout=subprocess.PIPE,
        text=True,
    )
    assert "ready\n" in iter(p.stdout.readline, "")  # the middleware may log to stdout first
    time.sleep(0.5)
    p.send_signal(signal.SIGTERM)
    sent = time.monotonic()
    try:
        out, _ = p.communicate(timeout=5)
    finally:
        p.kill()
    assert p.returncode == 0 and out == "returned\n"
    assert time.monotonic() - sent < 2.0


SERVE = """
import sys, threading, time
from flux import _flux
sp = _flux.signpost_name(sys.argv[1], _flux.NO_SCHEMA)
pub = _flux._Publisher(sp, sys.argv[1], "n", _flux.NO_SCHEMA, 4096, 4, _flux.MemoryPolicy.DEFAULT)
sub = _flux._Subscription(sp, sys.argv[1], "n", _flux.NO_SCHEMA, _flux.QoS(), _flux.MemoryPolicy.DEFAULT)
ex = _flux._Executor()
ex.add(sub, print, 0)
threading.Thread(target=ex.serve, daemon=True).start()
time.sleep(0.3)
"""


def test_a_daemon_thread_in_serve_outlives_interpreter_exit():
    # Preloaded, an exit handler sleeps once Python has finalized, and the serving thread's next
    # tick tries to take the GIL meanwhile. A tick that lands during finalization is safe either
    # way, hence several runs.
    # After what is already preloaded (a sanitizer run time), not in its place.
    preload = " ".join(filter(None, [os.environ.get("LD_PRELOAD"), os.environ["FLUX_EXIT_DELAY"]]))
    env = dict(os.environ, LD_PRELOAD=preload)
    runs = [
        subprocess.Popen([sys.executable, "-c", SERVE, topic(f"exit{i}")], env=env)
        for i in range(8)
    ]
    assert [p.wait(timeout=20) for p in runs] == [0] * 8


@pytest.mark.parametrize("ros_executor", ROS_EXECUTORS)
def test_frames_reach_a_spin_whose_ros_side_is_busy(node, ros_executor):
    name = topic(f"busyros_{ros_executor.__name__}")
    clock = os.path.join(os.path.dirname(__file__), "clock_pub.py")
    count = 100
    p = subprocess.Popen(
        [sys.executable, clock, name, str(count), "0.01"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    )
    assert "ready\n" in iter(p.stdout.readline, "")  # the middleware may log to stdout first
    got = []
    rex = ros_executor()
    ex = flux.Executor(rex)

    # The spin thread ends the spin itself. This thread cannot be counted on to: under the busy
    # timer it may wait tens of seconds for the GIL, as with a plain rclpy executor.
    def on_frame(v):
        got.append(1)
        if len(got) == count:
            ex.cancel()

    sub = flux.Subscription(node, name, callback=on_frame, qos=flux.QoS(depth=8, max_borrow=4))
    ros_node = Node(f"busy_side_{ros_executor.__name__}")
    ex.add(sub)
    ex.add_node(ros_node)
    t = threading.Thread(target=ex.spin)
    t.start()
    end = time.monotonic() + 3
    while not sub.attached and time.monotonic() < end:
        time.sleep(0.01)
    p.stdin.write("go\n")
    p.stdin.flush()
    late = time.monotonic() + 10  # the frames take 1 s

    def busy():
        if time.monotonic() > late:
            ex.cancel()
        end = time.perf_counter() + 0.001
        while time.perf_counter() < end:
            pass

    # Always ready, so the spin thread holds the GIL nearly all the time.
    ros_node.create_timer(0.0001, busy)
    t.join()
    p.wait(timeout=20)
    ros_node.destroy_node()
    # An rclpy executor that is not shut down keeps the node and its context to process exit.
    rex.shutdown()
    assert len(got) >= 95


def test_a_ros_callback_error_leaves_no_flux_pass_behind(node):
    pub = flux.Publisher(node, topic("stale"), **SMALL)
    ros_node = Node("stale_ros")
    rex = SingleThreadedExecutor()
    ex = flux.Executor(rex)
    outside = []
    ex.add(
        flux.Subscription(node, pub.topic_name, callback=lambda v: outside.append(not ex._spinning))
    )

    def fail():
        pub.publish(b"f")
        # Time for the frame's pass to be queued in rclpy as a task.
        time.sleep(0.05)
        raise KeyError("ros")

    tmr = ros_node.create_timer(0.05, fail)
    ex.add_node(ros_node)
    with pytest.raises(KeyError):
        ex.spin()
    ros_node.destroy_timer(tmr)
    for _ in range(3):
        rex.spin_once(timeout_sec=0.02)
    ros_node.destroy_node()
    assert True not in outside


def test_a_node_already_in_the_given_rclpy_executor_is_spun(node):
    ros_node = Node("prefilled")
    ticks = []
    ros_node.create_timer(0.01, lambda: ticks.append(1))
    rex = SingleThreadedExecutor()
    rex.add_node(ros_node)
    ex = flux.Executor(rex)
    ex.add(flux.Subscription(node, topic("prefilled"), callback=print))
    assert spin_until(ex, lambda: len(ticks) >= 3)
    ros_node.destroy_node()


def test_stop_does_not_wait_for_the_rclpy_task_lock(node):
    ex = flux.Executor()
    ros_node = Node("task_lock")
    ex.add_node(ros_node)
    stopped = threading.Event()
    # A signal handler runs on the thread that may be holding this lock.
    with ex._ros._tasks_lock:
        threading.Thread(target=lambda: (ex.cancel(), stopped.set()), daemon=True).start()
        assert stopped.wait(1)
    ros_node.destroy_node()


def test_two_threads_cannot_spin_at_once(node):
    class SlowCheck(flux.Executor):
        @property
        def _spinning(self):
            spinning = self.__dict__["spinning"]
            time.sleep(0.05)
            return spinning

        @_spinning.setter
        def _spinning(self, v):
            self.__dict__["spinning"] = v

    ex = SlowCheck()
    ex.add(flux.Subscription(node, topic("twice"), callback=print))
    errors = []

    def run():
        try:
            ex.spin()
        except RuntimeError as e:
            errors.append(e)

    threads = [threading.Thread(target=run, daemon=True) for _ in range(2)]
    for t in threads:
        t.start()
    assert eventually_true(lambda: errors), "neither spin() was refused within 3 s"
    ex.cancel()
    for t in threads:
        t.join(timeout=2)
    assert len(errors) == 1 and not any(t.is_alive() for t in threads)


def test_a_shutdown_racing_the_wait_set_ends_spin_quietly():
    class ShutDownInWait(SingleThreadedExecutor):
        # rclpy raises RCLError, not ExternalShutdownException, when a signal shuts the context
        # down while it builds a wait set.
        def spin_once(self, timeout_sec=None):
            rclpy.shutdown(context=self.context)
            raise _rclpy.RCLError("the given context is not valid")

    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("racing_shutdown", context=ctx)
    ex = flux.Executor(ShutDownInWait(context=ctx))
    ex.add_node(other)
    ex.spin()


def test_context_shutdown_ends_spin(node):
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("in_ctx", context=ctx)
    ex = flux.Executor(SingleThreadedExecutor(context=ctx))
    ex.add_node(other)
    t = threading.Thread(target=ex.spin)
    t.start()
    time.sleep(0.05)
    rclpy.shutdown(context=ctx)
    t.join(timeout=3)
    assert not t.is_alive()


def test_a_view_kept_by_a_callback_stays_readable(node):
    pub = flux.Publisher(node, topic("keep"), **SMALL)
    kept = []
    ex = flux.Executor()
    ex.add(
        flux.Subscription(
            node, pub.topic_name, callback=kept.append, qos=flux.QoS(depth=4, max_borrow=3)
        )
    )
    for i in range(3):
        pub.publish(np.full(4, i, np.int32))
        assert spin_until(ex, lambda i=i: len(kept) == i + 1)
    # Three of the four slots are kept, so these all go through the fourth.
    for i in range(8):
        assert pub.publish(np.full(4, 100 + i, np.int32))
    assert [int(v.array[0]) for v in kept] == [0, 1, 2]


def test_a_commit_inside_a_callback_is_published_once_it_returns(node):
    feed = flux.Publisher(node, topic("held_in"), **SMALL)
    out = flux.Publisher(node, topic("held_out"), commit_after_callback=True, **SMALL)
    seen = flux.Subscription(node, out.topic_name, qos=flux.QoS(depth=8))
    inside = []

    def stage(_):
        out.publish(b"a")
        loan = out.loan(shape=[1])
        loan.array[0] = ord("b")
        assert loan.commit()
        out.publish(b"c")
        inside.append(seen.take())

    ex = flux.Executor()
    ex.add(flux.Subscription(node, feed.topic_name, callback=stage))
    feed.publish(b"x")
    assert spin_until(ex, lambda: inside)
    assert inside == [None]
    assert [bytes(seen.take()) for _ in range(3)] == [b"a", b"b", b"c"]


def test_a_callback_that_raises_publishes_nothing_it_held(node):
    feed = flux.Publisher(node, topic("held_raise_in"), **SMALL)
    out = flux.Publisher(node, topic("held_raise"), commit_after_callback=True, **SMALL)
    seen = flux.Subscription(node, out.topic_name, qos=flux.QoS(depth=8))

    def stage(_):
        out.publish(b"a")
        raise KeyError("stage")

    ex = flux.Executor()
    ex.add(flux.Subscription(node, feed.topic_name, callback=stage))
    feed.publish(b"x")
    with pytest.raises(KeyError):
        ex.spin()
    assert seen.take() is None
    out.publish(b"b")
    assert bytes(seen.take()) == b"b"


def test_a_join_runs_once_every_input_has_a_frame_and_takes_the_oldest(node):
    pa = flux.Publisher(node, topic("join_a"), **SMALL)
    pb = flux.Publisher(node, topic("join_b"), **SMALL)
    a = flux.Subscription(node, pa.topic_name)
    b = flux.Subscription(node, pb.topic_name)
    runs = []
    ex = flux.Executor()
    join = flux.Join([a, b], lambda f: runs.append((bytes(f[0]), bytes(f[1]))))
    ex.add(join)
    pa.publish(b"a1")
    pa.publish(b"a2")
    assert not spin_until(ex, lambda: runs, limit=0.1)
    pb.publish(b"b1")
    pb.publish(b"b2")
    assert spin_until(ex, lambda: len(runs) == 2)
    assert runs == [(b"a1", b"b1"), (b"a2", b"b2")]
    assert join.stats == flux.JoinStats(sets=2)


def test_a_join_refuses_inputs_it_cannot_serve(node):
    a = flux.Subscription(node, topic("join_r_a"))
    b = flux.Subscription(node, topic("join_r_b"))
    with_cb = flux.Subscription(node, topic("join_r_c"), callback=lambda v: None)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a], print)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, a], print)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, with_cb], print)
    with pytest.raises(flux.InvalidArgument, match="2 to 16"):
        flux.Join([flux.Subscription(node, topic(f"join_r_{i}")) for i in range(17)], print)
    with pytest.raises(TypeError):
        flux.Join([a, b], None)


def test_an_explicit_scope_commits_on_return_and_drops_on_an_exception(node):
    out = flux.Publisher(node, topic("scope"), commit_after_callback=True, **SMALL)
    seen = flux.Subscription(node, out.topic_name, qos=flux.QoS(depth=8))
    with flux.callback_scope():
        out.publish(b"a")
        assert seen.take() is None
    assert bytes(seen.take()) == b"a"
    with pytest.raises(KeyError), flux.callback_scope():
        out.publish(b"b")
        raise KeyError("callback")
    assert seen.take() is None

    @flux.callback_scope
    def tick(fail):
        out.publish(b"c")
        assert seen.take() is None
        if fail:
            raise KeyError("tick")

    tick(False)
    assert bytes(seen.take()) == b"c"
    with pytest.raises(KeyError):
        tick(True)
    assert seen.take() is None


def test_an_explicit_scope_inside_a_flux_callback_joins_its_scope(node):
    feed = flux.Publisher(node, topic("scope_in"), **SMALL)
    out = flux.Publisher(node, topic("scope_out"), commit_after_callback=True, **SMALL)
    seen = flux.Subscription(node, out.topic_name, qos=flux.QoS(depth=8))
    inside = []

    def stage(_):
        with flux.callback_scope():
            out.publish(b"a")
        inside.append(seen.take())

    ex = flux.Executor()
    ex.add(flux.Subscription(node, feed.topic_name, callback=stage))
    feed.publish(b"x")
    assert spin_until(ex, lambda: inside)
    assert inside == [None]
    assert bytes(seen.take()) == b"a"


def test_a_join_with_a_latest_input_runs_on_every_frame_of_the_others(node):
    pa = flux.Publisher(node, topic("joinl_a"), **SMALL)
    pp = flux.Publisher(node, topic("joinl_p"), **SMALL)
    a = flux.Subscription(node, pa.topic_name)
    pose = flux.Subscription(node, pp.topic_name)
    runs = []
    ex = flux.Executor()
    ex.add(flux.Join([a], lambda f: runs.append((bytes(f[0]), bytes(f[1]))), latest=[pose]))
    pa.publish(b"a0")
    assert not spin_until(ex, lambda: runs, limit=0.1)
    pp.publish(b"p1")
    assert spin_until(ex, lambda: len(runs) == 1)
    pp.publish(b"p2")
    pp.publish(b"p3")
    assert not spin_until(ex, lambda: len(runs) > 1, limit=0.1)
    pa.publish(b"a1")
    pa.publish(b"a2")
    assert spin_until(ex, lambda: len(runs) == 3)
    assert runs == [(b"a0", b"p1"), (b"a1", b"p3"), (b"a2", b"p3")]


def test_a_join_hands_its_latest_frames_after_the_others(node):
    pubs = [flux.Publisher(node, topic(f"joino_{k}"), **SMALL) for k in "abpq"]
    a, b, p, q = (flux.Subscription(node, pub.topic_name) for pub in pubs)
    runs = []
    ex = flux.Executor()
    ex.add(flux.Join([a, b], lambda f: runs.append([bytes(x) for x in f]), latest=[p, q]))
    for pub, data in zip(pubs, (b"a", b"b", b"p", b"q"), strict=True):
        pub.publish(data)
    assert spin_until(ex, lambda: runs)
    assert runs == [[b"a", b"b", b"p", b"q"]]


def test_a_join_refuses_latest_inputs_alone_and_one_that_is_also_consumed(node):
    a = flux.Subscription(node, topic("joinl_r_a"))
    b = flux.Subscription(node, topic("joinl_r_b"))
    with pytest.raises(flux.InvalidArgument):
        flux.Join([], print, latest=[a, b])
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, b], print, latest=[b])
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a], print)


def join_by_key(node, name, timeout_sec, runs, key=lambda f: int(bytes(f)), tolerance_sec=0.0):
    pubs = [flux.Publisher(node, topic(f"{name}_{k}"), **SMALL) for k in "ab"]
    subs = [flux.Subscription(node, p.topic_name, qos=flux.QoS(depth=4)) for p in pubs]
    ex = flux.Executor()

    def record(frames):
        runs.append(tuple(f if f is None else bytes(f) for f in frames))

    join = flux.Join(subs, record, key=key, tolerance_sec=tolerance_sec, timeout_sec=timeout_sec)
    ex.add(join)
    return pubs, ex, join


def test_a_join_by_key_stays_paired_past_a_missing_frame(node):
    runs = []
    (pa, pb), ex, join = join_by_key(node, "joink", 60.0, runs)
    for n in (b"1", b"2", b"3"):
        pa.publish(n)
    pb.publish(b"1")
    pb.publish(b"3")
    assert spin_until(ex, lambda: len(runs) == 3)
    assert runs == [(b"1", b"1"), (b"2", None), (b"3", b"3")]
    assert join.stats == flux.JoinStats(sets=3)


@pytest.mark.parametrize("with_node", [False, True])
def test_a_join_by_key_runs_at_its_timeout_and_drops_the_late_frame(node, with_node):
    runs = []
    (pa, pb), ex, join = join_by_key(node, f"joinkt{with_node:d}", 0.2, runs)
    if with_node:
        ex.add_node(node)
    sent = time.monotonic()
    pa.publish(b"1")
    assert spin_until(ex, lambda: runs)
    assert 0.2 <= time.monotonic() - sent < 1
    pb.publish(b"1")
    pa.publish(b"2")
    pb.publish(b"2")
    assert spin_until(ex, lambda: len(runs) == 2)
    assert runs == [(b"1", None), (b"2", b"2")]
    assert join.stats == flux.JoinStats(sets=2, timed_out=1, late=1)


def test_a_join_by_key_does_not_wait_for_an_input_with_no_publisher(node):
    runs = []
    pubs, ex, join = join_by_key(node, "joinkg", 60.0, runs)
    pubs[0].publish(b"1")
    pubs[1].publish(b"1")
    assert spin_until(ex, lambda: runs)
    del pubs[1]
    pubs[0].publish(b"2")
    assert spin_until(ex, lambda: len(runs) == 2)
    assert runs[1] == (b"2", None)
    assert join.stats == flux.JoinStats(sets=2, without_publisher=1)


def test_a_join_by_key_pairs_within_the_tolerance_and_drops_a_frame_with_no_key(node):
    runs = []
    (pa, pb), ex, join = join_by_key(
        node,
        "joinkw",
        60.0,
        runs,
        key=lambda f: None if bytes(f) == b"?" else int(bytes(f)) * 1000,
        tolerance_sec=10e-6,
    )
    pa.publish(b"?")
    pa.publish(b"100")
    pb.publish(b"93")
    pa.publish(b"200")
    pb.publish(b"211")
    pa.publish(b"300")
    assert spin_until(ex, lambda: len(runs) == 3)
    assert runs == [(b"100", b"93"), (b"200", None), (None, b"211")]
    assert join.stats == flux.JoinStats(sets=3, no_key=1)


def test_a_join_by_key_with_no_timeout_waits_for_a_live_publisher(node):
    runs = []
    pubs, ex, join = join_by_key(node, "joinkn", None, runs)
    pubs[0].publish(b"1")
    assert not spin_until(ex, lambda: runs, limit=0.3)
    del pubs[1]
    assert spin_until(ex, lambda: runs)
    assert runs == [(b"1", None)]
    assert join.stats == flux.JoinStats(sets=1, without_publisher=1)


def test_a_joins_stats_are_zero_until_it_is_added_and_then_those_of_its_last_executor(node):
    pubs = [flux.Publisher(node, topic(f"joinks_{k}"), **SMALL) for k in "ab"]
    subs = [flux.Subscription(node, p.topic_name) for p in pubs]
    runs = []
    join = flux.Join(subs, runs.append, key=lambda f: int(bytes(f)))
    assert join.stats == flux.JoinStats()
    ex = flux.Executor()
    ex.add(join)
    for p in pubs:
        p.publish(b"1")
    assert spin_until(ex, lambda: runs)
    assert join.stats == flux.JoinStats(sets=1)
    del ex
    ex = flux.Executor()
    ex.add(join)
    assert join.stats == flux.JoinStats()
    for p in pubs:
        p.publish(b"2")
    assert spin_until(ex, lambda: len(runs) == 2)
    assert join.stats == flux.JoinStats(sets=1)


def test_stamp_of_needs_an_adapter_with_a_header():
    with pytest.raises(TypeError, match="header"):
        flux.stamp_of(type("Bare", (), {"View": object}))


def test_a_join_by_key_refuses_what_it_cannot_pair_by(node):
    a, b, c = (flux.Subscription(node, topic(f"joink_r_{k}")) for k in "abc")
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, b], print, tolerance_sec=1.0)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, b], print, timeout_sec=1.0)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, b], print, key=int, tolerance_sec=-1.0)
    with pytest.raises(flux.InvalidArgument):
        flux.Join([a, b], print, latest=[c], key=int, timeout_sec=1.0)
    with pytest.raises(TypeError):
        flux.Join([a, b], print, key=1, timeout_sec=1.0)
    (pa, _), ex, _ = join_by_key(node, "joink_neg", 1.0, [], key=lambda f: -1)
    pa.publish(b"1")
    with pytest.raises(TypeError, match="key"):
        ex.spin()


class _NotesAsks:
    """An executor core that notes each ask(), which a tick does not make."""

    def __init__(self, core):
        self._core = core
        self.asked = threading.Event()

    def ask(self):
        self.asked.set()
        self._core.ask()

    def __getattr__(self, name):
        return getattr(self._core, name)


class AsksOnly(flux.Executor):
    """Looks at its end in a flux-only spin only once something asked it to: a spin nothing asks
    runs on where flux.Executor ends it a tick late, so the test needs no clock."""

    def __init__(self, rclpy_executor=None):
        super().__init__(rclpy_executor)
        self._flux = _NotesAsks(self._flux)

    def _alone(self, future, end):
        return not self._flux.asked.is_set() or super()._alone(future, end)


class NotesWaits(SingleThreadedExecutor):
    """Notes the timeout of each rclpy wait, and when each one that ran out ended."""

    def __init__(self, context):
        super().__init__(context=context)
        self.timeouts = []
        self.ran_out = []

    def wait_for_ready_callbacks(self, *args, **kwargs):
        self.timeouts.append(args[0])
        try:
            return super().wait_for_ready_callbacks(*args, **kwargs)
        except TimeoutException:
            self.ran_out.append(time.monotonic())
            raise


def future_spin(node, with_node):
    ex = AsksOnly(NotesWaits(node.context) if with_node else None)
    if with_node:
        ex.add_node(node)
    return ex


def spin_future(ex, future, timeout_sec, limit=10.0):
    """spin_until_future_complete() on a thread, cancelled if it has not ended after `limit` s."""
    t = threading.Thread(
        target=ex.spin_until_future_complete, args=(future, timeout_sec), daemon=True
    )
    t.start()
    t.join(limit)
    if t.is_alive():
        ex.cancel()
        t.join(limit)
        pytest.fail(f"spin_until_future_complete had not ended after {limit} s")


@pytest.mark.parametrize("with_node", [False, True])
def test_spin_until_future_complete_ends_once_a_callback_completes_it(node, with_node):
    """At once, not at the next tick or rclpy wait, which is when the loop asks on its own."""
    pub = flux.Publisher(node, topic(f"future{with_node:d}"), **SMALL)
    future = Future()
    done_at = []

    def complete(frame):
        done_at.append(time.monotonic())
        future.set_result(bytes(frame))

    ex = future_spin(node, with_node)
    ex.add(flux.Subscription(node, pub.topic_name, callback=complete))
    threading.Timer(0.13, pub.publish, args=(b"x",)).start()
    # No timeout: nothing but the callback's completion asks a flux-only spin to look.
    spin_future(ex, future, None)
    assert future.result() == b"x"
    if with_node:
        assert [t for t in ex._ros.ran_out if t > done_at[0]] == [], "an rclpy wait ran out"


def test_spin_until_future_complete_ends_once_a_ros_callback_completes_it(node):
    other = Node("flux_exec_future")
    future = Future()
    other.create_timer(0.01, lambda: future.done() or future.set_result("tick"))
    ex = flux.Executor()
    ex.add_node(other)
    ex.spin_until_future_complete(future, timeout_sec=5)
    other.destroy_node()
    assert future.result() == "tick"


@pytest.mark.parametrize("with_node", [False, True])
def test_spin_until_future_complete_ends_at_its_timeout_in_seconds(node, with_node):
    ex = future_spin(node, with_node)
    ex.add(flux.Subscription(node, topic(f"never{with_node:d}"), callback=print))
    start = time.monotonic()
    spin_future(ex, Future(), 0.05)
    assert time.monotonic() - start >= 0.05
    if with_node:
        assert max(ex._ros.timeouts) <= 0.05, ex._ros.timeouts


def test_spin_until_future_complete_returns_at_once_for_a_done_or_cancelled_future(node):
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("donefuture"), callback=print))
    done = Future()
    done.set_result(1)
    ex.spin_until_future_complete(done)
    cancelled = Future()
    cancelled.cancel()
    ex.spin_until_future_complete(cancelled)
    later = Future()
    threading.Timer(0.05, later.cancel).start()
    ex.spin_until_future_complete(later, timeout_sec=5)
    assert later.cancelled()


def test_a_future_done_after_its_spin_ended_does_not_end_the_next_spin(node):
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("latefuture"), callback=print))
    future = Future()
    ex.spin_until_future_complete(future, timeout_sec=0.01)
    future.set_result(1)
    t = threading.Thread(target=ex.spin)
    t.start()
    time.sleep(0.3)
    assert t.is_alive()
    ex.cancel()
    t.join()


@pytest.mark.parametrize("with_node", [False, True])
def test_a_zero_timeout_future_spin_runs_the_ready_work_first(node, with_node):
    """As flux::Executor and rclpy: the timeout is looked at after one pass."""
    pub = flux.Publisher(node, topic(f"zero{with_node:d}"), **SMALL)
    got = []
    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=lambda v: got.append(bytes(v))))
    ticks = []
    other = Node("flux_exec_zero")
    timer = other.create_timer(0.001, lambda: ticks.append(1))
    if with_node:
        ex.add_node(other)
        assert eventually_true(lambda: timer.time_until_next_call() <= 0), (
            "the timer never came due"
        )
    pub.publish(b"x")
    ex.spin_until_future_complete(Future(), timeout_sec=0)
    other.destroy_node()
    assert got == [b"x"], "the ready frame did not run"
    assert bool(ticks) == with_node, "the ready ROS timer did not run"


@pytest.mark.parametrize("with_node", [False, True])
def test_a_cancel_held_across_a_future_spin_that_returns_at_once_ends_the_next_spin(
    node, with_node
):
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic(f"held_done{with_node:d}"), callback=print))
    other = Node("flux_exec_held_done")
    if with_node:
        ex.add_node(other)
    ex.cancel()
    done = Future()
    done.set_result(1)
    ex.spin_until_future_complete(done)
    t = threading.Thread(target=ex.spin)
    t.start()
    t.join(5)
    dropped = t.is_alive()
    if dropped:
        ex.cancel()
        t.join()
    other.destroy_node()
    assert not dropped, "the cancel() was dropped: the next spin() ran on for 5 s"


@pytest.mark.parametrize("with_node", [False, True])
def test_a_node_added_while_spinning_is_served(node, with_node):
    """As flux::Executor's add_node(), also on a spin that served flux alone until then."""
    pub = flux.Publisher(node, topic(f"added{with_node:d}"), **SMALL)
    got = []
    ex = flux.Executor()
    # bytes(): a kept Frame holds its slot, and max_borrow of them stop the delivery.
    ex.add(flux.Subscription(node, pub.topic_name, callback=lambda v: got.append(bytes(v))))
    first = Node("flux_exec_first")
    first_ticks = []
    if with_node:
        first.create_timer(0.005, lambda: first_ticks.append(1))
        ex.add_node(first)
    added = Node("flux_exec_added")
    ticks = []
    added.create_timer(0.005, lambda: ticks.append(1))
    t = threading.Thread(target=ex.spin)
    t.start()
    try:
        assert eventually_true(lambda: pub.publish(b"a") and got), "the spin never served a frame"
        ex.add_node(added)
        assert eventually_true(lambda: ticks), "the node added while spinning was not served"
        seen = len(got)
        assert eventually_true(lambda: pub.publish(b"b") and len(got) > seen), (
            "flux frames stopped once the node was added"
        )
        assert t.is_alive()
    finally:
        ex.cancel()
        t.join()
        ex.remove_node(added)
        ex.remove_node(first)
        added.destroy_node()
        first.destroy_node()
    assert bool(first_ticks) == with_node


def test_remove_node_stops_its_ros_callbacks_while_spinning_and_keeps_the_flux_ones(node):
    other = Node("flux_exec_removed")
    ticks = []
    other.create_timer(0.005, lambda: ticks.append(1))
    pub = flux.Publisher(node, topic("removed"), **SMALL)
    got = []
    ex = flux.Executor()
    ex.remove_node(other)  # never added: nothing, as rclpy
    ex.add(flux.Subscription(node, pub.topic_name, callback=got.append))
    ex.add_node(other)
    never = Node("flux_exec_never_added")
    ex.remove_node(never)
    t = threading.Thread(target=ex.spin)
    t.start()
    end = time.monotonic() + 3
    while not ticks and time.monotonic() < end:
        time.sleep(0.005)
    ex.remove_node(other)
    time.sleep(0.05)
    seen = len(ticks)
    pub.publish(b"x")
    time.sleep(0.1)
    assert eventually_true(lambda: got), "the frame published after remove_node() did not arrive"
    ex.cancel()
    t.join()
    other.destroy_node()
    never.destroy_node()
    assert seen > 0 and len(ticks) == seen
    assert len(got) == 1


def wakeups(tid):
    """Each return from a blocking wait is one voluntary context switch of the waiting thread."""
    with open(f"/proc/self/task/{tid}/status") as f:
        for line in f:
            if line.startswith("voluntary_ctxt_switches:"):
                return int(line.split()[1])
    return -1


def idle_wakeups(threads, windows=4, seconds=0.5):
    """[(seconds, {name: wake-ups})] of each of {name: native id} over a few windows, once a spin
    started just now settled. A thread's waits for the GIL and, on PREEMPT_RT, for a contended
    kernel spinlock count too, and load adds those to a window now and then: a bound is asked of
    the best window, per second it took."""
    time.sleep(0.3)
    got = []
    for _ in range(windows):
        t0 = time.monotonic()
        before = {name: wakeups(tid) for name, tid in threads.items()}
        time.sleep(seconds)
        counts = {name: wakeups(tid) - before[name] for name, tid in threads.items()}
        got.append((time.monotonic() - t0, counts))
    return got


def fewest(windows, name, most):
    """Whether one window has at most most(its seconds) wake-ups of `name`."""
    return any(counts[name] <= most(s) for s, counts in windows)


TICK_S = flux._TICK_NS / 1e9


class Spinning:
    def __init__(self, ex):
        self.ex = ex
        self.tid = None
        self.thread = threading.Thread(target=self._run)
        self.thread.start()
        assert eventually_true(lambda: self.tid is not None), "the spin thread had not started"

    def _run(self):
        self.tid = threading.get_native_id()
        self.ex.spin()

    def stop(self):
        self.ex.cancel()
        self.thread.join()


def eventually_true(done, limit=3.0):
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.001)
    return done()


def kernel_ids(*names, limit=3.0):
    """{name: kernel thread id} of the threads with these names, once every one has started."""
    end = time.monotonic() + limit
    while True:
        ids = {
            t.name: t.native_id
            for t in threading.enumerate()
            if t.name in names and t.native_id is not None
        }
        if len(ids) == len(names) or time.monotonic() >= end:
            break
        time.sleep(0.001)
    missing = sorted(set(names) - set(ids))
    assert not missing, f"threads {missing} had not started after {limit} s"
    return ids


def quiet_context():
    """Every rclpy node subscribes to /parameter_events, so a process making nodes on the same
    domain gives an idle executor real work: a wake-up count is taken on a domain of its own."""
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=101 + os.getpid() % 100)
    return ctx


def test_an_idle_spin_with_a_node_sleeps_until_there_is_work():
    ctx = quiet_context()
    idle = Node("flux_idle", context=ctx)
    got = []
    idle.create_subscription(String, topic("idle"), lambda m: got.append(1), 10)
    pub = idle.create_publisher(String, topic("idle"), 10)
    ros = NotesWaits(ctx)
    ex = flux.Executor(ros)
    ex.add_node(idle)
    s = Spinning(ex)

    def fresh_wait():
        # The rclpy wait now begun runs out flux._ROS_LOOK_S later, unless something wakes it.
        began = len(ros.timeouts)
        assert eventually_true(lambda: len(ros.timeouts) > began), "no rclpy wait began"
        return time.monotonic()

    try:
        windows = idle_wakeups({"spin": s.tid, **kernel_ids("flux-bridge", "flux-post")})
        print(f"idle flux.Executor with an rclpy node, (seconds, wake-ups): {windows}")
        # The spin thread's rclpy wait still ends once a second (flux._ROS_LOOK_S).
        assert fewest(windows, "spin", lambda s: s / flux._ROS_LOOK_S + 2), windows
        assert fewest(windows, "flux-bridge", lambda s: 1), windows
        assert fewest(windows, "flux-post", lambda s: 1), windows
        pub.publish(String())
        assert eventually_true(lambda: got == [1])
        # Made while idle: the node wakes its rclpy executor.
        ran = []
        t0 = fresh_wait()
        timer = idle.create_timer(0.002, lambda: ran.append(time.monotonic()))
        assert eventually_true(lambda: ran)
        print(f"timer made while idle: first run after {(ran[0] - t0) * 1000:.1f} ms")
        assert [t for t in ros.ran_out if t0 < t < ran[0]] == [], "the timer waited for a look"
        idle.destroy_timer(timer)
    finally:
        t0 = fresh_wait()
        s.stop()
        ex.remove_node(idle)
        idle.destroy_node()
        rclpy.shutdown(context=ctx)
    assert [t for t in ros.ran_out if t > t0] == [], "stop() waited for a look"


def test_an_idle_flux_only_spin_still_ticks_for_signals_and_its_context(node):
    # Ctrl-C and a context that rclpy's SIGTERM handler shut down are seen at the next tick.
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("idle_flux_only"), callback=print))
    s = Spinning(ex)
    try:
        windows = idle_wakeups({"spin": s.tid})
    finally:
        s.stop()
    print(f"idle flux-only flux.Executor, (seconds, wake-ups): {windows}")
    assert fewest(windows, "spin", lambda s: s / TICK_S + 3), windows


def _readable(ex, seconds):
    return bool(select.select([ex], [], [], seconds)[0])


def _settle(ex):
    while _readable(ex, 0.03):
        assert ex.spin_some() == 0


# The 100 ms look alone makes the descriptor readable: a frame is asked to do it within this, ten
# times over.
SOON = 0.02


# As C++'s TheDescriptorIsReadableOnceAFrameCame.
def test_the_descriptor_is_readable_once_a_frame_came(node):
    pub = flux.Publisher(node, topic("fd"), **SMALL)
    got = []
    ex = flux.Executor()
    assert ex.fileno() == ex.fileno()
    assert _readable(ex, 2.0)
    assert ex.spin_some() == 0
    # Added after the first pass, it asks for one.
    ex.add(flux.Subscription(node, topic("fd"), callback=lambda v: got.append(bytes(v))))
    assert _readable(ex, SOON)
    _settle(ex)
    for i in range(10):
        pub.publish(bytes([i]))
        assert _readable(ex, SOON), i
        assert ex.spin_some() == 1
        _settle(ex)
    assert got == [bytes([i]) for i in range(10)]


def test_an_asyncio_loop_runs_the_callbacks_through_the_descriptor(node):
    pub = flux.Publisher(node, topic("aio"), **SMALL)
    got = []
    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("aio"), callback=lambda v: got.append(time.monotonic())))

    async def run():
        loop = asyncio.get_running_loop()
        loop.add_reader(ex, ex.spin_some)
        sent = []
        try:
            await asyncio.sleep(0.05)
            for i in range(20):
                sent.append(time.monotonic())
                pub.publish(bytes([i]))
                await asyncio.sleep(0.005)
            end = loop.time() + 3.0
            while len(got) < 20 and loop.time() < end:
                await asyncio.sleep(0.005)
        finally:
            loop.remove_reader(ex)
        return sent

    sent = asyncio.run(run())
    assert len(got) == 20
    # Each within the sleep after its publish, not at a 100 ms look.
    assert max(g - s for g, s in zip(got, sent)) < SOON


def test_spin_some_ends_after_its_duration_and_the_descriptor_stays_readable(node):
    pub = flux.Publisher(node, topic("fd_long"), **SMALL)
    got = []

    def cb(v):
        got.append(bytes(v))
        time.sleep(0.02)

    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("fd_long"), callback=cb, qos=3))
    ex.fileno()
    ex.spin_some()
    for i in range(3):
        pub.publish(bytes([i]))
    assert ex.spin_some(max_duration_sec=0.001) == 1
    assert _readable(ex, SOON)
    assert ex.spin_some() == 2
    assert got == [b"\x00", b"\x01", b"\x02"]


def test_a_callback_that_raises_leaves_spin_some_and_the_frames_behind_it_still_come(node):
    pub = flux.Publisher(node, topic("fd_raise"), **SMALL)
    got = []

    def cb(v):
        got.append(bytes(v))
        if len(got) % 2 == 1:
            raise RuntimeError("odd")

    ex = flux.Executor()
    ex.add(flux.Subscription(node, topic("fd_raise"), callback=cb, qos=2))
    ex.fileno()
    _settle(ex)
    for _ in range(10):
        pub.publish(b"a")
        pub.publish(b"b")
        assert _readable(ex, SOON)
        with pytest.raises(RuntimeError, match="odd"):
            ex.spin_some()
        assert _readable(ex, SOON), "the frame behind the one that raised"
        assert ex.spin_some() == 1
        _settle(ex)
    assert got == [b"a", b"b"] * 10


def test_spin_some_and_fileno_are_refused_where_they_cannot_serve(node):
    ex = flux.Executor(SingleThreadedExecutor())
    with pytest.raises(flux.UsageError, match="rclpy"):
        ex.fileno()
    with pytest.raises(flux.UsageError, match="rclpy"):
        ex.spin_some()
    gave = flux.Executor()
    gave.fileno()
    with pytest.raises(flux.UsageError, match="descriptor"):
        gave.add_node(node)
    alone = flux.Executor()
    started = threading.Event()
    alone.add(flux.Subscription(node, topic("fd_busy"), callback=lambda v: None))
    t = threading.Thread(target=lambda: (started.set(), alone.spin()))
    t.start()
    started.wait()
    time.sleep(0.05)
    try:
        with pytest.raises(flux.UsageError, match="spinning"):
            alone.spin_some()
        with pytest.raises(flux.UsageError, match="spinning"):
            alone.fileno()
    finally:
        alone.cancel()
        t.join()
