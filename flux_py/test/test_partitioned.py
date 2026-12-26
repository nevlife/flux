import os
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.lifecycle import LifecycleNode
from rclpy.node import Node
from std_msgs.msg import String

import flux

SMALL = {"slot_size": 4096, "slot_count": 4}


def topic(name):
    return f"/q{os.getpid()}_{name}"


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    n = Node("flux_part_test")
    yield n
    n.destroy_node()


def eventually(done, limit=3.0):
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.005)
    return done()


class Spinning:
    """Spins on a thread; stop() ends it and returns what spin() raised, if anything."""

    def __init__(self, ex):
        self.ex = ex
        self.error = None
        self.thread = threading.Thread(target=self._run)
        self.thread.start()

    def _run(self):
        try:
            self.ex.spin()
        except BaseException as e:  # noqa: B036 reported by stop()
            self.error = e

    def stop(self):
        self.ex.cancel()
        self.thread.join()
        return self.error


def test_a_blocked_group_does_not_stall_another(node):
    pa = flux.Publisher(node, topic("a"), **SMALL)
    pb = flux.Publisher(node, topic("b"), **SMALL)
    release = threading.Event()
    a_in, b_got = [], []

    def slow(v):
        a_in.append(1)
        release.wait(3)

    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, pa.topic_name, callback=slow), MutuallyExclusiveCallbackGroup())
    ex.add(
        flux.Subscription(node, pb.topic_name, callback=lambda v: b_got.append(1)),
        MutuallyExclusiveCallbackGroup(),
    )
    s = Spinning(ex)
    pa.publish(b"x")
    assert eventually(lambda: a_in)
    pb.publish(b"y")
    assert eventually(lambda: b_got)
    release.set()
    assert s.stop() is None


def test_a_join_in_a_group_runs_on_its_thread(node):
    pa = flux.Publisher(node, topic("join_a"), **SMALL)
    pb = flux.Publisher(node, topic("join_b"), **SMALL)
    a = flux.Subscription(node, pa.topic_name)
    b = flux.Subscription(node, pb.topic_name)
    runs = []
    ex = flux.PartitionedExecutor()
    group = MutuallyExclusiveCallbackGroup()
    ex.add(flux.Join([a, b], lambda f: runs.append((bytes(f[0]), bytes(f[1])))), group)
    with pytest.raises(flux.InvalidArgument):
        ex.add(flux.Join([a, flux.Subscription(node, topic("join_c"))], print), group)
    s = Spinning(ex)
    pa.publish(b"a")
    pb.publish(b"b")
    assert eventually(lambda: runs)
    assert s.stop() is None
    assert runs == [(b"a", b"b")]


def test_a_lifecycle_node_carries_frames():
    node = LifecycleNode("flux_part_lifecycle")
    pub = flux.Publisher(node, topic("lifecycle"), **SMALL)
    got = []
    ex = flux.PartitionedExecutor()
    ex.add(
        flux.Subscription(node, pub.topic_name, callback=lambda v: got.append(1)),
        MutuallyExclusiveCallbackGroup(),
    )
    ex.add_node(node)
    s = Spinning(ex)
    pub.publish(b"x")
    assert eventually(lambda: got)
    assert s.stop() is None
    node.destroy_node()


def test_groups_and_nodes_get_threads_of_their_own(node):
    pa = flux.Publisher(node, topic("own"), **SMALL)
    seen = {}
    ex = flux.PartitionedExecutor()
    group = MutuallyExclusiveCallbackGroup()
    ex.add(
        flux.Subscription(
            node, pa.topic_name, callback=lambda v: seen.setdefault("flux", threading.get_ident())
        ),
        group,
    )
    node.create_timer(0.005, lambda: seen.setdefault("timer", threading.get_ident()))
    ex.add_node(node)
    hooked = {}
    ex.on_thread_start(group, lambda: hooked.setdefault("group", threading.get_ident()))
    s = Spinning(ex)
    assert eventually(lambda: pa.publish(b"x") and "flux" in seen and "timer" in seen)
    assert s.stop() is None
    assert seen["flux"] != seen["timer"]
    assert hooked["group"] == seen["flux"]


def test_a_flux_group_that_holds_a_ros_entity_is_refused(node):
    group = MutuallyExclusiveCallbackGroup()
    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, topic("mixed"), callback=print), group)
    ex.add_node(node)
    # The node's thread starts after spin() checked the groups, so the entity below comes later.
    started = threading.Event()
    ex.on_thread_start(node, started.set)
    s = Spinning(ex)
    assert started.wait(3), "the node's thread had not started after 3 s"
    node.create_subscription(String, topic("ros"), print, 10, callback_group=group)
    assert eventually(lambda: not s.thread.is_alive())
    assert isinstance(s.stop(), ValueError)


def test_misuse_is_refused(node):
    ex = flux.PartitionedExecutor()
    sub = flux.Subscription(node, topic("misuse"), callback=print)
    with pytest.raises(TypeError):
        ex.add(sub, "group")
    with pytest.raises(ValueError):
        ex.add(sub, ReentrantCallbackGroup())
    with pytest.raises(ValueError):
        ex.add(flux.Subscription(node, topic("nocb")), MutuallyExclusiveCallbackGroup())
    ex.add(sub, MutuallyExclusiveCallbackGroup())
    with pytest.raises(ValueError):
        ex.add(sub, MutuallyExclusiveCallbackGroup())
    ex.on_thread_start(MutuallyExclusiveCallbackGroup(), print)
    with pytest.raises(ValueError):
        ex.spin()


def test_a_callback_error_stops_every_thread_and_reaches_spin(node):
    pa = flux.Publisher(node, topic("raise"), **SMALL)

    def boom(v):
        raise KeyError("in a group")

    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, pa.topic_name, callback=boom), MutuallyExclusiveCallbackGroup())
    ex.add_node(node)
    pa.publish(b"x")
    with pytest.raises(KeyError):
        ex.spin()
    ex.cancel()
    ex.spin()


def test_context_shutdown_ends_spin():
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("in_ctx", context=ctx)
    ex = flux.PartitionedExecutor()
    ex.add_node(other)
    s = Spinning(ex)
    time.sleep(0.05)
    rclpy.shutdown(context=ctx)
    assert eventually(lambda: not s.thread.is_alive())
    assert s.stop() is None


def test_a_flux_only_spin_ends_when_its_context_shuts_down():
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("flux_only_ctx", context=ctx)
    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(other, topic("ctx"), callback=print), MutuallyExclusiveCallbackGroup())
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    time.sleep(0.05)
    rclpy.shutdown(context=ctx)
    t.join(timeout=3)
    assert not t.is_alive()


def test_a_shutdown_racing_a_node_threads_wait_set_ends_spin_quietly(monkeypatch):
    class ShutDownInWait(SingleThreadedExecutor):
        # rclpy raises RCLError, not ExternalShutdownException, when a signal shuts the context
        # down while it builds a wait set.
        def spin_once(self, timeout_sec=None):
            rclpy.shutdown(context=self.context)
            raise _rclpy.RCLError("the given context is not valid")

    monkeypatch.setattr(flux, "SingleThreadedExecutor", ShutDownInWait)
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("racing_shutdown", context=ctx)
    ex = flux.PartitionedExecutor()
    ex.add_node(other)
    ex.spin()


def test_frames_reach_a_group_beside_a_busy_node_thread(node):
    name = topic("busyros")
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
    sub = flux.Subscription(
        node, name, callback=lambda v: got.append(1), qos=flux.QoS(depth=8, max_borrow=4)
    )
    ex = flux.PartitionedExecutor()
    ex.add(sub, MutuallyExclusiveCallbackGroup())
    ex.add_node(node)
    s = Spinning(ex)
    assert eventually(lambda: sub.attached)
    p.stdin.write("go\n")
    p.stdin.flush()
    late = time.monotonic() + 10  # the frames take 1 s

    # The node thread ends the spin itself and is busy no more. This thread cannot be counted on
    # to: beside the busy timer it may wait seconds for the GIL.
    def busy():
        if len(got) == count or time.monotonic() > late:
            ex.cancel()
            return
        end = time.perf_counter() + 0.001
        while time.perf_counter() < end:
            pass

    # Always ready, so the node thread holds the GIL nearly all the time.
    node.create_timer(0.0001, busy)
    s.thread.join()
    assert s.error is None
    p.wait(timeout=20)
    assert len(got) >= 95


def test_a_thread_start_hook_for_every_thread_runs_ahead_of_the_units_own(node):
    """rclpy groups belong to no node: a group's thread gets (None, group), a node's (node, None)."""
    pa = flux.Publisher(node, topic("every"), **SMALL)
    group = MutuallyExclusiveCallbackGroup()
    got = []
    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, pa.topic_name, callback=got.append), group)
    ex.add_node(node)
    ran = []
    ex.on_thread_start(lambda n, g: ran.append(("every", n, g, threading.get_ident())))
    ex.on_thread_start(group, lambda: ran.append(("group", None, group, threading.get_ident())))
    ex.on_thread_start(node, lambda: ran.append(("node", node, None, threading.get_ident())))
    with pytest.raises(flux.InvalidArgument):
        ex.on_thread_start(lambda n, g: None)
    with pytest.raises(flux.InvalidArgument):
        ex.on_thread_start(None)
    with pytest.raises(TypeError):
        ex.on_thread_start(group)
    with pytest.raises(TypeError):
        ex.on_thread_start(group, print, print)
    s = Spinning(ex)
    assert eventually(lambda: len(ran) == 4)
    assert s.stop() is None
    for unit, n, g in (("group", None, group), ("node", node, None)):
        (own,) = [r for r in ran if r[0] == unit]
        (every,) = [r for r in ran if r[0] == "every" and r[3] == own[3]]
        assert (every[1], every[2]) == (n, g)
        assert ran.index(every) < ran.index(own)


def test_a_node_added_while_spinning_has_its_thread_or_is_refused_with_none(node):
    pa = flux.Publisher(node, topic("late_node"), **SMALL)
    group = MutuallyExclusiveCallbackGroup()
    started = []
    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, pa.topic_name, callback=print), group)
    ex.on_thread_start(lambda n, g: started.append(n))
    s = Spinning(ex)
    assert eventually(lambda: started == [None])
    refused = Node("flux_part_refused")
    refused.create_subscription(String, topic("ros_in_flux_group"), print, 10, callback_group=group)
    with pytest.raises(flux.InvalidArgument):
        ex.add_node(refused)
    late = Node("flux_part_late")
    ticks = []
    late.create_timer(0.005, lambda: ticks.append(threading.current_thread().name))
    ex.add_node(late)
    assert eventually(lambda: ticks)
    assert s.stop() is None
    assert started == [None, late]
    assert ticks[0].startswith("flux-n")
    refused.destroy_node()
    late.destroy_node()


def test_a_node_with_a_ros_entity_in_a_reentrant_group_is_refused_as_in_cpp(node):
    """One thread would run its callbacks one by one, and a callback that waits for another of its
    group would deadlock. Refused at spin(), at add_node() while spinning, and once one turns up."""
    at_spin = Node("flux_part_reentrant_at_spin")
    at_spin.create_timer(0.005, print, callback_group=ReentrantCallbackGroup())
    ex = flux.PartitionedExecutor()
    ex.add_node(at_spin)
    s = Spinning(ex)
    try:
        assert eventually(lambda: not s.thread.is_alive()), "spin() ran a Reentrant group"
    finally:
        error = s.stop()
    assert isinstance(error, flux.InvalidArgument), error
    assert "Reentrant" in str(error) and "/flux_part_reentrant_at_spin" in str(error)

    started = []
    ex = flux.PartitionedExecutor()
    ex.on_thread_start(lambda n, g: started.append(n))
    # rclpy puts a Rate's timer in a Reentrant group of the node's; C++ has no such timer.
    rate = node.create_rate(100)
    ex.add_node(node)
    added = Node("flux_part_reentrant_added")
    added.create_subscription(
        String, topic("reentrant"), print, 10, callback_group=ReentrantCallbackGroup()
    )
    s = Spinning(ex)
    try:
        assert eventually(lambda: started == [node]), "an ordinary node was not served"
        with pytest.raises(flux.InvalidArgument, match="Reentrant"):
            ex.add_node(added)
        node.create_timer(0.005, print, callback_group=ReentrantCallbackGroup())
        assert eventually(lambda: not s.thread.is_alive()), "a Reentrant group made later was run"
    finally:
        error = s.stop()
    assert isinstance(error, flux.InvalidArgument) and "Reentrant" in str(error), error
    assert started == [node]
    rate.destroy()
    added.destroy_node()
    at_spin.destroy_node()


class Contended:
    """A lock that tells when a thread waits for it while another holds it."""

    def __init__(self):
        self._lock = threading.Lock()
        self._holder = None
        self.waited = threading.Event()

    def __enter__(self):
        me = threading.get_ident()
        if self._holder not in (None, me):
            self.waited.set()
        self._lock.acquire()
        self._holder = me
        return self

    def __exit__(self, *exc):
        self._holder = None
        self._lock.release()


@pytest.mark.parametrize("call", ["add", "on_thread_start", "on_callback", "add_sync_group"])
def test_a_registration_racing_the_start_of_spin_is_refused_or_seen_by_it(node, call):
    """As C++, which checks and registers under the lock spin() takes. The spin starts from inside
    the call's check, and the call goes on once that spin has read the registrations or waits for
    the call's lock."""
    pa = flux.Publisher(node, topic(f"race_a_{call}"), **SMALL)
    pb = flux.Publisher(node, topic(f"race_b_{call}"), **SMALL)
    first, second = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
    sa = flux.Subscription(node, pa.topic_name, callback=print)
    got, seen = [], []
    # Not the frame: a kept frame keeps its slot, and once four are kept every publish below is
    # refused, so a group thread that took its first frames late would never be seen to.
    sb = flux.Subscription(node, pb.topic_name, callback=lambda v: got.append(1))
    ex = flux.PartitionedExecutor()
    ex.add(sa, first)
    if call == "add_sync_group":
        ex.add(sb, second)
    lock = ex._lock = Contended()
    check, spins = ex._idle, []

    def idle(what):
        check(what)
        if what == "spin":
            return
        spins.append(Spinning(ex))
        assert eventually(lambda: ex._node_threads is not None or lock.waited.is_set()), (
            "spin() neither started nor waited for the call"
        )

    ex._idle = idle
    try:
        try:
            if call == "add":
                ex.add(sb, second)
            elif call == "on_thread_start":
                ex.on_thread_start(lambda n, g: seen.append(g))
            elif call == "on_callback":
                ex.on_callback(lambda n, g: seen.append(g))
            else:
                ex.add_sync_group(sa, sb)
        except flux.UsageError:
            return
        s = spins[0]
        if call == "add":
            assert eventually(lambda: pb.publish(b"x") and got), (
                "the source was neither refused nor run"
            )
        elif call == "on_thread_start" or call == "on_callback":
            assert eventually(lambda: seen == [first]), "the hook was neither refused nor run"
        else:
            assert eventually(lambda: not s.thread.is_alive()), (
                "the synchronizer was neither refused nor checked"
            )
            assert isinstance(s.error, flux.InvalidArgument), s.error
    finally:
        errors = [s.stop() for s in spins]
    assert call == "add_sync_group" or errors == [None]


def test_remove_node_joins_the_nodes_thread_and_leaves_the_groups(node):
    pa = flux.Publisher(node, topic("remove"), **SMALL)
    got = []
    ex = flux.PartitionedExecutor()
    ex.add(
        flux.Subscription(node, pa.topic_name, callback=got.append),
        MutuallyExclusiveCallbackGroup(),
    )
    other = Node("flux_part_removed")
    threads, refused = [], []

    def tick():
        threads.append(threading.current_thread())
        if len(threads) == 1:
            try:
                ex.remove_node(other)
            except flux.UsageError as e:
                refused.append(e)

    other.create_timer(0.005, tick)
    ex.add_node(other)
    ex.on_thread_start(other, lambda: None)
    never = Node("flux_part_never_added")
    ex.remove_node(never)
    s = Spinning(ex)
    assert eventually(lambda: len(threads) > 1)
    assert len(refused) == 1
    ex.remove_node(other)
    assert not threads[0].is_alive()
    seen = len(threads)
    pa.publish(b"x")
    assert eventually(lambda: got)
    assert len(threads) == seen
    assert s.stop() is None
    # Its thread-start hook went with it, so no spin refuses a hook for a node no thread serves.
    s = Spinning(ex)
    time.sleep(0.05)
    assert s.stop() is None
    other.destroy_node()
    never.destroy_node()


def test_remove_node_while_spin_stops_waits_for_the_nodes_thread(node):
    # spin() takes the threads off its table before it joins them; remove_node() meanwhile still
    # returns only once the node's thread has ended.
    other = Node("flux_part_stopping")
    release = threading.Event()
    held, first = [], []

    def hold():
        held.append(threading.current_thread())
        release.wait(30)

    other.create_timer(0.001, hold)
    node.create_timer(0.001, lambda: first.append(threading.current_thread()))
    ex = flux.PartitionedExecutor()
    ex.add_node(node)
    ex.add_node(other)
    s = Spinning(ex)
    calling, removed, alive_on_return = threading.Event(), threading.Event(), []

    def remove():
        calling.set()
        ex.remove_node(other)
        alive_on_return.append(held[0].is_alive())
        removed.set()

    try:
        assert eventually(lambda: held and first)
        ex.cancel()
        # Cancelled only once spin() took every thread off its table.
        assert eventually(lambda: not first[0].is_alive()), "spin() did not stop"
        remover = threading.Thread(target=remove, daemon=True)
        remover.start()
        assert calling.wait(3.0), "the remover did not start"
        # Not returning cannot be waited for: the call gets this long to return early.
        removed.wait(0.2)
        release.set()
        remover.join(20.0)
        if remover.is_alive():
            # The threads it waits for cannot be ended here, nor this process left normally.
            print("remove_node() did not return within 20 s", file=sys.stderr, flush=True)
            os._exit(1)
    finally:
        release.set()
        assert s.stop() is None
        other.destroy_node()
    assert alive_on_return == [False], "remove_node returned while the node's thread ran a callback"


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


def test_idle_node_and_group_threads_sleep_until_there_is_work():
    # Every rclpy node subscribes to /parameter_events, so a process making nodes on the same
    # domain gives an idle executor real work: the count is taken on a domain of its own.
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=101 + os.getpid() % 100)
    idle = Node("flux_part_idle", context=ctx)
    idle.create_subscription(String, topic("idle_ros"), lambda m: None, 10)
    ex = flux.PartitionedExecutor()
    ex.add_node(idle)
    # No publisher has ever come up: the watch's word wakes the group's thread when one does.
    ex.add(
        flux.Subscription(idle, topic("idle_flux"), callback=print),
        MutuallyExclusiveCallbackGroup(),
    )
    t = threading.Thread(target=ex.spin, name="spin")
    t.start()
    try:
        windows = idle_wakeups(kernel_ids("spin", "flux-g0", "flux-n0"))
        print(f"idle flux.PartitionedExecutor, (seconds, wake-ups): {windows}")
        assert fewest(windows, "flux-n0", lambda s: 1), windows
        assert fewest(windows, "flux-g0", lambda s: 2), windows
        # The spinning thread still ticks: nothing announces a context that rclpy's SIGTERM
        # handler shut down, nor a flux group gaining a ROS entity.
        assert fewest(windows, "spin", lambda s: s / (flux._TICK_NS / 1e9) + 3), windows
        ran = []
        t0 = time.monotonic()
        timer = idle.create_timer(0.002, lambda: ran.append(time.monotonic()))
        # A node thread's rclpy wait has no timeout: without a wake the timer never runs.
        assert eventually(lambda: ran)
        print(f"timer made on an idle node thread: first run after {(ran[0] - t0) * 1000:.1f} ms")
        idle.destroy_timer(timer)
    finally:
        ex.cancel()
        t.join()
        idle.destroy_node()
        rclpy.shutdown(context=ctx)
