"""Frame.stamp_ns and the executors' on_callback() hook, as test_ros.cpp and
test_partitioned.cpp check them in C++."""

import os
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node

import flux

SMALL = {"slot_size": 4096, "slot_count": 4}
MSG = os.path.join(os.path.dirname(__file__), "msg")


def topic(name):
    return f"/h{os.getpid()}_{name}"


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = Node("flux_hook_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


@pytest.fixture(scope="module")
def Stamped(tmp_path_factory):  # noqa: N802 the generated class
    out = tmp_path_factory.mktemp("adapters")
    gen = os.path.join(get_package_prefix("flux_gen"), "lib", "flux_gen", "flux_gen")
    subprocess.run(
        [gen, "--pkg", "flux_test", "--msg", os.path.join(MSG, "Stamped.msg"), "--out-py", out],
        check=True,
    )
    sys.path.insert(0, str(out))
    from flux_test_flux.stamped import Stamped

    return Stamped


def spin_until(ex, done, limit=3.0):
    t = threading.Thread(target=ex.spin)
    t.start()
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.005)
    ex.cancel()
    t.join()
    return done()


def text(frame):
    return "-" if frame is None else bytes(frame).decode()


class Hooked:
    """Each hook call with its frames as text, and the order of hooks and callbacks."""

    def __init__(self):
        self.calls = []
        self.latest = []
        self.order = []
        self.thread = None

    def __call__(self, frames, latest, run):
        self.calls.append([text(f) for f in frames])
        self.latest.append(latest)
        self.order.append("hook")
        self.thread = threading.get_ident()
        run()


def test_a_frame_gives_its_header_stamp(node, Stamped):  # noqa: N803
    pub = flux.Publisher(node, topic("stamp"), fingerprint=Stamped.FINGERPRINT__, **SMALL)
    sub = flux.Subscription(node, pub.topic_name, fingerprint=Stamped.FINGERPRINT__)
    for sec in (7, -1):
        b = Stamped.build__(pub)
        b.set__header__stamp(sec, 8)
        assert b.commit__() == flux.Published.OK
    f = sub.take()
    assert f.stamp_ns == 7_000_000_008
    assert flux.stamp_of(Stamped)(f) == f.stamp_ns
    assert sub.take().stamp_ns is None, "a negative stamp"
    bare = flux.Publisher(node, topic("nostamp"), **SMALL)
    untyped = flux.Subscription(node, bare.topic_name)
    bare.publish(b"x")
    g = untyped.take()
    assert g.stamp_ns is None, "a type without a header"
    g.release()
    assert g.stamp_ns is None, "a released frame"


def test_a_callback_hook_runs_each_subscription_callback_with_its_frame(node):
    pub = flux.Publisher(node, topic("hook_sub"), **SMALL)
    hooked = Hooked()
    ran = []

    def callback(f):
        hooked.order.append(text(f))
        ran.append(threading.get_ident())

    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=callback))
    ex.on_callback(hooked)
    pub.publish(b"a")
    pub.publish(b"b")
    assert spin_until(ex, lambda: len(ran) == 2)
    assert hooked.calls == [["a"], ["b"]]
    assert hooked.order == ["hook", "a", "hook", "b"]
    assert hooked.latest == [0, 0]
    assert hooked.thread == ran[0]


def test_a_callback_hook_is_given_a_joins_frames_in_its_order(node):
    pa = flux.Publisher(node, topic("hook_join_a"), **SMALL)
    pb = flux.Publisher(node, topic("hook_join_b"), **SMALL)
    a = flux.Subscription(node, pa.topic_name)
    b = flux.Subscription(node, pb.topic_name)
    runs = []
    ex = flux.Executor()
    ex.add(flux.Join([a, b], lambda f: runs.append([text(x) for x in f])))
    hooked = Hooked()
    ex.on_callback(hooked)
    pb.publish(b"b1")
    pa.publish(b"a1")
    assert spin_until(ex, lambda: runs)
    assert hooked.calls == [["a1", "b1"]] == runs


def test_a_callback_hook_is_given_a_joins_latest_input_after_the_others(node):
    pa = flux.Publisher(node, topic("hook_latest_a"), **SMALL)
    pp = flux.Publisher(node, topic("hook_latest_p"), **SMALL)
    a = flux.Subscription(node, pa.topic_name)
    pose = flux.Subscription(node, pp.topic_name)
    runs = []
    ex = flux.Executor()
    ex.add(flux.Join([a], lambda f: runs.append([text(x) for x in f]), latest=[pose]))
    hooked = Hooked()
    ex.on_callback(hooked)
    pp.publish(b"p1")
    pa.publish(b"a1")
    assert spin_until(ex, lambda: len(runs) == 1)
    pa.publish(b"a2")
    assert spin_until(ex, lambda: len(runs) == 2)
    assert hooked.calls == [["a1", "p1"], ["a2", "p1"]]
    assert hooked.latest == [1, 1]


def test_a_callback_hook_is_given_none_for_a_missing_input(node):
    pubs = [flux.Publisher(node, topic(f"hook_key_{k}"), **SMALL) for k in "ab"]
    subs = [flux.Subscription(node, p.topic_name, qos=flux.QoS(depth=4)) for p in pubs]
    runs = []
    ex = flux.Executor()
    join = flux.Join(
        subs,
        lambda f: runs.append([text(x) for x in f]),
        key=lambda f: int(bytes(f)),
        timeout_sec=0.03,
    )
    ex.add(join)
    hooked = Hooked()
    ex.on_callback(hooked)
    pubs[0].publish(b"1")
    assert spin_until(ex, lambda: runs)
    assert hooked.calls == [["1", "-"]] == runs


def test_a_hook_that_does_not_run_skips_the_callback_and_releases_the_frames(node):
    pub = flux.Publisher(node, topic("hook_skip"), **SMALL)
    ran = []
    hooked = []
    # One frame at a time: a frame the hook left held would stop every later one.
    sub = flux.Subscription(
        node, pub.topic_name, callback=ran.append, qos=flux.QoS(depth=4, max_borrow=1)
    )
    ex = flux.Executor()
    ex.add(sub)
    ex.on_callback(lambda frames, latest, run: hooked.append(1))
    for i in range(1, 4):
        pub.publish(b"x")
        assert spin_until(ex, lambda i=i: len(hooked) == i)
    assert ran == []


def test_an_exception_from_the_hook_or_from_run_leaves_the_spin(node):
    pub = flux.Publisher(node, topic("hook_throw"), **SMALL)
    ran = []
    raise_in = {"hook": True, "callback": False}

    def callback(_):
        ran.append(1)
        if raise_in["callback"]:
            raise KeyError("callback")

    def hook(frames, latest, run):
        if raise_in["hook"]:
            raise ValueError("hook")
        run()

    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=callback))
    ex.on_callback(hook)
    pub.publish(b"x")
    with pytest.raises(ValueError, match="hook"):
        ex.spin()
    assert ran == []
    raise_in.update(hook=False, callback=True)
    pub.publish(b"y")
    with pytest.raises(KeyError):
        ex.spin()
    assert ran == [1]


def test_a_run_called_twice_raises_and_the_callback_runs_once(node):
    pub = flux.Publisher(node, topic("hook_twice"), **SMALL)
    ran = []

    def twice(frames, latest, run):
        run()
        run()

    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=ran.append))
    ex.on_callback(twice)
    pub.publish(b"x")
    with pytest.raises(flux.UsageError, match="twice"):
        ex.spin()
    assert len(ran) == 1


def test_a_run_kept_past_its_hook_raises(node):
    pub = flux.Publisher(node, topic("hook_kept"), **SMALL)
    ran = []
    kept = []
    ex = flux.Executor()
    ex.add(flux.Subscription(node, pub.topic_name, callback=ran.append))
    ex.on_callback(lambda frames, latest, run: kept.append(run))
    pub.publish(b"x")
    assert spin_until(ex, lambda: kept)
    with pytest.raises(flux.UsageError, match="while its hook runs"):
        kept[0]()
    elsewhere = []

    def call_kept():
        try:
            kept[0]()
        except flux.UsageError as e:
            elsewhere.append(str(e))

    t = threading.Thread(target=call_kept)
    t.start()
    t.join()
    assert len(elsewhere) == 1
    assert ran == []


# The hook runs inside the callback's commit scope: what the callback held is published once the
# hook returns, and dropped when the hook raises after run().
def test_a_callback_hook_runs_inside_the_commit_scope(node):
    feed = flux.Publisher(node, topic("hook_held_in"), **SMALL)
    out = flux.Publisher(node, topic("hook_held_out"), commit_after_callback=True, **SMALL)
    seen = flux.Subscription(node, out.topic_name, qos=flux.QoS(depth=8))
    inside = []
    raise_after_run = []

    def hook(frames, latest, run):
        run()
        inside.append(seen.take())
        if raise_after_run:
            raise KeyError("hook")

    ex = flux.Executor()
    ex.add(flux.Subscription(node, feed.topic_name, callback=lambda f: out.publish(bytes(f))))
    ex.on_callback(hook)
    feed.publish(b"a")
    assert spin_until(ex, lambda: inside)
    assert inside == [None]
    assert bytes(seen.take()) == b"a"
    raise_after_run.append(True)
    feed.publish(b"b")
    with pytest.raises(KeyError):
        ex.spin()
    assert seen.take() is None


def test_on_callback_is_refused_twice_without_a_hook_and_while_spinning(node):
    ex = flux.Executor()
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(None)
    ex.on_callback(lambda frames, latest, run: run())
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(lambda frames, latest, run: run())
    other = flux.Executor()
    t = threading.Thread(target=other.spin)
    t.start()
    try:
        end = time.monotonic() + 3
        while not other._spinning and time.monotonic() < end:
            time.sleep(0.005)
        with pytest.raises(flux.UsageError):
            other.on_callback(lambda frames, latest, run: run())
    finally:
        other.cancel()
        t.join()


def partitioned_spin_until(ex, done, limit=3.0):
    error = []

    def run():
        try:
            ex.spin()
        except BaseException as e:  # noqa: B036 asserted below
            error.append(e)

    t = threading.Thread(target=run)
    t.start()
    end = time.monotonic() + limit
    while not done() and time.monotonic() < end:
        time.sleep(0.005)
    ex.cancel()
    t.join()
    assert error == []
    return done()


def test_a_callback_hook_runs_only_the_callbacks_of_its_group(node):
    pa = flux.Publisher(node, topic("pg_a"), **SMALL)
    pb = flux.Publisher(node, topic("pg_b"), **SMALL)
    a_got, b_got, hooked = [], [], []
    group_a = MutuallyExclusiveCallbackGroup()
    group_b = MutuallyExclusiveCallbackGroup()
    ex = flux.PartitionedExecutor()
    ex.add(flux.Subscription(node, pa.topic_name, callback=lambda f: a_got.append(1)), group_a)
    ex.add(flux.Subscription(node, pb.topic_name, callback=lambda f: b_got.append(1)), group_b)

    def hook(frames, latest, run):
        hooked.append(len(frames))
        run()

    ex.on_callback(group_a, hook)
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(group_a, hook)
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(None, hook)
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(group_b, None)
    with pytest.raises(TypeError):
        ex.on_callback(node, hook)
    pa.publish(b"x")
    pb.publish(b"y")
    assert partitioned_spin_until(ex, lambda: a_got and b_got)
    assert hooked == [1]


def test_a_callback_hook_for_a_group_no_thread_serves_is_refused(node):
    ex = flux.PartitionedExecutor()
    ex.add_node(node)
    ex.on_callback(MutuallyExclusiveCallbackGroup(), lambda frames, latest, run: run())
    with pytest.raises(flux.InvalidArgument, match="no thread serves"):
        ex.spin()


def test_a_callback_hook_factory_is_asked_on_each_group_without_a_hook_before_its_start_hook(node):
    """As C++ on_callback(make), with no node: rclpy groups belong to none."""
    pubs = [flux.Publisher(node, topic(f"pm_{n}"), **SMALL) for n in "abc"]
    groups = [MutuallyExclusiveCallbackGroup() for _ in pubs]
    got, hooked, asked, ran = [], [], [], []
    ex = flux.PartitionedExecutor()
    for name, pub, group in zip("abc", pubs, groups, strict=True):
        cb = (lambda name: lambda f: got.append((name, threading.get_ident())))(name)
        ex.add(flux.Subscription(node, pub.topic_name, callback=cb), group)

    def own(frames, latest, run):
        hooked.append("a")
        run()

    def b_hook(frames, latest, run):
        hooked.append("b")
        run()

    def make(n, g):
        asked.append((n, g, threading.get_ident()))
        return b_hook if g is groups[1] else None

    ex.on_callback(groups[0], own)
    ex.on_callback(make)
    ex.on_thread_start(lambda n, g: ran.append((g, threading.get_ident(), len(asked))))
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(make)
    with pytest.raises(flux.InvalidArgument):
        ex.on_callback(None)
    with pytest.raises(TypeError):
        ex.on_callback(groups[2])
    for pub in pubs:
        pub.publish(b"x")
    assert partitioned_spin_until(ex, lambda: len(got) == 3)
    assert hooked == ["a", "b"] or hooked == ["b", "a"]
    assert {(n, g) for n, g, _ in asked} == {(None, groups[1]), (None, groups[2])}
    threads = dict(got)
    for n, g, ident in asked:
        assert ident == threads["abc"[groups.index(g)]]
        (start,) = [r for r in ran if r[0] is g]
        assert start[1] == ident and start[2] >= 1 + [a[1] for a in asked].index(g)
