import gc
import os
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.node import Node

import flux

SMALL = {"slot_size": 4096, "slot_count": 4}


def topic(name):
    return f"/t{os.getpid()}_{name}"


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = Node("flux_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_qos_fields_left_out_take_the_core_default():
    d = flux.QoS()
    q = flux.QoS(depth=d.depth + 3)
    assert (q.depth, q.replay, q.max_borrow) == (d.depth + 3, d.replay, d.max_borrow)
    q = flux.QoS(max_borrow=d.max_borrow + 1)
    assert (q.depth, q.replay, q.max_borrow) == (d.depth, d.replay, d.max_borrow + 1)


def test_create_functions_take_the_cpp_order_and_options_only_by_name(node):
    got = []
    pub = flux.create_publisher(node, topic("create"), fingerprint=7, **SMALL)
    sub = flux.create_subscription(node, topic("create"), None, got.append, fingerprint=7)
    pulled = flux.create_subscription(node, topic("create"), flux.QoS(depth=2), None, fingerprint=7)
    assert isinstance(pub, flux.Publisher) and isinstance(sub, flux.Subscription)
    ex = flux.Executor()
    ex.add(sub)
    with pytest.raises(ValueError):
        ex.add(pulled)
    assert pub.publish(b"x") == flux.Published.OK
    assert bytes(pulled.take()) == b"x"
    with pytest.raises(TypeError):
        flux.Publisher(node, topic("positional"), 7)
    with pytest.raises(TypeError):
        flux.Subscription(node, topic("positional"), None, 7)


def test_a_frame_reads_back_as_a_read_only_view(node):
    pub = flux.Publisher(node, topic("rt"), **SMALL)
    sub = flux.Subscription(node, topic("rt"))
    sent = np.arange(12, dtype=np.float32).reshape(3, 4)
    assert pub.publish(sent) == flux.Published.OK
    got = sub.take()
    assert got.dtype == np.float32 and got.shape == (3, 4)
    np.testing.assert_array_equal(got, sent)
    with pytest.raises(ValueError):
        got.array[0, 0] = 1
    assert sub.take() is None


def test_a_frame_converts_as_numpy_asks(node):
    pub = flux.Publisher(node, topic("convert"), **SMALL)
    sub = flux.Subscription(node, topic("convert"))
    assert pub.publish(np.arange(4, dtype=np.float32))
    f = sub.take()
    assert np.shares_memory(np.asarray(f), f.array)
    assert not np.shares_memory(np.array(f), f.array)
    np.testing.assert_array_equal(np.asarray(f, dtype=np.float64), [0, 1, 2, 3])
    assert bytes(f) == f.array.tobytes()
    # DLPack 0.x cannot mark memory read-only, so numpy refuses it; numpy 2 exports to a 1.0
    # consumer, with the flag set.
    with pytest.raises(BufferError):
        f.__dlpack__()
    if np.lib.NumpyVersion(np.__version__) >= "2.0.0":
        with pytest.raises(ValueError):
            np.array(f, dtype=np.float64, copy=False)
        d = np.from_dlpack(f)
        assert np.shares_memory(d, f.array) and not d.flags.writeable
    else:
        with pytest.raises(BufferError):
            np.from_dlpack(f)


def test_bytes_and_every_dtype_round_trip(node):
    pub = flux.Publisher(node, topic("dtypes"), **SMALL)
    sub = flux.Subscription(node, topic("dtypes"), qos=flux.QoS(depth=4, max_borrow=2))
    assert pub.publish(b"abc")
    np.testing.assert_array_equal(sub.take(), np.frombuffer(b"abc", np.uint8))
    for t in ["u1", "i1", "u2", "i2", "u4", "i4", "u8", "i8", "f2", "f4", "f8"]:
        a = np.arange(5).astype(t)
        assert pub.publish(a), t
        got = sub.take()
        assert got.dtype == np.dtype(t), t
        np.testing.assert_array_equal(got, a)
    assert pub.publish(np.float64(2.5))
    assert sub.take().shape == ()


def test_a_held_view_holds_its_slot_until_collected(node):
    # Another subscription of this process keeps the subscriber number, so only the release of
    # the frame can give its slot back.
    pub = flux.Publisher(node, topic("hold"), slot_size=64, slot_count=2)
    keeper = flux.Subscription(node, topic("hold"), qos=flux.QoS(depth=2))
    sub = flux.Subscription(node, topic("hold"), qos=flux.QoS(depth=2, max_borrow=2))
    assert pub.publish(b"a")
    assert pub.publish(b"b")
    held = [sub.take(), sub.take()]
    del sub
    assert pub.publish(b"c") == flux.Published.BACKPRESSURE
    assert bytes(held[0]) == b"a"
    del held
    gc.collect()
    assert pub.publish(b"c")
    assert pub.publish(b"d")
    del keeper


def _from_dlpack(f):
    # NumPy before 2 imports no read-only DLPack array: there the frame's own array stands in.
    if np.lib.NumpyVersion(np.__version__) >= "2.0.0":
        return np.from_dlpack(f)
    return f.array


@pytest.mark.parametrize(
    ("what", "hold"),
    [("array", lambda f: f.array), ("dlpack", _from_dlpack), ("aux", flux.aux)],
)
def test_an_array_outliving_its_subscription_holds_its_slot_until_collected(node, what, hold):
    # Another subscription of this process keeps the subscriber number, so only the release of
    # the frame can give its slot back.
    name = topic(f"outlive_{what}")
    pub = flux.Publisher(node, name, slot_size=64, slot_count=2, aux_size=8)
    keeper = flux.Subscription(node, name, qos=flux.QoS(depth=2))
    sub = flux.Subscription(node, name, qos=flux.QoS(depth=2, max_borrow=2))
    for data in (b"ab", b"cd"):
        loan = pub.loan((2,), "u1")
        loan.aux[:2] = np.frombuffer(data, np.uint8)
        loan.aux_len = 2
        loan.array[:] = list(data)
        assert loan.commit()
    held = [hold(sub.take()), hold(sub.take())]
    del sub
    gc.collect()
    assert pub.publish(b"x") == flux.Published.BACKPRESSURE
    assert [bytes(np.asarray(h)) for h in held] == [b"ab", b"cd"]
    del held
    gc.collect()
    assert pub.publish(b"x")
    assert pub.publish(b"y")
    del keeper


def test_a_loan_publishes_only_on_commit_and_seals_its_arrays(node):
    pub = flux.Publisher(node, topic("loan"), slot_size=64, slot_count=2)
    sub = flux.Subscription(node, topic("loan"), qos=flux.QoS(depth=2))
    loan = pub.loan((2, 3), "f4")
    a = loan.array
    a[:] = 7
    assert sub.take() is None
    assert loan.commit()
    assert not loan
    with pytest.raises(ValueError):
        a[0, 0] = 1
    np.testing.assert_array_equal(sub.take(), np.full((2, 3), 7, np.float32))

    whole = pub.loan()
    assert whole.capacity == 64 and whole.array.shape == (64,)
    whole.array[:3] = [1, 2, 3]
    assert whole.commit(nbytes=3)
    np.testing.assert_array_equal(sub.take(), [1, 2, 3])


def test_a_resized_loan_hands_out_and_commits_its_new_length(node):
    pub = flux.Publisher(node, topic("resize"), slot_size=64, slot_count=2)
    sub = flux.Subscription(node, topic("resize"), qos=flux.QoS(depth=2))
    loan = pub.loan()
    loan.resize(8)
    loan.resize(4)
    assert loan.array.shape == (4,) and loan.capacity == 64
    loan.array[:] = [4, 3, 2, 1]
    assert loan.commit()
    np.testing.assert_array_equal(sub.take(), [4, 3, 2, 1])
    with pytest.raises(RuntimeError, match="already committed"):
        loan.resize(1)
    floats = pub.loan((8,), "f4")
    for bad in (33, 6):  # past the loan, not whole items
        with pytest.raises(ValueError, match="resize"):
            floats.resize(bad)
    floats.resize(8)
    assert floats.array.shape == (2,)
    floats.abort()
    with pytest.raises(ValueError, match="1-D"):
        pub.loan((2, 2), "f4").resize(8)


def test_a_published_reads_as_in_cpp():
    """str() is flux::to_string() of C++."""
    assert str(flux.Published.TOO_LARGE) == "too large"
    assert f"{flux.Published.IN_USE}" == "in use by another thread"


def test_a_loans_aux_bytes_arrive_with_its_frame(node):
    pub = flux.Publisher(node, topic("aux"), slot_size=64, slot_count=2, aux_size=32)
    sub = flux.Subscription(node, topic("aux"), qos=flux.QoS(depth=2))
    assert pub.aux_size == 32
    loan = pub.loan((2,), "u1")
    aux = loan.aux
    assert aux.shape == (32,) and aux.dtype == np.uint8
    aux[:6] = np.frombuffer(b"header", np.uint8)
    loan.aux_len = 6
    loan.array[:] = [1, 2]
    assert loan.commit()
    with pytest.raises(ValueError):
        aux[0] = 1
    got = sub.take()
    np.testing.assert_array_equal(got, [1, 2])
    head = flux.aux(got)
    assert bytes(head) == b"header"
    with pytest.raises(ValueError):
        head[0] = 1
    # The aux view holds the frame: two more loans write the other slot, not this one.
    del got
    gc.collect()
    for _ in range(2):
        loan = pub.loan()
        loan.aux[:6] = np.frombuffer(b"zzzzzz", np.uint8)
        loan.aux_len = 6
        assert loan.commit(nbytes=1)
    assert bytes(head) == b"header"
    del head
    gc.collect()

    loan = pub.loan()
    loan.aux_len = 33
    assert loan.commit() == flux.Published.TOO_LARGE
    sub.take()
    assert pub.publish(b"x")
    assert bytes(flux.aux(sub.take())) == b""
    with pytest.raises(TypeError):
        flux.aux(np.zeros(2))
    with pytest.raises(flux.Error):
        flux.Publisher(node, topic("auxbad"), slot_size=64, slot_count=2, aux_size=1 << 16)


def test_a_refused_commit_ends_the_loan_as_in_cpp(node):
    pub = flux.Publisher(node, topic("loanbad"), slot_size=64, slot_count=2)
    for loan, nbytes in ((pub.loan((4,), "f4"), 3), (pub.loan((2, 2), "f4"), 8)):
        a = loan.array
        assert loan.commit(nbytes=nbytes) == flux.Published.TOO_LARGE
        assert not loan
        with pytest.raises(ValueError):
            a[0] = 1
    # Both slots are back in the ring.
    assert pub.loan() and pub.loan()


def test_publish_refusals_are_those_of_cpp(node):
    pub = flux.Publisher(node, topic("pubbad"), **SMALL)
    assert pub.publish(np.zeros((1,) * 9, np.uint8)) == flux.Published.TOO_LARGE
    for bad in (np.zeros(2, np.complex64), np.zeros(2, bool)):
        with pytest.raises(TypeError):
            pub.publish(bad)
    with pytest.raises(TypeError):
        pub.loan((2,), "c8")


def test_a_loan_in_a_foreign_byte_order_is_refused(node):
    pub = flux.Publisher(node, topic("loanbe"), slot_size=64, slot_count=2)
    with pytest.raises(TypeError):
        pub.publish(np.arange(4, dtype=">u4"))
    with pytest.raises(TypeError, match="native byte order"):
        pub.loan((4,), ">u4")


def test_a_loan_past_the_slot_is_refused(node):
    pub = flux.Publisher(node, topic("loanbig"), slot_size=64, slot_count=2)
    with pytest.raises(ValueError, match="exceeds slot_size"):
        pub.loan((17,), "f4")
    with pytest.raises(ValueError, match="overflows"):
        pub.loan((1 << 62, 8), "u1")
    assert pub.loan((16,), "f4").commit()


def test_a_loan_array_outlives_its_publisher(node):
    pub = flux.Publisher(node, topic("loanlife"), slot_size=1 << 20, slot_count=2)
    loan = pub.loan((16,))
    a = loan.array
    a[:] = 5
    assert loan.commit()
    loan.abort()
    del pub, loan
    gc.collect()
    assert a.sum() == 80
    # The array holds the memory, not the publisher: the topic is free for a new one.
    flux.Publisher(node, topic("loanlife"), slot_size=64, slot_count=2)


@pytest.mark.filterwarnings("ignore:This process .* is multi-threaded")
def test_a_subscription_inherited_across_fork_refuses_to_wait(node):
    pub = flux.Publisher(node, topic("fork"), **SMALL)
    sub = flux.Subscription(node, topic("fork"))
    assert pub.publish(b"a")
    assert sub.take() is not None
    pid = os.fork()
    if pid == 0:
        try:
            sub.take_blocking()
        except flux.UsageError:
            os._exit(0)
        except BaseException:  # the child must not go on into pytest
            os._exit(2)
        os._exit(1)
    _, status = os.waitpid(pid, 0)
    assert os.waitstatus_to_exitcode(status) == 0
    assert pub.publish(b"b")
    assert bytes(sub.take()) == b"b"


def test_misuse_fails_with_its_status(node):
    pub = flux.Publisher(node, topic("misuse"), **SMALL)
    with pytest.raises(flux.Error) as e:
        flux.Publisher(node, topic("misuse"), **SMALL)
    assert e.value.status == flux.Status.PUBLISHER_EXISTS
    with pytest.raises(flux.Error) as e:
        flux.Subscription(node, topic("misuse"), qos=flux.QoS(depth=2, replay=3))
    assert e.value.status == flux.Status.INVALID_ARGUMENT
    assert pub.publish(np.zeros(5000, np.uint8)) == flux.Published.TOO_LARGE
    assert flux.faulted(flux.Published.TOO_LARGE)
    assert not flux.faulted(flux.Published.BACKPRESSURE)


def test_the_publisher_sets_how_many_processes_may_subscribe(node):
    pub = flux.Publisher(node, topic("maxsubs"), max_subscribers=64, **SMALL)
    assert flux.read_channel_stats(pub.signpost_name).max_subscribers == 64
    default = flux.Publisher(node, topic("maxdefault"), max_subscribers=0, **SMALL)
    assert flux.read_channel_stats(default.signpost_name).max_subscribers == 16
    with pytest.raises(flux.Error) as e:
        flux.Publisher(node, topic("maxbad"), max_subscribers=5000, **SMALL)
    assert e.value.status == flux.Status.INVALID_ARGUMENT


def test_subscriber_count_follows_the_subscribing_processes(node):
    pub = flux.Publisher(node, topic("count"), **SMALL)
    assert pub.subscriber_count == 0
    sub = flux.Subscription(node, pub.topic_name)
    assert pub.subscriber_count == 1
    del sub
    assert pub.subscriber_count == 0


def test_topics_resolve_against_the_node(node):
    ns = Node("n", namespace=f"/ns{os.getpid()}")
    pub = flux.Publisher(ns, "cam", **SMALL)
    assert pub.topic_name == f"/ns{os.getpid()}/cam"
    sub = flux.Subscription(node, pub.topic_name)
    assert sub.signpost_name == pub.signpost_name
    ns.destroy_node()


def test_endpoints_are_listed_with_their_node(node):
    pub = flux.Publisher(node, topic("listed"), fingerprint=7, **SMALL)
    sub = flux.Subscription(node, pub.topic_name, fingerprint=7)  # noqa: F841 listed while alive
    (t,) = [t for t in flux.enumerate_topics() if t.signpost == pub.signpost_name]
    assert (t.key, t.key_exact, t.fingerprint) == (pub.topic_name, True, 7)
    assert sorted(e.publisher for e in t.endpoints) == [False, True]
    assert {(e.pid, e.label) for e in t.endpoints} == {
        (os.getpid(), node.get_fully_qualified_name())
    }
    stats = flux.read_channel_stats(pub.signpost_name)
    assert stats.live and stats.slot_size == SMALL["slot_size"]
    assert stats.max_subscribers == flux.DEFAULT_MAX_SUBSCRIBERS
    assert not flux.read_channel_stats(pub.signpost_name + "x").live


def test_take_blocking_waits_for_a_late_publisher(node):
    sub = flux.Subscription(node, topic("late"))
    assert not sub.attached and sub.take() is None
    held = []

    def late():
        time.sleep(0.15)
        held.append(flux.Publisher(node, topic("late"), **SMALL))
        time.sleep(0.15)
        held[0].publish(b"hi")

    t = threading.Thread(target=late)
    t.start()
    got = sub.take_blocking(timeout_sec=2.0)
    t.join()
    assert bytes(got) == b"hi"
    assert sub.take_blocking(timeout_sec=0.01) is None


def test_a_negative_timeout_waits_without_end(node):
    # As rclpy's timeouts: a negative one, like None, waits forever.
    pub = flux.Publisher(node, topic("negative"), **SMALL)
    sub = flux.Subscription(node, topic("negative"))
    got = []
    t = threading.Thread(target=lambda: got.append(sub.take_blocking(-1.0)), daemon=True)
    t.start()
    time.sleep(0.3)
    assert t.is_alive() and not got
    pub.publish(b"late")
    t.join(timeout=5.0)
    assert bytes(got[0]) == b"late"


def test_take_blocking_returns_as_soon_as_a_frame_lands(node):
    pub = flux.Publisher(node, topic("wake"), **SMALL)
    sub = flux.Subscription(node, topic("wake"))
    assert pub.publish(b"0") and sub.take() is not None
    late = []
    for _ in range(9):
        sent = []

        def publish(sent=sent):
            time.sleep(0.02)
            sent.append(time.monotonic())
            pub.publish(b"x")

        t = threading.Thread(target=publish)
        t.start()
        got = sub.take_blocking(timeout_sec=2.0)
        late.append(time.monotonic() - sent[0])
        t.join()
        del got
    # Woken, the wait returns in microseconds; polling, it would sleep out its 100 ms slice.
    assert sorted(late)[4] < 0.02


def test_take_blocking_ends_when_the_context_shuts_down(node):
    # As rclpy's wait_for_message: a shut down context ends the wait, attached or not.
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    other = Node("flux_ctx", context=ctx)
    pub = flux.Publisher(node, topic("ctx_on"), **SMALL)
    attached = flux.Subscription(other, topic("ctx_on"))
    waiting = flux.Subscription(other, topic("ctx_off"))
    got = {}
    threads = [
        threading.Thread(target=lambda: got.update(a=attached.take_blocking())),
        threading.Thread(target=lambda: got.update(w=waiting.take_blocking(3.0))),
    ]
    for t in threads:
        t.start()
    time.sleep(0.15)
    rclpy.shutdown(context=ctx)
    for t in threads:
        t.join(timeout=1)
    alive = [t.is_alive() for t in threads]
    pub.publish(b"x")  # ends the wait if the shutdown did not
    for t in threads:
        t.join()
    assert alive == [False, False]
    assert got == {"a": None, "w": None}


def test_sigterm_ends_a_take_blocking_loop():
    # rclpy's SIGTERM handler shuts the context down; Ctrl-C raises KeyboardInterrupt as before.
    code = (
        "import rclpy, flux\n"
        "rclpy.init()\n"
        "sub = flux.Subscription(rclpy.create_node('term'), '/term_take')\n"
        "print('ready', flush=True)\n"
        "while rclpy.ok():\n"
        "    sub.take_blocking()\n"
        "print('returned', flush=True)\n"
    )
    p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True)
    assert "ready\n" in iter(p.stdout.readline, "")  # the middleware may log to stdout first
    time.sleep(0.2)
    p.send_signal(signal.SIGTERM)
    try:
        out, _ = p.communicate(timeout=5)
    finally:
        p.kill()
    assert p.returncode == 0 and out == "returned\n"


def test_take_blocking_is_none_at_once_while_max_borrow_views_are_held(node):
    pub = flux.Publisher(node, topic("heldtb"), **SMALL)
    sub = flux.Subscription(node, topic("heldtb"), qos=flux.QoS(depth=4, max_borrow=1))
    assert pub.publish(b"a") and pub.publish(b"b")
    held = sub.take()
    start = time.monotonic()
    done = threading.Event()
    t = threading.Thread(target=lambda: (sub.take_blocking(), done.set()), daemon=True)
    t.start()
    assert done.wait(1.0)
    assert sub.take_blocking(timeout_sec=2.0) is None
    assert time.monotonic() - start < 0.5
    del held


def test_two_threads_publish_on_one_publisher_and_neither_is_refused(node):
    """As C++ TwoThreadsPublishOnOnePublisherAndNeitherIsRefused: with concurrent_publish, the
    default, a call that meets another thread's waits for it, and every frame arrives, each
    thread's in the order it sent them. A publish copies without the GIL, which is where the
    other thread's call meets it."""
    each, size = 6, 1 << 18
    pub = flux.Publisher(node, topic("concurrent"), slot_size=size, slot_count=16)
    sub = flux.Subscription(node, topic("concurrent"), qos=flux.QoS(depth=16))
    assert sub.take() is None
    refused = []

    def send(thread, start):
        frame = np.zeros(size, np.uint8)
        frame[0] = thread
        start.wait()
        for n in range(each):
            if n % 2 == 0:
                frame[1] = n
                sent = pub.publish(frame)
            else:
                loan = pub.loan()
                if loan is None:
                    refused.append((thread, n, None))
                    continue
                loan.array[:2] = (thread, n)
                sent = loan.commit(nbytes=2)
            if sent != flux.Published.OK:
                refused.append((thread, n, sent))

    for _ in range(30):
        start = threading.Barrier(2)
        threads = [threading.Thread(target=send, args=(t, start)) for t in range(2)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        got = {0: [], 1: []}
        while (frame := sub.take()) is not None:
            got[int(frame.array[0])].append(int(frame.array[1]))
            del frame
        assert not refused
        assert got == {0: list(range(each)), 1: list(range(each))}
    assert sub.lost == 0


def test_lost_counts_over_the_subscriptions_life(node):
    pub = flux.Publisher(node, topic("lost"), **SMALL)
    sub = flux.Subscription(node, topic("lost"), qos=flux.QoS(depth=1))
    for _ in range(3):
        assert pub.publish(b"a")
    assert sub.take() is not None and sub.lost == 2
    del pub
    gc.collect()
    end = time.monotonic() + 2
    while sub.attached and time.monotonic() < end:
        sub.take()
    assert not sub.attached and sub.lost == 2
    pub = flux.Publisher(node, topic("lost"), **SMALL)
    while not sub.attached and time.monotonic() < end + 2:
        sub.take()
    for _ in range(3):
        assert pub.publish(b"b")
    assert sub.take() is not None and sub.lost == 4


def test_exit_with_a_thread_in_take_blocking_is_quiet(node):
    code = (
        "import threading, time, rclpy, flux\n"
        "rclpy.init()\n"
        "sub = flux.Subscription(rclpy.create_node('quiet'), '/quiet_exit')\n"
        "threading.Thread(target=sub.take_blocking, daemon=True).start()\n"
        "time.sleep(0.2)\n"
    )
    p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=20)
    assert p.returncode == 0 and "leaked" not in p.stderr


def test_a_second_thread_in_one_subscription_is_refused(node):
    sub = flux.Subscription(node, topic("two"))
    # With no publisher, take_blocking stays inside the subscription until its timeout.
    t = threading.Thread(target=sub.take_blocking, kwargs={"timeout_sec": 0.3})
    t.start()
    time.sleep(0.05)
    with pytest.raises(flux.UsageError, match="two threads"):
        sub.take()
    t.join()
    assert sub.take() is None


def test_a_channel_is_seen_only_in_its_ros_domain(node):
    """As DDS keeps ROS domains apart, flux keeps their channels apart: names carry the domain."""
    domain = int(os.environ.get("ROS_DOMAIN_ID") or 0)
    pub = flux.Publisher(node, topic("domain"), **SMALL)
    assert f".d{domain}." in pub.signpost_name
    look = "import flux, sys; print(sys.argv[1] in [t.key for t in flux.enumerate_topics()])"
    for d, seen in ((domain, "True"), (domain + 1, "False")):
        env = dict(os.environ, ROS_DOMAIN_ID=str(d))
        out = subprocess.run(
            [sys.executable, "-c", look, pub.topic_name], env=env, capture_output=True, text=True
        )
        assert out.stdout.strip() == seen, (d, out.stderr)


def test_a_frame_gives_its_ticket_and_commit_time_as_cpp_does(node):
    pub = flux.Publisher(node, topic("ticket"), **SMALL)
    sub = flux.Subscription(node, topic("ticket"), qos=4)
    before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    assert pub.publish(b"a") and pub.publish(b"b")
    first, second = sub.take(), sub.take()
    assert second.ticket == first.ticket + 1
    assert before <= first.publish_ns <= second.publish_ns
    first.release()
    # As an empty flux::Frame.
    assert first.ticket == 0 and first.publish_ns == 0


def test_a_subscription_gives_its_publishers_slots_and_why_it_was_refused(node):
    sub = flux.Subscription(node, topic("slots"), qos=flux.QoS())
    assert (sub.slot_size, sub.slot_count, sub.aux_size, sub.refusal) == (0, 0, 0, "")
    sub.require_publisher_slots(SMALL["slot_count"] + 1)
    pub = flux.Publisher(node, topic("slots"), aux_size=8, **SMALL)
    assert pub.publish(b"x")
    assert sub.take() is None
    assert "slots" in sub.refusal
    fits = flux.Subscription(node, topic("slots"), qos=flux.QoS())
    assert (fits.slot_size, fits.slot_count, fits.aux_size) == (4096, 4, 8)
    assert fits.refusal == ""


def test_an_int_where_a_qos_goes_is_its_depth(node):
    """As C++'s implicit QoS(depth)."""
    sub = flux.create_subscription(node, topic("depth"), 3, None)
    assert sub.qos.depth == 3
    assert flux.Subscription(node, topic("depth"), qos=6).qos.depth == 6
    with pytest.raises(TypeError):
        flux.Subscription(node, topic("depth"), qos="3")


def test_a_host_loan_and_frame_give_their_memory_in_one_call(node):
    """As C++'s AHostLoanAndFrameGiveTheirMemoryInOneCall."""
    pub = flux.Publisher(node, topic("memory"), **SMALL)
    sub = flux.Subscription(node, topic("memory"))
    loan = pub.loan()
    m = loan.memory
    assert (m.device_type, m.device_id, m.device_ptr) == (1, 0, 0)
    assert (m.host_ptr, m.size) == (loan.array.ctypes.data, loan.capacity)
    loan.array[:3] = list(b"abc")
    assert loan.commit(3)
    with pytest.raises(flux.UsageError, match="already committed"):
        _ = loan.memory

    frame = sub.take()
    m = frame.memory
    assert (m.device_type, m.device_id, m.device_ptr) == (1, 0, 0)
    assert (m.host_ptr, m.size) == (frame.array.ctypes.data, 3)
    frame.release()
    with pytest.raises(flux.UsageError, match="already released"):
        _ = frame.memory


def test_a_frame_copies_its_bytes_from_at_into_a_buffer_as_cpp_does(node):
    """Frame::copy_to(at, dst, n), with the buffer giving n."""
    pub = flux.Publisher(node, topic("copy_to"), **SMALL)
    sub = flux.Subscription(node, topic("copy_to"))
    assert pub.publish(b"abcdef")
    frame = sub.take()
    whole = np.zeros(6, np.uint8)
    assert frame.copy_to(whole) is True
    assert bytes(whole) == b"abcdef"
    tail = bytearray(2)
    assert frame.copy_to(tail, at=4)
    assert tail == b"ef"
    assert not frame.copy_to(bytearray(3), at=4)
    with pytest.raises(TypeError):
        frame.copy_to(b"xx")  # read-only
    frame.release()
    with pytest.raises(flux.UsageError, match="already released"):
        frame.copy_to(whole)


def test_a_subscription_says_whether_it_has_a_callback(node):
    assert flux.Subscription(node, topic("has_cb"), callback=print).has_callback is True
    assert flux.Subscription(node, topic("has_cb")).has_callback is False


def test_channel_stats_give_the_storage_kind(node):
    pub = flux.Publisher(node, topic("storage"), **SMALL)
    assert flux.read_channel_stats(pub.signpost_name).storage_kind == 0  # host memory
