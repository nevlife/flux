"""The spellings flux replaced to mirror C++ still work until the next release, each with a
DeprecationWarning that names the new one."""

from datetime import timedelta
import os

import pytest
import rclpy
from rclpy.node import Node

import flux

SMALL = {"slot_size": 4096, "slot_count": 4}


def topic(name):
    return f"/old{os.getpid()}_{name}"


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    n = Node("flux_old_spellings")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_the_callback_third_is_the_old_order(node):
    pub = flux.Publisher(node, topic("order"), **SMALL)
    with pytest.warns(DeprecationWarning, match=r"\(node, topic, qos, callback\)"):
        sub = flux.Subscription(node, topic("order"), print, qos=flux.QoS(depth=2))
    assert sub.callback is print and sub.qos.depth == 2
    with pytest.warns(DeprecationWarning, match=r"\(node, topic, qos, callback\)"):
        sub = flux.Subscription(node, topic("order"), None, qos=flux.QoS(depth=3))
    assert sub.callback is None and sub.qos.depth == 3
    with pytest.warns(DeprecationWarning):
        sub = flux.Subscription(node, topic("order"), print)
    assert sub.callback is print and sub.qos.depth == flux.QoS().depth
    del pub


@pytest.mark.filterwarnings("error:flux:DeprecationWarning")
def test_no_call_in_the_new_order_is_taken_for_the_old_one(node):
    for qos in (None, flux.QoS(depth=2), 2):
        sub = flux.Subscription(node, topic("new"), qos, print)
        assert sub.callback is print
        sub = flux.Subscription(node, topic("new"), qos)
        assert sub.callback is None
        sub = flux.Subscription(node, topic("new"), qos, callback=print)
        assert sub.callback is print
    assert flux.Subscription(node, topic("new"), callback=print, qos=2).qos.depth == 2


def test_a_mixed_order_is_refused(node):
    with pytest.raises(TypeError):
        flux.Subscription(node, topic("mixed"), print, flux.QoS())
    with pytest.raises(TypeError):
        flux.Subscription(node, topic("mixed"), print, callback=print)


def test_timeout_sec_and_seconds_are_taken_for_take_blocking(node):
    sub = flux.Subscription(node, topic("timeout"))
    with pytest.warns(DeprecationWarning) as caught:
        assert sub.take_blocking(timeout_sec=0.01) is None
    assert {"pass timeout=", "pass a datetime.timedelta"} <= {
        str(w.message).rpartition("; ")[2] for w in caught
    }
    with pytest.warns(DeprecationWarning, match="timedelta"):
        assert sub.take_blocking(0.01) is None
    with pytest.raises(TypeError):
        sub.take_blocking(timeout=timedelta(0), timeout_sec=0)


def test_seconds_are_taken_for_fence_timeout(node):
    with pytest.warns(DeprecationWarning, match="timedelta"):
        flux.Publisher(node, topic("fence"), fence_timeout=1.0, **SMALL)
    with pytest.warns(DeprecationWarning, match="timedelta"):
        flux.Subscription(node, topic("fence"), fence_timeout=1)
    sub = flux.Subscription(node, topic("fence"))
    with pytest.warns(DeprecationWarning, match="timedelta"):
        sub.set_fence_timeout(0.5)


def test_the_mirror_constructor_arguments_are_taken(node):
    with pytest.warns(DeprecationWarning, match=r"mirror_to_ros\(qos\)"):
        pub = flux.Publisher(node, topic("mirror"), mirror_to_ros=False, **SMALL)
    assert not pub._mirrored
    # A mirror needs a typed channel: the old argument still asks for one.
    with pytest.warns(DeprecationWarning), pytest.raises(flux.Error):
        flux.Publisher(node, topic("mirror_on"), mirror_to_ros=True, mirror_qos=2, **SMALL)


def test_copy_from_takes_the_source_first(node):
    pub = flux.Publisher(node, topic("copy"), **SMALL)
    sub = flux.Subscription(node, topic("copy"))
    loan = pub.loan((4,))
    with pytest.warns(DeprecationWarning, match=r"copy_from\(at, src\)"):
        assert loan.copy_from(b"ab")
    with pytest.warns(DeprecationWarning, match=r"copy_from\(at, src\)"):
        assert loan.copy_from(b"cd", 2)
    assert loan.commit() == flux.Published.OK
    assert bytes(sub.take()) == b"abcd"


@pytest.mark.filterwarnings("error:flux:DeprecationWarning")
def test_copy_from_in_the_new_order_does_not_warn(node):
    pub = flux.Publisher(node, topic("copy_new"), **SMALL)
    sub = flux.Subscription(node, topic("copy_new"))
    loan = pub.loan((4,))
    assert loan.copy_from(0, b"ab") and loan.copy_from(at=2, src=b"cd")
    assert not loan.copy_from(loan.capacity, b"e")
    assert loan.commit() == flux.Published.OK
    assert bytes(sub.take()) == b"abcd"


def test_require_slots_is_require_publisher_slots(node):
    sub = flux.Subscription(node, topic("slots"))
    with pytest.warns(DeprecationWarning, match="require_publisher_slots"):
        sub._require_slots(SMALL["slot_count"] + 1)
    pub = flux.Publisher(node, topic("slots"), **SMALL)
    assert pub.publish(b"x")
    assert sub.take() is None and "slots" in sub.refusal


def test_the_warning_names_the_callers_line(node):
    sub = flux.Subscription(node, topic("line"))
    with pytest.warns(DeprecationWarning) as caught:
        sub.take_blocking(0.0)
    assert {w.filename for w in caught} == {__file__}
