import os
import subprocess
import sys

import pytest
from ament_index_python.packages import get_package_prefix

MSG = os.path.join(os.path.dirname(__file__), "msg")

CHILD = """
import sys

import rclpy
from rclpy.node import Node

import flux
from flux_test_flux.plain import Plain
from flux_test_flux.stamped import Stamped

rclpy.init()
node = Node("trace_node", namespace="/trace_ns")
ex = flux.Executor()
for i, kind in enumerate((Stamped, Plain)):
    topic = f"{sys.argv[1]}_{i}"
    pub = flux.Publisher(node, topic, fingerprint=kind.FINGERPRINT__, slot_size=64, slot_count=4)
    sub = flux.Subscription(
        node, topic, fingerprint=kind.FINGERPRINT__, callback=lambda v: ex.cancel()
    )
    ex.add(sub)
    b = kind.build__(pub)
    if kind is Stamped:
        b.set__header__stamp(7, 250)
    assert b.commit__() == flux.Published.OK
    ex.spin()
"""


def trace(tmp_path, child):
    """The trace events, split, of `child` run with a topic name."""
    gen = os.path.join(get_package_prefix("flux_gen"), "lib", "flux_gen", "flux_gen")
    subprocess.run(
        [gen, "--pkg", "flux_test", "--msg", os.path.join(MSG, "Stamped.msg")]
        + ["--msg", os.path.join(MSG, "Plain.msg"), "--out-py", str(tmp_path)],
        check=True,
    )
    log = tmp_path / "trace.log"
    env = dict(
        os.environ,
        # After what is already preloaded (a sanitizer run time), not in its place.
        LD_PRELOAD=" ".join(
            filter(None, [os.environ.get("LD_PRELOAD"), os.environ["FLUX_TRACE_LOG_LIB"]])
        ),
        FLUX_TRACE_LOG=str(log),
        PYTHONPATH=os.pathsep.join([str(tmp_path), os.environ.get("PYTHONPATH", "")]),
    )
    topic = f"/t{os.getpid()}_trace"
    subprocess.run([sys.executable, "-c", child, topic], env=env, check=True, timeout=60)
    return topic, [line.split() for line in log.read_text().splitlines()]


def test_endpoints_frames_and_the_gil_are_traced(tmp_path):
    topic, events = trace(tmp_path, CHILD)

    endpoints = [e for e in events if e[0] == "endpoint_init"]
    assert [(e[2], e[3], e[6], e[7]) for e in endpoints] == [
        ("/trace_ns/trace_node", f"{topic}_{i}", role, "1") for i in "01" for role in "01"
    ]
    stamps = [(e[0], int(e[3])) for e in events if e[0] in ("commit", "take")]
    assert stamps == [
        ("commit", 7 * 10**9 + 250),
        ("take", 7 * 10**9 + 250),
        ("commit", 0),
        ("take", 0),
    ]
    takes = [e[1:3] for e in events if e[0] == "take"]
    assert [e[1:3] for e in events if e[0] == "py_ready"] == takes
    gil = [e[1] for e in events if e[0] == "py_gil"]
    assert gil[:2] == ["0", "1"] and gil.count("0") == gil.count("1")


JOIN = """
import sys
from datetime import timedelta

import rclpy
from rclpy.node import Node

import flux
from flux_test_flux.stamped import Stamped

rclpy.init()
node = Node("trace_node", namespace="/trace_ns")
topics = [f"{sys.argv[1]}_{i}" for i in "ab"]
kind = {"fingerprint": Stamped.FINGERPRINT__}
pubs = [flux.Publisher(node, t, slot_size=64, slot_count=4, **kind) for t in topics]
subs = [flux.Subscription(node, t, **kind) for t in topics]


def send(pub, sec):
    b = Stamped.build__(pub)
    b.set__header__stamp(sec, 0)
    assert b.commit__() == flux.Published.OK


send(pubs[0], 1)
send(pubs[0], 2)
send(pubs[1], 2)


def spin(options):
    ex = flux.Executor()
    runs = []

    def on_frames(frames):
        runs.append(frames)
        if len(runs) == 2:
            ex.cancel()

    join = flux.Join(subs[:1] if options.latest else subs, on_frames, options)
    ex.add(join)
    if options.latest:
        send(pubs[1], 3)
        send(pubs[0], 3)
        send(pubs[0], 4)
    ex.spin()


spin(MODE)
"""


@pytest.mark.parametrize(
    ("mode", "inputs"),
    [
        # Of 1 and 2 against 2: the first set has a's frame alone, though b's is already taken.
        (
            "flux.JoinOptions(key=flux.stamp_of(Stamped), timeout=timedelta(seconds=60))",
            ["a1", "a2", "b2"],
        ),
        # The same latest frame in both runs.
        ("flux.JoinOptions(latest=[subs[1]])", ["a1", "b3", "a2", "b3"]),
    ],
)
def test_a_joins_inputs_are_traced(tmp_path, mode, inputs):
    _, events = trace(tmp_path, JOIN.replace("MODE", mode))
    stamp = {tuple(e[1:3]): int(e[3]) // 10**9 for e in events if e[0] == "take"}
    got = [tuple(e[1:3]) for e in events if e[0] == "callback_input"]
    # Runs that were ready already may follow the cancel.
    got = got[: len(inputs)]
    assert [stamp[g] for g in got] == [int(i[1:]) for i in inputs]
    channels = {i[0] for i in inputs}
    assert len({(i[0], g[0]) for i, g in zip(inputs, got)}) == len(channels)
