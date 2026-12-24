"""Executor.on_callback, its hook, PartitionedExecutor.on_callback and Frame.stamp_ns mirror
their flux:: namesakes of the C++ headers: same names, the same parameters in the same order, both
kinds methods."""

import inspect
import re
from pathlib import Path

from ament_index_python.packages import get_package_prefix

import flux

INCLUDE = Path(get_package_prefix("flux_cpp")) / "include" / "flux"


def class_body(header, name):
    """The code of `class name` in `header`, comments taken out."""
    code = re.sub(r"//[^\n]*", "", (INCLUDE / header).read_text())
    m = re.search(rf"\nclass (?:\[\[\w+\]\] )?{name}\b[^;{{]*\{{(.*?)\n\}};", code, re.S)
    assert m, f"class {name} in {header}"
    return m.group(1)


def overloads(body, method):
    """The parameter names of each declaration of `method` in a class body."""
    found = []
    for params in re.findall(
        rf"\b{method}\(([^;{{]*?)\)\s*(?:const\s*)?(?:noexcept\s*)?[;{{-]", body
    ):
        names = []
        for param in filter(None, (p.strip() for p in params.split(","))):
            declared = param.partition("=")[0]
            names.append(re.findall(r"\w+", declared)[-1])
        found.append(names)
    return found


def python_params(method):
    return [p.name for p in list(inspect.signature(method).parameters.values())[1:]]


def test_executor_on_callback_takes_the_cpp_parameters():
    cpp = overloads(class_body("executor.hpp", "Executor"), "on_callback")
    assert cpp == [["hook"]]
    assert python_params(flux.Executor.on_callback) == ["hook"]


# The C++ overload for every group (`make`) has no Python twin, as on_thread_start(ThreadStart).
def test_partitioned_on_callback_takes_the_cpp_parameters_of_the_group_overload():
    cpp = overloads(class_body("partitioned_executor.hpp", "PartitionedExecutor"), "on_callback")
    assert sorted(cpp) == [["group", "hook"], ["make"]]
    assert python_params(flux.PartitionedExecutor.on_callback) == ["group", "hook"]


def test_frame_stamp_ns_is_a_method_on_both_sides():
    body = class_body("channel.hpp", "Frame")
    assert re.search(r"\bauto stamp_ns\(\) const noexcept -> std::optional<std::uint64_t>", body), (
        "flux::Frame::stamp_ns() const noexcept -> std::optional<std::uint64_t>"
    )
    assert not isinstance(inspect.getattr_static(flux.Frame, "stamp_ns"), property)
    assert flux.Frame.stamp_ns.__nb_signature__[0][0] == "def stamp_ns(self) -> int | None"


# C++ passes the frames as a pointer and a count, Python as one list; the rest is the same.
def test_the_hook_takes_the_cpp_parameters_in_their_order():
    code = re.sub(r"//[^\n]*", "", (INCLUDE / "callback_scope.hpp").read_text())
    m = re.search(r"using CallbackHook = std::function<void\((.*?)\)>;", code, re.S)
    assert m, "flux::CallbackHook in callback_scope.hpp"
    cpp = [re.findall(r"\w+", p.strip())[-1] for p in m.group(1).split(",")]
    assert cpp == ["frames", "count", "latest", "run"]
    python = [p for p in cpp if p != "count"]
    assert f"hook({', '.join(python)})" in flux.Executor.on_callback.__doc__
