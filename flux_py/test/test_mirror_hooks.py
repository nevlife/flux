"""Executor.on_callback, its hook, PartitionedExecutor.on_callback and Frame.stamp_ns mirror
their flux:: namesakes of the C++ headers: same names, the same parameters in the same order. The
C++ accessor Frame::stamp_ns() is a Python property."""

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


# Python has no overloads: one function takes either form by its count of arguments, and its
# docstring names both.
def test_partitioned_on_callback_takes_the_cpp_parameters_of_each_overload():
    cpp = overloads(class_body("partitioned_executor.hpp", "PartitionedExecutor"), "on_callback")
    assert sorted(cpp) == [["group", "hook"], ["make"]]
    for params in cpp:
        assert f"on_callback({', '.join(params)})" in flux.PartitionedExecutor.on_callback.__doc__


def test_frame_stamp_ns_is_a_cpp_accessor_and_a_python_property():
    body = class_body("channel.hpp", "Frame")
    assert re.search(r"\bauto stamp_ns\(\) const noexcept -> std::optional<std::uint64_t>", body), (
        "flux::Frame::stamp_ns() const noexcept -> std::optional<std::uint64_t>"
    )
    assert isinstance(inspect.getattr_static(flux.Frame, "stamp_ns"), property)


# C++ passes the frames as a pointer and a count, Python as one list; the rest is the same.
def test_the_hook_takes_the_cpp_parameters_in_their_order():
    code = re.sub(r"//[^\n]*", "", (INCLUDE / "callback_scope.hpp").read_text())
    m = re.search(r"using CallbackHook = std::function<void\((.*?)\)>;", code, re.S)
    assert m, "flux::CallbackHook in callback_scope.hpp"
    cpp = [re.findall(r"\w+", p.strip())[-1] for p in m.group(1).split(",")]
    assert cpp == ["frames", "count", "latest", "run"]
    python = [p for p in cpp if p != "count"]
    assert f"hook({', '.join(python)})" in flux.Executor.on_callback.__doc__
