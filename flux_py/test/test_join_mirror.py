"""flux.Join, flux.JoinOptions and flux.JoinStats mirror their flux:: namesakes of the C++
header."""

import dataclasses
import inspect
import re
from datetime import timedelta
from pathlib import Path

from ament_index_python.packages import get_package_prefix

import flux

HEADER = Path(get_package_prefix("flux_cpp")) / "include" / "flux" / "join.hpp"


def code():
    return re.sub(r"//[^\n]*", "", HEADER.read_text())


def split(text, sep):
    """`text` split at each `sep` outside brackets."""
    parts, depth, start = [], 0, 0
    for i, c in enumerate(text):
        depth += (c in "<({[") - (c in ">)}]")
        if c == sep and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
    parts.append(text[start:].strip())
    return [p for p in parts if p]


def cpp_fields(struct="JoinOptions"):
    """(name, initializer or None) of each field of `struct`, in order."""
    body = re.search(rf"struct {struct}\s*\{{(.*?)\n\}};", code(), re.S).group(1)
    fields = []
    for member in split(body, ";"):
        m = re.fullmatch(r".*?(\w+)\s*(\{[^{}]*\})?", member, re.S)
        fields.append((m.group(1), m.group(2)))
    return fields


def cpp_join():
    return code()[code().index("class Join") :]


def cpp_join_parameters():
    """(name, has a default) of each parameter of the one constructor of class Join."""
    body = cpp_join()
    made = [
        params
        for params in re.findall(r"\n\s*Join\(([^;]*?)\)\s*;", body, re.S)
        if "Join &" not in params
    ]
    assert len(made) == 1, made
    named = []
    for param in split(made[0], ","):
        declared, _, default = param.partition("=")
        named.append((re.findall(r"\w+", declared)[-1], bool(default.strip())))
    return named


def python_default(field):
    if field.default_factory is not dataclasses.MISSING:
        return field.default_factory()
    return field.default


def test_join_options_has_the_cpp_fields_in_their_order_and_defaults():
    cpp = cpp_fields()
    py = dataclasses.fields(flux.JoinOptions)
    assert [name for name, _ in cpp] == [f.name for f in py]
    for (name, init), field in zip(cpp, py, strict=True):
        value = python_default(field)
        if init is None:
            assert value in (None, []), name
        else:
            # A C++ duration is in ns.
            n = int(init.strip("{} "))
            ns = value / timedelta(microseconds=1) * 1000 if isinstance(value, timedelta) else value
            assert ns == n, name


def test_join_has_the_cpp_constructors_parameters():
    params = list(inspect.signature(flux.Join.__init__).parameters.values())[1:]
    assert [(p.name, p.default is not inspect.Parameter.empty) for p in params] == (
        cpp_join_parameters()
    )
    assert all(p.kind is inspect.Parameter.POSITIONAL_OR_KEYWORD for p in params)


def test_join_stats_has_the_cpp_fields_in_their_order():
    py = dataclasses.fields(flux.JoinStats)
    assert cpp_fields("JoinStats") == [(f.name, "{0}") for f in py]
    assert all(f.default == 0 for f in py)


def test_join_has_the_cpp_stats():
    assert re.search(r"\bauto stats\(\) const noexcept -> JoinStats;", cpp_join())
    assert list(inspect.signature(flux.Join.stats).parameters) == ["self"]
