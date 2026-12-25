"""flux.Join and flux.JoinStats mirror their flux:: namesakes of the C++ header, whose JoinOptions
are the keyword-only arguments of flux.Join."""

import dataclasses
import inspect
import re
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
    """(name, initializer or None, whether a duration) of each field of `struct`, in order."""
    body = re.search(rf"struct {struct}\s*\{{(.*?)\n\}};", code(), re.S).group(1)
    fields = []
    for member in split(body, ";"):
        m = re.fullmatch(r".*?(\w+)\s*(\{[^{}]*\})?", member, re.S)
        fields.append((m.group(1), m.group(2), "std::chrono" in member))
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


def python_options():
    params = inspect.signature(flux.Join.__init__).parameters.values()
    return [p for p in params if p.kind is inspect.Parameter.KEYWORD_ONLY]


def test_join_takes_the_cpp_options_by_name_in_their_order_and_defaults():
    """A duration `x` in ns is `x_sec` in seconds, and a negative one, no limit, is None. A field
    initialized empty is None or empty."""
    cpp = cpp_fields()
    py = python_options()
    assert [name + "_sec" if chrono else name for name, _, chrono in cpp] == [p.name for p in py]
    for (name, init, chrono), p in zip(cpp, py, strict=True):
        if init in (None, "{}"):
            assert p.default in (None, ()), name
            continue
        n = int(init.strip("{} "))
        want = (None if n < 0 else n / 1e9) if chrono else n
        assert p.default == want, name


def test_join_has_the_cpp_constructors_parameters():
    params = list(inspect.signature(flux.Join.__init__).parameters.values())[1:]
    positional = [p for p in params if p.kind is inspect.Parameter.POSITIONAL_OR_KEYWORD]
    assert len(positional) + len(python_options()) == len(params)
    named = [(p.name, p.default is not inspect.Parameter.empty) for p in positional]
    # C++'s last parameter, its JoinOptions, is the keyword-only arguments.
    assert named + [("options", True)] == cpp_join_parameters()


def test_join_stats_has_the_cpp_fields_in_their_order():
    py = dataclasses.fields(flux.JoinStats)
    assert cpp_fields("JoinStats") == [(f.name, "{0}", False) for f in py]
    assert all(f.default == 0 for f in py)


def test_join_has_the_cpp_stats():
    assert re.search(r"\bauto stats\(\) const noexcept -> JoinStats;", cpp_join())
    assert isinstance(inspect.getattr_static(flux.Join, "stats"), property)
