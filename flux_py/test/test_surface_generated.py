"""Generated adapters mirror each other: what flux_gen emits for C++ and for Python, for a message
with a field of every kind (msg/Every.msg) and a tensor message, and flux::wire's DeviceSpan and
Tensor against flux.wire's, compared as test_surface compares the library. The ROS side files
(<snake>_ros.hpp, <snake>_ros.py) are compared too, for those two and for msg/Plain.msg, which has
no `data` and so no `_without_data` pair: the functions of the C++ namespace and the
flux::RosAdapter specialization against the module's own names.

The rules beyond test_surface's, which are no differences:
- A generated name that is no field ends in `__` or joins a field with `__` (`ok__`, `alloc__x`,
  `x__size`): a .msg field or constant cannot hold `__`. A C++ `kTypeName` is Python's
  `TYPE_NAME__`; in C++ a `kCamelCase` name cannot be a field (lower case) or a .msg constant
  (upper case) and has no `__`. A .msg constant keeps its name in both.
- A C++ Builder's `set__<x>(v)` is Python's write-only attribute `<x>`.
- A C++ `<x>__size()` beside `<x>(i)` is Python's property `<x>`, a sequence, and so is the
  `<Elem>Array` a C++ Builder's `alloc__<x>(n)` returns: `size()` and `[i]` are len() and `[i]`.
- A C++ `empty()` is Python's falsy value, len() being 0.
- What a ROS side module imports under its own name (Builder, View, array) is no member of it, as
  what a C++ header includes is none of its own.
Return types are not compared. Python's protocols (`__dlpack__`, `__len__`, `__bool__`) are no members.
"""

import importlib
import inspect
import subprocess
import sys
import types
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix

import flux.wire
import test_surface as surface

MSG = Path(__file__).resolve().parent / "msg"
TENSOR_MSG = Path(__file__).resolve().parents[2] / "flux_gen" / "test" / "msg" / "DlTensor.msg"
GEN = Path(get_package_prefix("flux_gen")) / "lib" / "flux_gen" / "flux_gen"
PKG = "flux_surface"
MESSAGES = {"Every": "every", "DlTensor": "dl_tensor"}
ROS_MODULES = ("every_ros", "dl_tensor_ros", "plain_ros")

FORCED, IDIOM, SCOPE = surface.FORCED, surface.IDIOM, surface.SCOPE
ALLOWED = {
    ("overloads", "Every::View.__init__"): f"{FORCED}: no overloads; a Frame or its bytes",
    ("overloads", "DlTensor::View.__init__"): f"{FORCED}: no overloads; a Frame or its bytes",
    ("overloads", "Every::Builder.__init__"): f"{FORCED}: no overloads; a buffer and its loan",
    ("overloads", "DlTensor::Builder.__init__"): f"{FORCED}: no overloads; a buffer and its loan",
    ("member", "Every::View.ok__"): (
        f"{IDIOM}: a Python View raises WireError at the read and keeps no bad state"
    ),
    ("member", "DlTensor::View.ok__"): (
        f"{IDIOM}: a Python View raises WireError at the read and keeps no bad state"
    ),
    ("member", "Every::View.copy__"): (
        f"{IDIOM}: C++ keeps the Frame, or copies with Schemas::Type::inline_arena into its own"
        " buffer"
    ),
    ("member", "DlTensor::View.copy__"): (
        f"{IDIOM}: C++ keeps the Frame, or copies with Schemas::Type::inline_arena into its own"
        " buffer"
    ),
    ("member", "Every::View.header__sec"): f"{IDIOM}: Python reads the stamp as one tuple",
    ("member", "Every::View.header__nanosec"): f"{IDIOM}: Python reads the stamp as one tuple",
    ("member", "Every::View.header__stamp"): f"{IDIOM}: (sec, nanosec), C++ reads each",
    ("member", "Every::View.stamp__sec"): f"{IDIOM}: Python reads the stamp as one tuple",
    ("member", "Every::View.stamp__nanosec"): f"{IDIOM}: Python reads the stamp as one tuple",
    ("member", "Every::View.stamp__stamp"): f"{IDIOM}: (sec, nanosec), C++ reads each",
    ("member", "Every::Builder.alloc__texts"): f"{IDIOM}: Python assigns the list, texts = [...]",
    ("member", "Every::Builder.set__texts"): f"{IDIOM}: Python assigns the list, texts = [...]",
    ("member", "Every::Builder.texts"): f"{IDIOM}: the list at once; C++ allocates, then sets each",
    ("member", "Every::Builder.alloc__fixed_texts"): f"{IDIOM}: Python assigns the list",
    ("member", "Every::Builder.set__fixed_texts"): f"{IDIOM}: Python assigns the list",
    ("member", "Every::Builder.fixed_texts"): (
        f"{IDIOM}: the list at once; C++ allocates, then sets each"
    ),
    ("form", "Every::Builder.block"): (
        f"{IDIOM}: a property as on the View; not const in C++, as it hands out writable memory"
    ),
    ("form", "DlTensor::View.as_tensor__"): (
        f"{IDIOM}: a method on both sides, a new tensor each call"
    ),
    ("overloads", "DlTensor::Builder.alloc_tensor__"): (
        f"{FORCED}: no overloads; dtype is a numpy dtype or a DLPack name"
    ),
    ("params", "wire::DeviceSpan.__init__"): (
        f"{SCOPE}: Python gets one from a View or a Builder, not by constructing it"
    ),
    ("member", "wire::DeviceSpan.data"): f"{FORCED}: __dlpack__ and __cuda_array_interface__",
    ("member", "wire::DeviceSpan.dtype"): f"{FORCED}: numpy, for the GPU array protocols",
    ("member", "wire::DeviceSpan.nbytes"): f"{FORCED}: numpy, for the GPU array protocols",
    ("member", "wire::Tensor.data"): f"{FORCED}: __dlpack__ and array",
    ("member", "wire::Tensor.as"): f"{FORCED}: numpy, through array",
    ("member", "wire::Tensor.array"): f"{FORCED}: numpy, the view C++ as<T>() gives",
    ("member", "wire::Tensor.bits"): f"{FORCED}: numpy has no bfloat16 or float8",
    ("member", "Every.LAYOUT_REGISTERED__"): (
        f"{FORCED}: a C++ header registers through a static, Python on import"
    ),
    ("member", "Every.STAMP_REGISTERED__"): (
        f"{FORCED}: a C++ header registers through a static, Python on import"
    ),
    ("member", "DlTensor.LAYOUT_REGISTERED__"): (
        f"{FORCED}: a C++ header registers through a static, Python on import"
    ),
}
for _ros in ROS_MODULES:
    ALLOWED[("overloads", f"{_ros}.frame_to_msg")] = (
        f"{FORCED}: no overloads; frame_to_msg(v) makes the message, as C++ frame_to_msg(v)"
    )
    ALLOWED[("member", f"{_ros}.MESSAGE")] = (
        f"{FORCED}: the rclpy class; C++ names <pkg>::msg::<Msg> at compile time"
    )
    ALLOWED[("member", f"{_ros}.flux::RosAdapter")] = (
        f"{FORCED}: C++ finds the adapter of a ROS type at compile time; Python imports its module"
    )
for _ros in ("every_ros", "dl_tensor_ros"):
    ALLOWED[("overloads", f"{_ros}.frame_to_msg_without_data")] = (
        f"{FORCED}: no overloads; frame_to_msg_without_data(v) makes the message, as in C++"
    )
# Numbered as the proposals of the mirror check record.
PENDING = {}


# The generated code.


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    out = tmp_path_factory.mktemp("surface")
    for msg in (MSG / "Every.msg", TENSOR_MSG, MSG / "Plain.msg"):
        cmd = [GEN, "--pkg", PKG, "--msg", msg, "--out-cpp", out, "--out-py", out]
        subprocess.run([str(c) for c in cmd], check=True, capture_output=True, text=True)
    sys.path.insert(0, str(out))
    try:
        yield out
    finally:
        sys.path.remove(str(out))


@pytest.fixture(scope="module")
def generated(out):
    return {
        msg: (
            surface.Header(
                out / PKG / "flux" / f"{module}.hpp", root=f"{PKG}::flux_msg", hidden=()
            ),
            importlib.import_module(f"{PKG}_flux.{module}"),
        )
        for msg, module in MESSAGES.items()
    }


@pytest.fixture(scope="module")
def generated_ros(out):
    """{module: (its C++ header, the module)} of the ROS side files."""
    # They import the rosidl types of flux_surface, which no package builds: a stand-in gives a
    # class of each name. Only the names are read.
    rosidl = types.ModuleType(f"{PKG}.msg")
    rosidl.__getattr__ = lambda name: type(name, (), {})
    stand_in = {PKG: types.ModuleType(PKG), f"{PKG}.msg": rosidl}
    saved = {n: sys.modules.get(n) for n in stand_in}
    sys.modules.update(stand_in)
    try:
        yield {
            m: (out / PKG / "flux" / f"{m}.hpp", importlib.import_module(f"{PKG}_flux.{m}"))
            for m in ROS_MODULES
        }
    finally:
        for n, m in saved.items():
            if m is None:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = m


def params(entry):
    return surface.render(
        [(n, "required" if d is None else surface.cpp_value(d)) for _, n, d in entry["params"]]
    )


def py_name(cpp):
    """A C++ constant's Python spelling, with the `__` of a generated name."""
    c = surface.constant(cpp)
    return f"{c}__" if c and not cpp.endswith("__") else cpp


def cpp_class(facts, subject, t):
    methods = dict(t["methods"])
    for c in t["constants"]:
        facts[("member", f"{subject}.{py_name(c)}")] = True
        facts[("form", f"{subject}.{py_name(c)}")] = "constant"
    for name in [n for n in methods if f"{n}__size" in methods]:
        # x__size() and x(i): a sequence property x.
        del methods[f"{name}__size"], methods[name]
        facts[("member", f"{subject}.{name}")] = True
        facts[("form", f"{subject}.{name}")] = "property"
    for name, overloads in methods.items():
        o = overloads[0]
        if name.startswith("set__") and len(o["params"]) == 1:
            # set__x(v): Python's write-only attribute x.
            facts[("member", f"{subject}.{name[5:]}")] = True
            facts[("form", f"{subject}.{name[5:]}")] = "property"
            continue
        if name != "__init__":
            facts[("member", f"{subject}.{name}")] = True
        if len(overloads) > 1:
            facts[("overloads", f"{subject}.{name}")] = len(overloads)
            continue
        accessor = not o["params"] and o["returns"] and o["const"] and not o.get("static")
        if name != "__init__":
            facts[("form", f"{subject}.{name}")] = "property" if accessor else "method"
        if not accessor:
            facts[("params", f"{subject}.{name}")] = params(o)


def cpp_facts(header, msg):
    facts = {}
    for name, t in header.types.items():
        if name.endswith("ElemArray"):
            continue  # Python's sequence
        cpp_class(facts, name, t)
        if "::" in name:
            facts[("member", f"{msg}.{name.partition('::')[2]}")] = True
            facts[("form", f"{msg}.{name.partition('::')[2]}")] = "class"
    return facts


def py_members(cls):
    """{name: form} of what the class itself defines, protocols and private names left out."""
    out = {}
    for name, attr in vars(cls).items():
        if name.startswith("_") and name != "__init__":
            continue
        if isinstance(attr, property):
            out[name] = "property"
        elif isinstance(attr, type):
            out[name] = "class"
        elif callable(attr) or isinstance(attr, staticmethod):
            out[name] = "method"
        else:
            out[name] = "constant"
    return out


def py_params(func):
    func = func.__func__ if isinstance(func, staticmethod) else func
    ps = list(inspect.signature(func).parameters.values())
    ps = ps[1:] if ps and ps[0].name == "self" else ps
    return surface.render([(p.name, surface.py_value(p.default)) for p in ps])


def py_facts(module, msg):
    facts = {}
    namespace = getattr(module, msg)
    for name, form in py_members(namespace).items():
        facts[("member", f"{msg}.{name}")] = True
        facts[("form", f"{msg}.{name}")] = form
        attr = vars(namespace)[name]
        if form == "method":
            facts[("params", f"{msg}.{name}")] = py_params(attr)
        if form == "class":
            for member, f in py_members(attr).items():
                subject = f"{msg}::{name}.{member}"
                if member != "__init__":
                    facts[("member", subject)] = True
                    facts[("form", subject)] = f
                if f == "method":
                    facts[("params", subject)] = py_params(vars(attr)[member])
    return facts


def compare(cpp, py):
    for key in [k for k in cpp if k[0] == "overloads"]:
        py.pop(("params", key[1]), None)
        py.pop(("form", key[1]), None)
    one_sided = {k[1] for k in set(cpp) ^ set(py) if k[0] == "member"}
    diff = {}
    for key in sorted(set(cpp) | set(py)):
        if key[0] != "member" and key[1] in one_sided:
            continue
        if key[0] == "params" and cpp.get(("form", key[1])) != py.get(("form", key[1])):
            continue
        if cpp.get(key) != py.get(key):
            diff[key] = (cpp.get(key), py.get(key))
    return diff


def adapter_differences(generated):
    diff = {}
    for msg, (header, module) in generated.items():
        diff.update(compare(cpp_facts(header, msg), py_facts(module, msg)))
    return diff


# The ROS side files.


def ros_cpp_facts(path, subject):
    facts = {}
    for name, overloads in surface.Header(
        path, root=f"{PKG}::flux_msg", hidden=()
    ).functions.items():
        facts[("member", f"{subject}.{name}")] = True
        if len(overloads) > 1:
            facts[("overloads", f"{subject}.{name}")] = len(overloads)
        else:
            facts[("params", f"{subject}.{name}")] = params(overloads[0])
    for name in surface.Header(path, root="flux", hidden=()).types:
        facts[("member", f"{subject}.flux::{name.partition('<')[0]}")] = True
    return facts


def imported(module, name, obj):
    """Whether `name` is what the module imported under the name it has where it is defined."""
    home = obj.__name__ if inspect.ismodule(obj) else getattr(obj, "__module__", module.__name__)
    return home != module.__name__ and getattr(obj, "__name__", None) == name


def ros_py_facts(module, subject):
    facts = {}
    for name, obj in vars(module).items():
        if name.startswith("_") or imported(module, name, obj):
            continue
        facts[("member", f"{subject}.{name}")] = True
        if inspect.isfunction(obj):
            facts[("params", f"{subject}.{name}")] = py_params(obj)
    return facts


def ros_differences(generated_ros):
    diff = {}
    for subject, (path, module) in generated_ros.items():
        diff.update(compare(ros_cpp_facts(path, subject), ros_py_facts(module, subject)))
    return diff


# flux::wire's spans, which generated accessors hand out.


def wire_differences():
    header = surface.Header(surface.INCLUDE / "wire.hpp")
    kept = ("wire::DeviceSpan", "wire::Tensor")
    header.types = {n: t for n, t in header.types.items() if n in kept}
    header.functions, header.constants = {}, []
    py = {n: getattr(flux.wire, n.partition("::")[2]) for n in kept}
    s = surface.Surface(read={"wire.hpp": header}, python=py)
    cpp = surface.cpp_facts(s)
    for name in kept:
        # empty() is Python's falsy value.
        if "__len__" in vars(py[name]):
            for kind in ("member", "form"):
                cpp.pop((kind, f"{name}.empty"), None)
    return surface.differences(s, cpp)


def all_differences(generated, generated_ros):
    return {
        **adapter_differences(generated),
        **ros_differences(generated_ros),
        **wire_differences(),
    }


def test_both_generators_are_read(generated):
    """A class or member the scanner stops reading would vanish from both sides unseen."""
    header, module = generated["Every"]
    assert {"Every", "Every::View", "Every::Builder", "Every::JaggedElem"} <= set(header.types)
    assert len(header.types["Every::View"]["methods"]) > 20
    assert len(py_members(module.View)) > 15
    facts = cpp_facts(header, "Every")
    for anchor in (
        ("member", "Every.TYPE_NAME__"),
        ("member", "Every.CONSTANT"),
        ("member", "Every::View.texts"),
        ("member", "Every::Builder.scalar"),
        ("member", "Every::JaggedElem.STRIDE__"),
        ("params", "Every::Builder.alloc__records"),
    ):
        assert anchor in facts, anchor


def test_both_ros_side_files_are_read(generated_ros):
    path, module = generated_ros["every_ros"]
    cpp, py = ros_cpp_facts(path, "every_ros"), ros_py_facts(module, "every_ros")
    for anchor in (
        ("params", "every_ros.msg_to_frame"),
        ("overloads", "every_ros.frame_to_msg"),
        ("params", "every_ros.msg_to_frame_without_data"),
        ("member", "every_ros.flux::RosAdapter"),
    ):
        assert anchor in cpp, anchor
    assert ("params", "every_ros.msg_to_frame") in py and ("member", "every_ros.MESSAGE") in py
    assert ("member", "every_ros.View") not in py  # imported from the adapter
    path, _ = generated_ros["plain_ros"]
    assert ("member", "plain_ros.msg_to_frame_without_data") not in ros_cpp_facts(path, "plain_ros")


def test_an_element_array_is_a_sequence_in_both(generated):
    header, module = generated["Every"]
    arrays = [t for n, t in header.types.items() if n.endswith("ElemArray")]
    assert len(arrays) == 3
    for t in arrays:
        assert set(t["methods"]) == {"__init__", "size"}
    seq = type(module.Builder(bytearray(4096)).alloc__records(1))
    assert {"__len__", "__getitem__"} <= set(vars(seq))


def test_generated_python_mirrors_generated_cpp_but_for_the_listed_differences(
    generated, generated_ros
):
    diff = all_differences(generated, generated_ros)
    missing = surface.unlisted(diff, ALLOWED, PENDING)
    assert not missing, "differences not in ALLOWED or PENDING:\n" + surface.report(missing, diff)


def test_every_listed_difference_still_differs(generated, generated_ros):
    gone = surface.stale(all_differences(generated, generated_ros), ALLOWED, PENDING)
    assert not gone, f"no longer differ, take them out of their list: {gone}"


def test_each_list_holds_its_kind():
    assert all(r.startswith((f"{FORCED}:", f"{IDIOM}:", f"{SCOPE}:")) for r in ALLOWED.values())
    assert all(r.startswith("pending ") for r in PENDING.values())


def test_the_module_names_what_its_namespace_class_holds(generated):
    """The module's public names are its namespace class's, and the class itself."""
    for msg, (_, module) in generated.items():
        public = {n for n in vars(module) if not n.startswith("_") and n != "np"}
        assert public - {msg} == set(py_members(getattr(module, msg))), msg
