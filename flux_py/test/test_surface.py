"""The Python module mirrors the installed C++ headers: where both give a feature, the same names,
parameters in the same order, and the same defaults.

Both surfaces are read into facts keyed (kind, subject), subjects spelled as in C++ without
`flux::`. A Python name reaches its C++ twin through NAMES; any other name is the same in both.
Every fact that differs must be in ALLOWED with its reason, and every entry of ALLOWED must still
differ, so the list cannot outlive what it excuses.

The rules that are no differences: a C++ enum value `ShmDirect` is Python's `SHM_DIRECT`; a C++
const member function without parameters that returns a value is a Python property, as is a
struct field; a C++ default-constructed default (`T()`, `T{}`, `{}`) is Python's None, as Python
evaluates a default once; a C++ duration is a datetime.timedelta; a C++ field without an
initializer is Python's None or []. A C++ class whose Python twin is a function or an exception
is compared by its name only. A C++ overload set leaves the Python parameters uncompared, and so
does a member whose form differs. A name or member on one side only is reported once, without
what it holds. Types are not compared: they differ by language.
"""

import dataclasses
import datetime
import enum
import inspect
import re
from pathlib import Path

from ament_index_python.packages import get_package_prefix

import flux
import flux.message_filters

INCLUDE = Path(get_package_prefix("flux_cpp")) / "include" / "flux"
# flux_ffi is a cargo package with no ament index entry; its header is read where test_emit reads it.
FLUX_H = Path(__file__).resolve().parents[2] / "flux_ffi" / "include" / "flux.h"

COMPARED = (
    "callback_scope.hpp",
    "channel.hpp",
    "executor.hpp",
    "join.hpp",
    "message_filters/subscriber.hpp",
    "partitioned_executor.hpp",
    "publisher.hpp",
    "subscription.hpp",
    "topics.hpp",
)
NOT_COMPARED = {
    "node_ref.hpp": "how C++ takes any rclcpp node type; Python takes the rclpy node",
    "nvbufsurface.hpp": "NvBufSurface for Jetson engines, a C++ API",
    "ros_adapter.hpp": "finds a generated C++ adapter by its ROS type at compile time",
    "schemas.hpp": "the schema registry of the ROS tools; Python has ros_type_of (pending 16)",
    "wire.hpp": "the frame layout generated C++ code reads; generated Python has its own",
}

# C++ name: Python name, where they differ.
NAMES = {
    "ArenaScope": "arena_scope",
    "CallbackScope": "callback_scope",
    "gpu::FenceWait": "FenceWait",
    "gpu::Platform": "Platform",
    "gpu::Route": "Route",
    "gpu::probe": "probe",
    "gpu::wedged": "gpu_wedged",
    "kNoSchema": "NO_SCHEMA",
    "message_filters::StampedFrame": "message_filters.StampedFrame",
    "message_filters::Subscriber": "message_filters.Subscriber",
}
# A C++ options struct is the keyword-only arguments of the Python constructor, `fingerprint`
# aside, in any order.
OPTIONS = {"PublisherOptions": "Publisher", "SubscriptionOptions": "Subscription"}
# Structs Python constructs too, so their defaults are compared.
CONSTRUCTED = ("JoinOptions", "JoinStats", *OPTIONS)

# The members of rclcpp::Executor that flux::Executor inherits and its header does not declare.
INHERITED = {"Executor": ("add_node", "remove_node", "spin_once", "spin_until_future_complete")}

# Each reason starts with its kind: "language", forced by the language; "idiom", judged the
# language's way (a property or a method, None for no limit); "pending <n>", not aligned yet, <n>
# numbering the change that is to align it.
FORCED = "language"
IDIOM = "idiom"
ALLOWED = {
    # Names and spellings.
    ("spelling", "ArenaScope"): f"{FORCED}: no destructor; a context manager yields open()",
    ("spelling", "CallbackScope"): f"{FORCED}: no destructor; a context manager and decorator",
    ("spelling", "gpu::FenceWait"): "pending 11: the gpu namespace",
    ("spelling", "gpu::Platform"): "pending 11: the gpu namespace",
    ("spelling", "gpu::Route"): "pending 11: the gpu namespace",
    ("spelling", "gpu::probe"): "pending 11: the gpu namespace",
    ("spelling", "gpu::wedged"): "pending 11: the gpu namespace, and its gpu_ prefix",
    ("spelling", "kNoSchema"): f"{FORCED}: Python spells a constant in capitals",
    ("spelling", "message_filters::StampedFrame"): f"{FORCED}: a module, not a namespace",
    ("spelling", "message_filters::Subscriber"): f"{FORCED}: a module, not a namespace",
    ("name", "Alloc"): "pending 9: option values are strings in Python",
    ("name", "CallbackHook"): f"{FORCED}: any Python callable",
    ("name", "DEFAULT_MAX_SUBSCRIBERS"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "DEFAULT_SLOT_COUNT"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "DEFAULT_SLOT_SIZE"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "DType"): f"{FORCED}: numpy dtypes",
    ("name", "Device"): "pending 9: option values are strings in Python",
    ("name", "FrameMeta"): f"{FORCED}: Frame.shape, dtype and nbytes, as a numpy array",
    ("name", "Growth"): "pending 9: option values are strings in Python",
    ("name", "ImageEncoding"): "pending 9: option values are strings in Python",
    ("name", "ImageLayout"): "pending 20: image_layout",
    ("name", "ImageSlots"): "pending 9: option values are strings in Python",
    ("name", "InvalidArgument"): f"{FORCED}: Python's ValueError, as an exception type",
    ("name", "MemoryPolicy"): "pending 9: option values are strings in Python",
    ("name", "PublisherOptions"): "pending 12: keyword arguments in Python",
    ("name", "SLOT_STRING_BYTES"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "SubscriptionOptions"): "pending 12: keyword arguments in Python",
    ("name", "UNTYPED_SLOT_SIZE"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "UsageError"): "pending 23: C++ throws std::logic_error",
    ("name", "WireError"): f"{FORCED}: an exception type; a C++ View answers ok__()",
    ("name", "aux"): f"{FORCED}: also reads the arrays a Frame handed out",
    ("name", "dtype_size"): f"{FORCED}: numpy's itemsize",
    ("name", "gpu::ReleaseMode"): "pending 9: option values are strings in Python",
    ("name", "gpu::Stream"): "pending 21: caller-made streams",
    ("name", "gpu::stream_for"): "pending 21: caller-made streams",
    ("name", "kMaxDims"): "pending 24: constant names",
    ("name", "ros_type_of"): "pending 16: C++ has Schemas",
    ("name", "to_string"): f"{FORCED}: str(published)",
    # Parameters of free functions.
    ("params", "create_publisher"): "pending 12: keyword arguments in Python",
    ("params", "create_subscription"): "pending 12: keyword arguments in Python",
    ("params", "stamp_of"): f"{FORCED}: C++ takes the adapter as a template argument",
    # Executor.
    ("member", "Executor.remove_node"): "pending 18",
    ("member", "Executor.spin_once"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_until_future_complete"): "pending 19",
    ("overloads", "Executor.add_node"): f"{FORCED}: rclcpp::Executor's, for each node type",
    ("member", "Executor.spin_all"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_some"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("overloads", "Executor.add"): f"{FORCED}: no overloads in Python",
    ("params", "Executor.__init__"): f"{FORCED}: Python wraps an rclpy executor",
    # Frame.
    ("form", "Frame.publish_ns"): f"{IDIOM}: read from the frame, a method as stamp_ns()",
    ("form", "Frame.stamp_ns"): f"{IDIOM}: a method on both sides",
    ("form", "Frame.ticket"): f"{IDIOM}: read from the frame, a method as stamp_ns()",
    ("member", "Frame.after"): f"{FORCED}: __dlpack__(stream=) orders the streams",
    ("member", "Frame.array"): f"{FORCED}: numpy",
    ("member", "Frame.before"): f"{FORCED}: __dlpack__(stream=) orders the streams",
    ("member", "Frame.copy_to"): "pending 15: copy_to(at, dst)",
    ("member", "Frame.copy_to_host"): "pending 15: copy_to(at, dst)",
    ("member", "Frame.data"): f"{FORCED}: numpy, through array",
    ("member", "Frame.device_ptr"): f"{FORCED}: DLPack and __cuda_array_interface__",
    ("member", "Frame.dmabuf_fd"): "pending 20: image slots",
    ("member", "Frame.dtype"): f"{FORCED}: numpy",
    ("member", "Frame.gpu_heap"): f"{FORCED}: what generated C++ reads; Python's is internal",
    ("member", "Frame.heap"): f"{FORCED}: what generated C++ reads; Python's is internal",
    ("member", "Frame.image_layout"): "pending 20: image slots",
    ("member", "Frame.meta"): f"{FORCED}: numpy, through shape, dtype and nbytes",
    ("member", "Frame.nbytes"): f"{FORCED}: numpy",
    ("member", "Frame.on_device"): "pending 24",
    ("member", "Frame.shape"): f"{FORCED}: numpy",
    ("member", "Frame.size"): f"{FORCED}: numpy, through nbytes",
    ("member", "Frame.trace_channel"): f"{FORCED}: what C++ trace reads; Python's is internal",
    # Join.
    ("member", "Join.add_to_callback_group"): f"{FORCED}: rclpy executors take nodes",
    ("member", "Join.callback"): f"{FORCED}: C++ keeps it private",
    ("member", "Join.subscriptions"): f"{FORCED}: C++ keeps them private",
    ("form", "Join.stats"): f"{IDIOM}: a method on both sides, a snapshot (test_join_mirror)",
    # Loan.
    ("member", "Loan.array"): f"{FORCED}: numpy",
    ("member", "Loan.aux_len"): "pending 24: C++ has no aux length read",
    ("member", "Loan.data"): f"{FORCED}: numpy, through array",
    ("member", "Loan.device_ptr"): f"{FORCED}: DLPack and __cuda_array_interface__",
    ("member", "Loan.dmabuf_fd"): "pending 20: image slots",
    ("member", "Loan.heap"): f"{FORCED}: what generated C++ writes; Python's is internal",
    ("member", "Loan.image_layout"): "pending 20: image slots",
    ("member", "Loan.resize"): f"{FORCED}: the arrays handed out carry the length",
    ("member", "Loan.set_aux_len"): f"{FORCED}: a property, aux_len",
    ("form", "Loan.aux"): f"{IDIOM}: a property as on a Frame; not const in C++ for the C call",
    ("form", "Loan.capacity"): f"{IDIOM}: a property; not const in C++ for the C call",
    ("overloads", "Loan.commit"): f"{FORCED}: no overloads in Python",
    ("params", "Loan.copy_from"): f"{FORCED}: a Python buffer carries its length",
    # PartitionedExecutor.
    ("member", "PartitionedExecutor.remove_node"): "pending 18",
    ("overloads", "PartitionedExecutor.add"): f"{FORCED}: no overloads in Python",
    ("overloads", "PartitionedExecutor.add_node"): f"{FORCED}: C++ takes any node type",
    ("overloads", "PartitionedExecutor.on_callback"): "pending 17: no hook for every thread",
    ("overloads", "PartitionedExecutor.on_thread_start"): "pending 17: no hook for every thread",
    # Publisher.
    ("default", "PublisherOptions.alloc"): "pending 9: option values are strings in Python",
    ("default", "PublisherOptions.device"): "pending 9: option values are strings in Python",
    ("default", "PublisherOptions.fence_timeout"): f"{IDIOM}: None is no bound; C++ spells it 0",
    ("default", "PublisherOptions.growth"): "pending 9: option values are strings in Python",
    ("default", "PublisherOptions.image_encoding"): "pending 9: option values are strings",
    ("default", "PublisherOptions.image_slots"): "pending 9: option values are strings",
    ("default", "PublisherOptions.memory"): "pending 9: option values are strings in Python",
    ("member", "PublisherOptions.stream"): "pending 21: caller-made streams",
    ("member", "Publisher.stream"): "pending 21: C++ has Loan::stream() and Frame::stream()",
    ("overloads", "Publisher.loan"): f"{FORCED}: no overloads in Python",
    ("overloads", "Publisher.publish"): f"{FORCED}: no overloads in Python",
    ("params", "Publisher.__init__"): "pending 12: keyword arguments in Python",
    ("params", "Publisher.mirror_to_ros"): f"{FORCED}: None is C++'s default rclcpp::QoS",
    # QoS.
    ("member", "QoS.transient_local"): "pending 22",
    ("overloads", "QoS.__init__"): f"{FORCED}: keyword arguments, as C++ chains setters",
    ("overloads", "QoS.max_borrow"): f"{FORCED}: set by the constructor, read as a property",
    # Subscription.
    ("default", "SubscriptionOptions.device"): "pending 9: option values are strings in Python",
    ("default", "SubscriptionOptions.fence_timeout"): f"{IDIOM}: None is no bound; C++ spells it 0",
    ("default", "SubscriptionOptions.memory"): "pending 9: option values are strings in Python",
    ("member", "SubscriptionOptions.release"): "pending 9: release in the options",
    ("member", "SubscriptionOptions.stream"): "pending 21: caller-made streams",
    ("member", "Subscription.add_to_callback_group"): f"{FORCED}: rclpy executors take nodes",
    ("member", "Subscription.callback"): "pending 14: has_callback",
    ("member", "Subscription.has_callback"): "pending 14: has_callback",
    ("member", "Subscription.set_release_mode"): "pending 9: release in the options",
    ("member", "Subscription.stream"): "pending 21: C++ has Frame::stream()",
    ("params", "Subscription.__init__"): "pending 12; None defaults where C++ requires them",
    ("params", "Subscription.take_blocking"): f"{IDIOM}: None waits forever; C++ spells it -1 ns",
    # message_filters.
    (
        "form",
        "message_filters::Subscriber.getTopic",
    ): f"{IDIOM}: message_filters' name, a method in rclpy",
    ("member", "message_filters::Subscriber.add_to_callback_group"): f"{FORCED}: rclpy nodes",
    ("params", "message_filters::Subscriber.__init__"): f"{FORCED}: the adapter, a template "
    "argument in C++",
    ("params", "message_filters::StampedFrame.__init__"): f"{FORCED}: a C++ aggregate",
    (
        "form",
        "message_filters::StampedFrame.view",
    ): f"{IDIOM}: a method on both sides, a new View each call",
    # Structs.
    ("member", "ChannelStats.storage_kind"): "pending 13",
}


# The C++ headers.


def strip(text):
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])'", "''", text)
    text = re.sub(r"^\s*#[^\n]*", "", text, flags=re.M)
    return re.sub(r"\[\[[^\]]*\]\]", "", text)


def split_top(text, sep):
    """`text` split at each `sep` outside brackets."""
    parts, depth, start = [], 0, 0
    for i, c in enumerate(text):
        depth += (c in "<({[") - (c in ">)}]")
        if c == sep and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
    parts.append(text[start:].strip())
    return [p for p in parts if p]


def closing(text, i):
    """The index past the bracket that closes the one at i."""
    open_, close = text[i], {"(": ")", "{": "}"}[text[i]]
    depth = 0
    for j in range(i, len(text)):
        depth += (text[j] == open_) - (text[j] == close)
        if depth == 0:
            return j + 1
    raise ValueError(f"unbalanced {open_}")


def declaration(text):
    """(type, name, default or None) of a parameter or field."""
    declared, eq, default = text.partition("=")
    if not eq:
        m = re.fullmatch(r"(.*\w)\s*(\{[^{}]*\})", declared.strip(), re.S)
        if m:
            declared, default = m.group(1), m.group(2)
    declared = " ".join(declared.split())
    name = re.findall(r"\w+", declared)[-1]
    return declared, name, " ".join(default.split()) or None


class Header:
    """The public declarations in namespace flux of one header, `detail` left out."""

    def __init__(self, path):
        self.types = {}  # name: {"kind", "values"} or {"kind", "methods", "fields", "ctor"}
        self.functions = {}  # name: [params]
        self.constants = []
        self._scan(strip(path.read_text()))

    def _scan(self, text):
        scopes = []  # [kind, name, access]; kind namespace, class or skip
        i, start, paren = 0, 0, 0
        while i < len(text):
            c = text[i]
            paren += (c == "(") - (c == ")")
            if paren or c not in "{};":
                i += 1
                continue
            head = " ".join(text[start:i].split())
            while m := re.match(r"(public|private|protected)\s*:(?!:)\s*", head):
                scopes[-1][2] = m.group(1)
                head = head[m.end() :]
            hidden = any(s[0] == "skip" for s in scopes)
            in_class = bool(scopes) and scopes[-1][0] == "class"
            visible = not hidden and (not in_class or scopes[-1][2] == "public")
            owner = "::".join(s[1] for s in scopes if s[1] != "flux")
            if c == "}":
                scopes.pop()
                i += 1
            elif c == "{":
                i = self._open(text, i, head, scopes, owner, visible)
            else:
                if visible:
                    self._statement(head, scopes, owner)
                i += 1
            start = i

    def _open(self, text, i, head, scopes, owner, visible):
        qualified = f"{owner}::" if owner else ""
        if m := re.fullmatch(r"namespace ([\w:]+)", head):
            name = m.group(1).removeprefix("flux::")
            flux_ns = m.group(1).startswith("flux") or (scopes and scopes[0][1] == "flux")
            scopes.append(["namespace" if flux_ns and name != "detail" else "skip", name, ""])
            return i + 1
        if m := re.fullmatch(r"(?:template <.*?> )?(class|struct) (\w+)(?: final)?(?: :.*)?", head):
            if visible:
                self.types[qualified + m.group(2)] = {
                    "kind": m.group(1),
                    "methods": {},
                    "fields": [],
                }
            access = "public" if m.group(1) == "struct" else "private"
            scopes.append(["class" if visible else "skip", m.group(2), access])
            return i + 1
        if m := re.fullmatch(r"enum class (\w+)(?: : [\w:]+)?", head):
            end = closing(text, i)
            if visible:
                values = [
                    v.partition("=")[0].strip() for v in split_top(text[i + 1 : end - 1], ",")
                ]
                self.types[qualified + m.group(1)] = {"kind": "enum", "values": values}
            return end
        end = closing(text, i)
        if visible and "(" in head:
            self._function(head, scopes, owner)
        elif visible and scopes and scopes[-1][0] == "class" and re.search(r"[\w=]$", head):
            self._field(head + " " + text[i:end], owner)
        return end

    def _statement(self, head, scopes, owner):
        if not head or head.startswith(("friend ", "static_assert", "class ", "struct ")):
            return
        if "operator" in head:
            return
        if head.startswith("using "):
            if "=" in head and not (scopes and scopes[-1][0] == "class"):
                self.types[(f"{owner}::" if owner else "") + head.split()[1]] = {"kind": "alias"}
            return
        if re.search(r"\w\s*\(", re.sub(r"<[^;]*>", "<>", head.partition("=")[0])):
            self._function(head, scopes, owner)
        elif scopes and scopes[-1][0] == "class":
            self._field(head, owner)
        elif m := re.match(r"inline constexpr [\w:]+ (\w+) =", head):
            self.constants.append((f"{owner}::" if owner else "") + m.group(1))

    def _function(self, head, scopes, owner):
        if "operator" in head:
            return
        depth = 0
        for j, ch in enumerate(head):
            depth += (ch == "<") - (ch == ">")
            if ch == "(" and depth == 0:
                break
        before, end = head[:j], closing(head, j)
        name = re.findall(r"~?\w+\s*$", before)[0].strip()
        after = head[end:]
        params = [declaration(p) for p in split_top(head[j + 1 : end - 1], ",")]
        entry = {
            "params": params,
            "returns": "->" in after or not re.search(r"\b(void|explicit)\b|^\s*$", before),
            "const": bool(re.match(r"\s*const\b", after)),
        }
        if not (scopes and scopes[-1][0] == "class"):
            self.functions.setdefault((f"{owner}::" if owner else "") + name, []).append(entry)
            return
        cls = self.types[owner]
        if name.startswith("~") or re.search(r"=\s*(delete|default)\s*$", after):
            return
        if name == scopes[-1][1]:
            # Copies and moves are no surface.
            if any(re.search(rf"\b{name}\s*&", t) for t, _, _ in params):
                return
            name, entry["returns"] = "__init__", False
        if re.match(r"\s*static\b", before):
            entry["static"] = True
        cls["methods"].setdefault(name, []).append(entry)

    def _field(self, head, owner):
        if head.startswith(("static ", "using ", "friend ")):
            return
        declared, name, default = declaration(head)
        self.types[owner]["fields"].append((name, default, "chrono" in declared))


def headers():
    return {h: Header(INCLUDE / h) for h in COMPARED}


def c_struct_fields(name):
    body = re.search(rf"typedef struct {name} \{{(.*?)\}} {name};", strip(FLUX_H.read_text()), re.S)
    return [re.findall(r"\w+", f)[-1] for f in body.group(1).split(";") if f.strip()]


# Values, in one vocabulary for both sides.

DEFAULT_OBJECT = None  # T(), T{}, {}: Python's None


def ns(duration):
    return f"{duration // datetime.timedelta(microseconds=1) * 1000} ns"


def cpp_value(expr, chrono=False):
    if expr is None:
        return "required"
    if re.fullmatch(r"-?\d+", expr):
        return int(expr)
    if m := re.fullmatch(r"\{(-?\d+)\}", expr):
        return f"{m.group(1)} ns" if chrono else int(m.group(1))
    if m := re.fullmatch(r"std::chrono::nanoseconds\((-?\d+)\)", expr):
        return f"{m.group(1)} ns"
    if expr in ("true", "false"):
        return expr == "true"
    if expr == "nullptr" or re.fullmatch(r"(\w+(::\w+)*)?(\(\)|\{\})", expr):
        return DEFAULT_OBJECT
    if expr == "kNoSchema":
        return flux.NO_SCHEMA
    if expr.startswith("FLUX_") and hasattr(flux, expr[5:]):
        return getattr(flux, expr[5:])
    return expr


def py_value(value):
    if value is inspect.Parameter.empty:
        return "required"
    if isinstance(value, datetime.timedelta):
        return ns(value)
    return value


def render(params):
    return "(" + ", ".join(p if v == "required" else f"{p}={v!r}" for p, v in params) + ")"


def cpp_params(params):
    out = []
    for declared, name, default in params:
        out.append(
            ("*" + name if "..." in declared else name, cpp_value(default, "chrono" in declared))
        )
    return render(out)


# The two surfaces as facts.


def cpp_facts():
    facts = {}
    for header in headers().values():
        for name in header.constants:
            facts[("name", name)] = True
        for name, overloads in header.functions.items():
            facts[("name", name)] = True
            facts[("params", name)] = cpp_params(overloads[0]["params"])
            if len(overloads) > 1:
                facts[("overloads", name)] = len(overloads)
        for name, t in header.types.items():
            facts[("name", name)] = True
            if t["kind"] == "enum":
                for v in t["values"]:
                    facts[("value", f"{name}.{upper(v)}")] = True
            elif t["kind"] == "alias":
                c = {"ChannelStats": "flux_channel_stats", "Refused": "flux_refused"}
                c["gpu::FenceWait"] = "flux_fence_wait"
                for f in c_struct_fields(c[name]) if name in c else ():
                    facts[("member", f"{name}.{f}")] = True
                    facts[("form", f"{name}.{f}")] = "property"
            else:
                class_facts(facts, name, t)
    return facts


def class_facts(facts, name, t):
    for field, default, chrono in t["fields"]:
        facts[("member", f"{name}.{field}")] = True
        facts[("form", f"{name}.{field}")] = "property"
        if name in CONSTRUCTED:
            facts[("default", f"{name}.{field}")] = (
                "empty" if default is None else cpp_value(default, chrono)
            )
    for method in INHERITED.get(name, ()):
        facts[("member", f"{name}.{method}")] = True
        facts[("overloads", f"{name}.{method}")] = "rclcpp"
    for method, overloads in t["methods"].items():
        subject = f"{name}.{method}"
        if method != "__init__":
            facts[("member", subject)] = True
        if len(overloads) > 1:
            facts[("overloads", subject)] = len(overloads)
            continue
        (o,) = overloads
        accessor = not o["params"] and o["returns"] and o["const"] and not o.get("static")
        if method != "__init__":
            facts[("form", subject)] = "property" if accessor else "method"
        if not accessor:
            facts[("params", subject)] = cpp_params(o["params"])


def upper(camel):
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", camel).upper()


def python_names():
    """{C++ spelling: Python object} of the module's public names."""
    py_to_cpp = {py: cpp for cpp, py in NAMES.items()}
    found = {name: getattr(flux, name) for name in flux.__all__}
    for name in dir(flux.message_filters):
        obj = getattr(flux.message_filters, name)
        if not name.startswith("_") and getattr(obj, "__module__", "") == "flux.message_filters":
            found[f"message_filters.{name}"] = obj
    return {
        py_to_cpp.get(name, name.replace("message_filters.", "message_filters::")): (name, obj)
        for name, obj in found.items()
    }


def py_facts():
    facts = {}
    for cpp, (py, obj) in python_names().items():
        facts[("name", cpp)] = True
        if cpp in NAMES:
            facts[("spelling", cpp)] = py
        if isinstance(obj, type) and issubclass(obj, enum.Enum):
            for v in obj.__members__:
                facts[("value", f"{cpp}.{v}")] = True
        elif isinstance(obj, type) and not issubclass(obj, BaseException):
            py_class_facts(facts, cpp, obj)
        elif isinstance(obj, type):
            pass  # an exception: its name
        elif callable(obj):
            facts[("params", cpp)] = py_params(obj)
    return facts


def py_class_facts(facts, cpp, cls):
    options = {v: k for k, v in OPTIONS.items()}.get(cpp)
    for name, attr in py_members(cls).items():
        subject = f"{cpp}.{name}"
        if name == "__init__":
            continue
        facts[("member", subject)] = True
        facts[("form", subject)] = "property" if attr is property else "method"
        if attr is not property:
            facts[("params", subject)] = py_params(attr, method=True)
    if dataclasses.is_dataclass(cls):
        for f in dataclasses.fields(cls):
            facts[("member", f"{cpp}.{f.name}")] = True
            facts[("form", f"{cpp}.{f.name}")] = "property"
            default = (
                f.default_factory() if f.default_factory is not dataclasses.MISSING else f.default
            )
            facts[("default", f"{cpp}.{f.name}")] = (
                "empty" if default in (None, []) else py_value(default)
            )
    init = vars_of(cls).get("__init__")
    own = inspect.isfunction(init) or hasattr(init, "__nb_signature__")
    if not own or dataclasses.is_dataclass(cls):
        return
    if hasattr(init, "__nb_signature__"):
        facts[("params", f"{cpp}.__init__")] = py_params(init, method=True)
        return
    params = list(inspect.signature(init).parameters.values())[1:]
    if options:
        kept = []
        for p in params:
            if p.kind is p.KEYWORD_ONLY and p.name != "fingerprint":
                facts[("member", f"{options}.{p.name}")] = True
                facts[("form", f"{options}.{p.name}")] = "property"
                facts[("default", f"{options}.{p.name}")] = py_value(p.default)
            else:
                kept.append(p)
        params = kept
    facts[("params", f"{cpp}.__init__")] = py_signature(params)


def vars_of(cls):
    """The attributes flux defines on cls and its flux bases."""
    found = {}
    for c in reversed(cls.__mro__):
        if c.__module__.startswith("flux"):
            found.update(vars(c))
    return found


def py_members(cls):
    """{name: property or the function} of the public members, instance attributes included."""
    found = {}
    for name, attr in vars_of(cls).items():
        if name == "__init__" or not name.startswith("_"):
            plain = isinstance(attr, property) or not callable(attr)
            found[name] = property if plain else attr
    for c in cls.__mro__:
        init = vars(c).get("__init__") if c.__module__.startswith("flux") else None
        # Python's own __init__, not nanobind's or a dataclass's.
        if inspect.isfunction(init) and not dataclasses.is_dataclass(c):
            for name in re.findall(r"\bself\.([a-z]\w*)\s*=", inspect.getsource(init)):
                found.setdefault(name, property)
    return found


def py_params(func, method=False):
    sig = getattr(func, "__nb_signature__", None)
    if sig is None:
        params = list(inspect.signature(func).parameters.values())
        return py_signature(params[1:] if method else params)
    # nanobind: the overload the docs name; a deprecated one is the old spelling.
    text, _, defaults = next(s for s in sig if not (s[1] or "").startswith("Deprecated"))
    inner = text[text.index("(") + 1 : text.rindex(")")]
    out = []
    for p in split_top(inner, ","):
        name, _, default = p.partition("=")
        name = name.split(":")[0].strip()
        if name in ("self", "*", "/"):
            continue
        default = default.strip()
        if m := re.fullmatch(r"\\(\d+)", default):
            value = py_value(defaults[int(m.group(1))])
        elif default:
            value = eval(default, {"None": None})  # a literal nanobind printed
        else:
            value = "required"
        out.append((name, value))
    return render(out)


def py_signature(params):
    out = []
    for p in params:
        if p.kind is p.VAR_POSITIONAL:
            out.append(("*" + p.name, "required"))
        elif p.kind is p.VAR_KEYWORD:
            out.append(("**" + p.name, "required"))
        else:
            out.append((p.name, py_value(p.default)))
    return render(out)


def cpp_classes():
    return {n for h in headers().values() for n, t in h.types.items() if "methods" in t}


def differences():
    cpp, py = cpp_facts(), py_facts()
    classes = cpp_classes()
    for c, (_, obj) in python_names().items():
        if c in classes and not (isinstance(obj, type) and not issubclass(obj, BaseException)):
            cpp = {k: v for k, v in cpp.items() if not k[1].startswith(c + ".")}
            py.pop(("params", c), None)
    for key in [k for k in cpp if k[0] == "overloads"]:
        py.pop(("params", key[1]), None)
        py.pop(("form", key[1]), None)
    one_sided = {k[1] for k in set(cpp) ^ set(py) if k[0] in ("name", "member")} - set(OPTIONS)
    diff = {}
    for key in sorted(set(cpp) | set(py)):
        owner = key[1].rpartition(".")[0]
        if key[0] != "name" and (
            owner in one_sided or (key[0] != "member" and key[1] in one_sided)
        ):
            continue
        # A property has no parameters: a form that differs is the one difference.
        if key[0] == "params" and cpp.get(("form", key[1])) != py.get(("form", key[1])):
            continue
        if cpp.get(key) != py.get(key):
            diff[key] = (cpp.get(key), py.get(key))
    return diff


def report(keys, diff):
    return "\n".join(f"{k}: C++ {diff[k][0]!r}, Python {diff[k][1]!r}" for k in keys)


def test_every_header_is_compared_or_says_why_not():
    installed = {
        str(p.relative_to(INCLUDE)) for p in INCLUDE.rglob("*.hpp") if p.parent.name != "detail"
    }
    assert installed == set(COMPARED) | set(NOT_COMPARED)


def test_the_headers_read_as_declarations():
    """A declaration the scanner stops reading would vanish from both sides unseen."""
    read = headers()
    for name, header in read.items():
        assert header.types or header.functions, name
    methods = sum(len(t.get("methods", ())) for h in read.values() for t in h.types.values())
    assert methods > 100
    facts = cpp_facts()
    for anchor in (
        ("params", "Subscription.take_blocking"),
        ("params", "Loan.copy_from"),
        ("default", "PublisherOptions.fence_timeout"),
        ("value", "gpu::Route.SHM_DIRECT"),
        ("member", "ChannelStats.waiters"),
        ("overloads", "PartitionedExecutor.add_node"),
    ):
        assert anchor in facts, anchor


def test_python_mirrors_cpp_but_for_the_listed_differences():
    diff = differences()
    unlisted = [k for k in diff if k not in ALLOWED]
    assert not unlisted, "differences not in ALLOWED:\n" + report(unlisted, diff)


def test_every_listed_difference_still_differs():
    diff = differences()
    stale = [k for k in ALLOWED if k not in diff]
    assert not stale, f"no longer differ, take them out of ALLOWED: {stale}"


def test_every_name_correspondence_names_two_live_names():
    cpp, py = cpp_facts(), python_names()
    for c, p in NAMES.items():
        assert ("name", c) in cpp, c
        assert c in py and py[c][0] == p, p


def test_no_python_timeout_is_in_seconds():
    """A duration is a datetime.timedelta, as JoinOptions'; no parameter is named for seconds."""
    for key, value in py_facts().items():
        if key[0] == "params":
            assert "_sec" not in value, key
