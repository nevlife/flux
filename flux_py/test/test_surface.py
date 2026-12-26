"""The Python module mirrors the installed C++ headers: where both give a feature, the same names,
parameters in the same order, and the same defaults.

Both surfaces are read into facts keyed (kind, subject), subjects spelled as in C++ without
`flux::`. A Python name reaches its C++ twin through NAMES; any other name is the same in both.
Every fact that differs must be in ALLOWED or PENDING with its reason, and every entry of either
must still differ, so the lists cannot outlive what they excuse.

The rules by which each language spells the same call, which are no differences:
- A C++ enum value `ShmDirect` is Python's `SHM_DIRECT`, and a C++ constant `kNoSchema` Python's
  `NO_SCHEMA`.
- A C++ const member function without parameters that returns a value is a Python property, as is
  a struct field; any other member function is a Python method.
- A C++ options struct (OPTIONS) is the keyword-only arguments of the Python constructor, and the
  C++ parameter that takes it is none in Python.
- A void C++ member function with parameters of Publisher or Subscription, `set_<x>` or `<x>`,
  called after construction, is the Python constructor's keyword `<x>` when there is one: an
  option. Its parameters and Python's default are not compared.
- A C++ enum class that types an option field or a `set_` parameter is a Python string: the
  value's name in snake case (`Growth::PowerOfTwo` is "power_of_two", `{}` the value listed
  first). Python has no name for it.
- A C++ duration `<x>`, a parameter or an option field, is Python's `<x>_sec`, seconds as a
  float, as rclpy's timeout_sec. A negative one, no limit, is Python's None.
- A C++ default-constructed default (`T()`, `T{}`, `{}`) is Python's None, as Python evaluates a
  default once; a C++ field without an initializer is Python's None or an empty sequence.
A C++ class whose Python twin is a function or an exception is compared by its name only. A C++
overload set leaves the Python parameters uncompared, and so does a member whose form differs. A
name or member on one side only is reported once, without what it holds. Types are not compared:
they differ by language.
"""

import dataclasses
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
    "schemas.hpp",
    "subscription.hpp",
    "topics.hpp",
)
NOT_COMPARED = {
    "node_ref.hpp": "how C++ takes any rclcpp node type; Python takes the rclpy node",
    "nvbufsurface.hpp": "NvBufSurface for Jetson engines, a C++ API",
    "ros_adapter.hpp": "finds a generated C++ adapter by its ROS type at compile time",
    "wire.hpp": "the frame layout generated code reads; test_surface_generated compares its spans",
}

# C++ name: Python name, where they differ.
NAMES = {
    "ArenaScope": "arena_scope",
    "CallbackScope": "callback_scope",
    "gpu::FenceWait": "FenceWait",
    "gpu::fingerprint": "gpu_fingerprint",
    "gpu::Platform": "Platform",
    "gpu::Route": "Route",
    "gpu::probe": "probe",
    "gpu::wedged": "gpu_wedged",
    "message_filters::StampedFrame": "message_filters.StampedFrame",
    "message_filters::Subscriber": "message_filters.Subscriber",
}
# A C++ options struct is the keyword-only arguments of the Python constructor, `fingerprint`
# aside, in any order.
OPTIONS = {
    "JoinOptions": "Join",
    "PublisherOptions": "Publisher",
    "SubscriptionOptions": "Subscription",
}
# Structs Python constructs too, so their defaults are compared.
CONSTRUCTED = ("JoinStats", *OPTIONS)

# The members of rclcpp::Executor that flux::Executor inherits and its header does not declare.
INHERITED = {"Executor": ("add_node", "remove_node", "spin_once", "spin_until_future_complete")}

# Differences no rule of the docstring explains, each with its reason, which starts with its kind:
# "language", forced by the language; "idiom", judged the language's way; "scope", a C++ feature
# Python is not given.
FORCED = "language"
IDIOM = "idiom"
SCOPE = "scope"
ALLOWED = {
    ("spelling", "ArenaScope"): f"{FORCED}: no destructor; a context manager yields open()",
    ("name", "CallbackHook"): f"{FORCED}: any Python callable",
    ("spelling", "CallbackScope"): f"{FORCED}: no destructor; a context manager and decorator",
    ("name", "DType"): f"{FORCED}: numpy dtypes",
    ("params", "Executor.__init__"): f"{FORCED}: Python wraps an rclpy executor",
    ("member", "Executor.spin_all"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_once"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_some"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("overloads", "Executor.add"): f"{FORCED}: no overloads in Python",
    ("overloads", "Executor.add_node"): f"{FORCED}: rclcpp::Executor's, for each node type",
    ("overloads", "Executor.remove_node"): f"{FORCED}: rclcpp::Executor's, for each node type",
    ("overloads", "Executor.spin_until_future_complete"): (
        f"{FORCED}: rclcpp::Executor's template, for any future and duration"
    ),
    ("member", "Frame.after"): f"{FORCED}: __dlpack__(stream=) orders the streams",
    ("member", "Frame.array"): f"{FORCED}: numpy",
    ("member", "Frame.before"): f"{FORCED}: __dlpack__(stream=) orders the streams",
    ("params", "Frame.copy_to"): (
        f"{IDIOM}: a buffer carries its length, and the defaulted `at` goes last"
    ),
    (
        "member",
        "Frame.copy_to_host",
    ): f"{FORCED}: numpy, a new array of the frame's shape and dtype",
    ("member", "Frame.data"): f"{FORCED}: numpy, through array",
    ("member", "Frame.device_ptr"): f"{FORCED}: DLPack and __cuda_array_interface__",
    ("member", "Frame.dmabuf_fd"): f"{SCOPE}: image slots, refused unless image_slots is on",
    ("member", "Frame.dtype"): f"{FORCED}: numpy",
    ("member", "Frame.gpu_heap"): f"{FORCED}: what generated C++ reads; Python's is internal",
    ("member", "Frame.heap"): f"{FORCED}: what generated C++ reads; Python's is internal",
    ("member", "Frame.image_layout"): f"{SCOPE}: image slots, refused unless image_slots is on",
    ("member", "Frame.meta"): f"{FORCED}: numpy, through shape, dtype and nbytes",
    ("member", "Frame.nbytes"): f"{FORCED}: numpy",
    ("member", "Frame.shape"): f"{FORCED}: numpy",
    ("member", "Frame.size"): f"{FORCED}: numpy, through nbytes",
    ("member", "Frame.trace_channel"): f"{FORCED}: what C++ trace reads; Python's is internal",
    ("name", "FrameMeta"): f"{FORCED}: Frame.shape, dtype and nbytes, as a numpy array",
    ("name", "ImageLayout"): f"{SCOPE}: image slots, refused unless image_slots is on",
    ("name", "InvalidArgument"): f"{FORCED}: Python's ValueError, as an exception type",
    ("member", "Join.add_to_callback_group"): f"{FORCED}: rclpy executors take nodes",
    ("member", "Join.callback"): f"{FORCED}: C++ keeps it private",
    ("member", "Join.subscriptions"): f"{FORCED}: C++ keeps them private",
    ("params", "Loan.copy_from"): (
        f"{IDIOM}: a buffer carries its length, and the defaulted `at` goes last"
    ),
    ("member", "Loan.array"): f"{FORCED}: numpy",
    ("member", "Loan.data"): f"{FORCED}: numpy, through array",
    ("member", "Loan.device_ptr"): f"{FORCED}: DLPack and __cuda_array_interface__",
    ("member", "Loan.dmabuf_fd"): f"{SCOPE}: image slots, refused unless image_slots is on",
    ("member", "Loan.heap"): f"{FORCED}: what generated C++ writes; Python's is internal",
    ("member", "Loan.image_layout"): f"{SCOPE}: image slots, refused unless image_slots is on",
    ("member", "Loan.resize"): f"{FORCED}: the arrays handed out carry the length",
    ("member", "Loan.set_aux_len"): f"{FORCED}: a property, aux_len",
    ("form", "Loan.aux"): f"{IDIOM}: a property as on a Frame; not const in C++ for the C call",
    ("form", "Loan.capacity"): f"{IDIOM}: a property; not const in C++ for the C call",
    ("overloads", "Loan.commit"): f"{FORCED}: no overloads in Python",
    ("overloads", "PartitionedExecutor.add"): f"{FORCED}: no overloads in Python",
    ("overloads", "PartitionedExecutor.add_node"): f"{FORCED}: C++ takes any node type",
    ("overloads", "PartitionedExecutor.on_callback"): (
        f"{FORCED}: no overloads in Python; the factory alone, or a group and its hook"
    ),
    ("overloads", "PartitionedExecutor.on_thread_start"): (
        f"{FORCED}: no overloads in Python; the hook for every thread alone, or a unit and its hook"
    ),
    ("overloads", "PartitionedExecutor.remove_node"): f"{FORCED}: C++ takes any node type",
    ("overloads", "Publisher.loan"): f"{FORCED}: no overloads in Python",
    ("overloads", "Publisher.publish"): f"{FORCED}: no overloads in Python",
    ("member", "PublisherOptions.mirror_qos"): f"{IDIOM}: the qos of C++ mirror_to_ros(qos)",
    ("default", "PublisherOptions.image_encoding"): (
        f"{IDIOM}: ImageEncoding::None is the empty string"
    ),
    ("overloads", "QoS.__init__"): f"{FORCED}: keyword arguments, as C++ chains setters",
    ("overloads", "QoS.max_borrow"): f"{FORCED}: set by the constructor, read as a property",
    ("overloads", "QoS.replay"): f"{FORCED}: set by the constructor, read as a property",
    ("member", "QoS.transient_local"): f"{IDIOM}: rclcpp's name for replay(n), kept beside it",
    ("name", "Schemas"): f"{SCOPE}: the ROS tools' schema registry; Python has ros_type_of",
    ("name", "Schemas::Type"): f"{SCOPE}: the ROS tools' schema registry; Python has ros_type_of",
    ("params", "Subscription.__init__"): (
        f"{IDIOM}: rclpy's order, callback then qos by name; create_subscription takes C++'s"
    ),
    ("member", "Subscription.add_to_callback_group"): f"{FORCED}: rclpy executors take nodes",
    ("member", "Subscription.callback"): (
        f"{IDIOM}: rclpy's Subscription.callback; C++ keeps it private"
    ),
    ("member", "SubscriptionOptions.qos"): (
        f"{IDIOM}: the constructor takes qos by name, after the callback"
    ),
    ("name", "UsageError"): (
        f"{IDIOM}: C++ throws std::logic_error; Python raises it as UsageError, a flux.Error"
    ),
    ("name", "WireError"): f"{FORCED}: an exception type; a C++ View answers ok__()",
    ("name", "aux"): f"{FORCED}: also reads the arrays a Frame handed out",
    ("name", "dtype_size"): f"{FORCED}: numpy's itemsize",
    ("name", "in_arena"): f"{SCOPE}: what Schemas::Type::inline_arena asks of a frame",
    ("spelling", "gpu::FenceWait"): f"{IDIOM}: one flat module, no gpu submodule",
    ("spelling", "gpu::Platform"): f"{IDIOM}: one flat module, no gpu submodule",
    ("spelling", "gpu::Route"): f"{IDIOM}: one flat module, no gpu submodule",
    ("spelling", "gpu::fingerprint"): f"{IDIOM}: one flat module, where gpu_ marks the GPU one",
    ("spelling", "gpu::probe"): f"{IDIOM}: one flat module, no gpu submodule",
    ("spelling", "gpu::wedged"): f"{IDIOM}: one flat module, where gpu_ marks the GPU one",
    ("params", "stamp_of"): f"{FORCED}: C++ takes the adapter as a template argument",
    ("name", "to_string"): f"{FORCED}: str(published)",
    ("spelling", "message_filters::StampedFrame"): f"{FORCED}: a module, not a namespace",
    ("params", "message_filters::StampedFrame.__init__"): f"{FORCED}: a C++ aggregate",
    ("form", "message_filters::StampedFrame.view"): (
        f"{IDIOM}: a method on both sides, a new View each call"
    ),
    ("spelling", "message_filters::Subscriber"): f"{FORCED}: a module, not a namespace",
    ("params", "message_filters::Subscriber.__init__"): (
        f"{FORCED}: the adapter, a template argument in C++"
    ),
    ("member", "message_filters::Subscriber.add_to_callback_group"): f"{FORCED}: rclpy nodes",
    ("form", "message_filters::Subscriber.getTopic"): (
        f"{IDIOM}: message_filters' name, a method in rclpy"
    ),
}

# Differences not aligned yet: "pending <n>", <n> numbering the change that is to align it.
PENDING = {
    ("name", "DEFAULT_MAX_SUBSCRIBERS"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "DEFAULT_SLOT_COUNT"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "DEFAULT_SLOT_SIZE"): "pending 24: C++ uses the FLUX_ macro",
    ("member", "Frame.on_device"): "pending 24",
    ("member", "Loan.aux_len"): "pending 24: C++ has no aux length read",
    ("member", "Publisher.stream"): "pending 21: C++ has Loan::stream() and Frame::stream()",
    ("member", "PublisherOptions.stream"): "pending 21: caller-made streams",
    ("name", "SLOT_STRING_BYTES"): "pending 24: C++ uses the FLUX_ macro",
    ("member", "Subscription.set_release_mode"): "pending 9: the name, Python's release=",
    ("member", "Subscription.stream"): "pending 21: C++ has Frame::stream()",
    ("member", "SubscriptionOptions.release"): "pending 9: the name, C++ set_release_mode()",
    ("member", "SubscriptionOptions.stream"): "pending 21: caller-made streams",
    ("name", "UNTYPED_SLOT_SIZE"): "pending 24: C++ uses the FLUX_ macro",
    ("name", "gpu::Stream"): "pending 21: caller-made streams",
    ("name", "gpu::stream_for"): "pending 21: caller-made streams",
    ("name", "kMaxDims"): "pending 24: constant names",
}


# The C++ headers.


def strip(text):
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])'", "''", text)
    text = re.sub(r"^\s*#(?:[^\n]*\\\n)*[^\n]*", "", text, flags=re.M)
    return re.sub(r"\[\[[^\]]*\]\]", "", text)


def preprocess(text, defined):
    """`text` with the branches of #if, #ifdef and #ifndef a build defining `defined` leaves out;
    a test of a header's presence is false."""
    kept, stack = [], []
    for line in re.sub(r"\\\n", " ", text).split("\n"):
        m = re.match(r"\s*#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)", line)
        if not m:
            kept.append(line if all(stack) else "")
            continue
        word, cond = m.group(1), m.group(2).strip()
        if word in ("ifdef", "ifndef"):
            stack.append((cond in defined) == (word == "ifdef"))
        elif word == "if":
            stack.append(_holds(cond, defined))
        elif word in ("elif", "else"):
            # Taken only if no branch before it was: a branch taken is marked None.
            taken = stack[-1] is None or stack[-1]
            stack[-1] = None if taken else (word == "else" or _holds(cond, defined))
        else:
            stack.pop()
        kept.append("")
    return "\n".join(kept)


def _holds(cond, defined):
    cond = re.sub(r"defined\s*\(?\s*(\w+)\s*\)?", lambda m: str(m.group(1) in defined), cond)
    cond = re.sub(r"\b(?!True|False)\w+\s*\([^)]*\)", "False", cond)
    cond = cond.replace("||", " or ").replace("&&", " and ").replace("!", " not ")
    return bool(eval(cond, {}))  # an #if of defined(), ||, && and !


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


def untemplated(head):
    """`head` without its leading `template <...>`s, whose defaults hold `=` and `>`."""
    while head.startswith("template <"):
        depth = 0
        for j, ch in enumerate(head):
            depth += (ch == "<") - (ch == ">")
            if ch == ">" and depth == 0:
                head = head[j + 1 :].strip()
                break
        else:
            return head
    return head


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


def call_at(head):
    """The index of the parenthesis outside template brackets, -1 for none."""
    depth = 0
    for j, ch in enumerate(head):
        depth += (ch == "<") - (ch == ">")
        if ch == "(" and depth == 0:
            return j
    return -1


class Header:
    """The public declarations in namespace `root` of one header, those in `hidden` namespaces
    left out. A class specialization is a type of its own, `View<sensor_msgs::msg::Image>`.
    `defined`, when given, are the macros of the build whose #if branches are read; otherwise every
    branch is."""

    def __init__(self, path, root="flux", hidden=("detail",), defined=None):
        self.root, self.hidden = root, hidden
        self.types = {}  # name: {"kind", "values"} or {"kind", "methods", "fields", "bases", ...}
        self.functions = {}  # name: [params]
        self.constants = []
        text = path.read_text()
        self._scan(strip(text if defined is None else preprocess(text, defined)))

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
            owner = "::".join(s[1] for s in scopes if s[1] != self.root)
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
            whole, root = m.group(1), self.root
            name = root if whole == root else whole.removeprefix(root + "::")
            inside = (
                whole == root or whole.startswith(root + "::") or (scopes and scopes[0][1] == root)
            )
            scopes.append(["namespace" if inside and name not in self.hidden else "skip", name, ""])
            return i + 1
        cls = r"(class|struct) (\w+)(<.*?>)?(?: final)?(?: : (.*))?"
        if m := re.fullmatch(cls, untemplated(head)):
            kind, name, args, bases = m.groups()
            if visible:
                self.types[qualified + name + (args or "")] = {
                    "kind": kind,
                    "methods": {},
                    "fields": [],
                    "constants": [],
                    "bases": [
                        re.sub(r"^(public|protected|private) ", "", b)
                        for b in split_top(bases or "", ",")
                    ],
                }
            access = "public" if kind == "struct" else "private"
            scopes.append(["class" if visible else "skip", name + (args or ""), access])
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
        head = untemplated(head)
        if visible and call_at(head) >= 0:
            self._function(head, scopes, owner)
        elif visible and scopes and scopes[-1][0] == "class" and re.search(r"[\w=]$", head):
            self._field(head + " " + text[i:end], owner)
        return end

    def _statement(self, head, scopes, owner):
        head = untemplated(head)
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
        j = call_at(head)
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
            if re.search(r"::\s*~?\w+\s*$", before):
                return  # a member defined outside its class
            self.functions.setdefault((f"{owner}::" if owner else "") + name, []).append(entry)
            return
        cls = self.types[owner]
        if name.startswith("~") or re.search(r"=\s*(delete|default)\s*$", after):
            return
        if name == scopes[-1][1].partition("<")[0]:
            # Copies and moves are no surface.
            if any(re.search(rf"\b{name}\s*&", t) for t, _, _ in params):
                return
            name, entry["returns"] = "__init__", False
        if re.match(r"\s*static\b", before):
            entry["static"] = True
        cls["methods"].setdefault(name, []).append(entry)

    def _field(self, head, owner):
        if m := re.match(r"(?:inline )?static (?:constexpr|const) .*?(\w+) ?[={]", head):
            self.types[owner]["constants"].append(m.group(1))
            return
        if head.startswith(("static ", "using ", "friend ")):
            return
        declared, name, default = declaration(head)
        self.types[owner]["fields"].append((name, default, declared))


def c_struct_fields(name):
    body = re.search(rf"typedef struct {name} \{{(.*?)\}} {name};", strip(FLUX_H.read_text()), re.S)
    return [re.findall(r"\w+", f)[-1] for f in body.group(1).split(";") if f.strip()]


# Values, in one vocabulary for both sides.

DEFAULT_OBJECT = None  # T(), T{}, {}: Python's None
EMPTY = "empty"  # a field left default-constructed: Python's None or an empty sequence


def type_of(declared):
    """The type a parameter or field `declared` names, without const and &."""
    return re.sub(r"\bconst\b|&", "", declared.rpartition(" ")[0]).strip()


def snake(value):
    return upper(value).lower()


def upper(camel):
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", camel).upper()


def constant(cpp):
    """Python's spelling of a C++ constant `kNoSchema`, NO_SCHEMA; None for another name."""
    m = re.fullmatch(r"k([A-Z]\w*)", cpp)
    return upper(m.group(1)) if m else None


def seconds(value):
    """A C++ duration's value as Python's: seconds, and None for a negative one, no limit."""
    if value == "required":
        return value
    n = int(value.split()[0])
    return None if n < 0 else n / 1e9


def cpp_value(expr, chrono=False):
    if expr is None:
        return "required"
    if re.fullmatch(r"-?\d+", expr):
        return int(expr)
    if m := re.fullmatch(r"\{(-?\d+)\}", expr):
        return f"{m.group(1)} ns" if chrono else int(m.group(1))
    if m := re.fullmatch(r"std::chrono::nanoseconds\((-?\d+)\)", expr):
        return f"{m.group(1)} ns"
    if m := re.fullmatch(r"(-?\d+\.\d*)[fF]?", expr):
        return float(m.group(1))
    if m := re.fullmatch(r"(?:rclcpp::)?QoS\((\d+)\)", expr):
        return int(m.group(1))  # a depth, as Python's qos takes it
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
    return value


def py_default(value):
    return (
        EMPTY if value is None or (isinstance(value, tuple | list | str) and not value) else value
    )


def render(params):
    return "(" + ", ".join(p if v == "required" else f"{p}={v!r}" for p, v in params) + ")"


# The two surfaces as facts.


@dataclasses.dataclass
class Surface:
    """One comparison: the C++ headers read, and the Python module's public names. `names` and
    the other maps are as NAMES, OPTIONS, CONSTRUCTED and INHERITED say for flux."""

    read: dict
    python: dict  # {Python name, or the C++ spelling of an unmapped one: object}
    names: dict = dataclasses.field(default_factory=dict)
    options: dict = dataclasses.field(default_factory=dict)
    constructed: tuple = ()
    inherited: dict = dataclasses.field(default_factory=dict)
    c_structs: dict = dataclasses.field(default_factory=dict)
    # Whether a C++ setter called after construction is the Python constructor's keyword.
    setters: bool = True


def flux_surface():
    found = {name: getattr(flux, name) for name in flux.__all__}
    for name in dir(flux.message_filters):
        obj = getattr(flux.message_filters, name)
        if not name.startswith("_") and getattr(obj, "__module__", "") == "flux.message_filters":
            found[f"message_filters.{name}"] = obj
    return Surface(
        read={h: Header(INCLUDE / h) for h in COMPARED},
        python=found,
        names=NAMES,
        options=OPTIONS,
        constructed=CONSTRUCTED,
        inherited=INHERITED,
        c_structs={
            "ChannelStats": "flux_channel_stats",
            "Refused": "flux_refused",
            "gpu::FenceWait": "flux_fence_wait",
        },
    )


def headers():
    return flux_surface().read


def is_options(declared, s):
    """Whether a parameter takes an options struct, which may be named from inside its class."""
    t = type_of(declared)
    return t in s.options or any(o.endswith("::" + t) for o in s.options)


def cpp_params(params, s):
    out = []
    for declared, name, default in params:
        if is_options(declared, s):
            continue
        value = cpp_value(default, "chrono" in declared)
        if "chrono" in declared:
            name, value = f"{name}_sec", seconds(value)
        out.append(("*" + name if "..." in declared else name, value))
    return render(out)


def string_enums(s):
    """{name: values} of the enums that type an option field or a `set_` parameter."""
    enums = {n: t["values"] for h in s.read.values() for n, t in h.types.items() if "values" in t}
    found = {}
    for h in s.read.values():
        for name, t in h.types.items():
            declared = [d for _, _, d in t["fields"]] if name in s.options else []
            if name in s.options.values():
                for method, overloads in t["methods"].items():
                    if method.startswith("set_"):
                        declared += [d for o in overloads for d, _, _ in o["params"]]
            found.update({type_of(d): enums[type_of(d)] for d in declared if type_of(d) in enums})
    return found


def cpp_facts(s):
    facts = {}
    strings = string_enums(s)
    for header in s.read.values():
        for name in header.constants:
            facts[("name", name)] = True
        for name, overloads in header.functions.items():
            facts[("name", name)] = True
            facts[("params", name)] = cpp_params(overloads[0]["params"], s)
            if len(overloads) > 1:
                facts[("overloads", name)] = len(overloads)
        for name, t in header.types.items():
            if name in strings:
                continue
            if name not in s.options:
                facts[("name", name)] = True
            if t["kind"] == "enum":
                for v in t["values"]:
                    facts[("value", f"{name}.{upper(v)}")] = True
            elif t["kind"] == "alias":
                for f in c_struct_fields(s.c_structs[name]) if name in s.c_structs else ():
                    facts[("member", f"{name}.{f}")] = True
                    facts[("form", f"{name}.{f}")] = "property"
            else:
                class_facts(facts, name, t, strings, s)
    return facts


def cpp_default(default, declared, strings):
    if type_of(declared) in strings:
        value = default if default not in (None, "{}") else strings[type_of(declared)][0]
        return snake(value.rpartition("::")[2])
    if default is None:
        return EMPTY
    value = cpp_value(default, "chrono" in declared)
    if "chrono" in declared:
        value = seconds(value)
    return EMPTY if value is DEFAULT_OBJECT else value


def class_facts(facts, name, t, strings, s):
    for field, default, declared in t["fields"]:
        if name in s.options and "chrono" in declared:
            field += "_sec"
        facts[("member", f"{name}.{field}")] = True
        facts[("form", f"{name}.{field}")] = "property"
        if name in s.constructed:
            facts[("default", f"{name}.{field}")] = cpp_default(default, declared, strings)
    for method in s.inherited.get(name, ()):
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
            facts[("params", subject)] = cpp_params(o["params"], s)
        setter = o["params"] and not o["returns"] and method != "__init__"
        if s.setters and name in s.options.values() and setter:
            facts[("setter", subject)] = method.removeprefix("set_")


def python_names(s):
    """{C++ spelling: (Python name, object)} of the module's public names."""
    py_to_cpp = {py: cpp for cpp, py in s.names.items()}
    for h in s.read.values():
        py_to_cpp.update({constant(c): c for c in h.constants if constant(c)})
    return {
        py_to_cpp.get(name, name.replace("message_filters.", "message_filters::")): (name, obj)
        for name, obj in s.python.items()
    }


def py_facts(s):
    facts = {}
    for cpp, (py, obj) in python_names(s).items():
        facts[("name", cpp)] = True
        if cpp in s.names:
            facts[("spelling", cpp)] = py
        if isinstance(obj, type) and issubclass(obj, enum.Enum):
            for v in obj.__members__:
                facts[("value", f"{cpp}.{v}")] = True
        elif isinstance(obj, type) and not issubclass(obj, BaseException):
            py_class_facts(facts, cpp, obj, s)
        elif isinstance(obj, type):
            pass  # an exception: its name
        elif callable(obj):
            facts[("params", cpp)] = py_params(obj)
    return facts


def py_class_facts(facts, cpp, cls, s):
    options = {v: k for k, v in s.options.items()}.get(cpp)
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
            facts[("default", f"{cpp}.{f.name}")] = py_default(default)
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
                facts[("default", f"{options}.{p.name}")] = py_default(p.default)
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
        # The `=` outside brackets: a type such as ndarray[order='C'] holds some.
        name, *default = split_top(p, "=")
        default = default[0] if default else ""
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
            if p.name != "options":  # **options is the C++ options struct
                out.append(("**" + p.name, "required"))
        else:
            out.append((p.name, py_value(p.default)))
    return render(out)


def cpp_classes(s):
    return {n for h in s.read.values() for n, t in h.types.items() if "methods" in t}


def as_options(cpp, py, s):
    """The C++ setters that are Python constructor keywords, as their options' fields."""
    struct = {v: k for k, v in s.options.items()}
    for key, option in [(k, v) for k, v in cpp.items() if k[0] == "setter"]:
        del cpp[key]
        subject = f"{struct[key[1].partition('.')[0]]}.{option}"
        if ("member", subject) in py:
            for kind in ("member", "form", "params"):
                cpp.pop((kind, key[1]), None)
            cpp[("member", subject)] = True
            cpp[("form", subject)] = "property"
            py.pop(("default", subject), None)


def differences(s=None, cpp=None):
    """{key: (C++, Python)} of the facts that differ. `cpp`, when given, are the C++ facts as a
    caller has completed them."""
    s = s or flux_surface()
    cpp, py = cpp if cpp is not None else cpp_facts(s), py_facts(s)
    as_options(cpp, py, s)
    classes = cpp_classes(s)
    for c, (_, obj) in python_names(s).items():
        if c in classes and not (isinstance(obj, type) and not issubclass(obj, BaseException)):
            cpp = {k: v for k, v in cpp.items() if not k[1].startswith(c + ".")}
            py.pop(("params", c), None)
    for key in [k for k in cpp if k[0] == "overloads"]:
        py.pop(("params", key[1]), None)
        py.pop(("form", key[1]), None)
    one_sided = {k[1] for k in set(cpp) ^ set(py) if k[0] in ("name", "member")} - set(s.options)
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


def unlisted(diff, *lists):
    listed = set().union(*lists)
    return [k for k in diff if k not in listed]


def stale(diff, *lists):
    return [k for lst in lists for k in lst if k not in diff]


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
    facts = cpp_facts(flux_surface())
    for anchor in (
        ("params", "Subscription.take_blocking"),
        ("params", "Loan.copy_from"),
        ("setter", "Publisher.set_fence_timeout"),
        ("default", "JoinOptions.timeout_sec"),
        ("value", "gpu::Route.SHM_DIRECT"),
        ("member", "ChannelStats.waiters"),
        ("overloads", "PartitionedExecutor.add_node"),
        ("name", "kNoSchema"),
    ):
        assert anchor in facts, anchor


def test_python_mirrors_cpp_but_for_the_listed_differences():
    diff = differences()
    missing = unlisted(diff, ALLOWED, PENDING)
    assert not missing, "differences not in ALLOWED or PENDING:\n" + report(missing, diff)


def test_every_listed_difference_still_differs():
    gone = stale(differences(), ALLOWED, PENDING)
    assert not gone, f"no longer differ, take them out of their list: {gone}"


def test_each_list_holds_its_kind():
    assert all(r.startswith((f"{FORCED}:", f"{IDIOM}:", f"{SCOPE}:")) for r in ALLOWED.values())
    assert all(r.startswith("pending ") for r in PENDING.values())


def test_every_name_correspondence_names_two_live_names():
    s = flux_surface()
    cpp, py = cpp_facts(s), python_names(s)
    for c, p in NAMES.items():
        assert ("name", c) in cpp, c
        assert c in py and py[c][0] == p, p


def test_a_constant_is_spelled_by_rule():
    assert constant("kNoSchema") == "NO_SCHEMA"
    assert constant("kTensorAt") == "TENSOR_AT"
    assert constant("kind") is None
