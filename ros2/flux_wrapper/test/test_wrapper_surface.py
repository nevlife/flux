"""The Python flux_wrapper mirrors its C++ headers, as flux_py's test_surface compares flux: the same
rules, read in a build with flux and CUDA, which has the most of the C++ surface.

The rules beyond test_surface's, which are no differences:
- A class's public members include those of its `detail` base, and a specialization's
  (`View<sensor_msgs::msg::Image>`) are the class's.
- A C++ View's accessor of a field of its message, `x()`, is Python's attribute `x`: a Python
  View reads every field of the message by its name. A C++ Loan's `set_x(v)` of a field is
  Python's `loan.x = v`.
"""

import importlib.util
import sys
from pathlib import Path

from sensor_msgs.msg import CompressedImage, Image, PointCloud2

import flux
import flux_wrapper
import flux_wrapper.message_filters

_TEST_SURFACE = Path(__file__).resolve().parents[3] / "flux_py" / "test" / "test_surface.py"
_spec = importlib.util.spec_from_file_location("flux_test_surface", _TEST_SURFACE)
surface = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = surface
_spec.loader.exec_module(surface)

INCLUDE = Path(__file__).resolve().parents[1] / "include" / "flux_wrapper"
COMPARED = (
    "detail/cloud.hpp",
    "detail/cloud_decimator.hpp",
    "detail/derived_topic.hpp",
    "detail/image_compressor.hpp",
    "detail/jpeg.hpp",
    "executor.hpp",
    "message_filters.hpp",
    "messages.hpp",
    "publisher.hpp",
    "runtime.hpp",
    "subscription.hpp",
)
NOT_COMPARED = {
    "detail/copy_but_data.hpp": "copies a ROS message but its data, for to_msg()",
    "flux_wrapper.hpp": "includes the others",
}
DEFINED = {"USE_FLUX_ENABLED", "FLUX_WRAPPER_CUDA"}
MESSAGES = {"Image": Image, "PointCloud2": PointCloud2, "CompressedImage": CompressedImage}

OPTIONS = {
    "PublisherOptions": "Publisher",
    "SubscriptionOptions": "Subscription",
    "ImageCompressor::Options": "ImageCompressor",
    "CloudDecimator::Options": "CloudDecimator",
}
FORCED, IDIOM, SCOPE = surface.FORCED, surface.IDIOM, surface.SCOPE
ALLOWED = {
    ("member", "CloudDecimator.close"): f"{FORCED}: no destructor; close() stops it as it does",
    ("member", "ImageCompressor.close"): f"{FORCED}: no destructor; close() stops it as it does",
    ("member", "CloudDecimator.produced"): f"{SCOPE}: the detail base's count; decimated is public",
    ("member", "ImageCompressor.produced"): f"{SCOPE}: the detail base's count; encoded is public",
    ("member", "ImageCompressor::Options.input"): (
        f"{SCOPE}: the Python compressor reads host copies only"
    ),
    ("member", "Executor.spin_all"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_once"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("member", "Executor.spin_some"): f"{FORCED}: inherited from rclcpp::Executor, refused",
    ("overloads", "Executor.add"): f"{FORCED}: no overloads; a Subscription or a Subscriber",
    ("overloads", "Executor.add_node"): f"{FORCED}: rclcpp::Executor's, for each node type",
    ("overloads", "Executor.remove_node"): f"{FORCED}: rclcpp::Executor's, for each node type",
    ("overloads", "Executor.spin_until_future_complete"): (
        f"{FORCED}: rclcpp::Executor's template, for any future and duration"
    ),
    ("overloads", "Publisher.publish"): f"{FORCED}: no overloads; a Loan or a ROS message",
    ("overloads", "Subscription.__init__"): (
        f"{FORCED}: no overloads; any Python callback may keep the View, as a HeldCallback"
    ),
    ("form", "Publisher.get_subscription_count"): f"{IDIOM}: rclcpp's and rclpy's, a method",
    ("form", "View.to_msg"): f"{IDIOM}: a method on both sides, a new message each call",
    ("form", "View.without_data"): f"{IDIOM}: a method on both sides, a new message each call",
    ("form", "message_filters::Subscriber.getTopic"): (
        f"{IDIOM}: message_filters' name, a method in rclpy"
    ),
    ("member", "Subscription.callback_group"): f"{IDIOM}: rclpy's Subscription.callback_group",
    ("member", "View.after"): f"{FORCED}: __dlpack__(stream=) orders the streams",
    ("member", "View.device_ptr"): f"{FORCED}: device_data, with __dlpack__ and the CUDA interface",
    ("member", "View.device_data"): f"{FORCED}: what C++ device_ptr() points at, as an array",
    ("name", "Buffer"): f"{IDIOM}: alloc_buffer(n) gives a flux.Loan or a numpy array",
    ("name", "Field"): f"{IDIOM}: view.fields is a list of rclpy PointField",
    ("name", "Published"): f"{IDIOM}: PublishResult.status is a string (2026-12-25, owner)",
    ("name", "Span"): f"{FORCED}: numpy arrays",
    ("params", "Loan.__init__"): f"{SCOPE}: made by Publisher.loan(), not by the user",
    ("params", "View.__init__"): f"{SCOPE}: made by the subscription, not by the user",
    (
        "params",
        "Publisher.__init__",
    ): f"{FORCED}: C++ takes the message type as a template argument",
    ("params", "create_publisher"): f"{FORCED}: C++ takes the message type as a template argument",
    ("params", "create_subscription"): (
        f"{IDIOM}: rclpy's order (2026-12-25, owner); msg_type is C++'s template argument"
    ),
    ("params", "message_filters::Stamped.__init__"): f"{FORCED}: a C++ aggregate",
    ("params", "message_filters::Subscriber.__init__"): (
        f"{FORCED}: msg_type is C++'s template argument; callback_group and device are"
        " SubscriptionOptions' fields"
    ),
    ("member", "View.field"): (
        f"{IDIOM}: view.fields, a list; the x__size() shape is for generated code only"
    ),
    ("member", "View.fields_size"): (
        f"{IDIOM}: len(view.fields); the x__size() shape is for generated code only"
    ),
    ("member", "View.frame_id"): (
        f"{IDIOM}: view.header.frame_id; a property would hide a message field of that name"
    ),
    ("member", "View.stamp"): (
        f"{IDIOM}: view.header.stamp; a property would hide a message field of that name"
    ),
    ("member", "View.size"): (
        f"{IDIOM}: len(view.data) or device_data.nbytes; a property would hide a message field"
        " of that name"
    ),
}
# Numbered as the proposals of the mirror check record.
PENDING = {}


def read():
    return {
        h: surface.Header(INCLUDE / h, root="flux_wrapper", hidden=(), defined=DEFINED)
        for h in COMPARED
    }


def merged(headers):
    """The headers with each class holding its detail bases' and its specializations' members,
    and the detail names gone."""
    types = {n: t for h in headers.values() for n, t in h.types.items()}
    for name, t in types.items():
        for base in t.get("bases", ()):
            b = types.get(base.partition("<")[0])
            if b is not None:
                for m, overloads in b["methods"].items():
                    if m != "__init__":
                        t["methods"].setdefault(m, overloads)
    for name in [n for n in types if "<" in n and not n.startswith("detail::")]:
        primary, _, args = name.partition("<")
        msg = args.rstrip(">").rpartition("::")[2]
        fields = set(MESSAGES[msg].get_fields_and_field_types())
        for m, overloads in types[name]["methods"].items():
            if m.removeprefix("set_") in fields or m == "__init__":
                continue  # a field: Python's attribute of that name
            types[primary]["methods"].setdefault(m, overloads)
    # A root header is a field of every message that has one.
    types["Loan"]["methods"].pop("set_header")
    for h in headers.values():
        h.types = {n: t for n, t in h.types.items() if "<" not in n and "detail" not in n}
        h.functions = {n: f for n, f in h.functions.items() if "detail" not in n}
        h.constants = [c for c in h.constants if "detail" not in c]
    return headers


def wrapper_surface():
    headers = merged(read())
    # flux_wrapper::Executor is flux::Executor in a build with flux.
    flux_executor = surface.Header(surface.INCLUDE / "executor.hpp").types["Executor"]
    headers["executor.hpp"].types["Executor"] = flux_executor
    found = {name: getattr(flux_wrapper, name) for name in flux_wrapper.__all__}
    mf = flux_wrapper.message_filters
    for name in ("Stamped", "Subscriber"):
        found[f"message_filters.{name}"] = getattr(mf, name)
    return surface.Surface(
        read=headers,
        python=found,
        options=OPTIONS,
        constructed=tuple(OPTIONS),
        inherited=surface.INHERITED,
        setters=False,
    )


def differences():
    s = wrapper_surface()
    cpp = surface.cpp_facts(s)
    # detail::default_max_borrow() is flux's QoS default.
    cpp[("default", "SubscriptionOptions.max_borrow")] = flux.QoS().max_borrow
    return surface.differences(s, cpp)


def test_every_header_is_compared_or_says_why_not():
    installed = {str(p.relative_to(INCLUDE)) for p in INCLUDE.rglob("*.hpp")}
    assert installed == set(COMPARED) | set(NOT_COMPARED)


def test_the_headers_read_as_declarations():
    s = wrapper_surface()
    facts = surface.cpp_facts(s)
    for anchor in (
        ("member", "Publisher.publish"),
        ("member", "Loan.alloc_data"),
        ("member", "View.to_msg"),
        ("member", "PublisherOptions.slot_size"),
        ("name", "Executor"),
        ("member", "message_filters::Subscriber.getTopic"),
    ):
        assert anchor in facts, anchor


def test_python_mirrors_cpp_but_for_the_listed_differences():
    diff = differences()
    missing = surface.unlisted(diff, ALLOWED, PENDING)
    assert not missing, "differences not in ALLOWED or PENDING:\n" + surface.report(missing, diff)


def test_every_listed_difference_still_differs():
    gone = surface.stale(differences(), ALLOWED, PENDING)
    assert not gone, f"no longer differ, take them out of their list: {gone}"


def test_each_list_holds_its_kind():
    assert all(r.startswith((f"{FORCED}:", f"{IDIOM}:", f"{SCOPE}:")) for r in ALLOWED.values())
    assert all(r.startswith("pending ") for r in PENDING.values())
