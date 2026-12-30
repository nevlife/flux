"""flux for rclpy nodes: zero-copy frames between processes on one host.

A Subscription hands its callback a Frame; on the host, frame.array is a read-only numpy view of
the slot in shared memory. The Frame and its arrays hold the slot until they are garbage or the
Frame is released: copy out what is kept long, or the publisher runs out of slots (QoS
max_borrow).
"""

import atexit
import contextlib
import dataclasses
import functools
import threading
import time
import weakref

from rclpy.callback_groups import CallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy

from . import _flux, wire  # noqa: F401  flux.wire is public
from ._flux import _register_layout, _register_stamp_offset  # noqa: F401  generated code calls
from ._flux import (
    NO_SCHEMA,
    ChannelStats,
    Endpoint,
    Error,
    FenceWait,
    Frame,
    InvalidArgument,
    Loan,
    Memory,
    MemoryPolicy as _MemoryPolicy,
    Platform,
    Published,
    QoS,
    Refused,
    Route,
    Status,
    Stream,
    Topic,
    UsageError,
    WireError,
    aux,
    enumerate_topics,
    faulted,
    gpu_wedged,
    probe,
    read_channel_stats,
    gpu_fingerprint,
    ros_type_of,
)

__all__ = [
    "DEFAULT_MAX_SUBSCRIBERS",
    "DEFAULT_SLOT_COUNT",
    "DEFAULT_SLOT_SIZE",
    "NO_SCHEMA",
    "SLOT_STRING_BYTES",
    "UNTYPED_SLOT_SIZE",
    "ChannelStats",
    "Endpoint",
    "Error",
    "Executor",
    "FenceWait",
    "Frame",
    "InvalidArgument",
    "Join",
    "JoinStats",
    "Loan",
    "Memory",
    "PartitionedExecutor",
    "Platform",
    "Published",
    "Publisher",
    "QoS",
    "Refused",
    "Route",
    "Status",
    "Stream",
    "Subscription",
    "Topic",
    "UsageError",
    "WireError",
    "arena_scope",
    "aux",
    "callback_scope",
    "create_publisher",
    "create_subscription",
    "enumerate_topics",
    "faulted",
    "gpu_wedged",
    "probe",
    "read_channel_stats",
    "gpu_fingerprint",
    "ros_type_of",
    "stamp_of",
]

# 0: the slot of the fingerprint's generated type (its scalar block, SLOT_STRING_BYTES for its
# own strings and the arena trailer, in pages), or UNTYPED_SLOT_SIZE without one.
DEFAULT_SLOT_SIZE = _flux.DEFAULT_SLOT_SIZE
UNTYPED_SLOT_SIZE = _flux.UNTYPED_SLOT_SIZE
SLOT_STRING_BYTES = _flux.SLOT_STRING_BYTES
DEFAULT_SLOT_COUNT = _flux.DEFAULT_SLOT_COUNT
# Subscribing processes, not subscriptions; each adds a counter that every publish reads.
DEFAULT_MAX_SUBSCRIBERS = _flux.DEFAULT_MAX_SUBSCRIBERS
_TICK_NS = _flux.DEFAULT_TICK_NS
# rclpy's SIGTERM handler wakes waits before the shutdown, which a wait begun in between misses.
_ROS_LOOK_S = 1.0
# What generated modules expect of flux._wire and the names they import; raised with any change
# to those, so a module generated against another flux fails at import, not in a frame.
_ADAPTER_ABI = 1


def _check_adapter(version):
    if version != _ADAPTER_ABI:
        raise ImportError(
            f"flux: this adapter was generated for adapter ABI {version}, and this flux is "
            f"{_ADAPTER_ABI}; regenerate it (rebuild its message package) against this flux"
        )


# rclpy raises it, not ExternalShutdownException, when the context shuts down as it builds a wait set.
_RCLError = _rclpy.RCLError
_InvalidHandle = _rclpy.InvalidHandle
# How long one dispatch may run before the ROS side gets its turn.
_TURN_NS = _flux.DEFAULT_TURN_NS
# Spins still running, as at exit they may be on daemon threads.
_live = weakref.WeakSet()
_MIRROR_POLL_S = 0.1
_KEEP_ALL_DEPTH = 10  # a KEEP_ALL mirror_qos's, ROS 2's default: C++'s detail::kKeepAllDepth


def _cuda(device):
    if device in ("cpu", "cuda"):
        return device == "cuda"
    raise InvalidArgument(f"flux: device is 'cpu' or 'cuda', not {device!r}")


def _stream(stream):
    if stream is None or isinstance(stream, Stream):
        return stream
    raise TypeError(
        "flux: stream is a flux.Stream; wrap a CUDA stream handle in flux.Stream.from_native()"
    )


def _slot(alloc):
    if alloc in ("arena", "slot"):
        return alloc == "slot"
    raise InvalidArgument(f"flux: alloc is 'arena' or 'slot', not {alloc!r}")


_MEMORY = ("default", "precommit", "lock")


def _memory(memory):
    if memory in _MEMORY:
        return _MemoryPolicy(_MEMORY.index(memory))
    raise InvalidArgument(f"flux: memory is one of {_MEMORY}, not {memory!r}")


_IMAGE_SLOTS = ("auto", "off", "on")


def _image_slots(mode):
    if mode in _IMAGE_SLOTS:
        return _IMAGE_SLOTS.index(mode)
    raise InvalidArgument(f"flux: image_slots is one of {_IMAGE_SLOTS}, not {mode!r}")


_GROWTHS = ("power_of_two", "best_fit", "static")


def _growth(rule):
    if rule in _GROWTHS:
        return _GROWTHS.index(rule)
    raise InvalidArgument(f"flux: growth is one of {_GROWTHS}, not {rule!r}")


_IMAGE_ENCODINGS = ("", "bgra8", "rgba8", "mono8", "mono16", "nv12", "uyvy", "yuyv")


def _image_encoding(encoding):
    if encoding in _IMAGE_ENCODINGS:
        return _IMAGE_ENCODINGS.index(encoding)
    raise InvalidArgument(
        f"flux: image_encoding is one of {_IMAGE_ENCODINGS[1:]}, not {encoding!r}"
    )


def _on_device(array):
    # A flux Frame is asked its device directly: reading its __cuda_array_interface__ would keep
    # its slot until the Frame goes.
    dlpack_device = getattr(array, "__dlpack_device__", None)
    if dlpack_device is not None:
        return dlpack_device()[0] != 1
    return hasattr(array, "__cuda_array_interface__")


@contextlib.contextmanager
def arena_scope():
    """This thread's allocations go to the process arena while open.

    Needs LD_PRELOAD=libflux_heaphook.so and the arena on (FLUX_ARENA_BYTES not 0); yields False
    without them. An array made inside can be handed to a Builder's adopt__<field>() without a
    copy.
    """
    opened = _flux._arena_scope_enter()
    try:
        yield opened
    finally:
        if opened:
            _flux._arena_scope_leave()


@contextlib.contextmanager
def _scope():
    opened = _flux._callback_begin()
    try:
        yield
    except BaseException:
        if opened:
            _flux._callback_end(False)
        raise
    if opened:
        _flux._callback_end(True)


def callback_scope(func=None):
    """A callback flux does not run itself: an rclpy callback, or a loop of a thread of one's own.

    Frames that publishers with commit_after_callback make on this thread inside it are published
    when it ends, in the order made, and dropped when it ends by an exception. `with
    flux.callback_scope():` opens one; `@flux.callback_scope` opens one around each call. One
    inside another, such as inside a callback of a flux subscription, adds to the outer one.
    """
    if func is None:
        return _scope()

    @functools.wraps(func)
    def scoped(*args, **kwargs):
        with _scope():
            return func(*args, **kwargs)

    return scoped


def _timeout_ns(seconds):
    if seconds is None:
        return 0
    if seconds <= 0:
        raise InvalidArgument("flux: fence_timeout must be positive, or None for no bound")
    return max(1, int(seconds * 1e9))


def _qos(qos):
    """None is QoS(); an int is a depth, as C++'s implicit QoS(depth)."""
    if qos is None:
        return QoS()
    return QoS(qos) if isinstance(qos, int) else qos


def _start_mirror(publisher, node, qos):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    if isinstance(qos, int):
        qos = QoSProfile(depth=qos)
    if qos is None:
        policy = {}
    else:
        keep_all = qos.history == HistoryPolicy.KEEP_ALL
        policy = {
            "reliable": qos.reliability == ReliabilityPolicy.RELIABLE,
            "transient_local": qos.durability == DurabilityPolicy.TRANSIENT_LOCAL,
            "depth": _KEEP_ALL_DEPTH if keep_all else max(1, qos.depth),
        }
    relay = _flux._RosMirror(publisher, publisher.signpost_name, publisher._fingerprint, **policy)
    mirror = _Mirror(node, relay, publisher.topic_name, qos)
    # The rclpy publisher exists from here on, so flux_bridge leaves the topic to the mirror.
    mirror.look()
    stop = threading.Event()
    # The thread holds the mirror, not the publisher, so dropping the publisher stops it.
    weakref.finalize(publisher, stop.set)
    threading.Thread(
        target=_mirror,
        args=(mirror, stop, node.get_logger()),
        name=f"flux mirror {publisher.topic_name}",
        daemon=True,
    ).start()


class _Mirror:
    """The graph and the rclpy publisher of a mirror. The rules are _RosMirror's, shared with the
    C++ mirror and flux_bridge: what it offers, when it reads, when it is made again."""

    def __init__(self, node, relay, topic, qos):
        from rosidl_runtime_py.utilities import get_message

        self.node, self.relay, self.topic, self.qos = node, relay, topic, qos
        self.msg_type = get_message(relay.ros_type)
        self.ros_pub = None

    def look(self):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        asked = [
            (
                i.qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL,
            )
            for i in self.node.get_subscriptions_info_by_topic(self.topic)
        ]
        if not self.relay.look(asked):
            return
        qos = self.qos
        if qos is None:
            r = self.relay
            qos = QoSProfile(
                depth=r.depth,
                reliability=ReliabilityPolicy.RELIABLE
                if r.reliable
                else ReliabilityPolicy.BEST_EFFORT,
                durability=(
                    DurabilityPolicy.TRANSIENT_LOCAL
                    if r.transient_local
                    else DurabilityPolicy.VOLATILE
                ),
            )
        old, self.ros_pub = self.ros_pub, self.node.create_publisher(self.msg_type, self.topic, qos)
        if old is not None:
            self.node.destroy_publisher(old)


def _mirror(mirror, stop, logger):
    try:
        due = time.monotonic() + _MIRROR_POLL_S
        while not stop.is_set():
            now = time.monotonic()
            if now >= due:
                mirror.look()
                due = now + _MIRROR_POLL_S
            if not mirror.relay.attached:
                stop.wait(due - now)
                continue
            data = mirror.relay.next(int((due - now) * 1e9))
            if data is not None:
                mirror.ros_pub.publish(data)
    except (_InvalidHandle, _RCLError):
        pass  # the node or its context went first
    except Exception as e:
        # Raised on a thread, it would only reach stderr.
        logger.error(f"{mirror.topic}: ROS 2 mirror stopped: {e}")


class Publisher(_flux._Publisher):
    """One per topic on the host: Error with Status.PUBLISHER_EXISTS while another is live.

    device="cuda" declares a stream flux creates: a commit waits for it, and a loan is written on
    the device through __cuda_array_interface__ or __dlpack__. stream=, a flux.Stream, declares
    that one instead, whatever the device.
    """

    def __init__(
        self,
        node,
        topic,
        *,
        fingerprint=NO_SCHEMA,
        slot_size=DEFAULT_SLOT_SIZE,
        slot_count=DEFAULT_SLOT_COUNT,
        memory="default",
        max_subscribers=DEFAULT_MAX_SUBSCRIBERS,
        device="cpu",
        stream=None,
        fence_timeout=None,
        mirror_to_ros=False,
        mirror_qos=None,
        aux_size=0,
        alloc="arena",
        max_slot_size=0,
        max_slot_count=0,
        alloc_on_subscriber=False,
        image_slots="auto",
        image_encoding="",
        image_width=0,
        image_height=0,
        growth="power_of_two",
        commit_after_callback=False,
        concurrent_publish=True,
    ):
        """alloc="slot" keeps every variable-length field of a frame in its slot, where an
        integrated GPU reads it in place; a frame that does not fit is refused. "arena" puts them
        in the process's arena. With "slot", or a "cuda" publisher with no type, a size or count
        of 0 takes flux's fixed-slot default and the maxima bound the slots; alloc_on_subscriber
        gives them memory once a subscriber attaches, and publish fails until then. A slot_size of
        0 there grows past a frame that does not fit, up to max_slot_size: growth "power_of_two"
        to the frame's size in a power of two, "best_fit" in pages, "static" never. That frame is
        refused; the frames after it go to the larger slots. fence_timeout, in seconds, bounds each
        commit's wait for the stream; None waits as long as it takes. A commit that runs out is
        FENCE_FAILED, and its slot comes back once the work is done. mirror_to_ros also publishes
        every frame as its ROS 2 message on the same topic while a ROS 2 subscriber wants it, by
        flux_bridge's rules: at depth 1, reliable when a subscription of the topic asks for
        reliable or transient_local, transient_local when one asks for that. mirror_qos (an rclpy
        QoSProfile or a depth) gives the QoS instead, a KEEP_ALL one at depth 10.
        aux_size gives each slot that many bytes of host memory beside its payload: a loan writes
        them through
        loan.aux and loan.aux_len, and flux.aux(frame) reads them. commit_after_callback holds
        a publish or commit made inside a callback of a flux subscription until that callback
        returns, then publishes them in the order made; a callback that raises publishes none of
        them. Meanwhile each keeps its slot, as a loan does. Elsewhere, such as in an rclpy
        callback or on another thread, it is published at once. concurrent_publish lets threads
        publish, loan and commit at once; False, for one thread, gives IN_USE or None instead."""
        bound = _timeout_ns(fence_timeout)
        slot = _slot(alloc)
        self.topic_name = node.resolve_topic_name(topic)
        self.signpost_name = _flux.signpost_name(self.topic_name, fingerprint)
        self._fingerprint = fingerprint
        super().__init__(
            self.signpost_name,
            self.topic_name,
            node.get_fully_qualified_name(),
            fingerprint,
            slot_size,
            slot_count,
            _memory(memory),
            max_subscribers,
            _cuda(device),
            aux_size,
            slot,
            max_slot_size,
            max_slot_count,
            alloc_on_subscriber,
            _image_slots(image_slots),
            _image_encoding(image_encoding),
            image_width,
            image_height,
            _growth(growth),
            _stream(stream),
        )
        self._set_fence_timeout(bound)
        if commit_after_callback:
            self._set_commit_after_callback(True)
        if concurrent_publish:
            self._set_concurrent_publish(True)
        if mirror_to_ros:
            _start_mirror(self, node, mirror_qos)

    def publish(self, array):
        """A host array. A device array is refused: loan() a slot and write it on the device."""
        if _on_device(array):
            raise TypeError("flux: publish() takes host arrays; loan() a slot for a device array")
        return super().publish(array)


class Subscription(_flux._Subscription):
    """Attaches once a publisher is up, and again after it restarts.

    Raises on a QoS or a stream the channel would refuse, before anything is announced. Under an executor, a
    subscription refused when it attaches is logged once and left out until its publisher
    restarts; the others keep running.
    """

    def __init__(
        self,
        node,
        topic,
        callback=None,
        *,
        fingerprint=NO_SCHEMA,
        qos=None,
        memory="default",
        device="cpu",
        stream=None,
        fence_timeout=None,
        release="wait",
    ):
        """A qos of None is QoS(), and an int a QoS of that depth. device="cuda" hands out Frames
        whose device memory is reachable only inside `with frame:` or the callback, and leaving
        either waits for the subscription's stream before the slot goes back. stream=, a
        flux.Stream, is that stream instead of one flux creates, whatever the device.
        fence_timeout, in seconds, bounds that
        wait; None waits as long as it takes. A release that runs out keeps its slot until the
        work is done, and counts in fence_failed. release="deferred" does not wait: the slot goes
        back once the device is done, at the next take or executor pass, and counts against
        max_borrow until then."""
        if callback is not None and not callable(callback):
            raise TypeError("flux: callback must be callable")
        if release not in ("wait", "deferred"):
            raise InvalidArgument('flux: release must be "wait" or "deferred"')
        bound = _timeout_ns(fence_timeout)
        self.topic_name = node.resolve_topic_name(topic)
        self.callback = callback
        self._logger = node.get_logger()
        # Weak: a thread that still holds the subscription at exit must not keep rclpy's context,
        # and so its middleware, alive.
        self._context = weakref.ref(node.context)
        super().__init__(
            _flux.signpost_name(self.topic_name, fingerprint),
            self.topic_name,
            node.get_fully_qualified_name(),
            fingerprint,
            _qos(qos),
            _memory(memory),
            _cuda(device),
            _stream(stream),
        )
        self._set_fence_timeout(bound)
        self._set_release_deferred(release == "deferred")

    @property
    def has_callback(self):
        return self.callback is not None

    def take_blocking(self, timeout_sec=None):
        """With no publisher yet it also waits for one; None or a negative timeout waits forever,
        as rclpy's. None at the timeout, once the node's context is shut down, and at once while
        max_borrow views are held."""
        ns = -1 if timeout_sec is None or timeout_sec < 0 else int(timeout_sec * 1e9)
        return super().take_blocking(ns, self._context_ok)

    def _context_ok(self):
        return _all_ok([self._context])

    def _left_out(self, why):
        self._logger.error(
            f"flux: {self.topic_name} is left out until its publisher restarts: {why}"
        )


def stamp_of(adapter):
    """A Join key: the header stamp, in ns, of a frame of `adapter`, a flux_gen adapter with a
    header. None when it does not read or is negative."""
    if not hasattr(adapter.View, "header__stamp"):
        raise TypeError("flux: stamp_of needs an adapter with a std_msgs/Header `header`")

    def key(frame):
        try:
            sec, nanosec = adapter.View(frame).header__stamp
        except ValueError:
            return None
        return None if sec < 0 else sec * 1_000_000_000 + nanosec

    return key


@dataclasses.dataclass(frozen=True)
class JoinStats:
    """What a Join did, as flux::JoinStats. `sets` counts its runs; the rest only a Join with a
    key: sets run at the timeout while an input that had a publisher was missing, inputs left out
    of a set for having no publisher (one per input per set), frames dropped as late, frames `key`
    gave None for."""

    sets: int = 0
    timed_out: int = 0
    without_publisher: int = 0
    late: int = 0
    no_key: int = 0


class Join:
    """One callback over several subscriptions made without a callback, as flux::Join.

    callback(frames) gets a list with one frame of each: first those of `each`, then those of
    `latest`, in their order. The frames of `each` decide when it runs, once per set: of every one
    the oldest it has not run with. Without a key, sets pair in the order frames came: one missed
    frame puts every later set off.

    A `latest` input gives each run its newest frame, which may come in several runs, and starts
    none; the first run waits for it. With a `key` a Join pairs frames by number: key(frame) is an
    int, a stamp in ns (stamp_of) or a count, growing on every input; None drops the frame. A set is
    the frames up to tolerance_sec past its smallest key. It runs once each input has sent its frame
    or a later one or has no publisher, at the latest timeout_sec (None or negative: no limit) after
    its first publish. A missing frame is None; a late one is dropped. Not both.

    An executor serves all inputs on one thread: give the Join to Executor.add() or
    PartitionedExecutor.add(), and its subscriptions to nothing else.
    """

    def __init__(self, each, callback, *, latest=(), key=None, tolerance_sec=0.0, timeout_sec=None):
        subs = (*each, *latest)
        self._consumed = len(subs) - len(latest)
        self._key = key
        self._tolerance_ns = round(tolerance_sec * 1e9)
        self._timeout_ns = -1 if timeout_sec is None else round(timeout_sec * 1e9)
        # In the order flux::Join checks.
        _flux._check_join(
            self._consumed,
            len(latest),
            self._key is not None,
            self._tolerance_ns,
            self._timeout_ns,
        )
        if len({id(s) for s in subs}) != len(subs):
            raise InvalidArgument("flux: a join's input is given twice")
        for sub in subs:
            if not isinstance(sub, Subscription):
                raise TypeError("flux: a join's inputs are flux.Subscription")
            if sub.callback is not None:
                raise InvalidArgument(
                    "flux: a join's input is made without a callback; the join's callback runs"
                )
        if not callable(callback):
            raise TypeError("flux: callback must be callable")
        if self._key is not None and not callable(self._key):
            raise TypeError("flux: key must be callable")
        self.subscriptions = subs
        self.callback = callback
        self._counts = None

    @property
    def stats(self):
        """A JoinStats, from any thread. The counts of the executor it was added to last, which
        start at zero; a PartitionedExecutor adds it again at every spin()."""
        return JoinStats() if self._counts is None else JoinStats(*self._counts.read())


def create_publisher(node, topic, *, fingerprint=NO_SCHEMA, **options):
    """As flux::create_publisher: a Publisher, with the options of its constructor."""
    return Publisher(node, topic, fingerprint=fingerprint, **options)


def create_subscription(node, topic, qos, callback, *, fingerprint=NO_SCHEMA, **options):
    """As flux::create_subscription: a Subscription, with the options of its constructor. A qos
    of None is QoS(); a callback of None leaves frames to take()."""
    return Subscription(node, topic, callback, fingerprint=fingerprint, qos=qos, **options)


class Executor:
    """flux subscriptions and rclpy nodes, with every callback on the thread that calls spin().

    With an rclpy executor, given or made by add_node(), spin() spins it. Helper threads wait for
    frames and hand each flux pass to it as a task: SingleThreadedExecutor or EventsExecutor, not
    MultiThreadedExecutor, which beside a busy subscription runs tasks other threads hand it late
    or not at all, rclpy alone; a pass no task has taken yet runs between rclpy callbacks. A pass ends after
    _TURN_NS: frames that keep coming would otherwise starve the ROS callbacks.
    """

    def __init__(self, rclpy_executor=None):
        self._flux = _flux._Executor()
        # Made only once a node is added: flux alone needs no rclpy executor.
        self._ros = rclpy_executor
        self._nodes = []
        self._contexts = []
        self._lock = threading.Lock()
        self._spinning = False
        self._stop = False
        self._error = None
        self._ended = threading.Event()
        self._has_fd = False

    def add(self, source, priority=0):
        """A Subscription with a callback, a flux.message_filters.Subscriber, or a Join."""
        # Under the lock spin() takes, so a spin starting meanwhile cannot walk the sources.
        with self._lock:
            if self._spinning:
                raise UsageError("flux: add() while spinning")
            source = _served(source)
            _add_to(self._flux, source, priority)
            for sub in _inputs(source):
                _add_context(self._contexts, sub._context)

    def on_callback(self, hook):
        """Calls hook(frames, latest, run) instead of each callback of a flux subscription, Join
        or flux.message_filters input this executor runs, on its thread: `frames` is a list of
        what the callback is given (one frame, or a Join's inputs in its order, None for a missing
        one), the last `latest` of them a Join's latest inputs, and the hook runs the callback by
        calling run() once, on its thread, while it runs; a second call, a call from another
        thread and a call after it returned raise UsageError. Without a call the callback does not
        run, and the frames are released as after it. Read the frames before run(). An exception
        from the hook or the callback ends spin() as a callback's does. rclpy callbacks have no
        frame and run without it. Not while spinning; one per executor."""
        with self._lock:
            if self._spinning:
                raise UsageError("flux: on_callback() while spinning")
            if hook is None:
                raise InvalidArgument("flux: on_callback() needs a hook")
            self._flux.on_callback(hook)

    def add_node(self, node):
        with self._lock:
            if node in self._nodes:
                return
            if self._has_fd:
                raise UsageError(
                    "flux: add_node() on an executor that gave its descriptor (fileno())"
                )
            made = self._ros is None
            if made:
                self._ros = SingleThreadedExecutor(context=node.context)
            self._ros.add_node(node)
            self._nodes.append(node)
            # A spin serving flux alone moves onto the new rclpy executor.
            if made and self._spinning:
                self._flux.ask()

    def remove_node(self, node):
        """As rclpy's, at any time, and a node never added is left as it is. The flux sources given
        to add() keep running, as in C++."""
        with self._lock:
            if node in self._nodes:
                self._ros.remove_node(node)
                self._nodes.remove(node)

    def __len__(self):
        return len(self._flux)

    def spin(self):
        """Runs until cancel(), a callback raises, or the rclpy context shuts down."""
        self._spin(None, None)

    def spin_until_future_complete(self, future, timeout_sec=None):
        """As rclpy's: spin() that also ends once `future`, an rclpy Future, is done or cancelled,
        or timeout_sec seconds have passed (None or negative: no limit)."""
        if _over(future, None):
            return
        end = None if timeout_sec is None or timeout_sec < 0 else time.monotonic() + timeout_sec
        self._spin(future, end)

    def fileno(self):
        """A descriptor readable while spin_some() has something to do, for an event loop:
        loop.add_reader(ex, ex.spin_some). For flux sources only; see docs/python.md."""
        with self._lock:
            if self._spinning:
                raise UsageError("flux: fileno() while spinning")
            if self._ros is not None:
                raise UsageError("flux: fileno() on an executor that serves rclpy nodes")
            self._has_fd = True
            return self._flux.fileno()

    def spin_some(self, max_duration_sec=0.0):
        """Runs the ready callbacks without waiting, at most the pass budget; how many ran. As
        rclcpp's, max_duration_sec ends it once one ran; 0 is no such limit."""
        with self._lock:
            if self._spinning:
                raise UsageError("flux: spin_some() while spinning")
            if self._ros is not None:
                raise UsageError("flux: spin_some() on an executor that serves rclpy nodes")
            self._spinning = True
        try:
            return self._flux.spin_some(int(max_duration_sec * 1e9))
        finally:
            self._spinning = False

    def _spin(self, future, end):
        with self._lock:
            if self._spinning:
                raise UsageError("flux: spin() while already spinning")
            self._spinning = True
        self._ended.clear()
        _live.add(self)
        timer = None
        try:
            if self._ros is None:
                if future is not None:
                    future.add_done_callback(lambda _: self._flux.ask())
                if end is not None:
                    timer = threading.Timer(max(0.0, end - time.monotonic()), self._flux.ask)
                    timer.daemon = True
                    timer.start()
                self._flux.serve(functools.partial(self._alone, future, end))
                if self._ros is None or self._stop or not self._running(future, end):
                    return
            if future is not None:
                future.add_done_callback(lambda _: self._ros.create_task(_nothing))
            self._spin_with_ros(future, end)
        finally:
            if timer is not None:
                timer.cancel()
            self._stop = False
            self._flux.spin_ended()
            self._spinning = False
            _live.discard(self)
            self._ended.set()

    def _running(self, future, end):
        return self._contexts_ok() and not _over(future, end)

    def _alone(self, future, end):
        return self._ros is None and self._running(future, end)

    def cancel(self):
        """Ends spin() from any thread, callback or signal handler. Held if spin() has not
        started."""
        self._stop = True
        self._flux.cancel()

    def _contexts_ok(self):
        return _all_ok(self._contexts)

    def _spin_with_ros(self, future, end):
        generation = self._flux.open_bridge()
        self._error = None
        post = functools.partial(self._post, generation)
        helpers = [
            threading.Thread(target=self._flux.bridge, name="flux-bridge", daemon=True),
            threading.Thread(target=self._flux.poster, args=(post,), name="flux-post", daemon=True),
        ]
        try:
            # The end is looked at after a pass, as in C++. The helpers start after the first one:
            # a task of theirs would take a ready ROS callback's place in that spin_once().
            while not self._stop and self._ros.context.ok():
                self._flux.dispatch_pending(_TURN_NS)
                if helpers[0].ident is None:
                    for h in helpers:
                        h.start()
                wait = _ROS_LOOK_S
                if end is not None:
                    wait = max(0.0, min(wait, end - time.monotonic()))
                try:
                    self._ros.spin_once(timeout_sec=wait)
                except ExternalShutdownException:
                    break
                except _RCLError:
                    if self._ros.context.ok():
                        raise
                    break
                if self._error is not None:
                    error, self._error = self._error, None
                    raise error
                if _over(future, end):
                    break
        finally:
            self._flux.close_bridge()
            for h in helpers:
                if h.ident is not None:
                    h.join()

    # On the post thread. cancel() leaves the waking to it: a signal handler that took the rclpy
    # executor's task lock would deadlock if the main thread held it.
    def _post(self, generation):
        if self._ros.context.ok():
            # Weak, so a task still queued when spin ends does not keep this executor alive.
            self._ros.create_task(functools.partial(_dispatch, weakref.ref(self), generation))

    def _dispatch(self, generation):
        try:
            self._flux.dispatch_posted(_TURN_NS, generation)
        except BaseException as e:  # noqa: B036 re-raised by spin() on its own thread
            self._error = e


class PartitionedExecutor:
    """One thread per callback group for flux subscriptions, and one per node for its ROS side.

    rclpy executors take nodes, not groups. So a group given flux subscriptions must hold no ROS
    entity: that entity would run on its node's thread, and the group's callbacks would no longer
    exclude each other. spin() refuses such a group, also one that gains an entity later. Nor does
    an rclpy group belong to a node, so a group's thread is no node's: remove_node() leaves it.
    """

    def __init__(self):
        self._groups = {}
        self._nodes = []
        self._init = {}
        self._any_init = None
        self._hooks = {}
        self._any_hook = None
        self._sync = []
        self._spinning = False
        self._stop = False
        self._failure = None
        self._lock = threading.Lock()
        # Under _lock: {id(node): its thread} while spin() serves, None otherwise.
        self._node_threads = None
        # Under _lock: the node threads spin() joins once it stopped serving, which remove_node()
        # waits for meanwhile.
        self._stopping = {}
        self._spawned = 0
        self._wake = threading.Event()
        self._ended = threading.Event()

    def add(self, source, group, priority=0):
        """A Subscription with a callback, a flux.message_filters.Subscriber, or a Join."""
        # As in C++, registrations are checked and made under the lock spin() starts under.
        with self._lock:
            self._idle("add")
            if not isinstance(group, CallbackGroup):
                raise TypeError("flux: add() takes an rclpy CallbackGroup")
            if isinstance(group, ReentrantCallbackGroup):
                raise InvalidArgument("flux: a Reentrant group cannot run on one thread")
            source = _served(source)
            assigned = {
                id(s)
                for _, entries in self._groups.values()
                for e, _ in entries
                for s in _inputs(e)
            }
            if any(id(s) in assigned for s in _inputs(source)):
                raise InvalidArgument("flux: subscription assigned twice")
            self._groups.setdefault(id(group), (group, []))[1].append((source, priority))

    def add_node(self, node):
        """While spinning too: returns with the node's thread started, or raises with none started,
        as for a node with a ROS entity in a group given flux sources or in a Reentrant group."""
        with self._lock:
            if node in self._nodes:
                return
            if self._node_threads is not None:
                self._check_nodes([node])
                self._spawn(node)
            self._nodes.append(node)

    def remove_node(self, node):
        """Returns once the node's thread has ended, and drops its on_thread_start() hook. A node
        never added is left as it is, as by rclpy's. The group threads go on, since an rclpy group
        belongs to no node. Not from the node's own thread: UsageError."""
        with self._lock:
            serving = self._node_threads is not None
            thread = (self._node_threads if serving else self._stopping).get(id(node))
            if thread is not None and thread.is_current():
                raise UsageError("flux: remove_node() on the thread of the node it removes")
            if node in self._nodes:
                self._nodes.remove(node)
            self._init.pop(id(node), None)
            if thread is not None and serving:
                del self._node_threads[id(node)]
        if thread is None:
            return
        if serving:
            thread.cancel()
            thread.join()
        else:
            thread.wait()

    def on_thread_start(self, *args):
        """on_thread_start(unit, init) runs init() on the thread of `unit`, a group or a node,
        before it serves. on_thread_start(init) runs init(node, group) on every thread, ahead of
        that: (None, group) on a group's thread and (node, None) on a node's, since an rclpy group
        belongs to no node. Not while spinning; one of each."""
        with self._lock:
            self._idle("on_thread_start")
            if len(args) == 1:
                self._any_init = _hook_for_every(
                    "on_thread_start", "thread-start", self._any_init, *args
                )
                return
            if len(args) != 2:
                raise TypeError("flux: on_thread_start() takes (init) or (unit, init)")
            unit, init = args
            if id(unit) in self._init:
                raise InvalidArgument("flux: this group or node already has a thread-start hook")
            self._init[id(unit)] = (unit, init)

    def on_callback(self, *args):
        """on_callback(group, hook) is Executor.on_callback() for the thread of `group`, an rclpy
        CallbackGroup given flux sources, under the rules of on_thread_start(). on_callback(make)
        asks make(None, group) on the thread of every such group without a hook of its own, ahead
        of the thread-start hooks: its hook, None for none. A node's thread runs only rclpy
        callbacks, which have no frame."""
        with self._lock:
            self._idle("on_callback")
            if len(args) == 1:
                self._any_hook = _hook_for_every("on_callback", "callback", self._any_hook, *args)
                return
            if len(args) != 2:
                raise TypeError("flux: on_callback() takes (make) or (group, hook)")
            group, hook = args
            if group is None or hook is None:
                raise InvalidArgument("flux: on_callback() needs both")
            if not isinstance(group, CallbackGroup):
                raise TypeError("flux: on_callback() takes an rclpy CallbackGroup")
            if id(group) in self._hooks:
                raise InvalidArgument("flux: the group already has a callback hook")
            self._hooks[id(group)] = (group, hook)

    def add_sync_group(self, *inputs):
        """The inputs of one synchronizer: all flux and in one group, refused otherwise."""
        with self._lock:
            self._idle("add_sync_group")
            if len(inputs) < 2:
                raise InvalidArgument("flux: a synchronizer has at least two inputs")
            self._sync.append(inputs)

    def spin(self):
        """The first error on any thread stops every thread and is raised here."""
        with self._lock:
            self._idle("spin")
            self._spinning = True
        self._failure = None
        self._ended.clear()
        _live.add(self)
        groups = []
        try:
            self._check()
            groups = [
                _FluxThread(
                    self,
                    f"flux-g{i}",
                    group,
                    subs,
                    self._any_init,
                    self._hook(group),
                    self._callback_hook(group),
                    self._any_hook,
                )
                for i, (group, subs) in enumerate(self._groups.values())
            ]
            # Serving from here: a node added from now on gets its thread from add_node().
            with self._lock:
                self._node_threads = {}
                self._spawned = 0
            # The nodes added before spin() get their threads once the group threads serve. Beside a
            # busy node thread, a thread that waits for the GIL outside flux code (its start, its
            # hooks) can wait for seconds: the node thread lets in only the waits flux code counts
            # (_step_aside).
            for c in groups:
                c.start()
            for c in groups:
                c.wait_serving()
            with self._lock:
                for node in self._nodes:
                    if id(node) not in self._node_threads:
                        self._spawn(node)
            while not self._stop and self._failure is None and self._contexts_ok():
                self._wake.wait(_TICK_NS / 1e9)
                self._wake.clear()
                self._check_nodes(self._nodes_now())
        except BaseException as e:  # noqa: B036 raised below, after the threads stop
            self._fail(e)
        finally:
            with self._lock:
                children = groups + list((self._node_threads or {}).values())
                self._stopping = self._node_threads or {}
                self._node_threads = None
            for c in children:
                c.cancel()
            for c in children:
                c.join()
            with self._lock:
                self._stopping = {}
            self._spinning = False
            self._stop = False
            _live.discard(self)
            self._ended.set()
        if self._failure is not None:
            failure, self._failure = self._failure, None
            raise failure

    def cancel(self):
        """Ends spin() from any thread. Held if spin() has not started."""
        self._stop = True
        self._wake.set()

    def _fail(self, e):
        if self._failure is None:
            self._failure = e
        self._wake.set()

    def _idle(self, what):
        if self._spinning:
            raise UsageError(f"flux: {what}() while spinning")

    def _hook(self, unit):
        return self._init.get(id(unit), (None, None))[1]

    def _callback_hook(self, group):
        return self._hooks.get(id(group), (None, None))[1]

    # Under _lock.
    def _spawn(self, node):
        thread = _RosThread(self, f"flux-n{self._spawned}", node, self._any_init, self._hook(node))
        try:
            thread.start()
        except BaseException:
            thread.release()
            raise
        self._spawned += 1
        self._node_threads[id(node)] = thread

    def _nodes_now(self):
        with self._lock:
            return list(self._nodes)

    def _contexts_ok(self):
        contexts = [weakref.ref(node.context) for node in self._nodes_now()]
        for _, entries in self._groups.values():
            for source, _ in entries:
                for sub in _inputs(source):
                    _add_context(contexts, sub._context)
        return _all_ok(contexts)

    def _group_of(self, sub):
        for key, (_, entries) in self._groups.items():
            if any(s is sub for e, _ in entries for s in _inputs(e)):
                return key
        raise InvalidArgument("flux: a synchronizer input was never assigned to a group")

    def _check(self):
        nodes = self._nodes_now()
        served = set(self._groups) | {id(n) for n in nodes}
        if any(key not in served for key in self._init):
            raise InvalidArgument(
                "flux: a thread-start hook names a group or node no thread serves"
            )
        if any(key not in self._groups for key in self._hooks):
            raise InvalidArgument("flux: a callback hook names a group no thread serves")
        self._check_nodes(nodes)
        for inputs in self._sync:
            if not all(isinstance(i, Subscription) or hasattr(i, "subscription") for i in inputs):
                raise InvalidArgument(
                    "flux: a synchronizer mixing flux and ROS inputs needs one thread; "
                    "use flux.Executor"
                )
            if len({self._group_of(_subscription_of(i)) for i in inputs}) > 1:
                raise InvalidArgument(
                    "flux: a synchronizer's inputs are in different callback groups; put them in one"
                )

    # Refused as in C++, but for rclpy's create_rate() timers, which only set an event.
    def _check_nodes(self, nodes):
        kinds = ("subscriptions", "timers", "clients", "services", "guards", "waitables")
        for node in nodes:
            for kind in kinds:
                for entity in getattr(node, kind):
                    group = entity.callback_group
                    if isinstance(group, ReentrantCallbackGroup) and group is not node._rate_group:
                        raise InvalidArgument(
                            "flux: a Reentrant group cannot run on one thread; make it "
                            f"MutuallyExclusive (node {node.get_fully_qualified_name()})"
                        )
                    if id(group) in self._groups:
                        raise InvalidArgument(
                            f"flux: a group with flux subscriptions also holds a ROS {kind[:-1]} "
                            f"of {node.get_name()}; rclpy would run it on another thread"
                        )


def _hook_for_every(what, kind, held, hook):
    if hook is None:
        raise InvalidArgument(f"flux: {what}() needs a hook")
    if not callable(hook):
        raise TypeError(f"flux: {what}() takes a callable, alone or after its group or node")
    if held is not None:
        raise InvalidArgument(f"flux: every thread already has a {kind} hook")
    return hook


class _FluxThread:
    def __init__(self, owner, name, group, subs, every, init, hook, make):
        self._ex = _flux._Executor()
        for source, priority in subs:
            _add_to(self._ex, source, priority)
        if hook is not None:
            self._ex.on_callback(hook)
            make = None
        self._thread = threading.Thread(
            target=self._run, args=(owner, group, every, init, make), name=name, daemon=True
        )
        self._serving = threading.Event()

    # As flux::PartitionedExecutor: the hook asked of `make`, then the hook for every thread,
    # then the group's own.
    def _run(self, owner, group, every, init, make):
        try:
            if make is not None and (hook := make(None, group)) is not None:
                self._ex.on_callback(hook)
            if every is not None:
                every(None, group)
            if init is not None:
                init()
            self._serving.set()
            self._ex.serve()
        except BaseException as e:  # noqa: B036 handed to the spinning thread
            owner._fail(e)
        finally:
            self._serving.set()

    def start(self):
        self._thread.start()

    # Until the thread serves or has failed.
    def wait_serving(self):
        self._serving.wait()

    def cancel(self):
        self._ex.cancel()

    def join(self):
        # Left unstarted when spin() failed before it got here.
        if self._thread.ident is not None:
            self._thread.join()


class _RosThread:
    def __init__(self, owner, name, node, every, init):
        self._node = node
        self._ex = SingleThreadedExecutor(context=node.context)
        self._ex.add_node(node)
        self._stop = False
        self._thread = threading.Thread(
            target=self._run, args=(owner, every, init), name=name, daemon=True
        )

    def _run(self, owner, every, init):
        try:
            if every is not None:
                every(self._node, None)
            if init is not None:
                init()
            while not self._stop and self._ex.context.ok():
                self._ex.spin_once()
                _flux._step_aside()
        except ExternalShutdownException:
            pass
        except _RCLError as e:
            if self._ex.context.ok():
                owner._fail(e)
        except BaseException as e:  # noqa: B036 handed to the spinning thread
            owner._fail(e)

    def start(self):
        self._thread.start()

    def is_current(self):
        return self._thread is threading.current_thread()

    # A task: wake() only has the wait rebuilt.
    def cancel(self):
        self._stop = True
        self._ex.create_task(_nothing)

    def wait(self):
        self._thread.join()

    def join(self):
        self.wait()
        self.release()

    def release(self):
        self._ex.remove_node(self._node)
        # After its context is gone rclpy can no longer release the executor's guards.
        if self._ex.context.ok():
            self._ex.shutdown()


def _nothing():
    pass


def _dispatch(ref, generation):
    ex = ref()
    if ex is not None:
        ex._dispatch(generation)


def _over(future, end):
    """Whether spin_until_future_complete() is done: rclpy's test, then the deadline."""
    if future is not None and (future.done() or future.cancelled()):
        return True
    return end is not None and time.monotonic() >= end


def _add_context(contexts, context):
    if context not in contexts:
        contexts.append(context)


def _all_ok(contexts):
    return all((c := ref()) is not None and c.ok() for ref in contexts)


def _subscription_of(source):
    return source if isinstance(source, Subscription) else source.subscription


def _served(source):
    """What an executor serves: a Join as it is, else the subscription with its callback."""
    return source if isinstance(source, Join) else _with_callback(source)


def _inputs(source):
    return source.subscriptions if isinstance(source, Join) else (source,)


def _add_to(ex, source, priority):
    if isinstance(source, Join):
        source._counts = ex.add_join(
            list(source.subscriptions),
            source._consumed,
            source.callback,
            source._key,
            source._tolerance_ns,
            source._timeout_ns,
            priority,
        )
    else:
        ex.add(source, source.callback, priority)


def _with_callback(source):
    sub = _subscription_of(source)
    if sub.callback is None:
        raise InvalidArgument(
            "flux: a Subscription without a callback gives an executor nothing to run; "
            "read it with take() instead"
        )
    return sub


# Stops spins left on daemon threads while the interpreter is whole: a thread that takes the GIL
# back once finalization has begun is ended by force before Python 3.14, and aborts.
def _before_exit():
    live = list(_live)
    for ex in live:
        ex.cancel()
    for ex in live:
        ex._ended.wait(1.0)
    _flux._before_exit()


atexit.register(_before_exit)
