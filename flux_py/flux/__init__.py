"""flux for rclpy nodes: zero-copy frames between processes on one host.

A Subscription hands its callback a Frame; on the host, frame.array is a read-only numpy view of
the slot in shared memory. The Frame and its arrays hold the slot until they are garbage or the
Frame is released: copy out what is kept long, or the publisher runs out of slots (QoS
max_borrow).
"""

import atexit
import contextlib
import dataclasses
import datetime
import functools
import threading
import warnings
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
    MemoryPolicy as _MemoryPolicy,
    Platform,
    Published,
    QoS,
    Refused,
    Route,
    Status,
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
    "JoinOptions",
    "JoinStats",
    "Loan",
    "PartitionedExecutor",
    "Platform",
    "Published",
    "Publisher",
    "QoS",
    "Refused",
    "Route",
    "Status",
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


def _cuda(device):
    if device in ("cpu", "cuda"):
        return device == "cuda"
    raise InvalidArgument(f"flux: device is 'cpu' or 'cuda', not {device!r}")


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


def _deprecated(old, new, stacklevel):
    warnings.warn(
        f"flux: {old} is deprecated; {new}", DeprecationWarning, stacklevel=stacklevel + 1
    )


def _duration_ns(value, what, stacklevel):
    """A datetime.timedelta in ns. shortcut: a number of seconds, the old spelling, is taken with a
    DeprecationWarning; remove in the next release."""
    if isinstance(value, datetime.timedelta):
        return _ns(value)
    if isinstance(value, int | float) and not isinstance(value, bool):
        _deprecated(f"a number of seconds for {what}", "pass a datetime.timedelta", stacklevel + 1)
        return int(value * 1e9)
    raise TypeError(f"flux: {what} takes a datetime.timedelta or None, not {type(value).__name__}")


def _fence_ns(timeout, stacklevel):
    # None, zero and negative are no bound, as C++'s set_fence_timeout() takes them.
    return 0 if timeout is None else _duration_ns(timeout, "fence_timeout", stacklevel + 1)


def _qos(qos):
    """None is QoS(); an int is a depth, as C++'s implicit QoS(depth)."""
    if qos is None:
        return QoS()
    return QoS(qos) if isinstance(qos, int) else qos


def _renamed(**old_to_new):
    """shortcut: keeps the old keyword names, with a DeprecationWarning; remove in the next
    release."""

    def wrap(func):
        @functools.wraps(func)
        def shim(*args, **kwargs):
            for old, new in old_to_new.items():
                if old in kwargs:
                    if new in kwargs:
                        raise TypeError(f"flux: {old}= and {new}= are the same argument")
                    _deprecated(f"{func.__qualname__}({old}=)", f"pass {new}=", 2)
                    kwargs[new] = kwargs.pop(old)
            return func(*args, **kwargs)

        return shim

    return wrap


def _old_mirror_arguments(init):
    """shortcut: Publisher(mirror_to_ros=, mirror_qos=), with a DeprecationWarning; remove in the
    next release."""

    @functools.wraps(init)
    def shim(self, *args, **kwargs):
        old = {k: kwargs.pop(k) for k in ("mirror_to_ros", "mirror_qos") if k in kwargs}
        init(self, *args, **kwargs)
        if old:
            _deprecated(
                "Publisher(mirror_to_ros=, mirror_qos=)", "call publisher.mirror_to_ros(qos)", 2
            )
            if old.get("mirror_to_ros"):
                self.mirror_to_ros(old.get("mirror_qos"))

    return shim


def _old_subscription_order(init):
    """shortcut: Subscription(node, topic, callback, *, qos=), the order before `qos` came third,
    with a DeprecationWarning; remove in the next release. A callable third argument is a callback,
    as is None beside qos=: neither is a valid call in the new order."""

    @functools.wraps(init)
    def shim(self, node, topic, *args, **kwargs):
        if args and (callable(args[0]) or (args[0] is None and "qos" in kwargs)):
            if len(args) > 1 or "callback" in kwargs:
                raise TypeError("flux: Subscription takes (node, topic, qos, callback, ...)")
            _deprecated(
                "Subscription(node, topic, callback, qos=)",
                "pass (node, topic, qos, callback), as C++ and create_subscription()",
                2,
            )
            kwargs["callback"], args = args[0], ()
        init(self, node, topic, *args, **kwargs)

    return shim


def _start_mirror(publisher, node, qos):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message

    if qos is None:
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE
        )
    elif isinstance(qos, int):
        qos = QoSProfile(depth=qos)
    mirror = _flux._RosMirror(
        publisher, publisher.signpost_name, publisher._fingerprint, depth=max(1, qos.depth)
    )
    ros_pub = node.create_publisher(get_message(mirror.ros_type), publisher.topic_name, qos)
    stop = threading.Event()
    # The thread holds the mirror, not the publisher, so dropping the publisher stops it.
    weakref.finalize(publisher, stop.set)
    threading.Thread(
        target=_mirror,
        args=(mirror, ros_pub, stop, node.get_logger()),
        name=f"flux mirror {publisher.topic_name}",
        daemon=True,
    ).start()


def _mirror(mirror, ros_pub, stop, logger):
    try:
        while not stop.is_set():
            if ros_pub.get_subscription_count() == 0:
                mirror.detach()
                stop.wait(_MIRROR_POLL_S)
                continue
            data = mirror.next(int(_MIRROR_POLL_S * 1e9))
            if data is not None:
                ros_pub.publish(data)
    except (_InvalidHandle, _RCLError):
        pass  # the node or its context went first
    except Exception as e:
        # Raised on a thread, it would only reach stderr.
        logger.error(f"{ros_pub.topic_name}: ROS 2 mirror stopped: {e}")


class Publisher(_flux._Publisher):
    """One per topic on the host: Error with Status.PUBLISHER_EXISTS while another is live.

    device="cuda" declares a stream flux creates: a commit waits for it, and a loan is written on
    the device through __cuda_array_interface__ or __dlpack__.
    """

    @_old_mirror_arguments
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
        fence_timeout=None,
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
    ):
        """alloc="slot" keeps every variable-length field of a frame in its slot, where an
        integrated GPU reads it in place; a frame that does not fit is refused. "arena" puts them
        in the process's arena. With "slot", or a "cuda" publisher with no type, a size or count
        of 0 takes flux's fixed-slot default and the maxima bound the slots; alloc_on_subscriber
        gives them memory once a subscriber attaches, and publish fails until then. A slot_size of
        0 there grows past a frame that does not fit, up to max_slot_size: growth "power_of_two"
        to the frame's size in a power of two, "best_fit" in pages, "static" never. That frame is
        refused; the frames after it go to the larger slots. fence_timeout is set_fence_timeout()'s.
        aux_size gives each slot that many bytes of host memory beside its payload: a loan writes
        them through loan.aux and loan.aux_len, and flux.aux(frame) reads them. commit_after_callback holds
        a publish or commit made inside a callback of a flux subscription until that callback
        returns, then publishes them in the order made; a callback that raises publishes none of
        them. Meanwhile each keeps its slot, as a loan does. Elsewhere, such as in an rclpy
        callback or on another thread, it is published at once."""
        bound = _fence_ns(fence_timeout, 3)  # a warning names the decorated call's caller
        slot = _slot(alloc)
        self.topic_name = node.resolve_topic_name(topic)
        self.signpost_name = _flux.signpost_name(self.topic_name, fingerprint)
        self._fingerprint = fingerprint
        # Weak, as a subscription's context: the publisher does not keep the node.
        self._node = weakref.ref(node)
        self._mirrored = False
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
        )
        self._set_fence_timeout(bound)
        if commit_after_callback:
            self._set_commit_after_callback(True)

    def mirror_to_ros(self, qos=None):
        """Also publishes each frame as its ROS 2 message on this topic, with `qos` (None: depth 1,
        best effort, volatile; an rclpy QoSProfile or a depth), while a ROS 2 subscriber wants it.
        A second call does nothing."""
        if self._mirrored:
            return
        node = self._node()
        if node is None:
            raise UsageError("flux: mirror_to_ros() after the publisher's node is gone")
        _start_mirror(self, node, qos)
        self._mirrored = True

    def set_fence_timeout(self, timeout):
        """Bounds each commit's wait for the stream, a datetime.timedelta; None or zero waits as
        long as it takes. A commit that runs out is FENCE_FAILED, and its slot comes back once the
        work is done."""
        self._set_fence_timeout(_fence_ns(timeout, 2))

    def publish(self, array):
        """A host array. A device array is refused: loan() a slot and write it on the device."""
        if _on_device(array):
            raise TypeError("flux: publish() takes host arrays; loan() a slot for a device array")
        return super().publish(array)


class Subscription(_flux._Subscription):
    """Attaches once a publisher is up, and again after it restarts.

    Raises on a QoS the channel would refuse, before anything is announced. Under an executor, a
    subscription refused when it attaches is logged once and left out until its publisher
    restarts; the others keep running.
    """

    @_old_subscription_order
    def __init__(
        self,
        node,
        topic,
        qos=None,
        callback=None,
        *,
        fingerprint=NO_SCHEMA,
        memory="default",
        device="cpu",
        fence_timeout=None,
        release="wait",
    ):
        """As flux::Subscription, with qos None for QoS() and an int for a depth; a callback of
        None leaves frames to take(). device="cuda" hands out Frames whose device memory is
        reachable only inside `with frame:` or the callback, and leaving either waits for the
        subscription's stream before the slot goes back. fence_timeout is set_fence_timeout()'s.
        release="deferred" does not wait: the slot goes back once the device is done, at the next
        take or executor pass, and counts against max_borrow until then."""
        if callback is not None and not callable(callback):
            raise TypeError("flux: callback must be callable")
        if release not in ("wait", "deferred"):
            raise InvalidArgument('flux: release must be "wait" or "deferred"')
        bound = _fence_ns(fence_timeout, 3)  # a warning names the decorated call's caller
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
        )
        self._set_fence_timeout(bound)
        self._set_release_deferred(release == "deferred")

    @_renamed(timeout_sec="timeout")
    def take_blocking(self, timeout=None):
        """With no publisher yet it also waits for one; `timeout`, a datetime.timedelta, None or
        negative waits forever. None at the timeout, once the node's context is shut down, and at
        once while max_borrow views are held."""
        ns = -1 if timeout is None else _duration_ns(timeout, "take_blocking()", 3)
        return super().take_blocking(max(ns, -1), self._context_ok)

    def set_fence_timeout(self, timeout):
        """Bounds each release's wait for the stream, a datetime.timedelta; None or zero waits as
        long as it takes. A release that runs out keeps its slot until the work is done, and counts
        in fence_failed. Kept across a re-attach."""
        self._set_fence_timeout(_fence_ns(timeout, 2))

    # shortcut: the old name, with a DeprecationWarning; remove in the next release.
    def _require_slots(self, n):
        _deprecated("Subscription._require_slots()", "call require_publisher_slots()", 2)
        self.require_publisher_slots(n)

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


@dataclasses.dataclass
class JoinOptions:
    """The fields and defaults of flux::JoinOptions.

    A `latest` input gives each run its newest frame, which may come in several runs, and starts
    none; the first run waits for it. With a `key` a Join pairs frames by number: key(frame) is an
    int, a stamp in ns (stamp_of) or a count, growing on every input; None drops the frame. A set is
    the frames up to `tolerance` past its smallest key. It runs once each input has sent its frame
    or a later one or has no publisher, at the latest `timeout` (None: no limit) after its first
    publish. A missing frame is None; a late one is dropped. Not both.
    """

    latest: list = dataclasses.field(default_factory=list)
    key: object = None
    tolerance: datetime.timedelta = datetime.timedelta(0)
    timeout: datetime.timedelta | None = None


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
    options.latest, in their order. The frames of `each` decide when it runs, once per set: of
    every one the oldest it has not run with. Without a key, sets pair in the order frames came:
    one missed frame puts every later set off.

    An executor serves all inputs on one thread: give the Join to Executor.add() or
    PartitionedExecutor.add(), and its subscriptions to nothing else.
    """

    def __init__(self, each, callback, options=None):
        options = JoinOptions() if options is None else options
        subs = (*each, *options.latest)
        self._consumed = len(subs) - len(options.latest)
        self._key = options.key
        self._tolerance_ns = _ns(options.tolerance)
        self._timeout_ns = -1 if options.timeout is None else _ns(options.timeout)
        # In the order flux::Join checks.
        _flux._check_join(
            self._consumed,
            len(options.latest),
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

    def stats(self):
        """A JoinStats, from any thread. The counts of the executor it was added to last, which
        start at zero; a PartitionedExecutor adds it again at every spin()."""
        return JoinStats() if self._counts is None else JoinStats(*self._counts.read())


def _ns(duration):
    return duration // datetime.timedelta(microseconds=1) * 1000


def create_publisher(node, topic, *, fingerprint=NO_SCHEMA, **options):
    """As flux::create_publisher: a Publisher, with the options of its constructor."""
    return Publisher(node, topic, fingerprint=fingerprint, **options)


def create_subscription(node, topic, qos, callback, *, fingerprint=NO_SCHEMA, **options):
    """As flux::create_subscription: a Subscription, with the options of its constructor. A qos
    of None is QoS(); a callback of None leaves frames to take()."""
    return Subscription(node, topic, qos, callback, fingerprint=fingerprint, **options)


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
            if self._spinning:
                raise UsageError("flux: add_node() while spinning")
            if node not in self._nodes:
                if self._ros is None:
                    self._ros = SingleThreadedExecutor(context=node.context)
                self._ros.add_node(node)
                self._nodes.append(node)

    def __len__(self):
        return len(self._flux)

    def spin(self):
        """Runs until cancel(), a callback raises, or the rclpy context shuts down."""
        with self._lock:
            if self._spinning:
                raise UsageError("flux: spin() while already spinning")
            self._spinning = True
        self._ended.clear()
        _live.add(self)
        try:
            if self._ros is not None:
                self._spin_with_ros()
            else:
                self._flux.serve(self._contexts_ok)
        finally:
            self._stop = False
            self._spinning = False
            _live.discard(self)
            self._ended.set()

    def cancel(self):
        """Ends spin() from any thread, callback or signal handler. Held if spin() has not
        started."""
        self._stop = True
        self._flux.cancel()

    def _contexts_ok(self):
        return _all_ok(self._contexts)

    def _spin_with_ros(self):
        generation = self._flux.open_bridge()
        self._error = None
        post = functools.partial(self._post, generation)
        helpers = [
            threading.Thread(target=self._flux.bridge, name="flux-bridge", daemon=True),
            threading.Thread(target=self._flux.poster, args=(post,), name="flux-post", daemon=True),
        ]
        for h in helpers:
            h.start()
        try:
            while not self._stop and self._ros.context.ok():
                self._flux.dispatch_pending(_TURN_NS)
                try:
                    self._ros.spin_once(timeout_sec=_TICK_NS / 1e9)
                except ExternalShutdownException:
                    break
                except _RCLError:
                    if self._ros.context.ok():
                        raise
                    break
                if self._error is not None:
                    error, self._error = self._error, None
                    raise error
        finally:
            self._flux.close_bridge()
            for h in helpers:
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
    exclude each other. spin() refuses such a group, also one that gains an entity later.
    """

    def __init__(self):
        self._groups = {}
        self._nodes = []
        self._init = {}
        self._hooks = {}
        self._sync = []
        self._spinning = False
        self._stop = False
        self._failure = None
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._ended = threading.Event()

    def add(self, source, group, priority=0):
        """A Subscription with a callback, a flux.message_filters.Subscriber, or a Join."""
        self._idle("add")
        if not isinstance(group, CallbackGroup):
            raise TypeError("flux: add() takes an rclpy CallbackGroup")
        if isinstance(group, ReentrantCallbackGroup):
            raise InvalidArgument("flux: a Reentrant group cannot run on one thread")
        source = _served(source)
        assigned = {
            id(s) for _, entries in self._groups.values() for e, _ in entries for s in _inputs(e)
        }
        if any(id(s) in assigned for s in _inputs(source)):
            raise InvalidArgument("flux: subscription assigned twice")
        self._groups.setdefault(id(group), (group, []))[1].append((source, priority))

    def add_node(self, node):
        self._idle("add_node")
        if node not in self._nodes:
            self._nodes.append(node)

    def on_thread_start(self, unit, init):
        """Runs `init` on the thread of `unit`, a group or a node, before it serves."""
        self._idle("on_thread_start")
        if id(unit) in self._init:
            raise InvalidArgument("flux: this group or node already has a thread-start hook")
        self._init[id(unit)] = (unit, init)

    def on_callback(self, group, hook):
        """Executor.on_callback() for the thread of `group`, an rclpy CallbackGroup given flux
        sources, under the rules of on_thread_start()."""
        self._idle("on_callback")
        if group is None or hook is None:
            raise InvalidArgument("flux: on_callback() needs both")
        if not isinstance(group, CallbackGroup):
            raise TypeError("flux: on_callback() takes an rclpy CallbackGroup")
        if id(group) in self._hooks:
            raise InvalidArgument("flux: the group already has a callback hook")
        self._hooks[id(group)] = (group, hook)

    def add_sync_group(self, *inputs):
        """The inputs of one synchronizer: all flux and in one group, refused otherwise."""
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
        children = []
        try:
            self._check()
            children = [
                _FluxThread(self, f"flux-g{i}", subs, self._hook(group), self._callback_hook(group))
                for i, (group, subs) in enumerate(self._groups.values())
            ] + [
                _RosThread(self, f"flux-n{i}", node, self._hook(node))
                for i, node in enumerate(self._nodes)
            ]
            for c in children:
                c.start()
            while not self._stop and self._failure is None and self._contexts_ok():
                self._wake.wait(_TICK_NS / 1e9)
                self._wake.clear()
                self._check_flux_only()
        except BaseException as e:  # noqa: B036 raised below, after the threads stop
            self._fail(e)
        finally:
            for c in children:
                c.cancel()
            for c in children:
                c.join()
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

    def _contexts_ok(self):
        contexts = [weakref.ref(node.context) for node in self._nodes]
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
        served = set(self._groups) | {id(n) for n in self._nodes}
        if any(key not in served for key in self._init):
            raise InvalidArgument(
                "flux: a thread-start hook names a group or node no thread serves"
            )
        if any(key not in self._groups for key in self._hooks):
            raise InvalidArgument("flux: a callback hook names a group no thread serves")
        self._check_flux_only()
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

    def _check_flux_only(self):
        kinds = ("subscriptions", "timers", "clients", "services", "guards", "waitables")
        for node in self._nodes:
            for kind in kinds:
                for entity in getattr(node, kind):
                    if id(entity.callback_group) in self._groups:
                        raise InvalidArgument(
                            f"flux: a group with flux subscriptions also holds a ROS {kind[:-1]} "
                            f"of {node.get_name()}; rclpy would run it on another thread"
                        )


class _FluxThread:
    def __init__(self, owner, name, subs, init, hook):
        self._ex = _flux._Executor()
        for source, priority in subs:
            _add_to(self._ex, source, priority)
        if hook is not None:
            self._ex.on_callback(hook)
        self._thread = threading.Thread(
            target=self._run, args=(owner, init), name=name, daemon=True
        )

    def _run(self, owner, init):
        try:
            if init is not None:
                init()
            self._ex.serve()
        except BaseException as e:  # noqa: B036 handed to the spinning thread
            owner._fail(e)

    def start(self):
        self._thread.start()

    def cancel(self):
        self._ex.cancel()

    def join(self):
        self._thread.join()


class _RosThread:
    def __init__(self, owner, name, node, init):
        self._node = node
        self._ex = SingleThreadedExecutor(context=node.context)
        self._ex.add_node(node)
        self._stop = False
        self._thread = threading.Thread(
            target=self._run, args=(owner, init), name=name, daemon=True
        )

    def _run(self, owner, init):
        try:
            if init is not None:
                init()
            while not self._stop and self._ex.context.ok():
                self._ex.spin_once(timeout_sec=_TICK_NS / 1e9)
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

    def cancel(self):
        self._stop = True
        if self._ex.context.ok():
            self._ex.wake()

    def join(self):
        self._thread.join()
        self._ex.remove_node(self._node)
        # After its context is gone rclpy can no longer release the executor's guards.
        if self._ex.context.ok():
            self._ex.shutdown()


def _dispatch(ref, generation):
    ex = ref()
    if ex is not None:
        ex._dispatch(generation)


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
