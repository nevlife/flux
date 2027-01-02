"""One publisher and subscription API for a node that runs with or without flux.

The path is chosen once per process: flux when ENABLE_FLUX=1 is set and the flux module imports,
ROS 2 otherwise. A flux subscriber gets nothing from a publisher on the ROS path, so a launch sets
ENABLE_FLUX once for every node.
"""

import array
import collections
import ctypes
import functools
import importlib
import itertools
import keyword
import os
import sys
import threading
import time
import weakref

import numpy as np
from ament_index_python.packages import PackageNotFoundError as _PackageNotFoundError
from ament_index_python.packages import get_package_prefix as _get_package_prefix
from ament_index_python.resources import has_resource as _has_resource_in
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField
from std_msgs.msg import Header

__all__ = [
    "CloudDecimator",
    "Executor",
    "ImageCompressor",
    "Loan",
    "PublishResult",
    "Publisher",
    "Subscription",
    "View",
    "create_publisher",
    "create_subscription",
    "use_flux",
]


def _has_resource(kind, name):
    try:
        return _has_resource_in(kind, name)
    except _PackageNotFoundError:
        return False


try:
    import flux as _flux
except ImportError:
    _flux = None

_DEFAULT_MAX_BORROW = _flux.QoS().max_borrow if _flux is not None else 4


@functools.cache
def use_flux():
    """True when this process's publishers and subscriptions go over flux: ENABLE_FLUX=1 at run
    time and flux_wrapper built with flux, as the C++ side decides."""
    requested = os.environ.get("ENABLE_FLUX") == "1"
    if not requested:
        return False
    import warnings

    if not _has_resource("flux_wrapper_with_flux", "flux_wrapper"):
        warnings.warn(
            "ENABLE_FLUX=1, but flux_wrapper was built without flux: ROS path", stacklevel=2
        )
        return False
    if _flux is None:
        warnings.warn("ENABLE_FLUX=1, but the flux module does not import: ROS path", stacklevel=2)
        return False
    return True


@functools.cache
def _adapter(msg_type):
    """The flux adapter of msg_type and its ROS bridge, named from the rosidl module (pkg.msg._snake)
    as flux_generate_adapters() names them: pkg_flux.snake and pkg_flux.snake_ros."""
    pkg = msg_type.__module__.split(".")[0]
    snake = msg_type.__module__.rsplit(".", 1)[1].removeprefix("_")
    base = f"{pkg}_flux.{snake}_" if keyword.iskeyword(snake) else f"{pkg}_flux.{snake}"
    ros = f"{pkg}_flux.{snake}_ros"
    try:
        adapter, bridge = importlib.import_module(base), importlib.import_module(ros)
    except ModuleNotFoundError as e:
        raise TypeError(
            f"flux_wrapper: no flux adapter for {pkg}/{msg_type.__name__}: {ros} does not import "
            f"({e}); flux_generate_adapters() in {pkg} generates it"
        ) from e
    if bridge.MESSAGE is not msg_type:
        raise TypeError(f"flux_wrapper: {ros} is the adapter of {bridge.MESSAGE}, not {msg_type}")
    return adapter, bridge


@functools.cache
def _root_data(msg_type):
    """Whether msg_type has a root data of bytes (uint8[] or byte[]), which the wrapper writes and
    reads in place and device="cuda" puts in GPU memory."""
    kind = msg_type.get_fields_and_field_types().get("data")
    return kind in ("sequence<uint8>", "sequence<octet>")


@functools.cache
def _keeps_array(msg_type):
    """Whether the data setter keeps a buffer: rclpy from Lyrical on turns a byte[] into a list."""
    m = msg_type()
    m.data = array.array("B")
    return not isinstance(m.data, list)


@functools.cache
def _root_header(msg_type):
    return msg_type.get_fields_and_field_types().get("header") == "std_msgs/Header"


def _copy_but_data(m):
    """A message with every field of m but data, which stays empty. The fields are m's own
    objects: rclpy's setters keep what they are given."""
    out = type(m)()
    for name in m.get_fields_and_field_types():
        if name != "data":
            setattr(out, name, getattr(m, name))
    return out


def _data_bytes(data):
    """A data field as a buffer. rclpy holds a byte[] it received as a list of one-byte bytes."""
    return b"".join(data) if isinstance(data, list) else data


def _set_data(m, buf):
    """buf (bytes) as m's data, in the form rclpy itself gives that field."""
    octets = m.get_fields_and_field_types()["data"] == "sequence<octet>"
    m.data = [bytes((x,)) for x in buf] if octets else buf


# The types with an accessor per field; any other is set from and read as its ROS message.
_SCALARS = {
    Image: ("height", "width", "encoding", "is_bigendian", "step"),
    PointCloud2: ("height", "width", "is_bigendian", "point_step", "row_step", "is_dense"),
}


def _depth(qos):
    # rclpy gives KEEP_ALL a depth of 10 and rclcpp a depth of 0, which a flux subscription
    # refuses: flux has no keep-all. Python refuses it the same way.
    if isinstance(qos, int):
        return qos
    return 0 if qos.history == HistoryPolicy.KEEP_ALL else qos.depth


def _replay(qos):
    # TRANSIENT_LOCAL first gets the depth of frames already in the ring, as C++ does.
    if isinstance(qos, int) or qos.durability != DurabilityPolicy.TRANSIENT_LOCAL:
        return 0
    return _depth(qos)


# The aux bytes of a device="cuda" publisher's frames: a frame of the type with data empty, as the
# C++ side writes it (flux_wrapper::detail::Gpu); the payload is the data field. The fingerprint is
# flux.gpu_fingerprint of the type's.
_GPU_AUX_BYTES = 4096
_GPU_OVER = "a field other than data is over the aux's 4096 bytes"


def _gpu_fingerprint(msg_type):
    return _flux.gpu_fingerprint(_adapter(msg_type)[0].FINGERPRINT__)


def _unpack(msg_type, aux):
    """The fields but data of a GPU frame, or None when its aux bytes, another process's, do not
    parse."""
    adapter, bridge = _adapter(msg_type)
    try:
        return bridge.frame_to_msg(adapter.View(bytes(aux)))
    except (_flux.wire.WireError, ValueError, IndexError):
        return None


_RUNTIME = []


def _cuda_runtime():
    """cuda.bindings.runtime, which the ROS path reaches device memory with as the C++ side does
    with the CUDA runtime; None where it does not import."""
    if not _RUNTIME:
        try:
            _RUNTIME.append(importlib.import_module("cuda.bindings.runtime"))
        except ImportError:
            _RUNTIME.append(None)
    return _RUNTIME[0]


def _cuda_ok(result):
    return int(result[0]) == 0


class _Staging:
    """A device buffer and its stream on the ROS path, as C++'s detail::DeviceStaging: it grows
    only for a size past every earlier one."""

    def __init__(self, rt, stream):
        self._rt = rt
        self.stream = stream
        self._ptr = 0
        self._capacity = 0
        # Bumped when the buffer moves, which frees the address handed out before, and when a loan
        # gives the buffer back.
        self.generation = 0

    @classmethod
    def create(cls):
        """None when no stream could be created."""
        rt = _cuda_runtime()
        try:
            err, stream = rt.cudaStreamCreateWithFlags(rt.cudaStreamNonBlocking)
        except Exception:  # noqa: BLE001  no usable driver raises what the bindings choose
            return None
        return cls(rt, stream) if int(err) == 0 else None

    def reserve(self, n):
        """The address of at least n bytes, or None when the allocation failed."""
        if n > self._capacity:
            self._free()
            err, ptr = self._rt.cudaMalloc(n)
            if int(err) != 0:
                return None
            self._ptr, self._capacity = ptr, n
            self.generation += 1
        return self._ptr

    def upload(self, host):
        """Queues a copy of the uint8 array on the stream, after the work queued there before;
        the address, or None when the buffer or the copy failed."""
        ptr = self.reserve(max(1, host.size))
        if ptr is None:
            return None
        if host.size and not self.write(ptr, host):
            return None
        return ptr

    def write(self, ptr, host):
        kind = self._rt.cudaMemcpyKind.cudaMemcpyHostToDevice
        src = np.ascontiguousarray(host)
        return _cuda_ok(self._rt.cudaMemcpyAsync(ptr, src.ctypes.data, src.size, kind, self.stream))

    def download(self, ptr, n):
        """n bytes as a uint8 array, once the stream's work is done; None when the copy failed."""
        out = np.empty(n, np.uint8)
        if n == 0:
            return out
        kind = self._rt.cudaMemcpyKind.cudaMemcpyDeviceToHost
        if not _cuda_ok(self._rt.cudaMemcpyAsync(out.ctypes.data, ptr, n, kind, self.stream)):
            return None
        return out if _cuda_ok(self._rt.cudaStreamSynchronize(self.stream)) else None

    def _free(self):
        if self._ptr:
            self._rt.cudaFree(self._ptr)
        self._ptr, self._capacity = 0, 0

    def __del__(self):
        try:
            self._free()
            self._rt.cudaStreamDestroy(self.stream)
        except Exception:  # noqa: BLE001  the interpreter may be going
            pass


class _LoanBuffers:
    """The device buffers of a ROS-path device="cuda" publisher, as C++'s detail::LoanBuffers: one
    for each loan that has asked for its data and is not published or dropped. A buffer given back
    is the next loan's, so loans held one at a time share one."""

    class Lease:
        """A buffer out, held by the loan and by what its alloc_buffer() gave; back at release(),
        or when they are gone."""

        def __init__(self, free, staging):
            self._free = free
            self.staging = staging

        def release(self):
            staging, self.staging = self.staging, None
            if staging is not None:
                staging.generation += 1
                self._free.append(staging)

        __del__ = release

    def __init__(self, first):
        # A deque, whose append() and pop() need no lock: the collector may run a Lease's __del__
        # on a thread inside take().
        self._free = collections.deque([first])

    @classmethod
    def create(cls):
        """None when no stream could be created."""
        first = _Staging.create()
        return None if first is None else cls(first)

    def take(self):
        """A Lease; None when every buffer is out and no stream could be created for another."""
        try:
            staging = self._free.pop()
        except IndexError:
            staging = _Staging.create()
        return None if staging is None else self.Lease(self._free, staging)


class _DeviceBuffer:
    """uint8[n] of a ROS-path device buffer, read or written through __cuda_array_interface__ on
    `stream`. A publisher's loan gives one to write; a subscription's View one to read, which
    holds its buffer while referenced."""

    def __init__(self, staging, ptr, n, readonly, lease=None):
        self._staging = staging
        self._lease = lease
        self._ptr = ptr
        self._n = n
        self._readonly = readonly
        self._generation = staging.generation

    @property
    def valid(self):
        """False once the loan is published, or a larger alloc_buffer() of the same loan moved its
        device buffer: the address is another loan's or freed."""
        return self._generation == self._staging.generation

    @property
    def nbytes(self):
        return self._n

    def __len__(self):
        return self._n

    @property
    def on_device(self):
        return True

    @property
    def stream(self):
        return int(self._staging.stream)

    @property
    def __cuda_array_interface__(self):
        if not self.valid:
            raise RuntimeError(
                "flux_wrapper: the loan was published, or a later, larger alloc_buffer() of it "
                "moved its device buffer"
            )
        return {
            "shape": (self._n,),
            "typestr": "|u1",
            "data": (self._ptr, self._readonly),
            "strides": None,
            "stream": None,
            "version": 3,
        }

    def copy_from(self, src):
        """As flux.Loan's: a host array into the buffer from its start, queued on the stream.
        False when it is past the buffer or the copy failed."""
        src = np.ascontiguousarray(src) if isinstance(src, np.ndarray) else np.frombuffer(src, "B")
        if self._readonly or not self.valid or src.nbytes > self._n:
            return False
        return src.nbytes == 0 or self._staging.write(self._ptr, src.reshape(-1).view(np.uint8))

    def copy_to_host(self):
        """As flux.Frame's: the bytes as a uint8 array, once the stream's work is done."""
        out = self._staging.download(self._ptr, self._n) if self.valid else None
        if out is None:
            raise RuntimeError("flux_wrapper: the device to host copy failed")
        return out


class _StagingPool:
    """The device buffers of a ROS-path device="cuda" subscription, as C++'s detail::StagingPool:
    one a View alive at once, each on its own stream."""

    def __init__(self, buffers):
        self._buffers = buffers
        self._busy = [False] * len(buffers)
        self._lock = threading.Lock()

    @classmethod
    def create(cls, n):
        buffers = [_Staging.create() for _ in range(n)]
        return None if any(b is None for b in buffers) else cls(buffers)

    def upload(self, host):
        """A _DeviceBuffer with the array's bytes, its buffer held until it goes; None when every
        buffer is held or the copy failed."""
        with self._lock:
            free = [i for i, busy in enumerate(self._busy) if not busy]
            if not free:
                return None
            i = free[0]
            self._busy[i] = True
        staging = self._buffers[i]
        ptr = staging.upload(host)
        if ptr is None:
            self._release(i)
            return None
        lease = _DeviceBuffer(staging, ptr, host.size, True)
        weakref.finalize(lease, self._release, i)
        return lease

    def _release(self, i):
        # No lock: the collector may run this on a thread inside upload(), which holds it.
        self._busy[i] = False


def _cuda_usable(logger, topic, device, msg_type):
    """Never raises for a "cuda" that cannot be had: it is "cpu", with the reason logged for this
    topic."""
    if device not in ("cpu", "cuda"):
        raise ValueError(f'flux_wrapper: device is "cpu" or "cuda", not {device!r}')
    if device == "cpu":
        return False
    if not _root_data(msg_type):
        logger.warning(
            f'{topic}: device="cuda", but the type has no root uint8[] data to put there; '
            'using "cpu"'
        )
        return False
    if not use_flux():
        if _cuda_runtime() is None:
            logger.warning(
                f'{topic}: device="cuda" on the ROS path needs CUDA Python (cuda.bindings), which '
                'does not import; using "cpu"'
            )
            return False
        return True
    p = _flux.probe()
    if p.route == _flux.Route.NONE:
        logger.warning(f'{topic}: device="cuda": no flux GPU route ({p.reason}); using "cpu"')
        return False
    return True


class PublishResult:
    """What publish() gives: truthy when the message went out, `status` why not otherwise, one of
    "ok", "backpressure" (no free slot), "too_large", "invalid_argument", "in_use",
    "not_publisher", "fence_failed", "gpu_wedged" and "device_error", as C++ flux_wrapper::Published.
    """

    __slots__ = ("status",)

    def __init__(self, status):
        self.status = status

    def __bool__(self):
        return self.status == "ok"

    def __repr__(self):
        return f"PublishResult({self.status!r})"


_OK = PublishResult("ok")


class Loan:
    """A message being written: set the fields of the ROS message, then Publisher.publish(loan).

    Image and PointCloud2 set each field by assignment; any other type, as in C++, all but data at
    once with set_from(m) and `header` alone when it has a root header. `alloc_data(n)` returns a
    writable uint8 array over the message's root data, written in place. A loan starts from a new
    message, so a field not set has the type's default. A false Loan had no free flux slot.

    On the flux path each field goes to the slot as it is set, so one that does not fit makes the
    Loan false at once. On a publisher with device="cuda" they go to the slot's aux bytes, as in
    C++, and fields over its 4096 bytes make the Loan false.
    """

    def __init__(self, msg_type, msg=None, builder=None, gpu=None, buffers=None):
        """gpu, of a device="cuda" flux publisher's loan: its flux.Loan (None when no slot was free),
        which builder writes the aux of, and whether that slot is in device memory. buffers, of a
        device="cuda" ROS publisher's loan: the publisher's _LoanBuffers."""
        object.__setattr__(self, "_type", msg_type)
        object.__setattr__(self, "_names", _SCALARS.get(msg_type))
        object.__setattr__(self, "_msg", msg)
        object.__setattr__(self, "_builder", builder)
        object.__setattr__(self, "_gpu", gpu is not None)
        object.__setattr__(self, "_slot", gpu[0] if gpu else None)
        object.__setattr__(self, "_device_backed", bool(gpu and gpu[1]))
        # The data asked for of the slot, and whether some asked for was past it.
        object.__setattr__(self, "_len", 0)
        object.__setattr__(self, "_too_large", False)
        # On the flux path: the first string or list that did not fit the slot, and header.stamp,
        # for the publisher's log line.
        object.__setattr__(self, "_over", None)
        object.__setattr__(self, "_stamp", (0, 0))
        object.__setattr__(self, "_step", None)
        # The data alloc_data(n) gave out on the ROS path, where the field cannot hold it.
        object.__setattr__(self, "_octets", None)
        # The ROS path's device buffers, the one of this loan, and what alloc_buffer(n) gave of it.
        object.__setattr__(self, "_buffers", buffers)
        object.__setattr__(self, "_lease", None)
        object.__setattr__(self, "_staged", None)

    def __bool__(self):
        if self._gpu:
            return bool(self._slot) and not self._too_large and bool(self._builder)
        if self._builder is not None:
            return bool(self._builder)
        return self._msg is not None

    def __setattr__(self, name, value):
        names = self._names or ()
        if not names and (name != "header" or not _root_header(self._type)):
            raise AttributeError(
                f"{self._type.__name__}: set {name} with set_from(m), as in C++; only a root header "
                "is set alone"
            )
        if (
            names
            and name not in names
            and name != "header"
            and (name != "fields" or self._type is not PointCloud2)
        ):
            raise AttributeError(
                f"{self._type.__name__}: no setter for {name}, as in C++; data is written with "
                "alloc_data(n) or alloc_buffer(n)"
            )
        if name == "step":
            object.__setattr__(self, "_step", value)
        b = self._builder
        if b is None:
            setattr(self._msg, name, value)
        elif not b:
            pass  # a field did not fit or no slot was free: the frame will not go out, as in C++
        elif name == "header":
            b.set__header__stamp(value.stamp.sec, value.stamp.nanosec)
            object.__setattr__(self, "_stamp", (value.stamp.sec, value.stamp.nanosec))
            self._put(
                "header.frame_id",
                len(value.frame_id.encode()),
                0,
                lambda: setattr(b, "header__frame_id", value.frame_id),
            )
        elif name == "fields":

            def fields():
                for out, f in zip(b.alloc__fields(len(value)), value):
                    out.name, out.offset, out.datatype, out.count = (
                        f.name,
                        f.offset,
                        f.datatype,
                        f.count,
                    )

            self._put("fields", sum(len(f.name.encode()) for f in value), len(value), fields)
        elif isinstance(value, str):
            self._put(name, len(value.encode()), 0, lambda: setattr(b, name, value))
        else:
            setattr(b, name, value)

    def set_from(self, m):
        """Every field of the ROS message m but data (every field, without a root data)."""
        root = _root_data(self._type)
        names = [n for n in m.get_fields_and_field_types() if n != "data" or not root]
        if self._names is not None:
            for name in names:
                setattr(self, name, getattr(m, name))
            return
        b = self._builder
        if b is None:
            for name in names:
                setattr(self._msg, name, getattr(m, name))
            return
        # As the C++ Loan: the fields go to the slot in one call, so which one did not fit is not
        # known.
        bridge = _adapter(self._type)[1]
        write = bridge.msg_to_frame_without_data if root else bridge.msg_to_frame
        if _root_header(self._type):
            object.__setattr__(self, "_stamp", (m.header.stamp.sec, m.header.stamp.nanosec))
        self._put("", 0, 0, lambda: write(m, b))

    def _put(self, field, nbytes, entries, put):
        """Runs put(), which writes `field`; notes it when it is the first that does not fit. The
        Loan is false then, as in C++."""
        b = self._builder
        fit, used = bool(b), b.size__
        try:
            put()
        except _flux.wire.WireError:
            pass  # the Builder is bad now
        if fit and not b and self._over is None:
            object.__setattr__(self, "_over", (field, nbytes, entries, used))

    def alloc_data(self, n):
        """None, as C++'s empty span, when the Loan is false (publish() would send nothing), when n
        bytes do not fit the flux slot, and on a slot in device memory: use alloc_buffer(n)."""
        if not _root_data(self._type):
            raise AttributeError(f"{self._type.__name__} has no root uint8[] data")
        if not self:
            return None
        if self._gpu:
            if not self._device_backed:
                slot = self._data(n)
                return None if slot is None else slot.array
            if n > self._slot.capacity:
                object.__setattr__(self, "_too_large", True)  # as _data(): the Loan is false
            return None
        if self._builder is not None:
            try:
                return self._builder.alloc__data(n)
            except _flux.wire.WireError:
                return None  # past the slot: the Builder is bad now
        object.__setattr__(self, "_staged", None)
        if not _keeps_array(self._type):
            object.__setattr__(self, "_octets", array.array("B", bytes(n)))
            return np.frombuffer(self._octets, np.uint8)
        # The setter keeps the array it is given, and rclpy serializes a byte[] from a buffer too.
        self._msg.data = array.array("B", bytes(n))
        return np.frombuffer(self._msg.data, np.uint8)

    def alloc_buffer(self, n):
        """n bytes of the data field. On a device="cuda" publisher a flux.Loan of uint8[n], written
        on the device through __dlpack__ or __cuda_array_interface__ (the publish waits for its
        stream), or None when the Loan is false or n does not fit the slot; else as alloc_data(n).
        On the ROS path with device="cuda" it is a device buffer of the loan's own, with
        __cuda_array_interface__, which publish() copies to the message; None when it could not
        be allocated."""
        if self._buffers is not None and self:
            if self._lease is None:
                object.__setattr__(self, "_lease", self._buffers.take())
            if self._lease is None:
                return None
            staging = self._lease.staging
            ptr = staging.reserve(max(1, n))
            if ptr is None:
                return None
            buf = _DeviceBuffer(staging, ptr, n, False, self._lease)
            object.__setattr__(self, "_staged", buf)
            return buf
        if not self._gpu:
            return self.alloc_data(n)
        return self._data(n) if self else None

    def _give_back(self):
        """The ROS path's device buffer, whose data the message has now, is the next loan's."""
        self._lease.release()
        object.__setattr__(self, "_lease", None)
        object.__setattr__(self, "_staged", None)

    def _data(self, n):
        """The slot of a true Loan as uint8[n], or None when n is past it. Past it, the Loan is
        false from then on, as in C++."""
        if n > self._slot.capacity:
            object.__setattr__(self, "_too_large", True)
            return None
        self._slot.resize(n)
        object.__setattr__(self, "_len", n)
        return self._slot


class Publisher:
    """One topic over flux or ROS. On the flux path `slot_size`, `slot_count`, `max_slot_size` and
    `max_slot_count` are as flux.Publisher's, 0 being flux's default: with device="cuda" the slot
    holds the data field (4 MiB by default); with alloc="arena" on "cpu" the data field goes to the
    publisher's arena, whatever its size. `mirror_to_ros` also publishes each one as its ROS message,
    with `qos` as the ROS path would, while a ROS subscriber wants it. A type other than Image and PointCloud2 needs its flux adapter on the flux path.

    device="cuda" puts the root data field in GPU memory (Loan.alloc_buffer()), on a flux GPU
    channel that the C++ flux_wrapper shares. Where that cannot be had (a type without a root data,
    no flux GPU route, the ROS path) the publisher is "cpu", with a warning; uses_device says which.


    alloc="slot" keeps every variable-length field of a "cpu" message in its flux slot, where an
    integrated GPU subscriber reads it in place; a message past the slot is refused, and with
    slot_size 0 the slot grows for the next as `growth` says, as flux.Publisher's.
    alloc_on_subscriber, with alloc="slot" or device="cuda", gives the slots memory once a
    subscriber attaches; publish() is False until then.
    """

    def __init__(
        self,
        node,
        msg_type,
        topic,
        qos,
        *,
        slot_size=0,
        slot_count=0,
        max_slot_size=0,
        max_slot_count=0,
        growth="power_of_two",
        mirror_to_ros=False,
        device="cpu",
        alloc="arena",
        alloc_on_subscriber=False,
        image_slots="auto",
        image_encoding="",
        image_width=0,
        image_height=0,
        compressed="off",
        jpeg_quality=95,
        jpeg_backend="auto",
        decimated="off",
        decimation="voxel",
        voxel_size=0.1,
        decimation_stride=10,
    ):
        self._type = msg_type
        self._flux = None
        self._ros = None
        self._compressor = None
        self._decimator = None
        self._logger = node.get_logger()
        self._fault_logged = False
        self._device_logged = False
        self._over_logged = False
        self._cuda = _cuda_usable(self._logger, topic, device, msg_type)
        if use_flux():
            if image_encoding and not self._cuda:
                # Asked of "cpu" it is a mistake; of a "cuda" that could not be had, the fallback
                # drops it.
                if device != "cuda":
                    raise ValueError("flux_wrapper: an image format needs device='cuda'")
                self._logger.warning(
                    f'{topic}: device="cuda" could not be had, so its image format is dropped'
                )
                image_encoding, image_width, image_height, image_slots = "", 0, 0, "auto"
            self._adapter = _adapter(msg_type)[0]
            fingerprint, aux_size = self._adapter.FINGERPRINT__, 0
            if self._cuda:
                fingerprint, aux_size = _gpu_fingerprint(msg_type), _GPU_AUX_BYTES
            self._flux = _flux.Publisher(
                node,
                topic,
                fingerprint=fingerprint,
                slot_size=slot_size,
                slot_count=slot_count,
                max_slot_size=max_slot_size,
                max_slot_count=max_slot_count,
                growth=growth,
                mirror_to_ros=mirror_to_ros,
                mirror_qos=qos,
                device="cuda" if self._cuda else "cpu",
                aux_size=aux_size,
                alloc=alloc,
                alloc_on_subscriber=alloc_on_subscriber,
                image_slots=image_slots,
                image_encoding=image_encoding,
                image_width=image_width,
                image_height=image_height,
            )
        else:
            self._buffers = None
            if self._cuda:
                self._buffers = _LoanBuffers.create()
                if self._buffers is None:
                    self._cuda = False
                    self._logger.warning(
                        f'{topic}: device="cuda": no CUDA stream could be created; using "cpu"'
                    )
            self._ros = node.create_publisher(msg_type, topic, qos)
        _check_quality(jpeg_quality)
        self._jpeg_quality = jpeg_quality
        self._make_compressor = None
        if msg_type is Image:
            self._make_compressor = functools.partial(
                ImageCompressor,
                node,
                topic,
                jpeg_backend=jpeg_backend,
                mirror_to_ros=mirror_to_ros,
                qos=qos,
            )
            self.set_compressed(compressed)
        elif compressed != "off":
            raise ValueError("flux_wrapper: compressed takes sensor_msgs/Image only")
        self._decimator = None
        self._make_decimator = None
        if msg_type is PointCloud2:
            _check_decimation(decimation, voxel_size, decimation_stride)
            self._make_decimator = functools.partial(
                CloudDecimator,
                node,
                topic,
                method=decimation,
                voxel_size=voxel_size,
                stride=decimation_stride,
                mirror_to_ros=mirror_to_ros,
                qos=qos,
            )
            self.set_decimated(decimated)
        elif decimated != "off":
            raise ValueError("flux_wrapper: decimated takes sensor_msgs/PointCloud2 only")

    def set_decimated(self, mode):
        """PointCloud2 only: starts ("on_demand", "always"), changes or stops ("off")
        <topic>/decimated, fewer points for a viewer (CloudDecimator)."""
        if self._make_decimator is None:
            raise ValueError("flux_wrapper: decimated takes sensor_msgs/PointCloud2 only")
        _check_mode(mode, off=True)
        if mode == "off":
            if self._decimator is not None:
                self._decimator.close()
                self._decimator = None
        elif self._decimator is not None:
            self._decimator.set_mode(mode)
        else:
            self._decimator = self._make_decimator(mode=mode)

    @property
    def decimator(self):
        """The CloudDecimator of decimated, or None."""
        return self._decimator

    def set_compressed(self, mode):
        """Image only: starts ("on_demand", "always"), changes or stops ("off") <topic>/compressed,
        the images as JPEG in image_transport's compressed format, encoded on a thread of the
        compressor's own (ImageCompressor)."""
        if self._make_compressor is None:
            raise ValueError("flux_wrapper: compressed takes sensor_msgs/Image only")
        _check_mode(mode, off=True)
        if mode == "off":
            if self._compressor is not None:
                self._compressor.close()
                self._compressor = None
        elif self._compressor is not None:
            self._compressor.set_mode(mode)
        else:
            self._compressor = self._make_compressor(mode=mode, jpeg_quality=self._jpeg_quality)

    def set_jpeg_quality(self, quality):
        """From the next image on; 1 to 100."""
        _check_quality(quality)
        if self._compressor is not None:
            self._compressor.set_jpeg_quality(quality)
        self._jpeg_quality = quality

    @property
    def compressor(self):
        """The ImageCompressor of compressed, or None."""
        return self._compressor

    @property
    def uses_flux(self):
        return self._flux is not None

    @property
    def uses_device(self):
        """device="cuda" was asked for and is used."""
        return self._cuda

    def loan(self):
        if self._flux is None:
            return Loan(self._type, msg=self._type(), buffers=self._buffers)
        if self._cuda:
            slot = self._flux.loan()
            b = self._adapter.Builder(None if slot is None else slot.aux)
            return Loan(self._type, builder=b, gpu=(slot, self._flux.device_backed))
        return Loan(self._type, builder=self._adapter.build__(self._flux))

    def publish(self, msg):
        """Publish a Loan or a ROS message (the flux path copies it into a slot once). A
        PublishResult, false when nothing went out."""
        if isinstance(msg, Loan):
            loan = msg
            if loan._gpu:
                return self._commit_gpu(loan)
            if loan._builder is not None:
                if not loan._builder and loan._over is not None:
                    loan._builder.commit__()  # refused
                    self._overflow("", "slot", self._flux.slot_size, loan)
                    return PublishResult("too_large")
                return self._report(loan._builder.commit__())
            if loan._staged is not None:
                try:
                    data = loan._staged.copy_to_host()
                except RuntimeError:
                    self._device_error("the device to host copy failed")
                    return PublishResult("device_error")
                _set_data(loan._msg, data.tobytes())
                loan._give_back()
            elif loan._octets is not None:
                _set_data(loan._msg, loan._octets.tobytes())
            self._ros.publish(loan._msg)
            return _OK
        if self._cuda and self._flux is not None:
            return self._publish_gpu(msg)
        if self._flux is not None:
            return self._publish_host(msg)
        self._ros.publish(msg)
        return _OK

    def get_subscription_count(self):
        """The flux path counts subscribing processes. With compressed or decimated, that thread
        counts as one while it works."""
        if self._flux is not None:
            n = self._flux.subscriber_count
        else:
            n = self._ros.get_subscription_count()
        for derived in (self._compressor, self._decimator):
            if derived is not None and n and not derived.running:
                n -= 1
        return n

    def _commit_gpu(self, loan):
        slot = loan._slot
        if not slot:
            return PublishResult("backpressure")
        # The slot is the subscribers' after the commit, and the slot of nobody after an abort.
        if loan._too_large or not loan._builder:
            slot.abort()
            if loan._over is not None:
                self._overflow(' on device="cuda"', "aux", _GPU_AUX_BYTES, loan)
            elif loan._too_large:
                self._report(_flux.Published.TOO_LARGE)  # data past the slot, as publish(msg)
            else:
                self._device_error(_GPU_OVER)
            return PublishResult("too_large")
        pitch = slot._image_pitch
        if pitch and loan._step != pitch:
            slot.abort()
            self._device_error(f"step {loan._step} is not the image slot's pitch {pitch}")
            return PublishResult("device_error")
        slot.aux_len = loan._builder.size__
        return self._report(slot.commit(nbytes=loan._len))

    def _publish_gpu(self, msg):
        loan = self.loan()
        loan.set_from(msg)
        data = _data_bytes(msg.data)
        # A false Loan, data past the slot among its causes, gives no buffer; _commit_gpu() logs
        # why.
        buf = loan.alloc_buffer(len(data))
        if buf is not None and not buf.copy_from(np.frombuffer(data, np.uint8)):
            buf.abort()
            self._device_error("the host to device copy failed")
            return PublishResult("device_error")
        return self._commit_gpu(loan)

    def _device_error(self, what):
        if not self._device_logged:
            self._device_logged = True
            self._logger.error(
                f'device="cuda" publish failed: {what}; later failures are not logged'
            )

    def _overflow(self, on, where, size, loan):
        """Once per publisher: which field of which message did not fit, to size the aux or slot
        by. Of fields set with set_from() only the size: they are written at once."""
        if self._over_logged:
            return
        self._over_logged = True
        field, nbytes, entries, used = loan._over
        sec, nanosec = loan._stamp
        stamp = f"; header.stamp {sec}.{nanosec:09d}" if _root_header(self._type) else ""
        if not field:
            what = (
                f"the fields set from it did not fit the {where} ({size} B, {used} B used before "
            )
            what += "them)"
        else:
            what = (
                f"{field} ({entries} entries, names {nbytes} B"
                if entries
                else f"{field} ({nbytes} B"
            )
            what += f") did not fit the {where} ({size} B, {used} B used before it)"
        self._logger.error(
            f"{self._flux.topic_name}: a message did not go out{on}: {what}{stamp}. "
            "Later ones are not logged"
        )

    def _publish_host(self, msg):
        """As a Loan filled from msg, so a field that does not fit is logged as one set by hand is."""
        loan = self.loan()
        if not loan:
            return PublishResult("backpressure")
        loan.set_from(msg)
        if _root_data(self._type):
            data = _data_bytes(msg.data)
            if loan and len(data):
                out = loan.alloc_data(len(data))
                if out is not None and len(out) == len(data):
                    out[:] = np.frombuffer(data, np.uint8)
        return self.publish(loan)

    def _report(self, p):
        if _flux.faulted(p) and not self._fault_logged:
            self._fault_logged = True
            self._logger.error(
                f"flux publish on {self._flux.topic_name} failed: {p} (slot "
                f"{self._flux.slot_size} bytes); later failures are not logged"
            )
        return PublishResult(p.name.lower())


class View:
    """The fields of a received message. On the flux path `data` and the View alias the slot and
    hold it while referenced; a subscription holds one, so a View kept past its callback stops
    the next frames until it goes. Copy out (to_msg()) what is kept longer.

    A field is read as an attribute of its ROS name. Image and PointCloud2 read each from the
    frame; any other type reads its fields from without_data(), made once per View, so that its
    root data stays in place.

    A device="cuda" subscription has `data` on the device too (on_device): device_data then has
    __dlpack__, __cuda_array_interface__ and nbytes, and stream is the stream to queue its work on.
    Of a device="cuda" publisher's frame it is a flux.Frame of uint8 and data is None; of a "cpu"
    publisher's, a flux.wire.DeviceSpan beside data in host memory."""

    def __init__(self, msg_type, msg=None, flux_view=None, frame=None, device=None, stream=None):
        self._type = msg_type
        self._msg = msg
        self._v = flux_view
        # A GPU channel's flux.Frame, on the host or the device, with its fields in _msg.
        self._frame = frame
        # A "cpu" publisher's data on the device, for a device="cuda" subscription.
        self._device = device
        self._stream = stream
        self._fields = None

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        if self._msg is not None:
            return getattr(self._msg, name)
        names = _SCALARS.get(self._type)
        if names is None:
            if self._fields is None:
                self._fields = self.without_data()
            return getattr(self._fields, name)
        if name in names:
            return getattr(self._v, name)
        if name == "header":
            sec, nanosec = self._v.header__stamp
            h = Header(frame_id=self._v.header__frame_id)
            h.stamp.sec, h.stamp.nanosec = sec, nanosec
            return h
        if name == "fields" and self._type is PointCloud2:
            return [
                PointField(name=f.name, offset=f.offset, datatype=f.datatype, count=f.count)
                for f in self._v.fields
            ]
        raise AttributeError(name)

    @property
    def data(self):
        """The root data in place: a uint8 array. Of a type without a root data, its field data."""
        if not _root_data(self._type):
            return self.__getattr__("data")
        if self._frame is not None:
            return None if self.on_device else self._frame.array
        if self._msg is not None:
            return np.frombuffer(_data_bytes(self._msg.data), np.uint8)
        return self._v.data

    @property
    def on_device(self):
        if self._device is not None:
            return True
        return self._frame is not None and self._frame.on_device

    @property
    def device_data(self):
        if self._device is not None:
            return self._device
        return self._frame if self.on_device else None

    @property
    def stream(self):
        """The stream device_data is read on, which the release waits for; None off the device."""
        if self._device is not None:
            return self._stream
        return self._frame.stream if self.on_device else None

    @property
    def ros_message(self):
        """The message itself on the ROS path; None on the flux path."""
        return self._msg if self._frame is None else None

    def to_msg(self):
        """The message with its data in host memory: a frame on the device is copied to the host,
        which waits for its stream."""
        if self._frame is not None:
            data = self._frame.copy_to_host() if self.on_device else self._frame.array
            m = _copy_but_data(self._msg)
            _set_data(m, data.tobytes())
            return m
        if self._msg is not None:
            return self._msg
        return _adapter(self._type)[1].frame_to_msg(self._v)

    def without_data(self):
        """As to_msg(), but data is left empty and not read, on either path: the other fields of a
        large message, whose data is read in place. Of a type without a root data, to_msg()."""
        if not _root_data(self._type):
            return self.to_msg()
        if self._msg is not None:
            return _copy_but_data(self._msg)
        return _adapter(self._type)[1].frame_to_msg_without_data(self._v)


class Subscription:
    """One topic over flux or ROS; the callback gets a View. Add it to a flux_wrapper.Executor.
    transport="compressed" (Image only) subscribes to <topic>/compressed, image_transport's JPEG
    topic or a publisher's compressed channel, and gives each image decoded in the encoding its
    format names; an image that does not decode is skipped and counted in rejected.
    On the flux path it also takes the frames of a device="cuda" publisher of a type with a root
    data, whose fields come in the frame's aux bytes; a frame whose aux bytes do not parse is
    skipped and counted in rejected.

    device="cuda" has every frame's data on the device (View.on_device): a device="cuda"
    publisher's in its slot, a "cpu" publisher's as this subscription's copy beside its host bytes.
    A type without a root data is "cpu", with a warning.

    max_borrow is how many Views may be alive at once, as C++ SubscriptionOptions::max_borrow: on
    the flux path a View holds its slot, so one kept past its callback stops the next frames once
    max_borrow are kept, and a publisher of max_borrow slots or fewer is refused.
    """

    def __init__(
        self,
        node,
        msg_type,
        topic,
        callback,
        qos,
        *,
        callback_group=None,
        device="cpu",
        max_borrow=_DEFAULT_MAX_BORROW,
        transport="raw",
        jpeg_backend="auto",
    ):
        self.callback_group = callback_group
        self._flux = None
        self._gpu = None
        self._ros = None
        self._decoding = None
        self._rejects = [0]
        logger = node.get_logger()
        if transport not in ("raw", "compressed"):
            raise ValueError(f'flux_wrapper: transport is "raw" or "compressed", not {transport!r}')
        if transport == "compressed":
            if msg_type is not Image:
                raise ValueError('flux_wrapper: transport="compressed" takes an Image topic')
            if device == "cuda":
                # shortcut: decoded images stay on the host; a device copy, as C++ does, needs a
                # device buffer the flux Python module does not give.
                logger.warning(f'{topic}: device="cuda" with transport="compressed"; using "cpu"')
            device = "cpu"
        cuda = _cuda_usable(logger, topic, device, msg_type)
        self._cuda = cuda
        if max_borrow < 1:
            raise ValueError("flux_wrapper: max_borrow must be >= 1")
        if transport == "compressed":
            if jpeg_backend not in _BACKENDS:
                raise ValueError(
                    f"flux_wrapper: jpeg_backend is auto, cpu or gpu, not {jpeg_backend!r}"
                )
            # "auto" is the CPU: a Python decoding subscription gives host memory only.
            decode = _Decoding(logger, topic + "/compressed", callback, self._rejects, jpeg_backend)
            self._decoding = decode
            inner = Subscription(
                node,
                CompressedImage,
                topic + "/compressed",
                decode,
                qos,
                callback_group=callback_group,
                max_borrow=1,
            )
            self._flux, self._gpu, self._ros = inner._flux, inner._gpu, inner._ros
            return
        if use_flux():
            adapter = _adapter(msg_type)[0]
            q = _flux.QoS(depth=_depth(qos), replay=_replay(qos), max_borrow=max_borrow)

            def on_typed(f):
                v = adapter.View(f)
                if f.on_device:
                    callback(View(msg_type, flux_view=v, device=v.data__device, stream=f.stream))
                else:
                    callback(View(msg_type, flux_view=v))

            self._flux = _flux.Subscription(
                node,
                topic,
                callback=on_typed,
                fingerprint=adapter.FINGERPRINT__,
                qos=q,
                device="cuda" if cuda else "cpu",
            )
            # Views kept past the callback hold slots, and the publisher needs one to write into.
            self._flux.require_publisher_slots(max_borrow + 1)
            if not _root_data(msg_type):
                return
            rejects = self._rejects

            def on_gpu(frame):
                aux = _flux.aux(frame)
                m = _unpack(msg_type, aux)
                if m is None:
                    rejects[0] += 1
                    if rejects[0] == 1:
                        logger.error(
                            f"{topic}: skipped a GPU frame with a bad aux header "
                            f"({len(aux)} bytes); later ones are counted in "
                            "rejected, not logged"
                        )
                    return
                callback(View(msg_type, msg=m, frame=frame))

            self._gpu = _flux.Subscription(
                node,
                topic,
                callback=on_gpu,
                fingerprint=_gpu_fingerprint(msg_type),
                qos=q,
                device="cuda" if cuda else "cpu",
            )
            self._gpu.require_publisher_slots(max_borrow + 1)
        else:
            pool = None
            if cuda:
                pool = _StagingPool.create(max_borrow)
                if pool is None:
                    self._cuda = False
                    logger.warning(
                        f'{topic}: device="cuda": no CUDA stream could be created; using "cpu"'
                    )
            logged = []

            def on_message(m):
                if pool is None:
                    callback(View(msg_type, msg=m))
                    return
                lease = pool.upload(np.frombuffer(_data_bytes(m.data), np.uint8))
                if lease is None:
                    if not logged:
                        logged.append(True)
                        logger.error(
                            f'{topic}: device="cuda": a message could not be copied to the '
                            "device, its max_borrow buffers held or the copy failed, and was "
                            "skipped; later ones are not logged"
                        )
                    return
                callback(View(msg_type, msg=m, device=lease, stream=lease.stream))

            self._ros = node.create_subscription(
                msg_type, topic, on_message, qos, callback_group=callback_group
            )

    @property
    def uses_flux(self):
        return self._flux is not None

    @property
    def uses_device(self):
        """device="cuda" was asked for and is used."""
        return self._cuda

    @property
    def decodes_on_gpu(self):
        """transport="compressed" decodes with nvJPEG (jpeg_backend="gpu")."""
        return self._decoding is not None and self._decoding.on_gpu

    @property
    def rejected(self):
        """Frames of a device="cuda" publisher skipped for a bad aux header, and with
        transport="compressed" images that did not decode; the first is logged."""
        return self._rejects[0]


def create_publisher(node, msg_type, topic, qos, **options):
    """As flux_wrapper::create_publisher<msg_type>, and create_subscription as its C++ twin."""
    return Publisher(node, msg_type, topic, qos, **options)


def create_subscription(node, msg_type, topic, callback, qos, **options):
    return Subscription(node, msg_type, topic, callback, qos, **options)


class Executor:
    """flux.Executor on the flux path, rclpy's SingleThreadedExecutor otherwise: what C++
    flux_wrapper::Executor is in a build with flux, flux::Executor, on either path."""

    def __init__(self):
        # The rclpy executor is made by the first add_node(), so it takes that node's context.
        self._ex = _flux.Executor() if use_flux() else None
        self._stop = False
        self._hooked = False

    def add(self, subscription):
        """A Subscription, or a flux_wrapper.message_filters.Subscriber."""
        subscription = getattr(subscription, "subscription", subscription)
        if subscription._flux is not None:
            self._ex.add(subscription._flux)
        if subscription._gpu is not None:
            self._ex.add(subscription._gpu)

    def add_node(self, node):
        if self._ex is None:
            self._ex = SingleThreadedExecutor(context=node.context)
        self._ex.add_node(node)

    def remove_node(self, node):
        """As rclpy's: the next spin runs none of its callbacks; a node never added is left as it
        is (C++ throws there, as rclcpp)."""
        if self._ex is not None:
            self._ex.remove_node(node)

    def on_callback(self, hook):
        """flux.Executor.on_callback on the flux path. The ROS path has no flux callback, so the
        hook is kept and never called, as in C++, where ROS callbacks run without it."""
        if use_flux():
            self._ex.on_callback(hook)
            return
        error = _flux.InvalidArgument if _flux is not None else ValueError
        if hook is None:
            raise error("flux_wrapper: on_callback() needs a hook")
        if self._hooked:
            raise error("flux_wrapper: the executor already has a callback hook")
        self._hooked = True

    def spin(self):
        if use_flux():
            self._ex.spin()
            return
        self._spin_ros(None, None)

    def spin_until_future_complete(self, future, timeout_sec=None):
        """As spin(), and also ends once `future`, an rclpy Future, is done, or after timeout_sec
        seconds (None or negative: no limit) and one pass. A future done already returns at
        once."""
        if use_flux():
            self._ex.spin_until_future_complete(future, timeout_sec)
            return
        if future.done():
            return
        end = None if timeout_sec is None or timeout_sec < 0 else time.monotonic() + timeout_sec
        self._spin_ros(future, end)

    def _spin_ros(self, future, end):
        # rclpy's own spin() ends only at shutdown(), after which the executor has no nodes. With no
        # node added it runs on the default context, as rclcpp's.
        try:
            if self._ex is None and not self._stop:
                self._ex = SingleThreadedExecutor()
            if future is not None and not self._stop:
                future.add_done_callback(lambda _: self._ex.create_task(_nothing))
            while not self._stop and self._ex.context.ok():
                wait = None if end is None else max(0.0, end - time.monotonic())
                self._ex.spin_once(timeout_sec=wait)
                if future is not None and future.done():
                    return
                if end is not None and time.monotonic() >= end:
                    return
        finally:
            self._stop = False

    def cancel(self):
        """Ends spin() from any thread, as flux.Executor.cancel(): held if spin() has not started,
        and the executor spins again after it."""
        if use_flux():
            self._ex.cancel()
            return
        self._stop = True
        # A task, since wake() leaves spin_once() waiting.
        if self._ex is not None:
            self._ex.create_task(_nothing)


def _nothing():
    pass


# JPEG: the C++ encoders and decoder of libflux_wrapper_jpeg, through its C functions.


@functools.cache
def _jpeg():
    lib = ctypes.CDLL(
        os.path.join(_get_package_prefix("flux_wrapper"), "lib", "libflux_wrapper_jpeg.so")
    )
    p, u8p, u32, sz = (
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint32,
        ctypes.c_size_t,
    )
    sigs = {
        "flux_wrapper_jpeg_encoder_new": ([ctypes.c_int], p),
        "flux_wrapper_jpeg_encoder_free": ([p], None),
        "flux_wrapper_jpeg_encoder_error": ([p], ctypes.c_char_p),
        "flux_wrapper_jpeg_encode": (
            [
                p,
                p,
                sz,
                ctypes.c_int,
                p,
                u32,
                u32,
                u32,
                ctypes.c_char_p,
                ctypes.c_int,
                ctypes.POINTER(u8p),
                ctypes.POINTER(sz),
            ],
            ctypes.c_int,
        ),
        "flux_wrapper_jpeg_format": ([ctypes.c_char_p, ctypes.c_char_p, sz], sz),
        "flux_wrapper_jpeg_decoder_new": ([], p),
        "flux_wrapper_jpeg_decoder_free": ([p], None),
        "flux_wrapper_jpeg_decoder_error": ([p], ctypes.c_char_p),
        "flux_wrapper_jpeg_decode_start": (
            [p, p, sz, ctypes.c_char_p, ctypes.POINTER(u32), ctypes.c_char_p],
            ctypes.c_int,
        ),
        "flux_wrapper_jpeg_decode_finish": ([p, p], ctypes.c_int),
        "flux_wrapper_jpeg_gpu_decoder_new": ([], p),
        "flux_wrapper_jpeg_gpu_decoder_free": ([p], None),
        "flux_wrapper_jpeg_gpu_decoder_error": ([p], ctypes.c_char_p),
        "flux_wrapper_jpeg_gpu_decoder_takes": ([ctypes.c_char_p], ctypes.c_int),
        "flux_wrapper_jpeg_gpu_decode_start": (
            [p, p, sz, ctypes.c_char_p, ctypes.POINTER(u32), ctypes.c_char_p],
            ctypes.c_int,
        ),
        "flux_wrapper_jpeg_gpu_decode_finish": ([p, p], ctypes.c_int),
    }
    for name, (args, res) in sigs.items():
        f = getattr(lib, name)
        f.argtypes, f.restype = args, res
    return lib


_MODES = ("on_demand", "always")
_BACKENDS = {"auto": 0, "cpu": 1, "gpu": 2}


def _check_mode(mode, off=False):
    if mode not in _MODES + (("off",) if off else ()):
        allowed = ", ".join(repr(m) for m in (("off",) if off else ()) + _MODES)
        raise ValueError(f"flux_wrapper: compressed is one of {allowed}, not {mode!r}")


def _check_quality(q):
    if not 1 <= q <= 100:
        raise ValueError("flux_wrapper: jpeg_quality must be 1 to 100")


def _jpeg_format(encoding):
    """image_transport's compressed format of encoding; "" when no encoder takes it."""
    out = ctypes.create_string_buffer(64)
    n = _jpeg().flux_wrapper_jpeg_format(encoding.encode(), out, len(out))
    return out.value.decode() if n else ""


def _address(a):
    """The address of a uint8 buffer: a numpy array or a buffer rclpy gives."""
    return (a if isinstance(a, np.ndarray) else np.frombuffer(a, np.uint8)).ctypes.data


class _Pixels:
    """A decoded image's host bytes, as View reads a frame's."""

    __slots__ = ("array",)
    on_device = False
    stream = None

    def __init__(self, a):
        self.array = a


class _Decoding:
    """transport="compressed": each JPEG decoded on the taking thread into a buffer used again
    while no View holds it. jpeg_backend "gpu" decodes rgb8, bgr8 and mono8 with nvJPEG."""

    def __init__(self, logger, topic, callback, rejects, backend):
        self._logger, self._topic, self._callback, self._rejects = logger, topic, callback, rejects
        lib = _jpeg()
        self._d = ctypes.c_void_p(lib.flux_wrapper_jpeg_decoder_new())
        self._gpu = None
        if backend == "gpu":
            self._gpu = ctypes.c_void_p(lib.flux_wrapper_jpeg_gpu_decoder_new())
            if not self._gpu:
                lib.flux_wrapper_jpeg_decoder_free(self._d)
                raise ValueError("flux_wrapper: nvJPEG cannot be had for jpeg_backend='gpu'")
        self._dims = (ctypes.c_uint32 * 3)()
        self._enc = ctypes.create_string_buffer(32)
        self._buf = None
        self._last = self._d

    @property
    def on_gpu(self):
        return bool(self._gpu)

    def __del__(self):
        lib = _jpeg()
        if getattr(self, "_d", None):
            lib.flux_wrapper_jpeg_decoder_free(self._d)
        if getattr(self, "_gpu", None):
            lib.flux_wrapper_jpeg_gpu_decoder_free(self._gpu)

    def __call__(self, v):
        lib = _jpeg()
        meta = v.without_data()
        data = v.data
        fmt = meta.format.encode()
        gpu = self._gpu and lib.flux_wrapper_jpeg_gpu_decoder_takes(fmt)
        start, finish, d = (
            (
                lib.flux_wrapper_jpeg_gpu_decode_start,
                lib.flux_wrapper_jpeg_gpu_decode_finish,
                self._gpu,
            )
            if gpu
            else (lib.flux_wrapper_jpeg_decode_start, lib.flux_wrapper_jpeg_decode_finish, self._d)
        )
        self._last = d
        if not start(d, _address(data), len(data), fmt, self._dims, self._enc):
            self._reject()
            return
        width, height, step = self._dims
        n = step * height
        # The callback's View is the other holder; a held one keeps the buffer past it.
        if self._buf is None or len(self._buf) != n or sys.getrefcount(self._buf) > 2:
            self._buf = np.empty(n, np.uint8)
        if not finish(d, self._buf.ctypes.data):
            self._reject()
            return
        m = Image(header=meta.header, height=height, width=width, step=step)
        m.encoding = self._enc.value.decode()
        self._callback(View(Image, msg=m, frame=_Pixels(self._buf)))

    def _reject(self):
        self._rejects[0] += 1
        if self._rejects[0] == 1:
            lib = _jpeg()
            error = (
                lib.flux_wrapper_jpeg_gpu_decoder_error
                if self._last is self._gpu
                else lib.flux_wrapper_jpeg_decoder_error
            )
            why = error(self._last).decode()
            self._logger.error(
                f"{self._topic}: skipped an image that did not decode: {why}; later ones are "
                "counted in rejected, not logged"
            )


class _DerivedTopic:
    """A topic made from another on a thread of its own, as C++ detail::DerivedTopic: only the
    latest message is used when the thread falls behind, and each once however many subscribe to
    the output. That thread takes the messages itself: on the flux path from a flux executor of
    its own, on the ROS path from a node of its own (`<node>_derived_<n>`, in the node's namespace
    and context), so the node needs no spinning. mode "on_demand" works only while the output topic
    has a subscriber. close() stops it. A subclass sets its own state, then calls this __init__,
    and implements _use(view)."""

    _count = itertools.count()

    def __init__(self, node, in_type, in_topic, out_type, out_topic, mode, mirror_to_ros, qos):
        _check_mode(mode)
        self._mode = mode
        self._topic = out_topic
        self._logger = node.get_logger()
        self._produced = 0
        self._failed_logged = False
        self._out = Publisher(node, out_type, out_topic, qos, mirror_to_ros=mirror_to_ros)
        self._closed = False
        self._own = None
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if use_flux():
            self._in = Subscription(node, in_type, in_topic, self._take, best_effort, max_borrow=1)
            self._ex = Executor()
            self._ex.add(self._in)
        else:
            # rclpy has no executor of one callback group, and the node's own executor may never
            # spin (a publishing loop), so the subscription lives on a node of this thread's.
            name = f"{node.get_name()}_derived_{next(_DerivedTopic._count)}"
            self._own = rclpy.create_node(
                name,
                namespace=node.get_namespace(),
                context=node.context,
                start_parameter_services=False,
                enable_rosout=False,
            )
            self._in = Subscription(
                self._own, in_type, node.resolve_topic_name(in_topic), self._take, best_effort
            )
            self._ex = SingleThreadedExecutor(context=node.context)
            self._ex.add_node(self._own)
        self._thread = threading.Thread(target=self._ex.spin, daemon=True)
        self._thread.start()

    def close(self):
        """Stops the thread and the output topic's publisher."""
        if self._closed:
            return
        self._closed = True
        if self._own is None:
            self._ex.cancel()
        else:
            self._ex.shutdown(timeout_sec=0)
        self._thread.join()
        if self._own is not None:
            self._own.destroy_node()
        if self._out._ros is not None:
            self._out._ros.destroy()
        self._out._flux = None
        self._in._flux = None
        self._ex = None

    def set_mode(self, mode):
        _check_mode(mode)
        self._mode = mode

    @property
    def mode(self):
        return self._mode

    @property
    def running(self):
        """Whether messages are being used: always, or on_demand while the output topic has a
        subscriber."""
        return self._mode == "always" or self._out.get_subscription_count() != 0

    def _take(self, v):
        if self.running:
            self._use(v)

    def _fail(self, what, why):
        if not self._failed_logged:
            self._failed_logged = True
            self._logger.error(f"{self._topic}: {what}: {why}; later ones are not logged")

    def _publish(self, meta, src, n):
        """meta (a message without data) and n bytes at address src as its data."""
        loan = self._out.loan()
        if not loan:
            return
        loan.set_from(meta)
        buf = loan.alloc_data(n)
        if buf is None:
            return
        ctypes.memmove(buf.ctypes.data, src, n)
        if self._out.publish(loan):
            self._produced += 1


class ImageCompressor(_DerivedTopic):
    """Encodes the images of a topic as JPEG into <topic>/compressed, a sensor_msgs/CompressedImage
    in image_transport's compressed format, as C++ flux_wrapper::ImageCompressor and with its
    encoder, on a thread of its own (see _DerivedTopic). It takes rgb8, bgr8, rgba8, bgra8 and
    mono8; another encoding, or an image without all its rows, is logged once and not encoded.
    """

    def __init__(
        self,
        node,
        topic,
        *,
        mode="always",
        jpeg_quality=95,
        jpeg_backend="auto",
        mirror_to_ros=False,
        qos=1,
    ):
        _check_mode(mode)
        _check_quality(jpeg_quality)
        if jpeg_backend not in _BACKENDS:
            raise ValueError(
                f"flux_wrapper: jpeg_backend is auto, cpu or gpu, not {jpeg_backend!r}"
            )
        lib = _jpeg()
        e = ctypes.c_void_p(lib.flux_wrapper_jpeg_encoder_new(_BACKENDS[jpeg_backend]))
        why = lib.flux_wrapper_jpeg_encoder_error(e).decode()
        if why and jpeg_backend == "gpu":
            lib.flux_wrapper_jpeg_encoder_free(e)
            raise ValueError(f"flux_wrapper: {why}")
        self._e = e
        self._quality = jpeg_quality
        self._format_of = {}
        self._jpeg_out = ctypes.POINTER(ctypes.c_uint8)()
        self._jpeg_len = ctypes.c_size_t()
        super().__init__(
            node, Image, topic, CompressedImage, topic + "/compressed", mode, mirror_to_ros, qos
        )

    def close(self):
        if not self._closed:
            super().close()
            _jpeg().flux_wrapper_jpeg_encoder_free(self._e)

    def set_jpeg_quality(self, quality):
        _check_quality(quality)
        self._quality = quality

    @property
    def encoding(self):
        """Whether images are being encoded."""
        return self.running

    @property
    def encoded(self):
        return self._produced

    def _use(self, v):
        enc = v.encoding
        fmt = self._format_of.get(enc)
        if fmt is None:
            fmt = self._format_of[enc] = _jpeg_format(enc)
        if not fmt:
            self._fail("an image was not compressed", f"encoding '{enc}' is not taken")
            return
        lib = _jpeg()
        data = v.data
        if not lib.flux_wrapper_jpeg_encode(
            self._e,
            _address(data),
            len(data),
            0,
            None,
            v.width,
            v.height,
            v.step,
            enc.encode(),
            self._quality,
            ctypes.byref(self._jpeg_out),
            ctypes.byref(self._jpeg_len),
        ):
            why = lib.flux_wrapper_jpeg_encoder_error(self._e).decode()
            self._fail("an image was not compressed", why)
            return
        meta = CompressedImage(header=v.header, format=fmt)
        self._publish(meta, self._jpeg_out, self._jpeg_len.value)


@functools.cache
def _sampler():
    lib = ctypes.CDLL(
        os.path.join(_get_package_prefix("flux_wrapper"), "lib", "libflux_wrapper_cloud.so")
    )
    p, u32 = ctypes.c_void_p, ctypes.c_uint32
    lib.flux_wrapper_sampler_new.argtypes, lib.flux_wrapper_sampler_new.restype = [], p
    lib.flux_wrapper_sampler_free.argtypes, lib.flux_wrapper_sampler_free.restype = [p], None
    lib.flux_wrapper_sample.argtypes = [
        p,
        ctypes.c_int,
        ctypes.c_double,
        p,
        u32,
        u32,
        u32,
        u32,
        ctypes.POINTER(u32),
        ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)),
        ctypes.POINTER(ctypes.c_size_t),
    ]
    lib.flux_wrapper_sample.restype = u32
    return lib


_METHODS = {"voxel": 0, "stride": 1}


def _check_decimation(method, voxel_size, stride):
    if method not in _METHODS:
        raise ValueError(f'flux_wrapper: decimation is "voxel" or "stride", not {method!r}')
    if not voxel_size > 0 or voxel_size != voxel_size or voxel_size == float("inf"):
        raise ValueError("flux_wrapper: voxel_size must be > 0")
    if not 1 <= stride < 2**32:
        raise ValueError("flux_wrapper: the decimation stride must be >= 1")


class CloudDecimator(_DerivedTopic):
    """Publishes a lighter copy of a PointCloud2 topic to <topic>/decimated for a viewer, as C++
    flux_wrapper::CloudDecimator and with its sampler, on a thread of its own (see _DerivedTopic).
    method "voxel" keeps the first point of each voxel_size (m) cube, "stride" every stride-th
    point. The output keeps every field of the kept points, as one row, dense: points whose x, y
    or z is not finite are dropped. x, y and z must be FLOAT32; another cloud is logged once and
    not decimated.
    """

    def __init__(
        self,
        node,
        topic,
        *,
        mode="always",
        method="voxel",
        voxel_size=0.1,
        stride=10,
        mirror_to_ros=False,
        qos=1,
    ):
        _check_mode(mode)
        _check_decimation(method, voxel_size, stride)
        self._method, self._voxel_size, self._stride = method, voxel_size, stride
        lib = _sampler()
        self._s = ctypes.c_void_p(lib.flux_wrapper_sampler_new())
        self._xyz = (ctypes.c_uint32 * 3)()
        self._points = ctypes.POINTER(ctypes.c_uint8)()
        self._points_len = ctypes.c_size_t()
        super().__init__(
            node, PointCloud2, topic, PointCloud2, topic + "/decimated", mode, mirror_to_ros, qos
        )

    def close(self):
        if not self._closed:
            super().close()
            _sampler().flux_wrapper_sampler_free(self._s)

    def set_method(self, method):
        _check_decimation(method, self._voxel_size, self._stride)
        self._method = method

    def set_voxel_size(self, size):
        _check_decimation(self._method, size, self._stride)
        self._voxel_size = size

    def set_stride(self, n):
        _check_decimation(self._method, self._voxel_size, n)
        self._stride = n

    @property
    def decimating(self):
        return self.running

    @property
    def decimated(self):
        return self._produced

    def _use(self, v):
        fields = v.fields
        point_step, row_step, width, height = v.point_step, v.row_step, v.width, v.height
        found = {}
        for f in fields:
            if f.name in ("x", "y", "z"):
                if f.datatype != PointField.FLOAT32 or f.offset + 4 > point_step:
                    self._fail("a cloud was not decimated", f"field {f.name} is not a FLOAT32")
                    return
                found[f.name] = f.offset
        if len(found) != 3:
            self._fail("a cloud was not decimated", "it has no x, y and z")
            return
        data = v.data
        if (
            width
            and height
            and (
                point_step == 0 or width > row_step // point_step or height > len(data) // row_step
            )
        ):
            self._fail("a cloud was not decimated", "its data is shorter than its shape")
            return
        self._xyz[0], self._xyz[1], self._xyz[2] = found["x"], found["y"], found["z"]
        stride = self._method == "stride"
        kept = _sampler().flux_wrapper_sample(
            self._s,
            _METHODS[self._method],
            self._stride if stride else self._voxel_size,
            _address(data),
            width,
            height,
            point_step,
            row_step,
            self._xyz,
            ctypes.byref(self._points),
            ctypes.byref(self._points_len),
        )
        meta = PointCloud2(
            header=v.header,
            height=1,
            width=kept,
            fields=list(fields),
            is_bigendian=v.is_bigendian,
            point_step=point_step,
            row_step=kept * point_step,
            is_dense=True,
        )
        self._publish(meta, self._points, self._points_len.value)
