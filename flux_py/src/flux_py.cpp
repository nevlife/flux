// Python over flux's C ABI, through the same RAII layer as flux_cpp (flux::detail). The ROS
// half (node names, the rclpy executor bridge) is Python, in flux/__init__.py.
#define FLUX_PY_IMPORT_NUMPY
#include "bind_wire.hpp"
#include "flux/channel.hpp"
#include "flux/detail/executor.hpp"
#include "flux/detail/join.hpp"
#include "flux/detail/manifest.hpp"
#include "flux/detail/ros_relay.hpp"
#include "flux/detail/subscriber.hpp"
#include "flux/schemas.hpp"
#include "flux/topics.hpp"
#include "flux/trace.h"
#include "numpy_api.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
using nb::dlpack::dtype_code;

namespace
{

auto finalizing() -> bool
{
#if PY_VERSION_HEX >= 0x030D0000
  return Py_IsFinalizing() != 0;
#else
  return _Py_IsFinalizing() != 0;
#endif
}

// Threads that have decided to take the GIL back and do not hold it yet, and whether the
// interpreter is on its way out (set at exit, before finalization begins).
auto regaining() -> std::atomic<int> &
{
  static std::atomic<int> n{0};
  return n;
}

auto exiting() -> std::atomic<bool> &
{
  static std::atomic<bool> on{false};
  return on;
}

// Threads waiting for the GIL in flux code, which a PartitionedExecutor node thread lets in after
// each rclpy callback. CPython forces a hand-over only after 5 ms without any switch, and a busy
// rclpy thread drops and retakes the GIL more often than that, so a waiting thread can starve.
class Turnstile
{
public:
  void arrive()
  {
    const std::lock_guard<std::mutex> l(m_);
    ++waiting_;
  }

  void enter()
  {
    {
      const std::lock_guard<std::mutex> l(m_);
      --waiting_;
      ++entered_;
    }
    cv_.notify_all();
  }

  // With the GIL: gives it up until a waiting thread has taken it.
  void step_aside();

private:
  std::mutex m_;
  std::condition_variable cv_;
  int waiting_ = 0;
  std::uint64_t entered_ = 0;
};

// Never destroyed: a daemon thread may still wait in it as the process exits.
auto turnstile() -> Turnstile &
{
  static auto * t = new Turnstile;  // NOLINT(cppcoreguidelines-owning-memory)
  return *t;
}

// Before 3.14, a thread that takes the GIL back while Python finalizes is ended by pthread_exit,
// which aborts as it unwinds through noexcept frames. 3.14 parks the thread; so does this. A thread
// already waiting for the GIL when finalization begins would still be ended, so before_exit()
// lets every such thread through first.
void take_gil_back(PyThreadState * ts)
{
  flux_trace_py_gil(0);
  regaining().fetch_add(1);
  if (exiting().load() || (PY_VERSION_HEX < 0x030E0000 && finalizing())) {
    regaining().fetch_sub(1);
    for (;;) {
      pause();
    }
  }
  turnstile().arrive();
  PyEval_RestoreThread(ts);
  turnstile().enter();
  flux_trace_py_gil(1);
  regaining().fetch_sub(1);
}

// From atexit, with the GIL.
void before_exit()
{
  exiting().store(true);
  Py_BEGIN_ALLOW_THREADS;
  while (regaining().load() != 0) {
    std::this_thread::yield();
  }
  Py_END_ALLOW_THREADS;
}

class Unlocked
{
public:
  Unlocked() noexcept : ts_(PyEval_SaveThread()) {}
  ~Unlocked() { take_gil_back(ts_); }

  // Runs f with the GIL, which f must not leave by an exception.
  template <class F>
  auto with_gil(F f)
  {
    take_gil_back(ts_);
    const auto r = f();
    ts_ = PyEval_SaveThread();
    return r;
  }
  Unlocked(const Unlocked &) = delete;
  auto operator=(const Unlocked &) -> Unlocked & = delete;
  Unlocked(Unlocked &&) = delete;
  auto operator=(Unlocked &&) -> Unlocked & = delete;

private:
  PyThreadState * ts_;
};

// The GIL comes back after the mutex is let go, as the thread that took it needs the mutex to say
// so.
void Turnstile::step_aside()
{
  std::unique_lock<std::mutex> l(m_);
  if (waiting_ == 0) {
    return;
  }
  const std::uint64_t seen = entered_;
  const Unlocked unlocked;
  cv_.wait(l, [&] { return entered_ != seen; });
  l.unlock();
}

// Runs f without the GIL, as a wait on a stream must: work queued on it may need the GIL. Not on
// the way out, where taking the GIL back would park this thread for good.
template <class F>
auto without_gil(F f)
{
  if (exiting().load() || finalizing()) {
    return f();
  }
  const Unlocked unlocked;
  return f();
}

auto dl(dtype_code code, std::uint8_t bits) -> nb::dlpack::dtype
{
  return nb::dlpack::dtype{static_cast<std::uint8_t>(code), bits, 1};
}

auto dtype_of(nb::dlpack::dtype t) -> flux::DType
{
  const auto code = static_cast<dtype_code>(t.code);
  const std::uint8_t bits = t.bits;
  if (t.lanes == 1) {
    if (code == dtype_code::UInt) {
      if (bits == 8) {
        return flux::DType::U8;
      }
      if (bits == 16) {
        return flux::DType::U16;
      }
      if (bits == 32) {
        return flux::DType::U32;
      }
      if (bits == 64) {
        return flux::DType::U64;
      }
    } else if (code == dtype_code::Int) {
      if (bits == 8) {
        return flux::DType::I8;
      }
      if (bits == 16) {
        return flux::DType::I16;
      }
      if (bits == 32) {
        return flux::DType::I32;
      }
      if (bits == 64) {
        return flux::DType::I64;
      }
    } else if (code == dtype_code::Float) {
      if (bits == 16) {
        return flux::DType::F16;
      }
      if (bits == 32) {
        return flux::DType::F32;
      }
      if (bits == 64) {
        return flux::DType::F64;
      }
    } else if (code == dtype_code::Bfloat && bits == 16) {
      return flux::DType::BF16;
    }
  }
  throw nb::type_error("flux: unsupported dtype; use a numpy integer or float dtype");
}

auto dtype_named(const nb::handle & dtype) -> flux::DType
{
  PyArray_Descr * raw = nullptr;
  if (PyArray_DescrConverter(dtype.ptr(), &raw) != NPY_SUCCEED) {
    throw nb::python_error();
  }
  const nb::object d = flux_py::own(raw);
  // A TypeError, as publish() gives for such an array.
  if (!PyArray_ISNBO(raw->byteorder)) {
    throw nb::type_error("flux: frames are in native byte order; use a native dtype");
  }
  // bfloat16 is a user dtype (ml_dtypes). Builtins skip the name, which numpy builds in Python.
  if (raw->type_num >= NPY_USERDEF && nb::cast<std::string>(d.attr("name")) == "bfloat16") {
    return flux::DType::BF16;
  }
  const char kind = raw->kind;
  const auto bits = static_cast<std::uint8_t>(8 * flux_py::elsize(raw));
  const dtype_code code = kind == 'u'   ? dtype_code::UInt
                          : kind == 'i' ? dtype_code::Int
                          : kind == 'f' ? dtype_code::Float
                                        : dtype_code::Complex;
  return dtype_of(dl(code, bits));
}

auto descr_of(flux::DType d) -> nb::object
{
  return flux_py::own(PyArray_DescrFromType(flux_py::npy_type(d)));
}

// The capsule a Frame's arrays hold its FrameHold in, so a wire Reader can find the view.
constexpr const char * kFrameCapsule = "flux.frame";

// Device addresses travel as integers through both GPU protocols.
auto addr_of(const void * p) noexcept -> std::uintptr_t
{
  return reinterpret_cast<std::uintptr_t>(p);  // NOLINT(*-reinterpret-cast)
}

auto ptr_of(std::uint64_t a) noexcept -> void *
{
  return reinterpret_cast<void *>(  // NOLINT(*-reinterpret-cast,performance-no-int-to-ptr)
    static_cast<std::uintptr_t>(a));
}

// numpy's spelling, which the CUDA array interface takes; bfloat16 has none.
auto typestr(flux::DType d) -> const char *
{
  switch (d) {
    case flux::DType::U8:
      return "|u1";
    case flux::DType::I8:
      return "|i1";
    case flux::DType::U16:
      return "<u2";
    case flux::DType::I16:
      return "<i2";
    case flux::DType::U32:
      return "<u4";
    case flux::DType::I32:
      return "<i4";
    case flux::DType::U64:
      return "<u8";
    case flux::DType::I64:
      return "<i8";
    case flux::DType::F16:
      return "<f2";
    case flux::DType::F32:
      return "<f4";
    case flux::DType::F64:
      return "<f8";
    case flux::DType::BF16:
      break;
  }
  throw nb::type_error(
    "flux: bfloat16 has no __cuda_array_interface__ typestr; take it with __dlpack__ "
    "(torch.from_dlpack)");
}

auto dl_of(flux::DType d) -> nb::dlpack::dtype
{
  const auto bits = static_cast<std::uint8_t>(8 * flux::dtype_size(d));
  switch (d) {
    case flux::DType::U8:
    case flux::DType::U16:
    case flux::DType::U32:
    case flux::DType::U64:
      return dl(dtype_code::UInt, bits);
    case flux::DType::I8:
    case flux::DType::I16:
    case flux::DType::I32:
    case flux::DType::I64:
      return dl(dtype_code::Int, bits);
    case flux::DType::BF16:
      return dl(dtype_code::Bfloat, bits);
    case flux::DType::F16:
    case flux::DType::F32:
    case flux::DType::F64:
      break;
  }
  return dl(dtype_code::Float, bits);
}

// Device memory of a frame or loan, as the two GPU protocols describe it. No stream to sync on:
// commit and release wait for the channel's stream, so the bytes are complete when handed out.
struct DeviceArray
{
  std::uint64_t ptr;
  flux::DType dtype;
  std::vector<std::size_t> shape;
  int device;
  bool readonly;
};

auto cuda_array_interface(const DeviceArray & a) -> nb::dict
{
  nb::list shape;
  for (const std::size_t s : a.shape) {
    shape.append(s);
  }
  nb::dict d;
  d["shape"] = nb::tuple(shape);
  d["typestr"] = typestr(a.dtype);
  d["data"] = nb::make_tuple(a.ptr, a.readonly);
  d["strides"] = nb::none();
  d["stream"] = nb::none();
  d["version"] = 3;
  return d;
}

// A "dltensor" capsule, which nanobind makes of an ndarray cast with no framework. It holds
// `owner` as long as the consumer's tensor lives. Not marked read-only, which torch refuses: a
// subscriber's mapping is read-only on the device already.
auto dlpack_of(const DeviceArray & a, nb::handle owner) -> nb::object
{
  const nb::ndarray<> arr(
    ptr_of(a.ptr), a.shape.size(), a.shape.data(), owner, nullptr, dl_of(a.dtype),
    nb::device::cuda::value, a.device);
  return nb::cast(arr);
}

// The stream a DLPack consumer names, which the channel's own fence does not cover; null when it
// names none. None and -1 ask for no ordering, and CUDA orders the legacy default stream (1) with
// the channel's blocking stream itself.
auto remember_stream(std::vector<flux::gpu::Stream> & streams, const nb::dict & kw)
  -> const flux::gpu::Stream *
{
  if (!kw.contains("stream") || kw["stream"].is_none()) {
    return nullptr;
  }
  const auto handle = nb::cast<std::intptr_t>(kw["stream"]);
  if (handle == -1 || handle == 0 || handle == 1) {
    return nullptr;
  }
  void * native = ptr_of(static_cast<std::uint64_t>(handle));
  for (const flux::gpu::Stream & s : streams) {
    if (s.native() == native) {
      return &s;
    }
  }
  return &streams.emplace_back(flux::gpu::Stream::from_native(native));
}

auto wait_all(const std::vector<flux::gpu::Stream> & streams) -> bool
{
  for (const flux::gpu::Stream & s : streams) {
    if (!s.wait()) {
      return false;
    }
  }
  return true;
}

// A frame's view and the streams its memory was handed to. It goes when its last holder does: the
// Frame's scope, or a tensor that outlived it. The release waits for those streams first; one that
// fails keeps the borrow, as a failed fence does.
struct FrameHold
{
  flux::Frame v;
  std::vector<flux::gpu::Stream> streams;
  // The channel defers releases: the consumer streams are ordered before the channel's on the
  // device instead, and the view's own release returns at once.
  bool deferred;
  // The channel stream's device.
  int device;

  FrameHold(const FrameHold &) = delete;
  auto operator=(const FrameHold &) -> FrameHold & = delete;
  FrameHold(FrameHold &&) = delete;
  auto operator=(FrameHold &&) -> FrameHold & = delete;
  FrameHold(flux::Frame && view, bool defer, int dev)
  : v(std::move(view)), deferred(defer), device(dev)
  {
  }
  ~FrameHold()
  {
    if (deferred && ordered()) {
      return;
    }
    if (wait_all(streams)) {
      return;
    }
    // NOLINTNEXTLINE(bugprone-unused-return-value)
    std::make_unique<flux::Frame>(std::move(v)).release();
  }
  // The release waits for the consumer's stream, and the consumer's stream for the copies the
  // take made: DLPack's producer orders both.
  void hand_to(const nb::kwargs & kw)
  {
    const flux::gpu::Stream * s = remember_stream(streams, kw);
    if (s != nullptr && !v.before(*s)) {
      throw flux::Error(
        flux::Status::Io,
        "flux: the device refused to order the consumer's stream after the frame");
    }
  }
  [[nodiscard]] auto ordered() const -> bool
  {
    for (const flux::gpu::Stream & s : streams) {
      if (!v.after(s)) {
        return false;
      }
    }
    return true;
  }
};

auto shape_of(const flux::FrameMeta & m) -> std::vector<std::size_t>
{
  return {m.shape, m.shape + m.ndim};
}

// A taken frame. On a channel that declared a stream (device >= 0) its device memory is handed
// out only inside a `with` block or a callback, and the release waits for the stream where the
// scope ends, unless the memory is still held: a DLPack tensor holds it until the tensor goes, and
// a CUDA array interface consumer, which holds the Frame itself, until the Frame goes. A host
// frame (device -1) hands out `array` at any time and holds its slot while it or an array lives.
class Frame
{
public:
  Frame(flux::Frame && v, int device, bool scoped, bool deferred)
  : meta_(v.meta()),
    stream_(addr_of(v.stream())),
    held_(std::make_shared<FrameHold>(std::move(v), deferred, device)),
    device_(device),
    scoped_(scoped)
  {
  }
  // held_ changes only under the GIL; the hold itself goes without it, after any thread copying
  // from it, which holds its own reference.
  ~Frame()
  {
    if (held_) {
      std::shared_ptr<FrameHold> h = std::move(held_);
      without_gil([&h] { h.reset(); });
    }
  }
  Frame(Frame &&) noexcept = default;
  auto operator=(Frame &&) noexcept -> Frame & = default;
  Frame(const Frame &) = delete;
  auto operator=(const Frame &) -> Frame & = delete;

  void enter()
  {
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    scoped_ = true;
  }

  void release()
  {
    scoped_ = false;
    if (!held_ || cai_out_) {
      return;
    }
    std::shared_ptr<FrameHold> h = std::move(held_);
    without_gil([&h] { h.reset(); });
  }

  auto cai() -> nb::dict
  {
    if (!on_device()) {
      throw nb::attribute_error("flux: a host frame has no __cuda_array_interface__");
    }
    nb::dict d = cuda_array_interface(array());
    cai_out_ = true;
    return d;
  }

  auto dlpack(const nb::kwargs & kw) -> nb::object
  {
    if (!on_device()) {
      // numpy's own rules for a read-only array: numpy 2 exports it to a consumer that asks for
      // DLPack 1.0 (max_version), which can mark it read-only; numpy 1 never does.
      return host_array().attr("__dlpack__")(**kw);
    }
    const DeviceArray a = array();
    held_->hand_to(kw);
    return dlpack_of(a, hold());
  }

  // Holds the frame as a DLPack tensor does.
  auto host() -> nb::object
  {
    const flux::Frame & v = host_view();
    const nb::object descr = descr_of(flux::DType::U8);
    return flux_py::numpy_view(v.data(), v.size(), flux_py::as_descr(descr), hold(), false);
  }

  // A tensor message's data on the device: its fields are read through the host mapping, and the
  // device address is where the frame's data field is on the device.
  auto tensor_dlpack(const flux_py::TensorAt & at, const nb::kwargs & kw) -> nb::object
  {
    const flux::Frame & v = host_view();
    const flux::wire::Reader r(v.data(), v.size(), v.heap(), v.gpu_heap());
    const flux_py::TensorFields f = flux_py::read_tensor(r, at);
    const auto host = r.span<std::uint8_t>(at[6]);
    const auto dev = r.device<std::uint8_t>(at[6]);
    if (dev.data() == nullptr) {
      throw flux::Error(
        flux::Status::Unsupported,
        "flux: this subscriber has no device address for the tensor's data (the publisher's "
        "arena was not registered with this GPU)");
    }
    held_->hand_to(kw);
    const auto addr = addr_of(dev.data() + (f.data - host.data()));
    return flux_py::tensor_dlpack(f, addr, hold(), nb::device::cuda::value, device_);
  }

  [[nodiscard]] auto dlpack_device() const -> nb::tuple
  {
    if (!on_device()) {
      return nb::make_tuple(nb::device::cpu::value, 0);
    }
    return nb::make_tuple(nb::device::cuda::value, device_);
  }

  // A host frame's payload in its dtype and shape, read-only, holding the slot.
  [[nodiscard]] auto host_array() const -> nb::object
  {
    if (on_device()) {
      throw flux_py::UsageError(
        "flux: a CUDA frame's payload is on the device; read it through __dlpack__, "
        "__cuda_array_interface__ or copy_to_host()");
    }
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    std::array<npy_intp, flux::kMaxDims> shape{};
    for (std::size_t i = 0; i < meta_.ndim; ++i) {
      shape.at(i) = static_cast<npy_intp>(meta_.shape[i]);
    }
    const nb::object descr = descr_of(static_cast<flux::DType>(meta_.dtype));
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast): numpy's signature; read-only
    void * data = const_cast<void *>(held_->v.data());
    return flux_py::numpy_view(
      data, meta_.ndim, shape.data(), flux_py::as_descr(descr), hold(), false);
  }

  // A new host array of the frame's dtype and shape, copied from wherever the payload is; a
  // device payload is copied on the frame's stream, which this waits for. No memory of the frame
  // is handed out, so it works outside a `with` block too.
  [[nodiscard]] auto copy_to_host() const -> nb::object
  {
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    std::vector<npy_intp> shape;
    for (const std::size_t d : shape_of(meta_)) {
      shape.push_back(static_cast<npy_intp>(d));
    }
    const nb::object descr = descr_of(static_cast<flux::DType>(meta_.dtype));
    Py_INCREF(descr.ptr());  // PyArray_NewFromDescr steals it
    nb::object a = nb::steal(PyArray_NewFromDescr(
      &PyArray_Type, flux_py::as_descr(descr), static_cast<int>(shape.size()), shape.data(),
      nullptr, nullptr, 0, nullptr));
    if (!a.is_valid()) {
      throw nb::python_error();
    }
    void * dst = PyArray_DATA(flux_py::as_array(a));
    const auto n = static_cast<std::size_t>(meta_.nbytes);
    const std::shared_ptr<FrameHold> h = held_;
    if (!without_gil([&] { return h->v.copy_to(0, dst, n); })) {
      throw flux::Error(flux::Status::Io, "flux: the frame's copy to the host failed");
    }
    return a;
  }

  // Frame::copy_to(at, dst, n) into a writable host buffer, n its size: false past the frame or
  // when the copy failed. As copy_to_host(), it needs no `with` block.
  [[nodiscard]] auto copy_to(nb::ndarray<nb::c_contig, nb::device::cpu> dst, std::size_t at) const
    -> bool
  {
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    const std::shared_ptr<FrameHold> h = held_;
    return without_gil([&] { return h->v.copy_to(at, dst.data(), dst.nbytes()); });
  }

  // Host memory whatever the payload is, so readable outside a `with` block too.
  [[nodiscard]] auto aux() const -> nb::object
  {
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    const auto a = held_->v.aux();
    const nb::object descr = descr_of(flux::DType::U8);
    return flux_py::numpy_view(a.data(), a.size(), flux_py::as_descr(descr), hold(), false);
  }

  // Addresses alone hold nothing, so a CUDA frame's are given as its arrays are, in its scope.
  [[nodiscard]] auto memory() const -> flux::Memory
  {
    in_scope();
    return held_->v.memory();
  }

  [[nodiscard]] auto valid() const noexcept -> bool { return held_ && held_->v.valid(); }
  [[nodiscard]] auto stamp_ns() const noexcept -> std::optional<std::uint64_t>
  {
    return held_ ? held_->v.stamp_ns() : std::nullopt;
  }
  // 0 once released, as an empty flux::Frame's.
  [[nodiscard]] auto ticket() const noexcept -> std::uint64_t
  {
    return held_ ? held_->v.ticket() : 0;
  }
  [[nodiscard]] auto publish_ns() const noexcept -> std::uint64_t
  {
    return held_ ? held_->v.publish_ns() : 0;
  }
  [[nodiscard]] auto shape() const -> nb::tuple
  {
    nb::list l;
    for (const std::size_t s : shape_of(meta_)) {
      l.append(s);
    }
    return nb::tuple(l);
  }
  [[nodiscard]] auto dtype() const -> nb::object
  {
    return descr_of(static_cast<flux::DType>(meta_.dtype));
  }
  [[nodiscard]] auto nbytes() const noexcept -> std::uint64_t { return meta_.nbytes; }
  [[nodiscard]] auto stream() const noexcept -> std::uintptr_t { return stream_; }
  [[nodiscard]] auto on_device() const noexcept -> bool { return device_ >= 0; }

private:
  [[nodiscard]] auto hold() const -> nb::capsule
  {
    return nb::capsule(new std::shared_ptr<FrameHold>(held_), kFrameCapsule, [](void * p) noexcept {
      auto * hold = static_cast<std::shared_ptr<FrameHold> *>(p);
      // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
      without_gil([hold] { delete hold; });
    });
  }

  // The host mapping a generated View reads a frame's fields through, which a route without one
  // (DeviceHandle) cannot give.
  [[nodiscard]] auto host_view() const -> const flux::Frame &
  {
    in_scope();
    if (held_->v.data() == nullptr) {
      throw flux::Error(
        flux::Status::Unsupported,
        "flux: this GPU route has no host mapping to read a frame's fields through");
    }
    return held_->v;
  }

  void in_scope() const
  {
    if (!valid()) {
      throw flux_py::UsageError("flux: the frame is already released");
    }
    if (!scoped_ && on_device()) {
      throw flux_py::UsageError(
        "flux: a CUDA frame's memory is handed out only inside `with frame:` or a "
        "callback, since its release waits for the stream");
    }
  }

  [[nodiscard]] auto array() const -> DeviceArray
  {
    in_scope();
    return {
      addr_of(held_->v.device_ptr()), static_cast<flux::DType>(meta_.dtype), shape_of(meta_),
      device_, true};
  }

  flux::FrameMeta meta_;
  std::uintptr_t stream_;
  std::shared_ptr<FrameHold> held_;
  int device_;
  bool scoped_;
  bool cai_out_ = false;
};

auto frame_or_none(flux::Frame && v, int device, bool deferred) -> nb::object
{
  if (!v) {
    return nb::none();
  }
  return nb::cast(Frame(std::move(v), device, false, deferred));
}

// The aux bytes of a taken Frame, or of an array one handed out: read-only uint8, holding it.
auto aux_of(nb::handle taken) -> nb::object
{
  if (nb::isinstance<Frame>(taken)) {
    return nb::inst_ptr<Frame>(taken)->aux();
  }
  int device = -1;
  const flux::Frame * v = flux_py::frame_of(taken, &device);
  if (v == nullptr) {
    throw nb::type_error("flux: aux() takes a frame that a subscription's take returned");
  }
  const auto a = v->aux();
  const nb::object descr = descr_of(flux::DType::U8);
  return flux_py::numpy_view(a.data(), a.size(), flux_py::as_descr(descr), taken, false);
}

}  // namespace

namespace
{

// A field's device memory, from a generated View's `<field>__device` or a Builder's
// `alloc_device__<field>`: both GPU protocols over it, holding `owner` (the reader, which holds the
// frame, or the writer) while a consumer's tensor lives.
class DeviceSpan
{
public:
  DeviceSpan(
    const DeviceArray & a, nb::handle owner, std::shared_ptr<FrameHold> frame, nb::handle loan)
  : a_(a), owner_(nb::borrow(owner)), frame_(std::move(frame)), loan_(nb::borrow(loan))
  {
  }

  [[nodiscard]] auto cai() const -> nb::dict { return cuda_array_interface(a_); }
  // A take result's field is handed out as the frame is: ordered both ways with the consumer.
  [[nodiscard]] auto dlpack(const nb::kwargs & kw) const -> nb::object
  {
    if (frame_) {
      frame_->hand_to(kw);
    } else if (loan_.is_valid() && !loan_.is_none()) {
      loan_.attr("_write_on")(kw);  // a Builder's field: the commit waits for that stream
    }
    return dlpack_of(a_, owner_);
  }
  [[nodiscard]] auto dlpack_device() const -> nb::tuple
  {
    return nb::make_tuple(nb::device::cuda::value, a_.device);
  }
  [[nodiscard]] auto size() const noexcept -> std::size_t { return a_.shape[0]; }
  [[nodiscard]] auto nbytes() const noexcept -> std::size_t
  {
    return a_.shape[0] * flux::dtype_size(a_.dtype);
  }
  [[nodiscard]] auto dtype() const -> nb::object { return descr_of(a_.dtype); }

private:
  DeviceArray a_;
  nb::object owner_;
  std::shared_ptr<FrameHold> frame_;
  nb::object loan_;
};

}  // namespace

namespace
{

// The frame a take result's array holds, null for other bytes.
auto hold_of(nb::handle buf) -> const std::shared_ptr<FrameHold> *
{
  PyObject * base = PyArray_Check(buf.ptr()) != 0 ? PyArray_BASE(flux_py::as_array(buf)) : nullptr;
  if (base != nullptr && PyCapsule_IsValid(base, kFrameCapsule) != 0) {
    return static_cast<const std::shared_ptr<FrameHold> *>(
      PyCapsule_GetPointer(base, kFrameCapsule));
  }
  return nullptr;
}

}  // namespace

auto flux_py::device_span(
  nb::handle owner, nb::handle frame, const void * p, std::size_t n, nb::handle dtype, int device,
  bool readonly, nb::handle loan) -> nb::object
{
  const std::shared_ptr<FrameHold> * h = frame.is_valid() ? hold_of(frame) : nullptr;
  return nb::cast(DeviceSpan(
    {addr_of(p), dtype_named(dtype), {n}, device, readonly}, owner, h != nullptr ? *h : nullptr,
    loan));
}

auto flux_py::frame_of(nb::handle buf, int * device) -> const flux::Frame *
{
  if (const std::shared_ptr<FrameHold> * h = hold_of(buf)) {
    *device = (*h)->device;
    return &(*h)->v;
  }
  return nullptr;
}

namespace
{

// Writable numpy views of a loaned slot. commit and abort make the arrays `array` handed out
// read-only; a slice or memoryview taken from one before then can still write to the slot.
class Loan
{
public:
  Loan(flux::Loan && w, flux::DType dtype, const std::vector<std::size_t> & shape, int device)
  : w_(std::move(w)),
    dtype_(dtype),
    shape_(shape.begin(), shape.end()),
    loaned_(shape.size() == 1 ? shape[0] : 0),
    device_(device)
  {
  }
  // A loan dropped unfinished is aborted only once its tensors' writes are done.
  ~Loan() { end(); }
  Loan(Loan &&) noexcept = default;
  auto operator=(Loan &&) noexcept -> Loan & = default;
  Loan(const Loan &) = delete;
  auto operator=(const Loan &) -> Loan & = delete;

  auto array(nb::handle self) -> nb::object
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    if (w_.data() == nullptr) {
      throw flux_py::UsageError(
        "flux: the loan's payload is device memory; write it through __cuda_array_interface__ "
        "or __dlpack__");
    }
    const nb::object descr = descr_of(dtype_);
    nb::object a = flux_py::numpy_view(
      w_.data(), static_cast<int>(shape_.size()), shape_.data(), flux_py::as_descr(descr), self,
      true);
    issued_.emplace_back(a);
    return a;
  }

  // The slot's whole aux region, sealed with the arrays at commit.
  auto aux(nb::handle self) -> nb::object
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    const auto a = w_.aux();
    const nb::object descr = descr_of(flux::DType::U8);
    nb::object o = flux_py::numpy_view(a.data(), a.size(), flux_py::as_descr(descr), self, true);
    issued_.emplace_back(o);
    return o;
  }
  [[nodiscard]] auto aux_len() const noexcept -> std::size_t { return aux_len_; }
  // An image slot's row pitch, 0 outside one.
  [[nodiscard]] auto image_pitch() const noexcept -> std::uint32_t
  {
    const auto l = w_.image_layout();
    return l ? l->pitch[0] : 0;
  }
  // Past the aux region, the commit is TOO_LARGE.
  void set_aux_len(std::size_t n)
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    w_.set_aux_len(n);
    aux_len_ = n;
  }

  // src's bytes at byte `at` of the payload: a plain copy into host memory, or a copy on the
  // loan's stream into device memory, which the commit waits for. src is held until the commit or
  // abort, in case it is page-locked. False past the capacity, or when the copy was not queued.
  auto copy_from(nb::handle src, std::size_t at) -> bool
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    const auto a = nb::cast<nb::ndarray<nb::ro, nb::c_contig, nb::device::cpu>>(src);
    const bool ok = busy([&] { return w_.copy_from(at, a.data(), a.nbytes()); });
    if (ok) {
      sources_.emplace_back(nb::borrow(src));
    }
    return ok;
  }

  // A one-dimensional loan's length set to nbytes, up to the length it was loaned with: the arrays
  // and device views handed out from now on, and commit(), cover that many. Those handed out
  // before keep their length.
  void resize(std::size_t nbytes)
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    const std::size_t item = flux::dtype_size(dtype_);
    if (shape_.size() != 1 || nbytes % item != 0 || nbytes / item > loaned_) {
      throw flux_py::ArgumentError(("flux: resize(" + std::to_string(nbytes) +
                                    ") needs a 1-D loan of at least that many bytes, whole items")
                                     .c_str());
    }
    shape_[0] = static_cast<npy_intp>(nbytes / item);
    resized_ = true;
  }

  // A refused commit ends the loan too, as in C++: commit(nbytes) on a loan that is not 1-D, or
  // with nbytes past it or not a whole number of items, is TOO_LARGE.
  auto commit(std::optional<std::size_t> nbytes) -> flux::Published
  {
    if (!nbytes && resized_) {
      nbytes = static_cast<std::size_t>(shape_[0]) * flux::dtype_size(dtype_);
    }
    const std::optional<flux::Published> p = busy([&]() -> std::optional<flux::Published> {
      if (!writers_done()) {
        return std::nullopt;
      }
      return nbytes ? w_.commit(*nbytes) : w_.commit();
    });
    if (!p) {
      return flux::Published::FenceFailed;
    }
    seal();
    return *p;
  }

  // After a commit, w_ keeps the mapping that sealed arrays still read; only the Loan's end
  // lets go of it.
  void abort()
  {
    idle();
    end();
    seal();
  }

  [[nodiscard]] auto memory() const -> flux::Memory
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    return w_.memory();
  }

  [[nodiscard]] auto valid() const noexcept -> bool { return !busy_ && w_.valid(); }
  auto capacity() noexcept -> std::size_t { return w_.capacity(); }

  // The loan's arena handle for a wire Writer, None without an arena.
  [[nodiscard]] auto heap() const -> nb::object
  {
    idle();
    const flux::wire::Heap h = w_.heap();
    if (h.channel == nullptr) {
      return nb::none();
    }
    return nb::make_tuple(
      reinterpret_cast<std::uintptr_t>(h.base), h.size,     // NOLINT(*-reinterpret-cast)
      reinterpret_cast<std::uintptr_t>(h.channel), h.slot,  // NOLINT(*-reinterpret-cast)
      h.alloc_device != nullptr ? device_ : -1);
  }

  auto cai() -> nb::dict { return cuda_array_interface(device_array()); }
  // The DLPack arguments a Builder's device field was handed out with: its stream is waited for
  // before the commit, as one this Loan's own tensors were handed to.
  void write_on(const nb::dict & kw)
  {
    idle();
    (void)remember_stream(writers_, kw);
  }
  auto dlpack(nb::handle self, const nb::kwargs & kw) -> nb::object
  {
    const DeviceArray a = device_array();
    (void)remember_stream(writers_, kw);
    return dlpack_of(a, self);
  }
  [[nodiscard]] auto dlpack_device() const -> nb::tuple
  {
    return nb::make_tuple(nb::device::cuda::value, device_);
  }
  [[nodiscard]] auto stream() const noexcept -> std::uintptr_t { return addr_of(w_.stream()); }

private:
  // One thread at a time: a call that lets go of the GIL marks the loan busy, and another thread's
  // call meanwhile is refused instead of reaching the loan while that one does.
  void idle() const
  {
    if (busy_) {
      throw flux_py::UsageError("flux: the loan is in use by another thread");
    }
  }
  template <class F>
  auto busy(F f) -> decltype(f())
  {
    idle();
    busy_ = true;
    auto r = without_gil(f);
    busy_ = false;
    return r;
  }

  // Not refused when busy: abort checked, and a dropped Loan has no caller left.
  void end()
  {
    busy_ = true;
    without_gil([this] {
      if (w_.valid() && writers_done()) {
        w_.abort();
      }
    });
    busy_ = false;
  }

  // The streams the loan's tensors were handed to, waited for before the slot is published or
  // given back. One that fails keeps the claim, as a failed commit fence does.
  auto writers_done() -> bool
  {
    if (wait_all(writers_)) {
      return true;
    }
    // NOLINTNEXTLINE(bugprone-unused-return-value)
    std::make_unique<flux::Loan>(std::move(w_)).release();
    return false;
  }

  auto device_array() -> DeviceArray
  {
    idle();
    if (!w_) {
      throw flux_py::UsageError("flux: the loan is already committed or aborted");
    }
    if (w_.device_ptr() == nullptr) {
      throw flux_py::UsageError(
        "flux: the publisher declared no device; write the loan through .array");
    }
    return {
      addr_of(w_.device_ptr()), dtype_, std::vector<std::size_t>(shape_.begin(), shape_.end()),
      device_, false};
  }

  void seal()
  {
    sources_.clear();
    for (const nb::weakref & ref : issued_) {
      const nb::object a = ref();
      if (!a.is_none()) {
        PyArray_CLEARFLAGS(flux_py::as_array(a), NPY_ARRAY_WRITEABLE);
      }
    }
    issued_.clear();
  }

  flux::Loan w_;
  bool busy_ = false;
  flux::DType dtype_;
  std::vector<npy_intp> shape_;
  std::size_t loaned_;  // a 1-D loan's items as loaned, the most resize() takes
  bool resized_ = false;
  int device_;
  std::vector<nb::weakref> issued_;
  std::vector<flux::gpu::Stream> writers_;
  std::vector<nb::object> sources_;
  std::size_t aux_len_ = 0;
};

auto config(
  bool slot, std::uint32_t slot_size, std::uint32_t slot_count, std::uint32_t max_slot_size,
  std::uint32_t max_slot_count, std::uint32_t max_subscribers, std::uint32_t aux_size,
  bool on_subscriber, std::int32_t image_slots, std::uint32_t image_encoding,
  std::uint32_t image_width, std::uint32_t image_height,
  std::int32_t growth) -> flux_publisher_config
{
  flux_publisher_config c = flux_publisher_config_default();
  c.alloc = slot ? FLUX_ALLOC_SLOT : FLUX_ALLOC_ARENA;
  c.slot_size = slot_size;
  c.slot_count = slot_count;
  c.max_slot_size = max_slot_size;
  c.max_slot_count = max_slot_count;
  c.max_subscribers = max_subscribers;
  c.aux_size = aux_size;
  c.alloc_on_subscriber = on_subscriber;
  c.image_slots = image_slots;
  c.image_encoding = image_encoding;
  c.image_width = image_width;
  c.image_height = image_height;
  c.growth = growth;
  return c;
}

// As the C++ options: a declared stream takes precedence over the device.
auto declared_stream(const flux::gpu::Stream * stream, bool cuda) -> flux::gpu::Stream
{
  return stream != nullptr ? *stream
                           : flux::gpu::stream_for(cuda ? flux::Device::Cuda : flux::Device::Cpu);
}

class Publisher
{
public:
  Publisher(
    const std::string & signpost, const std::string & topic, const std::string & label,
    std::uint64_t fingerprint, std::uint32_t slot_size, std::uint32_t slot_count,
    flux::MemoryPolicy mem, std::uint32_t max_subscribers, bool cuda, std::uint32_t aux_size,
    bool slot, std::uint32_t max_slot_size, std::uint32_t max_slot_count, bool on_subscriber,
    std::int32_t image_slots, std::uint32_t image_encoding, std::uint32_t image_width,
    std::uint32_t image_height, std::int32_t growth, const flux::gpu::Stream * stream)
  : stream_(declared_stream(stream, cuda)),
    ch_(flux::detail::Channel::create_config(
      signpost,
      config(
        slot, slot_size, slot_count, max_slot_size, max_slot_count, max_subscribers, aux_size,
        on_subscriber, image_slots, image_encoding, image_width, image_height, growth),
      fingerprint, mem, stream_)),
    announced_(signpost, topic, label, true)
  {
    flux_trace_endpoint_init(
      this, label.c_str(), topic.c_str(), signpost.c_str(), fingerprint, FLUX_TRACE_ROLE_PUBLISHER,
      FLUX_TRACE_LANG_PYTHON);
  }

  // More than kMaxDims dimensions is the channel's TOO_LARGE, as in C++.
  auto publish(nb::ndarray<nb::ro, nb::c_contig, nb::device::cpu> a) -> flux::Published
  {
    const flux::DType dtype = dtype_of(a.dtype());
    std::vector<std::uint64_t> shape(a.ndim());
    for (std::size_t i = 0; i < a.ndim(); ++i) {
      shape[i] = a.shape(i);
    }
    const Unlocked unlocked;
    return ch_.publish(a.data(), dtype, shape.data(), a.ndim());
  }

  // None while every slot is borrowed. Without a shape the loan is the whole slot.
  auto loan(std::optional<std::vector<std::size_t>> shape, nb::handle dtype) -> std::optional<Loan>
  {
    const flux::DType d = dtype_named(dtype);
    std::vector<std::size_t> dims =
      shape ? *shape : std::vector<std::size_t>{ch_.slot_size() / flux::dtype_size(d)};
    if (dims.size() > flux::kMaxDims) {
      throw flux_py::ArgumentError("flux: more than 8 dimensions");
    }
    // The numpy view spans the shape, so a shape past the slot would write into the next one.
    std::uint64_t nbytes = flux::dtype_size(d);
    for (const std::size_t s : dims) {
      if (s != 0 && nbytes > UINT64_MAX / s) {
        throw flux_py::ArgumentError("flux: loan shape overflows");
      }
      nbytes *= s;
    }
    if (nbytes > ch_.slot_size()) {
      throw flux_py::ArgumentError(("flux: a loan of " + std::to_string(nbytes) +
                                    " bytes exceeds slot_size " + std::to_string(ch_.slot_size()))
                                     .c_str());
    }
    const std::vector<std::uint64_t> wide(dims.begin(), dims.end());
    flux::Loan w = ch_.loan(wide.data(), wide.size(), d);
    if (!w) {
      return std::nullopt;
    }
    return Loan(std::move(w), d, dims, stream_.device());
  }

  [[nodiscard]] auto dropped() const noexcept -> std::uint64_t { return ch_.dropped(); }
  [[nodiscard]] auto subscriber_count() const noexcept -> std::uint32_t
  {
    return ch_.subscriber_count();
  }
  [[nodiscard]] auto slot_size() const noexcept -> std::uint32_t { return ch_.slot_size(); }
  auto channel() noexcept -> flux::detail::Channel & { return ch_; }
  [[nodiscard]] auto stream() const noexcept -> const flux::gpu::Stream & { return stream_; }

private:
  flux::gpu::Stream stream_;
  flux::detail::Channel ch_;
  flux::detail::Announcement announced_;
};

class Subscription
{
public:
  Subscription(
    const std::string & signpost, const std::string & topic, const std::string & label,
    std::uint64_t fingerprint, const flux::QoS & qos, flux::MemoryPolicy mem, bool cuda,
    const flux::gpu::Stream * stream)
  : sub_(signpost, fingerprint, qos, mem, declared_stream(stream, cuda)),
    announced_(signpost, topic, label, false)
  {
    flux_trace_endpoint_init(
      this, label.c_str(), topic.c_str(), signpost.c_str(), fingerprint,
      FLUX_TRACE_ROLE_SUBSCRIPTION, FLUX_TRACE_LANG_PYTHON);
    sub_.attach();
  }

  auto take() -> nb::object { return wrap(sub_.take()); }

  // Ctrl-C, and `running` once it returns False, end the wait between its slices.
  auto take_blocking(std::int64_t timeout_ns, const nb::object & running) -> nb::object
  {
    // With the GIL. An error is left set, to be raised once the wait is over.
    const auto stop = [&] {
      try {
        if (PyErr_CheckSignals() != 0) {
          return true;
        }
        return !running.is_none() && PyObject_IsTrue(running().ptr()) != 1;
      } catch (nb::python_error & e) {
        e.restore();
        return true;
      }
    };
    flux::Frame v;
    if (!stop()) {
      Unlocked unlocked;
      v = sub_.take_blocking(timeout_ns, [&] { return unlocked.with_gil(stop); });
    }
    if (PyErr_Occurred() != nullptr) {
      throw nb::python_error();
    }
    return wrap(std::move(v));
  }

  // A Frame of the stream's device on a channel that declared one, else a host Frame.
  auto wrap(flux::Frame && v) -> nb::object
  {
    const flux::gpu::Stream & s = sub_.stream();
    const bool deferred = sub_.release_mode() == flux::gpu::ReleaseMode::Deferred;
    return frame_or_none(std::move(v), s.declared() ? s.device() : -1, deferred);
  }

  auto core() noexcept -> flux::detail::Subscriber & { return sub_; }

private:
  flux::detail::Subscriber sub_;
  flux::detail::Announcement announced_;
};

// Publisher(mirror_to_ros=True)'s relay, by the rules flux_bridge and the C++ mirror run
// (detail::RelayLife, detail::RosRelay). Python's are the thread, the graph it reads, and the
// rclpy publisher, which is called under the GIL.
class RosMirror
{
public:
  // A policy left None follows the topic's ROS 2 subscribers.
  RosMirror(
    Publisher & publisher, const std::string & signpost, std::uint64_t fingerprint,
    std::optional<bool> reliable, std::optional<bool> transient_local, std::uint32_t depth)
  : life_(flux::detail::RelayPolicy{reliable, transient_local, depth}),
    relay_(
      flux::detail::relay_type(schemas_, publisher.channel(), fingerprint),
      [signpost, fingerprint](const flux::QoS & q) {
        return std::make_unique<flux::detail::Subscriber>(
          signpost, fingerprint, q, flux::MemoryPolicy{});
      })
  {
  }

  // One look at the ROS graph: (reliable, transient_local) asked by each subscription of the
  // topic. True when the rclpy publisher must be made again, with reliable, transient_local and
  // depth.
  auto look(const std::vector<std::pair<bool, bool>> & requests) -> bool
  {
    std::optional<flux::detail::RosRequest> request;
    for (const auto & [reliable, transient_local] : requests) {
      (request ? *request : request.emplace()).add(reliable, transient_local);
    }
    const flux::detail::RelayLife::Step step = life_.look(request);
    {
      const Unlocked unlocked;
      relay_.follow(step, life_.qos());
    }
    return step.remake;
  }

  // The CDR bytes of the next frame, or None after `timeout_ns` or while detached.
  auto next(std::int64_t timeout_ns) -> nb::object
  {
    std::size_t n = 0;
    {
      const Unlocked unlocked;
      n = relay_.next(
        timeout_ns, [] { return false; },
        [this](std::size_t size) {
          out_.resize(size);
          return out_.data();
        });
    }
    if (n == 0) {
      return nb::none();
    }
    return nb::bytes(out_.data(), n);
  }

  [[nodiscard]] auto ros_type() const -> std::string { return relay_.ros_type(); }
  [[nodiscard]] auto attached() const noexcept -> bool { return relay_.attached(); }
  [[nodiscard]] auto reliable() const noexcept -> bool { return life_.qos().reliable; }
  [[nodiscard]] auto transient_local() const noexcept -> bool
  {
    return life_.qos().transient_local;
  }
  [[nodiscard]] auto depth() const noexcept -> std::size_t { return life_.qos().depth; }

private:
  flux::Schemas schemas_;
  flux::detail::RelayLife life_;
  flux::detail::RosRelay<flux::detail::Subscriber> relay_;
  std::vector<std::uint8_t> out_;
};

// The thread state of the serve() on this thread while it runs without the GIL. Its callbacks
// take the GIL back with it: PyGILState_Ensure would look the thread up again, through state a
// daemon thread finds freed once Python has finalized, where take_gil_back parks it.
auto released() -> PyThreadState *&
{
  thread_local PyThreadState * ts = nullptr;
  return ts;
}

class Released
{
public:
  Released() noexcept : outer_(released()) { released() = PyEval_SaveThread(); }
  ~Released()
  {
    take_gil_back(released());
    released() = outer_;
  }
  Released(const Released &) = delete;
  auto operator=(const Released &) -> Released & = delete;
  Released(Released &&) = delete;
  auto operator=(Released &&) -> Released & = delete;

private:
  PyThreadState * outer_;
};

// The GIL for a callback under serve(). Under dispatch() the caller holds it already.
class Held
{
public:
  Held() noexcept : ts_(std::exchange(released(), nullptr))
  {
    if (ts_ != nullptr) {
      take_gil_back(ts_);
    }
  }
  ~Held()
  {
    if (ts_ == nullptr) {
      return;
    }
    PyEval_SaveThread();
    released() = ts_;
  }
  Held(const Held &) = delete;
  auto operator=(const Held &) -> Held & = delete;
  Held(Held &&) = delete;
  auto operator=(Held &&) -> Held & = delete;

private:
  PyThreadState * ts_;
};

// A source of the Python executor, whose references the garbage collector walks.
class PySource : public flux::detail::Source
{
public:
  virtual auto traverse(visitproc visit, void * arg) const -> int = 0;
};

auto report_refusal(flux::detail::Subscriber & core, const nb::object & sub) -> void
{
  const std::string * why = core.new_refusal();
  if (why == nullptr) {
    return;
  }
  const Held held;
  sub.attr("_left_out")(*why);
}

// run() of a hook (flux::CallbackHook): runs the callback once, on the hook's thread, while the
// hook runs.
class HookRun
{
public:
  explicit HookRun(const std::function<void()> * run) noexcept
  : run_(run), thread_(std::this_thread::get_id())
  {
  }
  void operator()()
  {
    if (run_ == nullptr || thread_ != std::this_thread::get_id()) {
      throw flux_py::UsageError("flux: run() is called on the hook's thread while its hook runs");
    }
    if (ran_) {
      throw flux_py::UsageError("flux: a callback hook called run() twice");
    }
    ran_ = true;
    (*run_)();
  }
  void close() noexcept { run_ = nullptr; }

private:
  const std::function<void()> * run_;
  std::thread::id thread_;
  bool ran_ = false;
};

// Calls `callback`, or with a hook set (valid) hook(frames, latest, run) as flux::CallbackHook
// says.
template <class F>
void call_hooked(const nb::object & hook, const nb::list & frames, std::size_t latest, F & callback)
{
  const std::function<void()> run = [&callback] { callback(); };
  const nb::object r = nb::cast(HookRun(&run));
  HookRun & h = nb::cast<HookRun &>(r);
  try {
    hook(frames, latest, r);
  } catch (...) {
    h.close();
    throw;
  }
  h.close();
}

auto callback_frame(flux::Frame && v, const flux::detail::Subscriber & core) -> nb::object
{
  const flux::gpu::Stream & s = core.stream();
  const bool deferred = core.release_mode() == flux::gpu::ReleaseMode::Deferred;
  return nb::cast(Frame(std::move(v), s.declared() ? s.device() : -1, true, deferred));
}

class Source final : public PySource
{
public:
  // `hook` is the executor's, which outlives this.
  Source(nb::object sub, nb::callable cb, const nb::object & hook)
  : sub_(std::move(sub)),
    endpoint_(&nb::cast<Subscription &>(sub_)),
    core_(&nb::cast<Subscription &>(sub_).core()),
    cb_(std::move(cb)),
    hook_(&hook)
  {
  }

  auto attach() -> bool override
  {
    const bool attached = core_->attach_for_executor();
    report_refusal();
    return attached;
  }
  auto deliver_one(const flux::CallbackHook &) -> bool override
  {
    flux::Frame v = core_->take_for_executor();
    report_refusal();
    if (!v) {
      return false;
    }
    const Held held;
    const void * channel = v.trace_channel();
    const std::uint64_t ticket = v.ticket();
    const nb::object frame = callback_frame(std::move(v), *core_);
    flux_trace_py_ready(channel, ticket);
    if (!core_->stream().declared()) {
      // A host frame holds its slot while it is referenced, as a numpy array would.
      call(frame);
      return true;
    }
    // The callback is a device frame's scope, as a `with` block is for take().
    try {
      call(frame);
    } catch (...) {
      nb::cast<Frame &>(frame).release();
      throw;
    }
    nb::cast<Frame &>(frame).release();
    return true;
  }
  [[nodiscard]] auto channel() const -> const flux::detail::Channel * override
  {
    return core_->channel();
  }
  [[nodiscard]] auto watch() const -> const flux::detail::Watch * override
  {
    return core_->watch();
  }
  [[nodiscard]] auto endpoint() const -> const void * override { return endpoint_; }

  auto traverse(visitproc visit, void * arg) const -> int override
  {
    Py_VISIT(sub_.ptr());
    Py_VISIT(cb_.ptr());
    return 0;
  }

private:
  void report_refusal() { ::report_refusal(*core_, sub_); }

  void call(const nb::object & frame)
  {
    if (!hook_->is_valid()) {
      cb_(frame);
      return;
    }
    nb::list frames;
    frames.append(frame);
    auto callback = [this, &frame] { cb_(frame); };
    call_hooked(*hook_, frames, 0, callback);
  }

  nb::object sub_;
  const void * endpoint_;
  flux::detail::Subscriber * core_;
  nb::callable cb_;
  const nb::object * hook_;
};

// What flux.Join.stats() reads; it keeps no Python object, so it holds no cycle the GC cannot see.
struct JoinCounts
{
  std::shared_ptr<const flux_join> join;
};

// flux.Join's inputs: the callback runs with one frame of each once every input has one
// (flux::Join). Its inputs are sources of one executor, so of one thread.
class JoinState
{
public:
  // The first `consumed` of `subs` are consumed, the rest are latest inputs. A `key` that is not
  // None makes it a join by key (flux::JoinOptions). `hook` is the executor's, which outlives this.
  JoinState(
    std::vector<nb::object> subs, std::size_t consumed, nb::callable cb, nb::object key,
    std::int64_t tolerance_ns, std::int64_t timeout_ns, const nb::object & hook)
  : subs_(std::move(subs)),
    frames_(consumed, subs_.size() - consumed),
    kept_(subs_.size()),
    traced_(subs_.size()),
    cb_(std::move(cb)),
    key_(std::move(key)),
    sets_(
      consumed, subs_.size() - consumed, by_key(), std::chrono::nanoseconds(tolerance_ns),
      std::chrono::nanoseconds(timeout_ns)),
    hook_(&hook)
  {
    for (const nb::object & s : subs_) {
      cores_.push_back(&nb::cast<Subscription &>(s).core());
    }
  }

  [[nodiscard]] auto size() const noexcept -> std::size_t { return cores_.size(); }
  [[nodiscard]] auto core(std::size_t i) const noexcept -> flux::detail::Subscriber &
  {
    return *cores_[i];
  }
  [[nodiscard]] auto sub(std::size_t i) const noexcept -> const nb::object & { return subs_[i]; }

  [[nodiscard]] auto by_key() const noexcept -> bool { return !key_.is_none(); }
  [[nodiscard]] auto due() const noexcept -> std::int64_t { return sets_.due(); }
  [[nodiscard]] auto counts() const noexcept -> JoinCounts { return JoinCounts{sets_.handle()}; }

  auto run() -> bool
  {
    if (by_key()) {
      return run_set();
    }
    if (!frames_.fill([this](std::size_t i) { return take(i); })) {
      return false;
    }
    sets_.ran();
    const Held held;
    nb::list args;
    for (std::size_t i = 0; i < cores_.size(); ++i) {
      flux::Frame & f = frames_.frames()[i];
      if (f) {
        traced_[i] = {f.trace_channel(), f.ticket()};
      }
      if (!frames_.latest(i)) {
        args.append(callback_frame(std::move(f), *cores_[i]));
        continue;
      }
      // A latest input's Frame object is handed to every run until a newer frame comes.
      if (f) {
        kept_[i] = callback_frame(std::move(f), *cores_[i]);
        frames_.kept(i);
      }
      args.append(kept_[i]);
    }
    frames_.clear();
    call(args);
    return true;
  }

  auto traverse(visitproc visit, void * arg) const -> int
  {
    for (const nb::object & s : subs_) {
      Py_VISIT(s.ptr());
    }
    Py_VISIT(cb_.ptr());
    Py_VISIT(key_.ptr());
    return 0;
  }

private:
  auto take(std::size_t i) -> flux::Frame
  {
    flux::Frame f = cores_[i]->take_for_executor();
    report_refusal(*cores_[i], subs_[i]);
    return f;
  }

  auto run_set() -> bool
  {
    sets_.fill([this](std::size_t i) {
      flux::Frame f = take(i);
      if (!f) {
        return false;
      }
      const std::uint64_t publish_ns = f.publish_ns();
      const Traced traced{f.trace_channel(), f.ticket()};
      const Held held;
      nb::object frame = callback_frame(std::move(f), *cores_[i]);
      const std::optional<std::uint64_t> key = key_of(frame);
      if (!key) {
        sets_.no_key();
      } else if (sets_.offer(i, *key, publish_ns)) {
        kept_[i] = std::move(frame);
        traced_[i] = traced;
      }
      return true;
    });
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const bool ready = sets_.ready(
      static_cast<std::uint64_t>(std::chrono::nanoseconds(now).count()),
      [this](std::size_t i, bool probe) { return cores_[i]->publisher_up(probe); });
    if (!ready) {
      return false;
    }
    const Held held;
    nb::list args;
    for (std::size_t i = 0; i < cores_.size(); ++i) {
      args.append(sets_.in_set(i) ? std::exchange(kept_[i], nb::object()) : nb::none());
    }
    // Before the callback: one that raises used its frames too.
    sets_.ran();
    call(args);
    return true;
  }

  [[nodiscard]] auto key_of(const nb::object & frame) const -> std::optional<std::uint64_t>
  {
    const nb::object got = key_(frame);
    std::uint64_t key = 0;
    if (got.is_none()) {
      return std::nullopt;
    }
    if (!nb::try_cast(got, key)) {
      throw nb::type_error("flux: a join's key returns an int from 0 to 2**64 - 1, or None");
    }
    return key;
  }

  // The callback is a device frame's scope, as for a single subscription; a latest input's frame
  // stays held for the next runs.
  void call(const nb::list & given)
  {
    // The callback may change the list it is given.
    const nb::tuple args(given);
    const auto release = [&] {
      for (std::size_t i = 0; i < cores_.size(); ++i) {
        if (!frames_.latest(i) && cores_[i]->stream().declared() && !args[i].is_none()) {
          nb::cast<Frame &>(args[i]).release();
        }
      }
    };
    for (std::size_t i = 0; i < cores_.size(); ++i) {
      if (!args[i].is_none()) {
        flux_trace_callback_input(traced_[i].channel, traced_[i].ticket);
      }
    }
    try {
      if (hook_->is_valid()) {
        nb::list frames;
        for (const nb::handle f : args) {
          frames.append(f);
        }
        auto callback = [this, &given] { cb_(given); };
        call_hooked(*hook_, frames, frames_.latest_count(), callback);
      } else {
        cb_(given);
      }
    } catch (...) {
      release();
      throw;
    }
    release();
  }

  std::vector<nb::object> subs_;
  std::vector<flux::detail::Subscriber *> cores_;
  flux::detail::JoinFrames frames_;
  // What a latest input handed last or, by key, what each input holds for the sets to come.
  std::vector<nb::object> kept_;
  // The frame each input hands next, as trace events name it.
  struct Traced
  {
    const void * channel = nullptr;
    std::uint64_t ticket = 0;
  };
  std::vector<Traced> traced_;
  nb::callable cb_;
  nb::object key_;
  flux::detail::JoinSets sets_;
  const nb::object * hook_;
};

class JoinInput final : public PySource
{
public:
  JoinInput(std::shared_ptr<JoinState> join, std::size_t i) : join_(std::move(join)), i_(i) {}

  auto attach() -> bool override
  {
    const bool attached = join_->core(i_).attach_for_executor();
    report_refusal(join_->core(i_), join_->sub(i_));
    return attached;
  }
  auto deliver_one(const flux::CallbackHook &) -> bool override { return join_->run(); }
  [[nodiscard]] auto channel() const -> const flux::detail::Channel * override
  {
    return join_->core(i_).channel();
  }
  [[nodiscard]] auto watch() const -> const flux::detail::Watch * override
  {
    return join_->core(i_).watch();
  }
  [[nodiscard]] auto endpoint() const -> const void * override
  {
    return &nb::cast<Subscription &>(join_->sub(i_));
  }
  [[nodiscard]] auto timed() const -> bool override { return join_->by_key(); }
  [[nodiscard]] auto due() const -> std::int64_t override { return join_->due(); }
  // The state's references are walked once, by its first input.
  auto traverse(visitproc visit, void * arg) const -> int override
  {
    return i_ == 0 ? join_->traverse(visit, arg) : 0;
  }

private:
  std::shared_ptr<JoinState> join_;
  std::size_t i_;
};

// Runs alone in serve(), or in ROS mode across three threads. There the bridge thread waits for
// frames without ever taking the GIL, the post thread hands each pass to rclpy as a task, and the
// spin thread runs that task, or between rclpy callbacks a pass no task was queued for yet: a
// frame does not wait for another thread to win the GIL. One thread at a time is on the core:
// the bridge waits only once a pass is over, and a pass is run by whoever claims it.
class Executor
{
public:
  Executor() : core_(std::in_place), handle_(core_->handle()) {}

  void add(nb::object sub, nb::callable cb, std::int32_t priority)
  {
    auto src = std::make_unique<Source>(std::move(sub), std::move(cb), hook_);
    core_->add(*src, priority);
    sources_.push_back(std::move(src));
  }

  auto add_join(
    std::vector<nb::object> subs, std::size_t consumed, nb::callable cb, nb::object key,
    std::int64_t tolerance_ns, std::int64_t timeout_ns, std::int32_t priority) -> JoinCounts
  {
    auto join = std::make_shared<JoinState>(
      std::move(subs), consumed, std::move(cb), std::move(key), tolerance_ns, timeout_ns, hook_);
    for (std::size_t i = 0; i < join->size(); ++i) {
      auto src = std::make_unique<JoinInput>(join, i);
      core_->add(*src, priority);
      sources_.push_back(std::move(src));
    }
    return join->counts();
  }

  // Called instead of each callback (flux.Executor.on_callback); the Python side refuses it while
  // spinning.
  void on_callback(nb::callable hook)
  {
    if (hook_.is_valid()) {
      throw flux::Error(
        flux::Status::InvalidArgument, "flux: the executor already has a callback hook");
    }
    hook_ = std::move(hook);
  }

  // Held if serve() has not started, so a stop racing its start is not lost. A pass the rclpy
  // executor drives ends at its next callback too, and none starts until the spin is over.
  void stop() noexcept
  {
    canceled_.store(true, std::memory_order_relaxed);
    handle_.stop();
  }
  // The spin a stop ended is over.
  void spin_ended() noexcept { canceled_.store(false, std::memory_order_relaxed); }

  // From any thread: serve() asks `running` now rather than at the next tick. Unlike stop(), one
  // that comes after serve() returned only has the next serve() ask at its first pass, as it does.
  void ask() noexcept
  {
    asked_.store(true, std::memory_order_relaxed);
    handle_.interrupt();
  }

  // dispatch and wait in turn until stop(). The GIL is released for the whole loop and taken
  // per callback, and once a tick or after ask() to raise a pending signal such as Ctrl-C and to
  // ask `running`, whose False ends the loop. Without `running` there is no tick: that serve() is a
  // PartitionedExecutor thread's, which sees no signal.
  void serve(const nb::object & running)
  {
    auto next = std::chrono::steady_clock::now();
    core_->on_pass([&] {
      const auto now = std::chrono::steady_clock::now();
      if (now < next && !asked_.exchange(false, std::memory_order_relaxed)) {
        return;
      }
      next = now + std::chrono::nanoseconds(FLUX_DEFAULT_TICK_NS);
      const Held held;
      if (PyErr_CheckSignals() != 0) {
        throw nb::python_error();
      }
      if (!running.is_none() && !nb::cast<bool>(running())) {
        handle_.stop();
      }
    });
    std::exception_ptr error;
    {
      const Released unlocked;
      try {
        core_->spin(running.is_none() ? -1 : FLUX_DEFAULT_TICK_NS);
      } catch (...) {
        error = std::current_exception();
      }
    }
    if (error) {
      std::rethrow_exception(error);
    }
  }

  // Returns the generation that tasks pass back to dispatch_posted.
  auto open_bridge() -> std::uint64_t
  {
    const std::lock_guard<std::mutex> l(m_);
    // The spin thread's first pass attaches and samples, which the bridge's first wait relies on.
    pending_ = true;
    posted_ = false;
    closed_ = false;
    return ++generation_;
  }

  void close_bridge()
  {
    {
      const std::lock_guard<std::mutex> l(m_);
      closed_ = true;
    }
    cv_.notify_all();
    handle_.wake();
  }

  // The bridge thread, until close_bridge().
  void bridge()
  {
    const Unlocked unlocked;
    std::unique_lock<std::mutex> l(m_);
    for (;;) {
      cv_.wait(l, [this] { return closed_ || (!pending_ && !dispatching_); });
      if (closed_) {
        return;
      }
      l.unlock();
      // A pass cut short by its budget leaves frames the wait would not see again.
      if (!core_->has_more()) {
        core_->wait_for_work(-1);
      }
      l.lock();
      if (closed_) {
        return;
      }
      pending_ = true;
      cv_.notify_all();
    }
  }

  // The post thread, until close_bridge(). `post` queues a task that calls dispatch_posted.
  void poster(const nb::callable & post)
  {
    for (;;) {
      {
        const Unlocked unlocked;
        std::unique_lock<std::mutex> l(m_);
        cv_.wait(l, [this] { return closed_ || (pending_ && !posted_); });
        if (closed_) {
          return;
        }
      }
      // The spin thread may have claimed the pass while this thread waited for the GIL.
      bool post_it = false;
      {
        const std::lock_guard<std::mutex> l(m_);
        post_it = pending_ && !posted_ && !closed_;
        posted_ = posted_ || post_it;
      }
      if (post_it) {
        post();
      }
    }
  }

  // The spin thread, between rclpy callbacks: a pass no task was queued for.
  auto dispatch_pending(std::int64_t budget_ns) -> std::size_t
  {
    {
      const std::lock_guard<std::mutex> l(m_);
      if (!pending_ || posted_) {
        return 0;
      }
      pending_ = false;
      dispatching_ = true;
    }
    return run_pass(budget_ns);
  }

  // A task the bridge queued. One left over from an earlier spin does nothing.
  auto dispatch_posted(std::int64_t budget_ns, std::uint64_t generation) -> std::size_t
  {
    {
      const std::lock_guard<std::mutex> l(m_);
      if (closed_ || generation != generation_ || !pending_) {
        return 0;
      }
      pending_ = false;
      posted_ = false;
      dispatching_ = true;
    }
    return run_pass(budget_ns);
  }

  [[nodiscard]] auto size() const noexcept -> std::size_t { return sources_.size(); }

  // flux.Executor.fileno() and spin_some(): the Python side keeps them off a spin.
  [[nodiscard]] auto fileno() -> int { return core_->fd(); }
  // Ends once max_ns has gone by, after at least one callback; 0 for no such limit.
  auto spin_some(std::int64_t max_ns) -> std::size_t
  {
    if (max_ns <= 0) {
      return core_->dispatch();
    }
    const auto end = std::chrono::steady_clock::now() + std::chrono::nanoseconds(max_ns);
    auto over = [&]() noexcept { return std::chrono::steady_clock::now() >= end; };
    return core_->dispatch(over);
  }

  // A callback that closes over its executor is the usual case, so the cycle must be
  // collectable.
  auto traverse(visitproc visit, void * arg) const -> int
  {
    for (const auto & s : sources_) {
      if (const int r = s->traverse(visit, arg); r != 0) {
        return r;
      }
    }
    Py_VISIT(hook_.ptr());
    return 0;
  }

  // The core goes first: it points at the sources, and they at the hook.
  void clear() noexcept
  {
    core_.reset();
    sources_.clear();
    hook_.reset();
  }

private:
  // A pass ends once budget_ns has gone by, after at least one frame. The bridge may wait again
  // once it is over, also after a callback raised.
  auto run_pass(std::int64_t budget_ns) -> std::size_t
  {
    const Done done(*this);
    if (canceled_.load(std::memory_order_relaxed)) {
      return 0;
    }
    const auto end = std::chrono::steady_clock::now() + std::chrono::nanoseconds(budget_ns);
    auto over = [&]() noexcept {
      return canceled_.load(std::memory_order_relaxed) || std::chrono::steady_clock::now() >= end;
    };
    return core_->dispatch(over);
  }

  class Done
  {
  public:
    explicit Done(Executor & e) noexcept : e_(e) {}
    ~Done()
    {
      {
        const std::lock_guard<std::mutex> l(e_.m_);
        e_.dispatching_ = false;
      }
      e_.cv_.notify_all();
    }
    Done(const Done &) = delete;
    auto operator=(const Done &) -> Done & = delete;
    Done(Done &&) = delete;
    auto operator=(Done &&) -> Done & = delete;

  private:
    Executor & e_;
  };

  std::optional<flux::detail::Executor> core_;
  flux::detail::ExecutorHandle handle_;
  nb::object hook_;
  std::vector<std::unique_ptr<PySource>> sources_;
  std::mutex m_;
  std::condition_variable cv_;
  bool pending_ = false;
  bool posted_ = false;
  bool dispatching_ = false;
  bool closed_ = false;
  std::uint64_t generation_ = 0;
  std::atomic<bool> asked_{false};
  std::atomic<bool> canceled_{false};
};

auto executor_traverse(PyObject * self, visitproc visit, void * arg) -> int
{
  if (nb::inst_ready(self)) {
    if (const int r = nb::inst_ptr<Executor>(self)->traverse(visit, arg); r != 0) {
      return r;
    }
  }
  Py_VISIT(Py_TYPE(self));
  return 0;
}

auto executor_clear(PyObject * self) -> int
{
  if (nb::inst_ready(self)) {
    nb::inst_ptr<Executor>(self)->clear();
  }
  return 0;
}

// NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): PyType_Slot takes a function as void *.
const std::array<PyType_Slot, 3> executor_slots{{
  {Py_tp_traverse, reinterpret_cast<void *>(executor_traverse)},
  {Py_tp_clear, reinterpret_cast<void *>(executor_clear)},
  {0, nullptr},
}};
// NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)

}  // namespace

NB_MODULE(_flux, m)
{
  if (_import_array() < 0) {
    throw nb::python_error();
  }
  // Objects a daemon thread still holds at exit are not a reference counting bug.
  nb::set_leak_warnings(false);
  m.attr("NO_SCHEMA") = flux::kNoSchema;
  m.def(
    "gpu_fingerprint", &flux::gpu::fingerprint, "fingerprint"_a,
    "The fingerprint of a GPU memory channel of the type with this fingerprint: its payload is "
    "the type's data field, its aux a frame of the type with data empty.");
  m.attr("DEFAULT_SLOT_SIZE") = FLUX_DEFAULT_SLOT_SIZE;
  m.attr("UNTYPED_SLOT_SIZE") = FLUX_UNTYPED_SLOT_SIZE;
  m.attr("SLOT_STRING_BYTES") = FLUX_SLOT_STRING_BYTES;
  m.attr("DEFAULT_SLOT_COUNT") = FLUX_DEFAULT_SLOT_COUNT;
  m.attr("DEFAULT_MAX_SUBSCRIBERS") = FLUX_DEFAULT_MAX_SUBSCRIBERS;
  m.attr("DEFAULT_TICK_NS") = FLUX_DEFAULT_TICK_NS;
  m.attr("DEFAULT_TURN_NS") = FLUX_DEFAULT_TURN_NS;

  // Every error flux raises is a flux.Error, with its status; the subclasses are also the Python
  // exceptions code expects for a bad argument and a call the state does not allow.
  static nb::exception<flux::Error> error(m, "Error", PyExc_Exception);
  static const nb::object invalid =
    flux_py::error_subclass(m, "InvalidArgument", error, PyExc_ValueError);
  static const nb::object usage =
    flux_py::error_subclass(m, "UsageError", error, PyExc_RuntimeError);
  nb::register_exception_translator([](const std::exception_ptr & p, void *) {
    try {
      std::rethrow_exception(p);
    } catch (const flux::Error & e) {
      const nb::handle cls =
        e.status() == flux::Status::InvalidArgument ? nb::handle(invalid) : nb::handle(error);
      const nb::object err = cls(e.what());
      err.attr("status") = nb::cast(e.status());
      PyErr_SetObject(cls.ptr(), err.ptr());
    } catch (const flux_py::UsageError & e) {
      PyErr_SetString(usage.ptr(), e.what());
    } catch (const flux_py::ArgumentError & e) {
      PyErr_SetString(invalid.ptr(), e.what());
    } catch (const std::logic_error & e) {
      // flux_cpp reports a call the state does not allow (take on a served subscription, two
      // threads, a fork's child) as a plain std::logic_error; its standard subclasses go on to
      // nanobind's own mapping.
      if (typeid(e) != typeid(std::logic_error)) {
        throw;
      }
      PyErr_SetString(usage.ptr(), e.what());
    }
  });

  nb::enum_<flux::Status>(m, "Status")
    .value("OK", flux::Status::Ok)
    .value("INVALID_ARGUMENT", flux::Status::InvalidArgument)
    .value("MISMATCH", flux::Status::Mismatch)
    .value("NOT_READY", flux::Status::NotReady)
    .value("PUBLISHER_EXISTS", flux::Status::PublisherExists)
    .value("SUBSCRIBERS_FULL", flux::Status::SubscribersFull)
    .value("UNSUPPORTED", flux::Status::Unsupported)
    .value("CALLBACK", flux::Status::Callback)
    .value("IO", flux::Status::Io)
    .value("IN_USE", flux::Status::InUse)
    .value("BUFFER_TOO_SMALL", flux::Status::BufferTooSmall)
    .value("NO_FRAME", flux::Status::NoFrame);
  invalid.attr("status") = flux::Status::InvalidArgument;
  usage.attr("status") = nb::none();

  nb::enum_<flux::Published>(m, "Published")
    .value("OK", flux::Published::Ok)
    .value("BACKPRESSURE", flux::Published::Backpressure)
    .value("TOO_LARGE", flux::Published::TooLarge)
    .value("NOT_PUBLISHER", flux::Published::NotPublisher)
    .value("INVALID_ARGUMENT", flux::Published::InvalidArgument)
    .value("IN_USE", flux::Published::InUse)
    .value("FENCE_FAILED", flux::Published::FenceFailed)
    .value("GPU_WEDGED", flux::Published::GpuWedged)
    .def("__bool__", [](flux::Published p) { return p == flux::Published::Ok; })
    .def("__str__", [](flux::Published p) { return flux::to_string(p); });
  m.def("faulted", &flux::faulted, "published"_a);

  nb::class_<flux::QoS>(m, "QoS")
    .def(
      "__init__",
      [](
        flux::QoS * q, std::optional<std::uint32_t> depth, std::optional<std::uint32_t> replay,
        std::optional<std::uint32_t> max_borrow) {
        new (q) flux::QoS(depth ? flux::QoS(*depth) : flux::QoS());
        if (replay) {
          q->replay(*replay);
        }
        if (max_borrow) {
          q->max_borrow(*max_borrow);
        }
      },
      "depth"_a = nb::none(), nb::kw_only(), "replay"_a = nb::none(), "max_borrow"_a = nb::none())
    .def_prop_ro("depth", &flux::QoS::depth)
    .def_prop_ro("replay", [](const flux::QoS & q) { return q.replay(); })
    .def_prop_ro("max_borrow", [](const flux::QoS & q) { return q.max_borrow(); });

  nb::enum_<flux::MemoryPolicy>(m, "MemoryPolicy")
    .value("DEFAULT", flux::MemoryPolicy::Default)
    .value("PRECOMMIT", flux::MemoryPolicy::Precommit)
    .value("LOCK", flux::MemoryPolicy::Lock);

  nb::class_<flux::Refused>(m, "Refused")
    .def_ro("max_borrow", &flux::Refused::max_borrow)
    .def_ro("no_reader", &flux::Refused::no_reader)
    .def_ro("contended", &flux::Refused::contended)
    .def_ro("bad_frame", &flux::Refused::bad_frame)
    .def_ro("fence", &flux::Refused::fence);

  nb::class_<flux::gpu::FenceWait>(m, "FenceWait")
    .def_ro("commit_ns", &flux::gpu::FenceWait::commit_ns)
    .def_ro("commit_waits", &flux::gpu::FenceWait::commit_waits)
    .def_ro("commit_max_ns", &flux::gpu::FenceWait::commit_max_ns)
    .def_ro("release_ns", &flux::gpu::FenceWait::release_ns)
    .def_ro("release_waits", &flux::gpu::FenceWait::release_waits)
    .def_ro("release_max_ns", &flux::gpu::FenceWait::release_max_ns);

  nb::enum_<flux::gpu::Route>(m, "Route")
    .value("NONE", flux::gpu::Route::None)
    .value("SHM_DIRECT", flux::gpu::Route::ShmDirect)
    .value("SHM_REGISTERED", flux::gpu::Route::ShmRegistered)
    .value("DEVICE_HANDLE", flux::gpu::Route::DeviceHandle);

  nb::class_<flux::gpu::Platform>(m, "Platform")
    .def_ro("route", &flux::gpu::Platform::route)
    .def_ro("device", &flux::gpu::Platform::device)
    .def_ro("integrated", &flux::gpu::Platform::integrated)
    .def_ro("pageable_access", &flux::gpu::Platform::pageable_access)
    .def_ro("host_register", &flux::gpu::Platform::host_register)
    .def_ro("vmm", &flux::gpu::Platform::vmm)
    .def_ro("posix_fd_handle", &flux::gpu::Platform::posix_fd_handle)
    .def_ro("reason", &flux::gpu::Platform::reason);
  m.def("probe", &flux::gpu::probe, "device"_a = 0);
  m.def("gpu_wedged", &flux::gpu::wedged);

  nb::class_<flux::gpu::Stream>(
    m, "Stream",
    "A CUDA stream to declare on a channel, whose commits and releases wait for all of its work.")
    .def_static(
      "create", &flux::gpu::Stream::create,
      "A stream flux owns, on the current context or the current device's primary one.")
    .def_static(
      "from_native",
      [](std::uint64_t native) { return flux::gpu::Stream::from_native(ptr_of(native)); },
      "native"_a,
      "The caller's cudaStream_t as an int, such as torch.cuda.Stream().cuda_stream. It must "
      "outlive every channel and Frame declared on it.")
    .def_prop_ro("native", [](const flux::gpu::Stream & s) { return addr_of(s.native()); })
    .def_prop_ro("device", &flux::gpu::Stream::device)
    .def(
      "wait",
      [](const flux::gpu::Stream & s) {
        const Unlocked unlocked;
        return s.wait();
      },
      "Until the work queued on it so far has run; False when it could not wait.");

  nb::class_<flux::Memory>(
    m, "Memory",
    "Where a frame's or loan's bytes are; it does not hold the slot. Pointers are ints, 0 for "
    "none.")
    .def_ro("device_type", &flux::Memory::device_type)
    .def_ro("device_id", &flux::Memory::device_id)
    .def_prop_ro("host_ptr", [](const flux::Memory & a) { return addr_of(a.host_ptr); })
    .def_prop_ro("device_ptr", [](const flux::Memory & a) { return addr_of(a.device_ptr); })
    .def_ro("size", &flux::Memory::size);

  nb::class_<DeviceSpan>(m, "DeviceSpan")
    .def_prop_ro("__cuda_array_interface__", &DeviceSpan::cai)
    .def("__dlpack__", &DeviceSpan::dlpack)
    .def("__dlpack_device__", &DeviceSpan::dlpack_device)
    .def("__len__", &DeviceSpan::size)
    .def_prop_ro("size", &DeviceSpan::size)
    .def_prop_ro("nbytes", &DeviceSpan::nbytes)
    .def_prop_ro("dtype", &DeviceSpan::dtype);

  nb::class_<Frame>(m, "Frame")
    .def(
      "__enter__",
      [](nb::handle self) {
        nb::inst_ptr<Frame>(self)->enter();
        return nb::borrow(self);
      })
    .def("__exit__", [](Frame & f, const nb::args &) { f.release(); })
    .def("release", &Frame::release)
    .def_prop_ro("__cuda_array_interface__", &Frame::cai)
    .def("__dlpack__", [](Frame & f, const nb::kwargs & kw) { return f.dlpack(kw); })
    .def("__dlpack_device__", &Frame::dlpack_device)
    .def("_host", &Frame::host)
    .def("copy_to", &Frame::copy_to, "dst"_a, "at"_a = 0)
    .def("copy_to_host", &Frame::copy_to_host)
    .def(
      "_tensor_dlpack",
      [](Frame & f, const flux_py::TensorAt & at, const nb::kwargs & kw) {
        return f.tensor_dlpack(at, kw);
      })
    .def_prop_ro("array", &Frame::host_array)
    .def(
      "__array__",
      [](const Frame & f, const nb::object & dtype, const nb::object & copy) {
        // numpy 1 passes no copy and copies itself when asked; numpy 2 passes it and trusts it.
        const nb::module_ np = nb::module_::import_("numpy");
        if (copy.is_none()) {
          return np.attr("asarray")(f.host_array(), "dtype"_a = dtype);
        }
        return np.attr("array")(f.host_array(), "dtype"_a = dtype, "copy"_a = copy);
      },
      "dtype"_a = nb::none(), "copy"_a = nb::none())
    .def("__bytes__", [](const Frame & f) { return f.host_array().attr("tobytes")(); })
    .def_prop_ro("aux", &Frame::aux)
    .def_prop_ro("on_device", &Frame::on_device)
    .def_prop_ro("memory", &Frame::memory)
    .def_prop_ro("valid", &Frame::valid)
    .def("__bool__", &Frame::valid)
    .def_prop_ro("stamp_ns", &Frame::stamp_ns)
    .def_prop_ro("ticket", &Frame::ticket)
    .def_prop_ro("publish_ns", &Frame::publish_ns)
    .def_prop_ro("shape", &Frame::shape)
    .def_prop_ro("dtype", &Frame::dtype)
    .def_prop_ro("nbytes", &Frame::nbytes)
    .def_prop_ro("stream", &Frame::stream);

  nb::class_<Loan>(m, "Loan")
    .def_prop_ro("array", [](nb::handle self) { return nb::inst_ptr<Loan>(self)->array(self); })
    .def("commit", &Loan::commit, "nbytes"_a = nb::none())
    .def("resize", &Loan::resize, "nbytes"_a)
    .def("copy_from", &Loan::copy_from, "src"_a, "at"_a = 0)
    .def("abort", &Loan::abort)
    .def_prop_ro("valid", &Loan::valid)
    .def("__bool__", &Loan::valid)
    .def_prop_ro("capacity", &Loan::capacity)
    .def_prop_ro("memory", &Loan::memory)
    .def_prop_ro("aux", [](nb::handle self) { return nb::inst_ptr<Loan>(self)->aux(self); })
    .def_prop_rw("aux_len", &Loan::aux_len, &Loan::set_aux_len)
    .def_prop_ro("_heap", &Loan::heap)
    .def("_write_on", &Loan::write_on, "kwargs"_a)
    .def_prop_ro("_image_pitch", &Loan::image_pitch)
    .def_prop_ro("__cuda_array_interface__", &Loan::cai)
    .def(
      "__dlpack__",
      [](nb::handle self, const nb::kwargs & kw) {
        return nb::inst_ptr<Loan>(self)->dlpack(self, kw);
      })
    .def("__dlpack_device__", &Loan::dlpack_device)
    .def_prop_ro("stream", &Loan::stream);

  nb::class_<Publisher>(m, "_Publisher")
    .def(
      nb::init<
        const std::string &, const std::string &, const std::string &, std::uint64_t, std::uint32_t,
        std::uint32_t, flux::MemoryPolicy, std::uint32_t, bool, std::uint32_t, bool, std::uint32_t,
        std::uint32_t, bool, std::int32_t, std::uint32_t, std::uint32_t, std::uint32_t,
        std::int32_t, const flux::gpu::Stream *>(),
      "signpost"_a, "topic"_a, "label"_a, "fingerprint"_a, "slot_size"_a, "slot_count"_a,
      "memory"_a, "max_subscribers"_a = FLUX_DEFAULT_MAX_SUBSCRIBERS, "cuda"_a = false,
      "aux_size"_a = 0, "slot"_a = false, "max_slot_size"_a = 0, "max_slot_count"_a = 0,
      "alloc_on_subscriber"_a = false, "image_slots"_a = FLUX_IMAGE_SLOTS_AUTO,
      "image_encoding"_a = 0, "image_width"_a = 0, "image_height"_a = 0,
      "growth"_a = FLUX_GROWTH_POWER_OF_TWO, "stream"_a = nb::none())
    .def("publish", &Publisher::publish, "array"_a)
    .def("loan", &Publisher::loan, "shape"_a = nb::none(), "dtype"_a = "uint8")
    .def_prop_ro("dropped", &Publisher::dropped)
    .def_prop_ro("subscriber_count", &Publisher::subscriber_count)
    .def_prop_ro("slot_size", &Publisher::slot_size)
    .def_prop_ro("aux_size", [](Publisher & p) { return p.channel().aux_size(); })
    .def_prop_ro("fence_failed", [](Publisher & p) { return p.channel().fence_failed(); })
    .def_prop_ro("fence_wait", [](Publisher & p) { return p.channel().fence_wait(); })
    .def_prop_ro("device_backed", [](Publisher & p) { return p.channel().device_backed(); })
    .def(
      "_set_commit_after_callback",
      [](Publisher & p, bool on) { p.channel().set_commit_after_callback(on); }, "on"_a)
    .def(
      "_set_concurrent_publish",
      [](Publisher & p, bool on) { p.channel().set_concurrent_publish(on); }, "on"_a)
    .def(
      "_set_fence_timeout",
      [](Publisher & p, std::int64_t ns) {
        p.channel().set_fence_timeout(std::chrono::nanoseconds(ns));
      })
    .def_prop_ro("stream", [](Publisher & p) { return addr_of(p.stream().native()); });

  nb::class_<Subscription>(m, "_Subscription")
    .def(
      nb::init<
        const std::string &, const std::string &, const std::string &, std::uint64_t,
        const flux::QoS &, flux::MemoryPolicy, bool, const flux::gpu::Stream *>(),
      "signpost"_a, "topic"_a, "label"_a, "fingerprint"_a, "qos"_a, "memory"_a, "cuda"_a = false,
      "stream"_a = nb::none())
    .def("take", &Subscription::take)
    .def(
      "take_blocking", &Subscription::take_blocking, "timeout_ns"_a = -1, "running"_a = nb::none())
    .def_prop_ro("attached", [](Subscription & s) { return s.core().attached(); })
    .def_prop_ro("lost", [](Subscription & s) { return s.core().lost(); })
    .def_prop_ro("attach_generation", [](Subscription & s) { return s.core().attach_generation(); })
    .def_prop_ro("resizes", [](Subscription & s) { return s.core().resizes(); })
    .def_prop_ro("refused", [](Subscription & s) { return s.core().refused(); })
    .def_prop_ro("fence_failed", [](Subscription & s) { return s.core().fence_failed(); })
    .def_prop_ro("fence_wait", [](Subscription & s) { return s.core().fence_wait(); })
    .def_prop_ro("stream", [](Subscription & s) { return addr_of(s.core().stream().native()); })
    .def_prop_ro("qos", [](Subscription & s) { return s.core().qos(); })
    .def(
      "_set_fence_timeout",
      [](Subscription & s, std::int64_t ns) {
        s.core().set_fence_timeout(std::chrono::nanoseconds(ns));
      })
    .def(
      "_set_release_deferred",
      [](Subscription & s, bool deferred) {
        s.core().set_release_mode(
          deferred ? flux::gpu::ReleaseMode::Deferred : flux::gpu::ReleaseMode::Wait);
      })
    .def_prop_ro("signpost_name", [](Subscription & s) { return s.core().signpost_name(); })
    .def_prop_ro(
      "slot_size",
      [](Subscription & s) {
        const auto * ch = s.core().channel();
        return ch != nullptr ? ch->slot_size() : 0;
      })
    .def_prop_ro(
      "slot_count",
      [](Subscription & s) {
        const auto * ch = s.core().channel();
        return ch != nullptr ? ch->slot_count() : 0;
      })
    .def_prop_ro(
      "aux_size",
      [](Subscription & s) {
        const auto * ch = s.core().channel();
        return ch != nullptr ? ch->aux_size() : 0;
      })
    .def_prop_ro("refusal", [](Subscription & s) { return s.core().refusal(); })
    .def(
      "require_publisher_slots",
      [](Subscription & s, std::uint32_t n) { s.core().require_slots(n); }, "n"_a);

  nb::class_<RosMirror>(m, "_RosMirror")
    .def(
      nb::init<
        Publisher &, const std::string &, std::uint64_t, std::optional<bool>, std::optional<bool>,
        std::uint32_t>(),
      "publisher"_a, "signpost"_a, "fingerprint"_a, "reliable"_a = nb::none(),
      "transient_local"_a = nb::none(), "depth"_a = 1)
    .def("look", &RosMirror::look, "requests"_a)
    .def("next", &RosMirror::next, "timeout_ns"_a)
    .def_prop_ro("ros_type", &RosMirror::ros_type)
    .def_prop_ro("attached", &RosMirror::attached)
    .def_prop_ro("reliable", &RosMirror::reliable)
    .def_prop_ro("transient_local", &RosMirror::transient_local)
    .def_prop_ro("depth", &RosMirror::depth);

  nb::class_<HookRun>(m, "_HookRun").def("__call__", &HookRun::operator());
  nb::class_<JoinCounts>(m, "_JoinCounts").def("read", [](const JoinCounts & c) {
    const flux_join_stats s = flux::detail::JoinSets::stats_of(c.join.get());
    return nb::make_tuple(s.sets, s.timed_out, s.without_publisher, s.late, s.no_key);
  });

  nb::class_<Executor>(m, "_Executor", nb::type_slots(executor_slots.data()))
    .def(nb::init<>())
    .def("add", &Executor::add, "sub"_a, "callback"_a, "priority"_a = 0)
    .def("on_callback", &Executor::on_callback, "hook"_a)
    .def(
      "add_join", &Executor::add_join, "subs"_a, "consumed"_a, "callback"_a, "key"_a.none(),
      "tolerance_ns"_a, "timeout_ns"_a, "priority"_a = 0)
    .def("cancel", &Executor::stop)
    .def("spin_ended", &Executor::spin_ended)
    .def("ask", &Executor::ask)
    .def("serve", &Executor::serve, "running"_a = nb::none())
    .def("open_bridge", &Executor::open_bridge)
    .def("close_bridge", &Executor::close_bridge)
    .def("bridge", &Executor::bridge)
    .def("poster", &Executor::poster, "post"_a)
    .def("dispatch_pending", &Executor::dispatch_pending, "budget_ns"_a)
    .def("dispatch_posted", &Executor::dispatch_posted, "budget_ns"_a, "generation"_a)
    .def("fileno", &Executor::fileno)
    .def("spin_some", &Executor::spin_some, "max_ns"_a)
    .def("__len__", &Executor::size);

  m.def("_step_aside", [] { turnstile().step_aside(); });
  m.def("_before_exit", &before_exit);
  m.def("signpost_name", &flux::detail::signpost_name, "key"_a, "fingerprint"_a);
  m.def("aux", &aux_of, "frame"_a);
  m.def("_register_stamp_offset", &flux_stamp_offset_register, "fingerprint"_a, "offset"_a);
  m.def("_register_layout", &flux_layout_register, "fingerprint"_a, "scalar_bytes"_a);

  nb::class_<flux::Endpoint>(m, "Endpoint")
    .def_ro("pid", &flux::Endpoint::pid)
    .def_ro("publisher", &flux::Endpoint::publisher)
    .def_ro("label", &flux::Endpoint::label);
  nb::class_<flux::Topic>(m, "Topic")
    .def_ro("signpost", &flux::Topic::signpost)
    .def_ro("key", &flux::Topic::key)
    .def_ro("fingerprint", &flux::Topic::fingerprint)
    .def_ro("key_exact", &flux::Topic::key_exact)
    .def_ro("endpoints", &flux::Topic::endpoints);
  nb::class_<flux::ChannelStats>(m, "ChannelStats")
    .def_ro("live", &flux::ChannelStats::live)
    .def_ro("slot_size", &flux::ChannelStats::slot_size)
    .def_ro("slot_count", &flux::ChannelStats::slot_count)
    .def_ro("max_subscribers", &flux::ChannelStats::max_subscribers)
    .def_ro("storage_kind", &flux::ChannelStats::storage_kind)
    .def_ro("epoch", &flux::ChannelStats::epoch)
    .def_ro("fingerprint", &flux::ChannelStats::fingerprint)
    .def_ro("publish_seq", &flux::ChannelStats::publish_seq)
    .def_ro("waiters", &flux::ChannelStats::waiters);
  m.def("enumerate_topics", &flux::enumerate_topics);
  m.def("read_channel_stats", &flux::read_channel_stats, "signpost"_a);
  m.def("ros_type_of", &flux::ros_type_of, "fingerprint"_a);

  bind_wire(m, error);
  // Throws what the join would when it is served, at the line that makes it.
  m.def(
    "_check_join", [](
                     std::size_t each, std::size_t latest, bool by_key, std::int64_t tolerance_ns,
                     std::int64_t timeout_ns) {
      const flux::detail::JoinSets checked(
        each, latest, by_key, std::chrono::nanoseconds(tolerance_ns),
        std::chrono::nanoseconds(timeout_ns));
    });
  m.def("_callback_begin", &flux_callback_begin);
  // Without the GIL: dropping what a failed callback held may wait for its GPU work.
  m.def("_callback_end", [](bool completed) {
    const Unlocked unlocked;
    flux_callback_end(completed);
  });
  m.def("_arena_scope_enter", &flux_arena_scope_enter);
  m.def("_arena_scope_leave", &flux_arena_scope_leave);
}
