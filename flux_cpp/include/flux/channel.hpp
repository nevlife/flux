#ifndef FLUX_CHANNEL_HPP
#define FLUX_CHANNEL_HPP

#include "flux.h"
#include "flux/wire.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace flux
{

inline constexpr std::uint64_t kNoSchema = FLUX_NO_SCHEMA;

namespace gpu
{
// The fingerprint of a GPU memory channel of the type `fingerprint`: its payload is the type's
// `data` field, its aux a frame of the type with `data` empty. As flux_gpu_fingerprint, at compile
// time.
constexpr auto fingerprint(std::uint64_t fingerprint) noexcept -> std::uint64_t
{
  std::uint64_t h = 0xcbf29ce484222325ULL;
  for (const char c : std::string_view("flux/gpu-data/")) {
    h = (h ^ static_cast<std::uint8_t>(c)) * 0x100000001b3ULL;
  }
  for (int i = 0; i < 8; ++i) {
    h = (h ^ ((fingerprint >> (8 * i)) & 0xFF)) * 0x100000001b3ULL;
  }
  return h;
}
}  // namespace gpu
inline constexpr std::size_t kMaxDims = FLUX_MAX_DIMS;

// Why a setup call failed (`Error::status()`); flux_status's values, which may grow.
enum class Status : std::int32_t {
  Ok = FLUX_OK,
  InvalidArgument = FLUX_INVALID_ARGUMENT,
  Mismatch = FLUX_MISMATCH,
  NotReady = FLUX_NOT_READY,
  PublisherExists = FLUX_PUBLISHER_EXISTS,
  SubscribersFull = FLUX_SUBSCRIBERS_FULL,
  Unsupported = FLUX_UNSUPPORTED,
  Callback = FLUX_CALLBACK,
  Io = FLUX_IO,
  InUse = FLUX_IN_USE,
  BufferTooSmall = FLUX_BUFFER_TOO_SMALL,
  NoFrame = FLUX_NO_FRAME,
};
using FrameMeta = flux_frame_meta;
using Refused = flux_refused;

// Where a channel's payload pages come from: on first touch, reserved when made, or reserved and
// locked in RAM.
enum class MemoryPolicy : std::int32_t {
  Default = FLUX_MEMORY_DEFAULT,
  Precommit = FLUX_MEMORY_PRECOMMIT,
  Lock = FLUX_MEMORY_LOCK,
};

class Error : public std::runtime_error
{
public:
  Error(Status status, const char * what) : std::runtime_error(what), status_(status) {}
  Error(Status status, const std::string & what) : std::runtime_error(what), status_(status) {}
  [[nodiscard]] auto status() const noexcept -> Status { return status_; }

private:
  Status status_;
};

namespace detail
{
class Channel;

inline void check(flux_status st)
{
  if (st != FLUX_OK) {
    throw Error(static_cast<Status>(st), flux_last_error());
  }
}

// The library loaded at run time must be the one these headers describe: another lays out views,
// loans and sources differently and writes past them. Hidden and uncached, so each binary checks
// with its own headers: in a container, the container's copy would answer for every component.
[[gnu::visibility("hidden")]] inline void require_abi()
{
  const std::uint32_t lib = flux_abi_version();
  if (lib == FLUX_ABI_VERSION) {
    return;
  }
  throw Error(
    Status::Mismatch, ("flux: the libflux_ffi loaded has ABI version " + std::to_string(lib) +
                       ", and the flux headers this was built with need " +
                       std::to_string(FLUX_ABI_VERSION) + "; rebuild against the installed flux")
                        .c_str());
}

// The C storage holds a Rust value, which moves by copying its bytes; zeroed storage is empty.
// It is never copied by value: this is the only move.
template <class C>
void relocate(C & to, C & from) noexcept
{
  std::memcpy(&to, &from, sizeof(C));
  std::memset(&from, 0, sizeof(C));
}

inline auto raw_heap(const wire::Heap & h) noexcept -> flux_arena
{
  return {
    reinterpret_cast<std::uint8_t *>(h.base), h.size, h.channel, h.slot,  // NOLINT
    h.alloc_device != nullptr};
}

// A loan's flux_arena as the Writer takes it; empty when there is no arena.
inline auto heap_of(const flux_arena & h) noexcept -> wire::Heap
{
  if (h.channel == nullptr) {
    return {};
  }
  wire::Heap w;
  w.base = reinterpret_cast<std::byte *>(h.base);  // NOLINT(*-reinterpret-cast)
  w.size = h.size;
  w.channel = h.channel;
  w.slot = h.slot;
  w.alloc = [](const wire::Heap & x, std::size_t n, std::size_t a, std::uint64_t * off) -> void * {
    const flux_arena r = raw_heap(x);
    return flux_arena_alloc(&r, n, a, off);
  };
  w.adopt = [](
              const wire::Heap & x, const void * p, std::size_t n, void (*release)(void *),
              void * owner, std::uint64_t * off) {
    const flux_arena r = raw_heap(x);
    return flux_arena_adopt(&r, static_cast<const std::uint8_t *>(p), n, release, owner, off);
  };
  if (h.gpu) {
    w.alloc_device =
      [](const wire::Heap & x, std::size_t n, std::size_t a, std::uint64_t * off) -> std::uint64_t {
      const flux_arena r = raw_heap(x);
      return flux_arena_alloc_device(&r, n, a, off);
    };
  }
  return w;
}
}  // namespace detail

// While one is open, this thread's allocations go to the process arena, when libflux_heaphook.so
// is preloaded and the arena is on. A container filled meanwhile can be handed to a Builder
// (adopt__) without a copy.
class ArenaScope
{
public:
  ArenaScope() : open_(flux_arena_scope_enter()) {}
  ~ArenaScope()
  {
    if (open_) {
      flux_arena_scope_leave();
    }
  }
  ArenaScope(const ArenaScope &) = delete;
  auto operator=(const ArenaScope &) -> ArenaScope & = delete;
  ArenaScope(ArenaScope &&) = delete;
  auto operator=(ArenaScope &&) -> ArenaScope & = delete;

  [[nodiscard]] auto open() const noexcept -> bool { return open_; }

private:
  bool open_;
};

// Where a channel's frames are produced or consumed. Cuda declares a stream flux creates.
enum class Device : std::uint8_t {
  Cpu = 0,
  Cuda,
};

// Where a publisher's loans put a frame's variable-length fields: the process's arena, or all in
// the slot (a frame that does not fit is refused).
enum class Alloc : std::int32_t {
  Arena = FLUX_ALLOC_ARENA,
  Slot = FLUX_ALLOC_SLOT,
};

// How a slot whose size was left at 0 grows past a frame that does not fit (Alloc::Slot and GPU
// memory channels): to the frame's size in a power of two, or in pages, or not at all. That frame
// is refused; the publisher moves to the larger slots for the frames after it.
enum class Growth : std::int32_t {
  PowerOfTwo = FLUX_GROWTH_POWER_OF_TWO,
  BestFit = FLUX_GROWTH_BEST_FIT,
  Static = FLUX_GROWTH_STATIC,
};

// Whether a fixed-slot publisher's slots are image slots. Only On makes them, and
// an image format needs it.
enum class ImageSlots : std::int32_t {
  Auto = FLUX_IMAGE_SLOTS_AUTO,
  Off = FLUX_IMAGE_SLOTS_OFF,
  On = FLUX_IMAGE_SLOTS_ON,
};

// The sensor_msgs/Image encodings an image slot takes.
enum class ImageEncoding : std::uint32_t {
  None = FLUX_IMAGE_NONE,
  Bgra8 = FLUX_IMAGE_BGRA8,
  Rgba8 = FLUX_IMAGE_RGBA8,
  Mono8 = FLUX_IMAGE_MONO8,
  Mono16 = FLUX_IMAGE_MONO16,
  Nv12 = FLUX_IMAGE_NV12,
  Uyvy = FLUX_IMAGE_UYVY,
  Yuyv = FLUX_IMAGE_YUYV,
};
using ImageLayout = flux_image_layout;

// Where a frame's or loan's bytes are, for a consumer that takes a buffer. Good while that Frame or
// Loan holds the slot; a frame's are read-only. All 0 for an empty one.
struct Memory
{
  // DLPack's DLDeviceType: 1 CPU, 2 CUDA, 3 CUDA host, which the device reads in place.
  int device_type = 0;
  int device_id = 0;
  // Null when the host cannot address the bytes. With type 2, the host's own copy of them.
  void * host_ptr = nullptr;
  // Null with type 1.
  void * device_ptr = nullptr;
  std::size_t size = 0;
};

namespace detail
{
inline auto memory_of(const flux_memory & m) noexcept -> Memory
{
  return {
    m.device_type, m.device_id, m.host_ptr,
    reinterpret_cast<void *>(  // NOLINT(*-reinterpret-cast,performance-no-int-to-ptr)
      static_cast<std::uintptr_t>(m.device_ptr)),
    m.size};
}
}  // namespace detail

class Frame;

namespace gpu
{

enum class Route : std::int32_t {
  None = FLUX_ROUTE_NONE,
  ShmDirect = FLUX_ROUTE_SHM_DIRECT,
  ShmRegistered = FLUX_ROUTE_SHM_REGISTERED,
  DeviceHandle = FLUX_ROUTE_DEVICE_HANDLE,
};

struct Platform
{
  Route route = Route::None;
  int device = -1;
  bool integrated = false;
  bool pageable_access = false;
  bool host_register = false;
  bool vmm = false;
  bool posix_fd_handle = false;
  // Non-empty exactly when route is None.
  std::string reason;
};

// Initializes CUDA on first use. Never throws: a host without a GPU is Route::None with a reason.
inline auto probe(int device = 0) -> Platform
{
  flux_gpu_platform p{};
  const flux_status st = flux_gpu_probe(device, &p);
  return {
    static_cast<Route>(p.route),
    p.device,
    p.integrated,
    p.pageable_access,
    p.host_register,
    p.vmm,
    p.posix_fd_handle,
    st == FLUX_OK ? std::string() : std::string(flux_last_error())};
}

// The sticky CUresult that wedged this process's GPU, 0 while none has. After one, every GPU
// channel refuses at once and only a restart helps.
inline auto wedged() noexcept -> int
{
  return flux_gpu_wedged();
}

// A CUDA stream declared on a channel. Commit and release wait for it, which is per stream: keep
// it for frame work, or the fence waits for the application's other work too. Copies share it.
class Stream
{
public:
  // None declared: a host channel.
  Stream() = default;

  // A stream flux owns, on the current context or the current device's primary one.
  static auto create() -> Stream
  {
    flux_stream * s = nullptr;
    detail::check(flux_stream_create(&s));
    return Stream(s);
  }

  // The caller's cudaStream_t, which must outlive every channel and view declared on it. The
  // legacy default stream (nullptr) is refused: it is a different stream on each thread. So is
  // cudaStreamPerThread, by the channel: a Frame's after() and before() take it.
  static auto from_native(void * native) -> Stream
  {
    flux_stream * s = nullptr;
    detail::check(flux_stream_from_native(native, &s));
    return Stream(s);
  }

  [[nodiscard]] auto declared() const noexcept -> bool { return s_ != nullptr; }
  [[nodiscard]] auto native() const noexcept -> void *
  {
    return s_ ? flux_stream_native(s_.get()) : nullptr;
  }
  // The ordinal of the stream's device, -1 when none is declared.
  [[nodiscard]] auto device() const noexcept -> int
  {
    return s_ ? flux_stream_device(s_.get()) : -1;
  }
  [[nodiscard]] auto wait() const noexcept -> bool { return !s_ || flux_stream_wait(s_.get()); }

private:
  friend class flux::Frame;
  friend class flux::detail::Channel;
  [[nodiscard]] auto raw() const noexcept -> const flux_stream * { return s_.get(); }

  explicit Stream(flux_stream * s) : s_(s, flux_stream_free) {}

  std::shared_ptr<flux_stream> s_;
};

// Device::Cpu declares nothing; Device::Cuda creates a stream.
inline auto stream_for(Device device) -> Stream
{
  return device == Device::Cpu ? Stream() : Stream::create();
}

using FenceWait = flux_fence_wait;

// Wait: a view's release waits for the stream. Deferred: it returns at once, and the slot goes back
// once the device is done, at the next take or executor pass; until then it counts in max_borrow.
enum class ReleaseMode : std::int32_t {
  Wait = FLUX_RELEASE_WAIT,
  Deferred = FLUX_RELEASE_DEFERRED
};

}  // namespace gpu

enum class DType : std::uint8_t {
  U8 = FLUX_DTYPE_U8,
  I8 = FLUX_DTYPE_I8,
  U16 = FLUX_DTYPE_U16,
  I16 = FLUX_DTYPE_I16,
  U32 = FLUX_DTYPE_U32,
  I32 = FLUX_DTYPE_I32,
  U64 = FLUX_DTYPE_U64,
  I64 = FLUX_DTYPE_I64,
  F16 = FLUX_DTYPE_F16,
  F32 = FLUX_DTYPE_F32,
  F64 = FLUX_DTYPE_F64,
  BF16 = FLUX_DTYPE_BF16,
};

enum class [[nodiscard]] Published : std::int32_t {
  Ok = FLUX_PUBLISHED_OK,
  Backpressure = FLUX_PUBLISHED_BACKPRESSURE,
  TooLarge = FLUX_PUBLISHED_TOO_LARGE,
  NotPublisher = FLUX_PUBLISHED_NOT_PUBLISHER,
  InvalidArgument = FLUX_PUBLISHED_INVALID_ARGUMENT,
  // Another thread is in a call on the same publisher.
  InUse = FLUX_PUBLISHED_IN_USE,
  // The declared stream could not be waited for; the slot stays claimed until the work is done
  // with a fence timeout set, else for good.
  FenceFailed = FLUX_PUBLISHED_FENCE_FAILED,
  // A sticky CUDA error wedged this process's GPU (gpu::wedged()); restart the process.
  GpuWedged = FLUX_PUBLISHED_GPU_WEDGED,
};

inline auto dtype_size(DType d) noexcept -> std::size_t
{
  switch (d) {
    case DType::U8:
    case DType::I8:
      return 1;
    case DType::U16:
    case DType::I16:
    case DType::F16:
    case DType::BF16:
      return 2;
    case DType::U32:
    case DType::I32:
    case DType::F32:
      return 4;
    case DType::U64:
    case DType::I64:
    case DType::F64:
      return 8;
  }
  return 0;
}

// Backpressure is a full ring, which the next publish may not hit. The rest repeat until fixed.
inline auto faulted(Published published) noexcept -> bool
{
  return published != Published::Ok && published != Published::Backpressure;
}

inline auto to_string(Published p) noexcept -> const char *
{
  switch (p) {
    case Published::Ok:
      return "ok";
    case Published::Backpressure:
      return "backpressure";
    case Published::TooLarge:
      return "too large";
    case Published::NotPublisher:
      return "not a publisher";
    case Published::InvalidArgument:
      return "invalid argument";
    case Published::InUse:
      return "in use by another thread";
    case Published::FenceFailed:
      return "stream wait failed";
    case Published::GpuWedged:
      return "GPU wedged by a sticky CUDA error";
  }
  return "unknown";
}

// Checked when a channel takes it, not here.
class QoS
{
public:
  QoS() : q_(flux_qos_default()) {}
  QoS(std::uint32_t depth) : QoS() { q_.depth = depth; }  // NOLINT(runtime/explicit): QoS q = 4;

  auto replay(std::uint32_t n) -> QoS &
  {
    q_.replay = n;
    return *this;
  }
  // rclcpp's name for replay(n).
  auto transient_local(std::uint32_t n) -> QoS & { return replay(n); }
  auto max_borrow(std::uint32_t n) -> QoS &
  {
    q_.max_borrow = n;
    return *this;
  }

  [[nodiscard]] auto depth() const noexcept -> std::uint32_t { return q_.depth; }
  [[nodiscard]] auto replay() const noexcept -> std::uint32_t { return q_.replay; }
  [[nodiscard]] auto max_borrow() const noexcept -> std::uint32_t { return q_.max_borrow; }

private:
  friend class detail::Channel;
  explicit QoS(flux_qos q) : q_(q) {}
  flux_qos q_;
};

class [[nodiscard]] Frame
{
public:
  Frame() = default;
  ~Frame() { release(); }
  Frame(Frame && o) noexcept { detail::relocate(v_, o.v_); }
  auto operator=(Frame && o) noexcept -> Frame &
  {
    if (this != &o) {
      release();
      detail::relocate(v_, o.v_);
    }
    return *this;
  }
  Frame(const Frame &) = delete;
  auto operator=(const Frame &) -> Frame & = delete;

  [[nodiscard]] auto valid() const noexcept -> bool { return flux_frame_valid(raw()); }
  explicit operator bool() const noexcept { return valid(); }

  // Null when the payload is device memory, while size() is still the frame's: use device_ptr().
  [[nodiscard]] auto data() const noexcept -> const void *
  {
    std::size_t n = 0;
    return flux_frame_data(raw(), &n);
  }
  [[nodiscard]] auto size() const noexcept -> std::size_t
  {
    const FrameMeta * m = flux_frame_get_meta(raw());
    return m != nullptr ? static_cast<std::size_t>(m->nbytes) : 0;
  }
  // Null on a host channel; read-only memory on a subscriber's mapping.
  [[nodiscard]] auto device_ptr() const noexcept -> const void *
  {
    return reinterpret_cast<const void *>(  // NOLINT(*-reinterpret-cast,performance-no-int-to-ptr)
      static_cast<std::uintptr_t>(flux_frame_device_ptr(raw())));
  }
  // size() bytes, and both addresses at once.
  [[nodiscard]] auto memory() const noexcept -> Memory
  {
    return detail::memory_of(flux_frame_memory(raw()));
  }
  // An image slot's planes, if its publisher declared a format.
  [[nodiscard]] auto image_layout() const noexcept -> std::optional<ImageLayout>
  {
    ImageLayout l{};
    return flux_frame_image_layout(raw(), &l) ? std::optional<ImageLayout>(l) : std::nullopt;
  }
  // An image slot's dmabuf, owned by the channel; -1 otherwise.
  [[nodiscard]] auto dmabuf_fd() const noexcept -> int { return flux_frame_dmabuf_fd(raw()); }
  // The channel's cudaStream_t: queue the frame's work on it, since the release waits for it.
  [[nodiscard]] auto stream() const noexcept -> void * { return flux_frame_stream(raw()); }
  // Copies n bytes from byte `at` of the frame into host dst. A device payload is copied on
  // stream(), and this waits for that stream. False past size(), or when the copy failed.
  [[nodiscard]] auto copy_to(std::size_t at, void * dst, std::size_t n) const noexcept -> bool
  {
    return flux_frame_copy_to(raw(), at, static_cast<std::uint8_t *>(dst), n);
  }
  // Orders the channel stream's next work after what s has queued, on the device: a deferred
  // release then covers work that read the frame on s.
  [[nodiscard]] auto after(const gpu::Stream & s) const noexcept -> bool
  {
    return flux_frame_after(raw(), s.raw());
  }
  // Orders what s queues next after the channel stream's work so far, on the device: work on s
  // then reads the copies the take made.
  [[nodiscard]] auto before(const gpu::Stream & s) const noexcept -> bool
  {
    return flux_frame_before(raw(), s.raw());
  }
  // The frame's aux bytes, in host memory whatever the payload is.
  [[nodiscard]] auto aux() const noexcept -> wire::Span<const std::uint8_t>
  {
    std::size_t n = 0;
    const std::uint8_t * p = flux_frame_aux(raw(), &n);
    return {p, n};
  }
  // Requires valid().
  [[nodiscard]] auto meta() const noexcept -> const FrameMeta &
  {
    return *flux_frame_get_meta(raw());
  }
  [[nodiscard]] auto ticket() const noexcept -> std::uint64_t { return flux_frame_ticket(raw()); }
  // The channel as trace events name it (flux/trace.h).
  [[nodiscard]] auto trace_channel() const noexcept -> const void *
  {
    return flux_frame_trace_channel(raw());
  }
  // The header's stamp in ns. None for a type without a top-level std_msgs/Header, a frame too
  // short to hold it or in device memory, a negative stamp, and an empty Frame.
  [[nodiscard]] auto stamp_ns() const noexcept -> std::optional<std::uint64_t>
  {
    std::uint64_t ns = 0;
    return flux_frame_stamp_ns(raw(), &ns) ? std::optional<std::uint64_t>(ns) : std::nullopt;
  }
  // CLOCK_MONOTONIC at commit.
  [[nodiscard]] auto publish_ns() const noexcept -> std::uint64_t
  {
    return flux_frame_publish_ns(raw());
  }
  // The arena the frame's trailer names, read-only; empty for none.
  [[nodiscard]] auto heap() const noexcept -> wire::Span<const std::byte>
  {
    std::size_t n = 0;
    const auto * p = flux_frame_arena(raw(), &n);
    return {reinterpret_cast<const std::byte *>(p), p != nullptr ? n : 0};  // NOLINT
  }
  // How the frame's fields are reached across PCIe, for a wire::Reader; empty for a CPU reader of
  // a frame without GPU arena blocks. The first call copies what sits on the other side.
  [[nodiscard]] auto gpu_heap() const noexcept -> wire::GpuHeap
  {
    flux_gpu_arena g{};
    if (!flux_frame_gpu_arena(raw(), &g)) {
      return {};
    }
    static_assert(wire::kWireHeap == FLUX_ARENA_BASE && wire::kWireGpu == FLUX_GPU_ARENA_BASE);
    static_assert(wire::kArenaUnit == FLUX_ARENA_UNIT && wire::kGpuBase == FLUX_GPU_ARENA_POS);
    // The trailers, padded to their 8-byte boundary.
    static_assert(wire::kHeapTrailer == FLUX_ARENA_TRAILER_BYTES + 7);
    static_assert(wire::kGpuTrailer == FLUX_GPU_ARENA_TRAILER_BYTES + 7);
    static_assert(wire::kGpuArenaSpan == FLUX_MAX_GPU_ARENA_BYTES);
    static_assert(sizeof(wire::GpuBlock) == sizeof(flux_gpu_block));
    static_assert(offsetof(wire::GpuBlock, host) == offsetof(flux_gpu_block, host));
    static_assert(offsetof(wire::GpuBlock, device) == offsetof(flux_gpu_block, device));
    // NOLINTBEGIN(*-reinterpret-cast): the same layout, asserted above
    return {g.device, reinterpret_cast<const std::byte *>(g.host),        g.size,
            g.frame,  reinterpret_cast<const wire::GpuBlock *>(g.blocks), g.count};
    // NOLINTEND(*-reinterpret-cast)
  }

  void release() noexcept { flux_frame_release(&v_); }

private:
  friend class detail::Channel;
  [[nodiscard]] auto raw() const noexcept -> const flux_frame * { return &v_; }
  flux_frame v_{};
};

// Commit it while no other thread is in a call on its publisher: unlike those calls, a commit is
// not refused. Dropped without a commit, nothing is published, but the frame the slot held is gone:
// the loan wrote over it.
class [[nodiscard]] Loan
{
public:
  Loan() = default;
  ~Loan() { abort(); }
  Loan(Loan && o) noexcept { detail::relocate(l_, o.l_); }
  auto operator=(Loan && o) noexcept -> Loan &
  {
    if (this != &o) {
      abort();
      detail::relocate(l_, o.l_);
    }
    return *this;
  }
  Loan(const Loan &) = delete;
  auto operator=(const Loan &) -> Loan & = delete;

  [[nodiscard]] auto valid() const noexcept -> bool { return flux_loan_valid(raw()); }
  explicit operator bool() const noexcept { return valid(); }

  // Null when the payload is device memory: use device_ptr().
  auto data() noexcept -> void *
  {
    std::size_t n = 0;
    return flux_loan_data(&l_, &n);
  }
  // Null on a host channel.
  [[nodiscard]] auto device_ptr() const noexcept -> void *
  {
    return reinterpret_cast<void *>(  // NOLINT(*-reinterpret-cast,performance-no-int-to-ptr)
      static_cast<std::uintptr_t>(flux_loan_device_ptr(raw())));
  }
  // capacity() bytes, and both addresses at once.
  [[nodiscard]] auto memory() const noexcept -> Memory
  {
    return detail::memory_of(flux_loan_memory(raw()));
  }
  [[nodiscard]] auto image_layout() const noexcept -> std::optional<ImageLayout>
  {
    ImageLayout l{};
    return flux_loan_image_layout(raw(), &l) ? std::optional<ImageLayout>(l) : std::nullopt;
  }
  [[nodiscard]] auto dmabuf_fd() const noexcept -> int { return flux_loan_dmabuf_fd(raw()); }
  // The channel's cudaStream_t: queue the producing work on it, since the commit waits for it.
  [[nodiscard]] auto stream() const noexcept -> void * { return flux_loan_stream(raw()); }
  // Copies n host bytes from src to byte `at` of the payload: a plain copy into host memory, or a
  // copy queued on stream() into device memory, which the commit waits for. Pageable src is read
  // before this returns; page-locked src must stay unchanged until the commit or abort. False
  // past capacity(), or when the copy was not queued.
  [[nodiscard]] auto copy_from(std::size_t at, const void * src, std::size_t n) noexcept -> bool
  {
    return flux_loan_copy_from(&l_, at, static_cast<const std::uint8_t *>(src), n);
  }
  auto capacity() noexcept -> std::size_t
  {
    std::size_t n = 0;
    flux_loan_data(&l_, &n);
    return n;
  }
  // The slot's whole aux region, in host memory whatever the payload is. set_aux_len says how many
  // bytes the frame carries; past the region, the commit is TooLarge.
  auto aux() noexcept -> wire::Span<std::uint8_t>
  {
    std::size_t n = 0;
    std::uint8_t * p = flux_loan_aux(&l_, &n);
    return {p, n};
  }
  void set_aux_len(std::size_t n) noexcept { flux_loan_set_aux_len(&l_, n); }

  // The loan's handle on the process arena, for a Writer; empty without one.
  [[nodiscard]] auto heap() const noexcept -> wire::Heap
  {
    return detail::heap_of(flux_loan_arena(raw()));
  }

  auto commit() noexcept -> Published { return static_cast<Published>(flux_loan_commit(&l_)); }
  // Shrinks a one-dimensional loan to nbytes.
  auto commit(std::size_t nbytes) noexcept -> Published
  {
    return static_cast<Published>(flux_loan_commit_len(&l_, nbytes));
  }
  void abort() noexcept { flux_loan_abort(&l_); }

private:
  friend class detail::Channel;
  [[nodiscard]] auto raw() const noexcept -> const flux_loan * { return &l_; }
  flux_loan l_{};
};

namespace detail
{

// A subscription's hold on a signpost while it has no publisher: the publisher that comes up wakes
// it. Creates the signpost if absent.
class Watch
{
public:
  explicit Watch(const std::string & signpost)
  {
    require_abi();
    detail::check(flux_watch_open(signpost.c_str(), &w_));
  }
  ~Watch() { flux_watch_free(w_); }
  Watch(const Watch &) = delete;
  auto operator=(const Watch &) -> Watch & = delete;
  Watch(Watch &&) = delete;
  auto operator=(Watch &&) -> Watch & = delete;

  // 0 until the first publisher; it changes with every restart.
  [[nodiscard]] auto epoch() const noexcept -> std::uint32_t { return flux_watch_epoch(w_); }
  // Notes the epoch now, for wait() and an executor to wait until it moves. Returns it.
  [[nodiscard]] auto arm() const noexcept -> std::uint32_t { return flux_watch_arm(w_); }
  // What the last arm() or open saw.
  [[nodiscard]] auto armed() const noexcept -> std::uint32_t { return flux_watch_armed(w_); }
  // False only on a timeout. A negative timeout waits forever.
  [[nodiscard]] auto wait(std::int64_t timeout_ns) const noexcept -> bool
  {
    return flux_watch_wait(w_, timeout_ns);
  }
  [[nodiscard]] auto raw() const noexcept -> const flux_watch * { return w_; }

private:
  flux_watch * w_ = nullptr;
};

// One call at a time: a publish, loan, take or qos() that meets another thread's call is refused
// with Published::InUse, an empty result or Error, or waits after set_concurrent_publish(). A
// moved-from channel is empty: publish gives InvalidArgument, loan and take an empty result, the
// getters 0.
class Channel
{
public:
  // In-process, for tests and single-process pipelines.
  Channel(std::uint32_t slot_size, std::uint32_t slot_count)
  {
    require_abi();
    detail::check(flux_channel_new(slot_size, slot_count, &ch_));
  }

  // Error with Status::PublisherExists while another publisher of `name` is live.
  // A declared `stream` makes a GPU channel for its life. Each slot carries `aux_size` host bytes
  // beside its payload, up to FLUX_MAX_AUX_SIZE.
  static auto create(
    const std::string & name, std::uint32_t slot_size, std::uint32_t slot_count,
    std::uint64_t fingerprint = kNoSchema, MemoryPolicy mem = {},
    std::uint32_t max_subscribers = FLUX_DEFAULT_MAX_SUBSCRIBERS, const gpu::Stream & stream = {},
    std::uint32_t aux_size = 0) -> Channel
  {
    flux_publisher_config c = flux_publisher_config_default();
    c.slot_size = slot_size;
    c.slot_count = slot_count;
    c.max_subscribers = max_subscribers;
    c.aux_size = aux_size;
    return create_config(name, c, fingerprint, mem, stream);
  }

  // As create, with every publisher setting in `config` (from flux_publisher_config_default()).
  static auto create_config(
    const std::string & name, const flux_publisher_config & config,
    std::uint64_t fingerprint = kNoSchema, MemoryPolicy mem = {},
    const gpu::Stream & stream = {}) -> Channel
  {
    require_abi();
    flux_channel * ch = nullptr;
    detail::check(flux_channel_create(
      name.c_str(), &config, fingerprint, static_cast<std::int32_t>(mem), stream.raw(), &ch));
    return Channel(ch);
  }

  // Error with Status::NotReady until a publisher is up.
  static auto open(
    const std::string & name, std::uint64_t fingerprint = kNoSchema, MemoryPolicy mem = {},
    const gpu::Stream & stream = {}) -> Channel
  {
    require_abi();
    flux_channel * ch = nullptr;
    detail::check(flux_channel_open(
      name.c_str(), fingerprint, static_cast<std::int32_t>(mem), stream.raw(), &ch));
    return Channel(ch);
  }

  // Throws on a stream no channel takes, before there is a publisher to attach to.
  static void check_stream(const gpu::Stream & stream)
  {
    if (stream.declared()) {
      detail::check(flux_stream_check_channel(stream.raw()));
    }
  }

  // Through a watch, which arms it first. Once the watch has attached, a channel starts at its
  // publisher's oldest frame: they all came after this subscriber joined.
  static auto open(
    const Watch & watch, std::uint64_t fingerprint, const QoS & qos, MemoryPolicy mem = {},
    const gpu::Stream & stream = {}) -> Channel
  {
    flux_channel * ch = nullptr;
    detail::check(flux_channel_open_watched(
      watch.raw(), fingerprint, qos.q_, static_cast<std::int32_t>(mem), stream.raw(), &ch));
    return Channel(ch);
  }
  // As open(watch, ...), empty instead of Error(NotReady) while no publisher is up: an executor
  // asks on every pass, and a throw each time costs more than the attach.
  static auto open_if_ready(
    const Watch & watch, std::uint64_t fingerprint, const QoS & qos, MemoryPolicy mem = {},
    const gpu::Stream & stream = {}) -> std::optional<Channel>
  {
    flux_channel * ch = nullptr;
    const flux_status st = flux_channel_open_watched(
      watch.raw(), fingerprint, qos.q_, static_cast<std::int32_t>(mem), stream.raw(), &ch);
    if (st == FLUX_NOT_READY) {
      return std::nullopt;
    }
    detail::check(st);
    return Channel(ch);
  }

  ~Channel() { flux_channel_free(ch_); }
  Channel(Channel && o) noexcept : ch_(o.ch_) { o.ch_ = nullptr; }
  auto operator=(Channel && o) noexcept -> Channel &
  {
    if (this != &o) {
      flux_channel_free(ch_);
      ch_ = o.ch_;
      o.ch_ = nullptr;
    }
    return *this;
  }
  Channel(const Channel &) = delete;
  auto operator=(const Channel &) -> Channel & = delete;

  auto publish(const void * data, std::size_t n) noexcept -> Published
  {
    if (!ch_) {
      return Published::InvalidArgument;
    }
    return static_cast<Published>(
      flux_channel_publish(ch_, static_cast<const std::uint8_t *>(data), n));
  }
  auto publish(
    const void * data, DType dtype, const std::uint64_t * shape,
    std::size_t ndim) noexcept -> Published
  {
    if (!ch_) {
      return Published::InvalidArgument;
    }
    std::size_t n = dtype_size(dtype);
    for (std::size_t i = 0; i < ndim; ++i) {
      n *= shape[i];
    }
    return static_cast<Published>(flux_channel_publish_typed(
      ch_, static_cast<const std::uint8_t *>(data), n, static_cast<std::uint8_t>(dtype), shape,
      ndim));
  }
  auto publish(const void * data, DType dtype, std::initializer_list<std::uint64_t> shape) noexcept
    -> Published
  {
    return publish(data, dtype, shape.begin(), shape.size());
  }

  // Empty when every slot is borrowed or this is a subscriber.
  auto loan() noexcept -> Loan
  {
    Loan w;
    if (ch_) {
      (void)flux_channel_loan(ch_, &w.l_);
    }
    return w;
  }
  // The shape is checked at commit.
  auto loan(const std::uint64_t * shape, std::size_t ndim, DType dtype) noexcept -> Loan
  {
    Loan w;
    if (ch_) {
      (void)flux_channel_loan_typed(ch_, static_cast<std::uint8_t>(dtype), shape, ndim, &w.l_);
    }
    return w;
  }
  auto loan(std::initializer_list<std::uint64_t> shape, DType dtype) noexcept -> Loan
  {
    return loan(shape.begin(), shape.size(), dtype);
  }

  // The oldest frame newer than the cursor.
  auto take() noexcept -> Frame
  {
    Frame v;
    if (ch_) {
      (void)flux_channel_take(ch_, &v.v_);
    }
    return v;
  }
  // A negative timeout waits forever.
  auto take_blocking(std::int64_t timeout_ns) noexcept -> Frame
  {
    Frame v;
    if (ch_) {
      (void)flux_channel_take_blocking(ch_, timeout_ns, &v.v_);
    }
    return v;
  }

  void qos(const QoS & q)
  {
    if (!ch_) {
      throw Error(Status::InvalidArgument, "flux: this channel was moved from");
    }
    detail::check(flux_channel_set_qos(ch_, q.q_));
  }
  [[nodiscard]] auto qos() const noexcept -> QoS
  {
    return ch_ ? QoS(flux_channel_qos(ch_)) : QoS();
  }

  [[nodiscard]] auto refused() const noexcept -> Refused
  {
    return ch_ ? flux_channel_refused(ch_) : Refused{};
  }
  [[nodiscard]] auto fence_failed() const noexcept -> std::uint64_t
  {
    return ch_ ? flux_channel_fence_failed(ch_) : 0;
  }
  [[nodiscard]] auto fence_wait() const noexcept -> gpu::FenceWait
  {
    return ch_ ? flux_channel_fence_wait(ch_) : gpu::FenceWait{};
  }
  // Bounds each commit and release fence; zero, the default, for none. A wait that runs out counts
  // in fence_failed() and keeps its slot until the work is done.
  void set_fence_timeout(std::chrono::nanoseconds t) const noexcept
  {
    if (ch_) {
      flux_channel_set_fence_timeout(
        ch_, t.count() > 0 ? static_cast<std::uint64_t>(t.count()) : 0);
    }
  }
  void set_release_mode(gpu::ReleaseMode m) const noexcept
  {
    if (ch_) {
      flux_channel_set_release_mode(ch_, static_cast<std::int32_t>(m));
    }
  }
  // A publish or commit made inside a callback a flux executor runs waits for it to return.
  void set_commit_after_callback(bool on)
  {
    check(flux_channel_set_commit_after_callback(ch_, on));
  }
  // A call that meets another thread's waits for it, and loans may be committed on two threads.
  void set_concurrent_publish(bool on) { check(flux_channel_set_concurrent_publish(ch_, on)); }
  [[nodiscard]] auto device_backed() const noexcept -> bool
  {
    return ch_ && flux_channel_device_backed(ch_);
  }
  [[nodiscard]] auto ready() const noexcept -> bool { return ch_ && flux_channel_ready(ch_); }
  [[nodiscard]] auto can_borrow() const noexcept -> bool
  {
    return ch_ && flux_channel_can_borrow(ch_);
  }
  [[nodiscard]] auto lost() const noexcept -> std::uint64_t
  {
    return ch_ ? flux_channel_lost(ch_) : 0;
  }
  [[nodiscard]] auto dropped() const noexcept -> std::uint64_t
  {
    return ch_ ? flux_channel_dropped(ch_) : 0;
  }
  [[nodiscard]] auto subscriber_count() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_subscriber_count(ch_) : 0;
  }
  [[nodiscard]] auto attach_generation() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_attach_generation(ch_) : 0;
  }
  [[nodiscard]] auto resizes() const noexcept -> std::uint64_t
  {
    return ch_ ? flux_channel_resizes(ch_) : 0;
  }
  [[nodiscard]] auto orphaned() const noexcept -> bool { return ch_ && flux_channel_orphaned(ch_); }
  // Throws why takes find nothing until the publisher restarts: the restarted publisher refused
  // this subscriber, or a slot it added would not commit or lock as the memory policy asks.
  void check_attach()
  {
    if (ch_) {
      detail::check(flux_channel_attach_status(ch_));
    }
  }
  // The epoch check_attach() speaks of, read before that attach; 0 for none.
  [[nodiscard]] auto refused_epoch() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_refused_epoch(ch_) : 0;
  }
  [[nodiscard]] auto inherited() const noexcept -> bool
  {
    return ch_ && flux_channel_inherited(ch_);
  }
  [[nodiscard]] auto slot_size() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_slot_size(ch_) : 0;
  }
  [[nodiscard]] auto slot_count() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_slot_count(ch_) : 0;
  }
  [[nodiscard]] auto aux_size() const noexcept -> std::uint32_t
  {
    return ch_ ? flux_channel_aux_size(ch_) : 0;
  }
  [[nodiscard]] auto payload_readonly() const noexcept -> bool
  {
    return ch_ && flux_channel_payload_readonly(ch_);
  }
  [[nodiscard]] auto pages_committed() const noexcept -> bool
  {
    return ch_ && flux_channel_pages_committed(ch_);
  }
  [[nodiscard]] auto pages_locked() const noexcept -> bool
  {
    return ch_ && flux_channel_pages_locked(ch_);
  }

  [[nodiscard]] auto raw() const noexcept -> const flux_channel * { return ch_; }

private:
  explicit Channel(flux_channel * ch) noexcept : ch_(ch) {}
  flux_channel * ch_ = nullptr;
};

inline auto signpost_name(const std::string & key, std::uint64_t fingerprint = kNoSchema)
  -> std::string
{
  require_abi();
  std::string out(256, '\0');
  std::size_t len = 0;
  detail::check(flux_signpost_name(key.c_str(), fingerprint, out.data(), out.size(), &len));
  out.resize(len);
  return out;
}

}  // namespace detail

}  // namespace flux

#endif  // FLUX_CHANNEL_HPP
