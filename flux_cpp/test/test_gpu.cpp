// On the host GPU, skipped where there is none. The device writes and reads with the driver's
// memset and copy, so no kernel has to be compiled.
#include "flux/callback_scope.hpp"
#include "flux/channel.hpp"
#include "flux/executor.hpp"
#include "flux/join.hpp"
#include "flux/publisher.hpp"
#include "flux/subscription.hpp"
#include "flux_test/flux/blob.hpp"

#include <rclcpp/rclcpp.hpp>

#include <dlfcn.h>
#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

using MemsetAsync = int (*)(std::uint64_t, unsigned char, std::size_t, void *);
using CopyDtoH = int (*)(void *, std::uint64_t, std::size_t);
using HostFn = void (*)(void *);
using LaunchHostFunc = int (*)(void *, HostFn, void *);

struct Driver
{
  MemsetAsync memset = nullptr;
  CopyDtoH copy = nullptr;
  LaunchHostFunc host_func = nullptr;
};

auto driver() -> const Driver *
{
  static const Driver d = [] {
    Driver out;
    void * lib = dlopen("libcuda.so.1", RTLD_LAZY | RTLD_LOCAL);
    if (lib == nullptr) {
      return out;
    }
    // NOLINTBEGIN(*-reinterpret-cast): dlsym hands back an untyped address.
    out.memset = reinterpret_cast<MemsetAsync>(dlsym(lib, "cuMemsetD8Async"));
    out.copy = reinterpret_cast<CopyDtoH>(dlsym(lib, "cuMemcpyDtoH_v2"));
    out.host_func = reinterpret_cast<LaunchHostFunc>(dlsym(lib, "cuLaunchHostFunc"));
    // NOLINTEND(*-reinterpret-cast)
    return out;
  }();
  return d.memset != nullptr && d.copy != nullptr ? &d : nullptr;
}

auto addr(const void * p) -> std::uint64_t
{
  return reinterpret_cast<std::uintptr_t>(p);  // NOLINT(*-reinterpret-cast)
}

auto read_back(const void * device, std::size_t n) -> std::vector<unsigned char>
{
  std::vector<unsigned char> out(n);
  EXPECT_EQ(driver()->copy(out.data(), addr(device), n), 0);
  return out;
}

// Holds a stream's later work until the Gate goes (or 10 s pass, so a failing test cannot hang).
class Gate
{
public:
  explicit Gate(const flux::gpu::Stream & s)
  {
    EXPECT_EQ(driver()->host_func(s.native(), &Gate::hold, &open_), 0);
  }
  ~Gate() { open_ = true; }
  Gate(const Gate &) = delete;
  auto operator=(const Gate &) -> Gate & = delete;
  Gate(Gate &&) = delete;
  auto operator=(Gate &&) -> Gate & = delete;
  void open() { open_ = true; }

private:
  static void hold(void * p)
  {
    const auto & open = *static_cast<std::atomic<bool> *>(p);
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!open && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  std::atomic<bool> open_{false};
};

// The driver's error when it refuses to register the dmabuf mapping that holds `p` as flux
// registers a subscriber's slot (portable, device-mapped, read-only where the device supports it).
// None when the mapping is not a dmabuf's or registers.
auto dmabuf_registration_refused(const void * p) -> std::optional<int>
{
  std::ifstream maps("/proc/self/maps");
  std::uintptr_t lo = 0;
  std::uintptr_t hi = 0;
  bool found = false;
  std::string line;
  while (!found && std::getline(maps, line)) {
    std::size_t end = 0;
    lo = std::stoull(line, &end, 16);
    hi = std::stoull(line.substr(end + 1), nullptr, 16);
    found = lo <= addr(p) && addr(p) < hi && line.find("dmabuf") != std::string::npos;
  }
  void * lib = dlopen("libcuda.so.1", RTLD_LAZY | RTLD_LOCAL);
  if (!found || lib == nullptr) {
    return std::nullopt;
  }
  using DeviceGet = int (*)(int *, int);
  using Attribute = int (*)(int *, int, int);
  using Retain = int (*)(void **, int);
  using Release = int (*)(int);
  using Push = int (*)(void *);
  using Pop = int (*)(void **);
  using Register = int (*)(void *, std::size_t, unsigned);
  using Unregister = int (*)(void *);
  // NOLINTBEGIN(*-reinterpret-cast): dlsym hands back an untyped address.
  const auto device_get = reinterpret_cast<DeviceGet>(dlsym(lib, "cuDeviceGet"));
  const auto attribute = reinterpret_cast<Attribute>(dlsym(lib, "cuDeviceGetAttribute"));
  const auto retain = reinterpret_cast<Retain>(dlsym(lib, "cuDevicePrimaryCtxRetain"));
  const auto release = reinterpret_cast<Release>(dlsym(lib, "cuDevicePrimaryCtxRelease_v2"));
  const auto push = reinterpret_cast<Push>(dlsym(lib, "cuCtxPushCurrent_v2"));
  const auto pop = reinterpret_cast<Pop>(dlsym(lib, "cuCtxPopCurrent_v2"));
  const auto reg = reinterpret_cast<Register>(dlsym(lib, "cuMemHostRegister_v2"));
  const auto unreg = reinterpret_cast<Unregister>(dlsym(lib, "cuMemHostUnregister"));
  auto * base = reinterpret_cast<void *>(lo);
  // NOLINTEND(*-reinterpret-cast)
  int dev = 0;
  void * ctx = nullptr;
  if (device_get(&dev, 0) != 0 || retain(&ctx, dev) != 0) {
    return std::nullopt;
  }
  int read_only = 0;
  // CU_DEVICE_ATTRIBUTE_READ_ONLY_HOST_REGISTER_SUPPORTED
  EXPECT_EQ(attribute(&read_only, 113, dev), 0);
  // CU_MEMHOSTREGISTER_PORTABLE | DEVICEMAP, and READ_ONLY
  const unsigned flags = 0x1U | 0x2U | (read_only != 0 ? 0x8U : 0U);
  EXPECT_EQ(push(ctx), 0);
  const int rc = reg(base, hi - lo, flags);
  if (rc == 0) {
    EXPECT_EQ(unreg(base), 0);
  }
  EXPECT_EQ(pop(&ctx), 0);
  EXPECT_EQ(release(dev), 0);
  return rc != 0 ? std::optional<int>(rc) : std::nullopt;
}

auto all(const std::vector<unsigned char> & v, unsigned char b) -> bool
{
  for (const unsigned char x : v) {
    if (x != b) {
      return false;
    }
  }
  return true;
}

// The exit status of a shell command, and its standard output in out.
auto shell(const std::string & cmd, std::string & out) -> int
{
  FILE * p = popen(cmd.c_str(), "r");  // NOLINT(bugprone-command-processor): our own script
  if (p == nullptr) {
    return -1;
  }
  std::array<char, 256> buf{};
  while (std::fgets(buf.data(), buf.size(), p) != nullptr) {
    out += buf.data();
  }
  const int status = pclose(p);
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

auto unique_name(const char * test) -> std::string
{
  return flux::detail::signpost_name("/gpu" + std::to_string(getpid()) + "_" + test);
}

auto cuda_subscription() -> flux::SubscriptionOptions
{
  flux::SubscriptionOptions o;
  o.device = flux::Device::Cuda;
  return o;
}

// Four 64 KiB slots on the GPU.
auto cuda_slots() -> flux::PublisherOptions
{
  flux::PublisherOptions o;
  o.slot_size = 1 << 16;
  o.slot_count = 4;
  o.device = flux::Device::Cuda;
  return o;
}

class Gpu : public ::testing::Test
{
protected:
  // A GPU or IOMMU fault in the kernel log (scripts/kernel_log.sh) fails the run: one can leave no
  // CUDA error behind.
  static void SetUpTestSuite()
  {
    mark_.clear();
    readable_ = shell(FLUX_KERNEL_LOG " mark", mark_) == 0;
    if (!mark_.empty() && mark_.back() == '\n') {
      mark_.pop_back();
    }
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();  // rmw_zenoh aborts a process that exits with its context still up
    if (!readable_) {
      std::fputs("the kernel log is not readable without root; not judged by it\n", stderr);
      return;
    }
    std::string faults;
    EXPECT_EQ(shell(FLUX_KERNEL_LOG " check '" + mark_ + "' 2>&1", faults), 0) << faults;
  }

  void SetUp() override
  {
    platform_ = flux::gpu::probe();
    if (platform_.route == flux::gpu::Route::None || driver() == nullptr) {
      GTEST_SKIP() << "no GPU route: " << platform_.reason;
    }
  }
  flux::gpu::Platform platform_;
  static inline std::string mark_;
  static inline bool readable_ = false;
};

TEST_F(Gpu, TheProbeNamesTheRouteAndTheAttributes)
{
  RecordProperty("route", static_cast<int>(platform_.route));
  EXPECT_TRUE(platform_.reason.empty());
  EXPECT_GE(platform_.device, 0);
  EXPECT_EQ(flux::gpu::wedged(), 0);
}

TEST_F(Gpu, TheLegacyDefaultStreamIsRefused)
{
  EXPECT_THROW(flux::gpu::Stream::from_native(nullptr), flux::Error);
}

// What a kernel writes into a loan, after the commit's fence, both kinds of subscriber read.
TEST_F(Gpu, AFrameWrittenOnTheDeviceReachesHostAndDeviceSubscribers)
{
  const std::string name = unique_name("loan");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  ASSERT_NE(w.device_ptr(), nullptr);
  ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x6b, 4096, w.stream()), 0);
  ASSERT_EQ(w.commit(4096), flux::Published::Ok);
  EXPECT_EQ(pub.fence_wait().commit_waits, 1U);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  auto cpu = flux::detail::Channel::open(watch, flux::kNoSchema, q);
  flux::Frame v = cpu.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(v.device_ptr(), nullptr);
  EXPECT_EQ(static_cast<const unsigned char *>(v.data())[4095], 0x6b);
  v.release();

  auto dev =
    flux::detail::Channel::open(watch, flux::kNoSchema, q, {}, flux::gpu::Stream::create());
  v = dev.take();
  ASSERT_TRUE(v);
  ASSERT_NE(v.device_ptr(), nullptr);
  EXPECT_TRUE(all(read_back(v.device_ptr(), 4096), 0x6b));
  v.release();
  EXPECT_EQ(dev.fence_wait().release_waits, 1U);
  EXPECT_EQ(dev.fence_failed(), 0U);
}

// An integrated GPU's slot has both addresses, a discrete one's only the device's. As Python's
// test_a_cuda_loan_and_frame_give_their_memory_in_one_call.
TEST_F(Gpu, ACudaLoanAndFrameGiveTheirMemoryInOneCall)
{
  const std::string name = unique_name("memory");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  const int type = pub.device_backed() ? 2 : 3;
  const flux::Memory m = w.memory();
  EXPECT_EQ(m.device_type, type);
  EXPECT_EQ(m.device_id, 0);
  EXPECT_EQ(m.host_ptr, w.data());
  EXPECT_EQ(m.device_ptr, w.device_ptr());
  EXPECT_NE(m.device_ptr, nullptr);
  EXPECT_EQ(m.size, w.capacity());
  ASSERT_EQ(driver()->memset(addr(m.device_ptr), 0x6b, 4096, w.stream()), 0);
  ASSERT_EQ(w.commit(4096), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  for (const bool device : {false, true}) {
    auto sub = flux::detail::Channel::open(
      watch, flux::kNoSchema, q, {}, device ? flux::gpu::Stream::create() : flux::gpu::Stream{});
    flux::Frame v = sub.take();
    ASSERT_TRUE(v);
    const flux::Memory f = v.memory();
    EXPECT_EQ(f.device_type, device ? type : 1);
    EXPECT_EQ(f.host_ptr, v.data());
    EXPECT_EQ(f.device_ptr, v.device_ptr());
    EXPECT_EQ(f.size, 4096U);
  }
}

// Host bytes copied into a loan reach both kinds of subscriber, and a device subscriber copies
// them back to the host; the host route has a host payload, the device-handle route a device one.
TEST_F(Gpu, HostBytesCopiedIntoALoanAreCopiedBackByBothKindsOfSubscriber)
{
  const std::string name = unique_name("copy");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  std::vector<unsigned char> want(4096);
  for (std::size_t i = 0; i < want.size(); ++i) {
    want[i] = static_cast<unsigned char>(i * 7);
  }
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  EXPECT_FALSE(w.copy_from(w.capacity() - 1, want.data(), 2));
  ASSERT_TRUE(w.copy_from(0, want.data(), 1000));
  ASSERT_TRUE(w.copy_from(1000, want.data() + 1000, want.size() - 1000));
  ASSERT_EQ(w.commit(want.size()), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  for (const bool device : {false, true}) {
    auto sub = flux::detail::Channel::open(
      watch, flux::kNoSchema, q, {}, device ? flux::gpu::Stream::create() : flux::gpu::Stream{});
    flux::Frame v = sub.take();
    ASSERT_TRUE(v);
    std::vector<unsigned char> got(want.size());
    ASSERT_TRUE(v.copy_to(0, got.data(), got.size()));
    EXPECT_EQ(got, want) << "device " << device;
    EXPECT_FALSE(v.copy_to(want.size() - 1, got.data(), 2));
  }
}

// A loan of device memory aborted with work still queued on its stream, its channel dropped at
// once: that work must not land in device memory that is gone, which leaves a sticky
// CUDA_ERROR_LAUNCH_FAILED on the process and fails every later CUDA call.
TEST_F(Gpu, AnAbortedLoanWithWorkQueuedDoesNotOutliveItsMemory)
{
  constexpr std::size_t kBytes = std::size_t{64} << 20;
  flux_publisher_config c = flux_publisher_config_default();
  c.slot_size = c.max_slot_size = kBytes;
  c.slot_count = 2;
  for (int i = 0; i < 10; ++i) {
    auto pub = flux::detail::Channel::create_config(
      unique_name("abort") + std::to_string(i), c, flux::kNoSchema, {},
      flux::gpu::Stream::create());
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    ASSERT_NE(w.device_ptr(), nullptr);
    for (int k = 0; k < 20; ++k) {
      ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x6b, kBytes, w.stream()), 0);
    }
    w.abort();
  }
  EXPECT_EQ(flux::gpu::wedged(), 0);
  EXPECT_NO_THROW(flux::gpu::Stream::create());
}

// The aux bytes stay in host memory, whatever the payload is, for both kinds of subscriber.
TEST_F(Gpu, AuxBytesReachHostAndDeviceSubscribers)
{
  const std::string name = unique_name("aux");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, flux::kNoSchema, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create(), 64);
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  ASSERT_EQ(w.aux().size(), 64u);
  std::memset(w.aux().data(), 0x5a, 10);
  w.set_aux_len(10);
  ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x6b, 4096, w.stream()), 0);
  ASSERT_EQ(w.commit(4096), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  for (const bool device : {false, true}) {
    auto sub = flux::detail::Channel::open(
      watch, flux::kNoSchema, q, {}, device ? flux::gpu::Stream::create() : flux::gpu::Stream{});
    flux::Frame v = sub.take();
    ASSERT_TRUE(v);
    const auto aux = v.aux();
    ASSERT_EQ(aux.size(), 10u);
    for (const std::uint8_t b : aux) {
      EXPECT_EQ(b, 0x5a);
    }
  }
}

TEST_F(Gpu, PublisherAndSubscriptionTakeADevice)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_test");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_node";
  flux::Publisher pub(*node, topic, cuda_slots());
  flux::QoS q(4);
  q.transient_local(4);
  flux::Subscription sub(*node, topic, q, {}, cuda_subscription());
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x11, 64, w.stream()), 0);
  ASSERT_EQ(w.commit(64), flux::Published::Ok);
  flux::Frame v = sub.take_blocking(std::chrono::nanoseconds(1'000'000'000));
  ASSERT_TRUE(v);
  EXPECT_TRUE(all(read_back(v.device_ptr(), 64), 0x11));
  EXPECT_NE(v.stream(), nullptr);
  v.release();
  // The counters are as of the last take: a release is not a call into the subscription.
  EXPECT_FALSE(sub.take());
  EXPECT_EQ(sub.fence_wait().release_waits, 1U);
  EXPECT_EQ(sub.fence_failed(), 0U);
}

// A generated type's publisher that declares a stream keeps host slots: the device field goes to
// the GPU arena, and the small ones stay in the slot, for both kinds of subscriber. A CPU reader
// of device memory reads its own copy.
TEST_F(Gpu, ADeviceFieldGoesThroughTheGpuArena)
{
  using Blob = flux_test::flux_msg::Blob;
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_arena");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_arena";
  flux::Publisher pub(*node, topic, cuda_slots(), Blob::kFingerprint);
  EXPECT_FALSE(pub.device_backed());
  flux::QoS q(4);
  q.transient_local(4);
  flux::Subscription gpu(*node, topic, q, {}, cuda_subscription(), Blob::kFingerprint);
  flux::Subscription cpu(*node, topic, q, {}, {}, Blob::kFingerprint);
  // The second frame reaches past the chunks the subscriber imported for the first.
  for (const auto & [bytes, fill] :
       {std::pair<std::size_t, unsigned char>{3 << 20, 0x41}, {40 << 20, 0x42}}) {
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    Blob::Builder b(w);
    b.set__name("frame");
    const flux::wire::DeviceSpan<std::uint8_t> d = b.alloc_device__data(bytes);
    ASSERT_EQ(d.size(), bytes);
    ASSERT_EQ(driver()->memset(addr(d.data()), fill, bytes, w.stream()), 0);
    ASSERT_EQ(b.commit__(), flux::Published::Ok);

    flux::Frame v = gpu.take_blocking(std::chrono::nanoseconds(1'000'000'000));
    ASSERT_TRUE(v);
    const Blob::View m(v);
    EXPECT_EQ(m.name(), "frame");
    const flux::wire::DeviceSpan<const std::uint8_t> got = m.data__device();
    ASSERT_EQ(got.size(), bytes);
    EXPECT_TRUE(all(read_back(got.data(), bytes), fill));
    EXPECT_TRUE(m.ok__());
    v.release();

    flux::Frame c = cpu.take_blocking(std::chrono::nanoseconds(1'000'000'000));
    ASSERT_TRUE(c);
    const Blob::View h(c);
    EXPECT_EQ(h.name(), "frame");
    EXPECT_TRUE(h.data__device().empty());
    ASSERT_EQ(h.data().size(), bytes);
    EXPECT_EQ(h.data()[0], fill);
    EXPECT_EQ(h.data()[bytes - 1], fill);
    EXPECT_TRUE(h.ok__());
  }
  EXPECT_EQ(gpu.fence_failed(), 0U);
}

// Each device field of a frame is a block of its own, nested ones too, and a CPU reader finds
// every one in its copy.
TEST_F(Gpu, EveryDeviceBlockOfAFrameReachesACpuReader)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("arena_blocks");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  Blob::Builder b(w);
  const auto data = b.alloc_device__data(5000);
  ASSERT_EQ(driver()->memset(addr(data.data()), 0x21, 5000, w.stream()), 0);
  const auto items = b.alloc__items(3);
  for (std::size_t i = 0; i < items.size(); ++i) {
    const auto ids = items[i].alloc_device__ids(100 * (i + 1));
    ASSERT_EQ(ids.size(), 100 * (i + 1));
    const auto fill = static_cast<unsigned char>(0x30 + i);
    ASSERT_EQ(driver()->memset(addr(ids.data()), fill, ids.size() * 2, w.stream()), 0);
  }
  ASSERT_EQ(b.commit__(), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  auto cpu = flux::detail::Channel::open(watch, Blob::kFingerprint, q);
  flux::Frame v = cpu.take();
  ASSERT_TRUE(v);
  const Blob::View m(v);
  ASSERT_EQ(m.data().size(), 5000u);
  EXPECT_EQ(m.data()[4999], 0x21);
  ASSERT_EQ(m.items__size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    const auto ids = m.items(i).ids();
    ASSERT_EQ(ids.size(), 100 * (i + 1));
    const auto fill = static_cast<std::uint16_t>((0x30 + i) * 0x101);
    EXPECT_EQ(ids[0], fill);
    EXPECT_EQ(ids[ids.size() - 1], fill);
  }
  EXPECT_TRUE(m.ok__());
  // A second View of the same frame reads the same copy.
  const Blob::View again(v);
  EXPECT_EQ(again.items(2).ids()[299], static_cast<std::uint16_t>(0x32 * 0x101));
}

// The same frame read on the device: each nested device field is found in place, at its own
// device address.
TEST_F(Gpu, EveryDeviceBlockOfAFrameReachesAGpuReader)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("arena_blocks_gpu");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  Blob::Builder b(w);
  const auto data = b.alloc_device__data(5000);
  ASSERT_EQ(driver()->memset(addr(data.data()), 0x21, 5000, w.stream()), 0);
  const auto items = b.alloc__items(3);
  for (std::size_t i = 0; i < items.size(); ++i) {
    const auto ids = items[i].alloc_device__ids(100 * (i + 1));
    ASSERT_EQ(ids.size(), 100 * (i + 1));
    const auto fill = static_cast<unsigned char>(0x30 + i);
    ASSERT_EQ(driver()->memset(addr(ids.data()), fill, ids.size() * 2, w.stream()), 0);
  }
  ASSERT_EQ(b.commit__(), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  const flux::gpu::Stream stream = flux::gpu::Stream::create();
  auto gpu = flux::detail::Channel::open(watch, Blob::kFingerprint, q, {}, stream);
  flux::Frame v = gpu.take();
  ASSERT_TRUE(v);
  const Blob::View m(v);
  const auto d = m.data__device();
  ASSERT_EQ(d.size(), 5000u);
  ASSERT_TRUE(stream.wait());
  EXPECT_TRUE(all(read_back(d.data(), d.size()), 0x21));
  ASSERT_EQ(m.items__size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    const auto ids = m.items(i).ids__device();
    ASSERT_EQ(ids.size(), 100 * (i + 1)) << i;
    EXPECT_TRUE(all(read_back(ids.data(), ids.size() * 2), static_cast<unsigned char>(0x30 + i)))
      << i;
  }
  EXPECT_TRUE(m.ok__());
}

// An aborted loan's queued device work may still run after its block is freed. Another channel,
// on another stream, that is handed the block next must not have its frame written over by it.
// `refused`: the loan ends in a commit it refuses, not in its destructor.
void late_work_does_not_reach_the_next_owner(bool refused)
{
  using Blob = flux_test::flux_msg::Blob;
  constexpr std::size_t kBytes = 1 << 20;
  const flux::gpu::Stream first = flux::gpu::Stream::create();
  const flux::gpu::Stream second = flux::gpu::Stream::create();
  auto a = flux::detail::Channel::create(
    unique_name("late_a"), 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS, first);
  const std::string b_name = unique_name("late_b");
  auto b = flux::detail::Channel::create(
    b_name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS, second);

  Gate gate(first);
  const void * aborted = nullptr;
  {
    flux::Loan w = a.loan();
    ASSERT_TRUE(w);
    Blob::Builder build(w);
    const auto d = build.alloc_device__data(kBytes);
    aborted = d.data();
    ASSERT_EQ(driver()->memset(addr(d.data()), 0xAA, kBytes, first.native()), 0);
    if (refused) {
      ASSERT_EQ(w.commit(std::size_t{1} << 40), flux::Published::TooLarge);
    }
  }
  // The next claim of that slot frees its block; an aborted slot waits behind the empty ones.
  for (int i = 0; i < 4; ++i) {
    const flux::Loan again = a.loan();
  }

  flux::Loan w = b.loan();
  ASSERT_TRUE(w);
  Blob::Builder build(w);
  const auto d = build.alloc_device__data(kBytes);
  EXPECT_NE(static_cast<const void *>(d.data()), aborted)
    << "the aborted loan's block was handed out while its work was queued";
  ASSERT_EQ(driver()->memset(addr(d.data()), 0x55, kBytes, second.native()), 0);
  ASSERT_EQ(build.commit__(), flux::Published::Ok);
  gate.open();
  ASSERT_TRUE(first.wait());

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(b_name);
  auto cpu = flux::detail::Channel::open(watch, Blob::kFingerprint, q);
  const flux::Frame v = cpu.take();
  ASSERT_TRUE(v);
  const Blob::View m(v);
  ASSERT_EQ(m.data().size(), kBytes);
  EXPECT_EQ(m.data()[0], 0x55);
  EXPECT_EQ(m.data()[kBytes - 1], 0x55);
}

TEST_F(Gpu, AnAbortedLoansLateWorkDoesNotReachTheNextOwnerOfItsBlock)
{
  late_work_does_not_reach_the_next_owner(false);
}

TEST_F(Gpu, ARefusedCommitsLateWorkDoesNotReachTheNextOwnerOfItsBlock)
{
  late_work_does_not_reach_the_next_owner(true);
}

// A slot's device block is freed when the slot is claimed again: frames that add up to more than
// the arena all go out.
TEST_F(Gpu, DeviceBlocksGoBackWithTheirSlots)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("arena_reuse");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  for (int i = 0; i < 40; ++i) {
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    Blob::Builder b(w);
    ASSERT_EQ(b.alloc_device__data(std::size_t{40} << 20).size(), std::size_t{40} << 20) << i;
    ASSERT_EQ(b.commit__(), flux::Published::Ok) << i;
  }
}

namespace
{

// A CPU publisher's fields, in its slot and wherever its Alloc puts the rest, reach a GPU reader
// on the device. A discrete GPU reads its copies, which the take and the View made; an integrated
// GPU reads the slot and the arena in place, through their registrations.
void expect_cpu_fields_on_device(
  flux::detail::Channel & pub, const std::string & name, bool in_slot)
{
  using Blob = flux_test::flux_msg::Blob;
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  Blob::Builder b(w);
  const auto data = b.alloc__data(std::size_t{3} << 20);
  ASSERT_EQ(data.size(), std::size_t{3} << 20);
  std::memset(data.data(), 0x5a, data.size());
  // More blocks than a slot's header lists, so the list is in the arena too.
  std::array<std::size_t, 16> lens{10, 100'000, 20};
  std::fill(lens.begin() + 3, lens.end(), 5);
  const auto items = b.alloc__items(lens.size());
  for (std::size_t i = 0; i < lens.size(); ++i) {
    const auto ids = items[i].alloc__ids(lens.at(i));
    ASSERT_EQ(ids.size(), lens.at(i));
    for (auto & x : ids) {
      x = static_cast<std::uint16_t>(0x100 + i);
    }
  }
  ASSERT_EQ(b.commit__(), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  const flux::gpu::Stream stream = flux::gpu::Stream::create();
  auto gpu = flux::detail::Channel::open(watch, Blob::kFingerprint, q, {}, stream);
  flux::Frame v = gpu.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(v.heap().empty(), in_slot);
  const Blob::View m(v);
  const auto d = m.data__device();
  ASSERT_EQ(d.size(), data.size());
  ASSERT_TRUE(stream.wait());
  EXPECT_TRUE(all(read_back(d.data(), d.size()), 0x5a));
  ASSERT_EQ(m.items__size(), lens.size());
  for (std::size_t i = 0; i < lens.size(); ++i) {
    const auto ids = m.items(i).ids__device();
    ASSERT_EQ(ids.size(), lens.at(i)) << i;
    const std::vector<unsigned char> got = read_back(ids.data(), ids.size() * 2);
    std::vector<std::uint16_t> back(ids.size());
    std::memcpy(back.data(), got.data(), got.size());
    for (const std::uint16_t x : back) {
      ASSERT_EQ(x, 0x100 + i) << i;
    }
  }
  EXPECT_TRUE(m.ok__());
}

}  // namespace

TEST_F(Gpu, EveryCpuFieldOfAFrameReachesAGpuReader)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("cpu_fields");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS);
  expect_cpu_fields_on_device(pub, name, false);
}

// Frames whose arena fields sit further and further in reach a GPU reader; on an integrated GPU
// the arena is registered again, further, and the views taken before still read theirs.
TEST_F(Gpu, ArenaFieldsFurtherInReachAGpuReader)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("cpu_fields_further");
  auto pub = flux::detail::Channel::create(
    name, 1 << 16, 4, Blob::kFingerprint, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS);
  const flux::gpu::Stream stream = flux::gpu::Stream::create();
  flux::detail::Watch watch(name);
  auto gpu =
    flux::detail::Channel::open(watch, Blob::kFingerprint, flux::QoS(4).max_borrow(3), {}, stream);
  const std::array<std::size_t, 3> mib{1, 3, 9};
  std::vector<flux::Frame> views;
  for (const std::size_t n : mib) {
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    Blob::Builder b(w);
    const auto data = b.alloc__data(n << 20);
    ASSERT_EQ(data.size(), n << 20);
    std::memset(data.data(), static_cast<int>(n), data.size());
    ASSERT_EQ(b.commit__(), flux::Published::Ok);
    views.push_back(gpu.take());
    ASSERT_TRUE(views.back()) << n;
    EXPECT_FALSE(views.back().heap().empty()) << n;
  }
  for (std::size_t i = 0; i < views.size(); ++i) {
    const Blob::View m(views[i]);
    const auto d = m.data__device();
    ASSERT_EQ(d.size(), mib.at(i) << 20) << i;
    ASSERT_TRUE(stream.wait());
    EXPECT_TRUE(all(read_back(d.data(), d.size()), static_cast<unsigned char>(mib.at(i)))) << i;
  }
}

// Alloc::Slot keeps every field in the slot, which an integrated GPU reads in place.
TEST_F(Gpu, EveryCpuFieldOfASlotFrameReachesAGpuReader)
{
  using Blob = flux_test::flux_msg::Blob;
  const std::string name = unique_name("cpu_slot_fields");
  flux_publisher_config c = flux_publisher_config_default();
  c.alloc = FLUX_ALLOC_SLOT;
  c.slot_count = 4;
  auto pub = flux::detail::Channel::create_config(name, c, Blob::kFingerprint);
  EXPECT_EQ(pub.slot_size(), std::uint32_t{4} << 20);
  expect_cpu_fields_on_device(pub, name, true);
}

// A raw tensor loan's channel keeps its device payload: the type registered nothing.
TEST_F(Gpu, AnUnregisteredFingerprintKeepsTheDevicePayload)
{
  if (platform_.route != flux::gpu::Route::DeviceHandle) {
    GTEST_SKIP() << "a host payload is the only one here";
  }
  auto pub = flux::detail::Channel::create(
    unique_name("raw"), 1 << 16, 4, 0x1234, {}, FLUX_DEFAULT_MAX_SUBSCRIBERS,
    flux::gpu::Stream::create());
  EXPECT_TRUE(pub.device_backed());
}

// An image slot is a dmabuf of its own, which a CPU and a GPU subscriber both read.
TEST_F(Gpu, AnImageSlotReachesACpuAndAGpuSubscriber)
{
  if (!platform_.integrated) {
    GTEST_SKIP() << "image slots need an integrated GPU";
  }
  flux_publisher_config c = flux_publisher_config_default();
  c.alloc = FLUX_ALLOC_SLOT;
  c.slot_size = 3 << 20;
  c.slot_count = 4;
  c.image_slots = FLUX_IMAGE_SLOTS_ON;
  const std::string name = unique_name("image");
  auto pub = flux::detail::Channel::create_config(name, c, flux::kNoSchema);
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  EXPECT_EQ(w.capacity(), std::size_t{4} << 20);
  std::memset(w.data(), 0x5c, 4096);
  ASSERT_EQ(w.commit(4096), flux::Published::Ok);

  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  auto cpu = flux::detail::Channel::open(watch, flux::kNoSchema, q);
  flux::Frame v = cpu.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(static_cast<const unsigned char *>(v.data())[4095], 0x5c);
  const void * mapped = v.data();
  v.release();
  auto dev =
    flux::detail::Channel::open(watch, flux::kNoSchema, q, {}, flux::gpu::Stream::create());
  v = dev.take();
  if (!v && dev.refused().fence > 0) {
    if (const auto rc = dmabuf_registration_refused(mapped)) {
      GTEST_SKIP() << "the driver refuses to register a subscriber's dmabuf mapping of an image "
                      "slot (CUDA error "
                   << *rc << ")";
    }
  }
  ASSERT_TRUE(v);
  ASSERT_NE(v.device_ptr(), nullptr);
  EXPECT_TRUE(all(read_back(v.device_ptr(), 4096), 0x5c));
}

// A declared format sizes the slot and gives both ends the layout and the slot's dmabuf.
TEST_F(Gpu, AnImageFormatReachesTheSubscriber)
{
  if (!platform_.integrated) {
    GTEST_SKIP() << "image slots need an integrated GPU";
  }
  flux_publisher_config c = flux_publisher_config_default();
  c.alloc = FLUX_ALLOC_SLOT;
  c.slot_count = 4;
  c.image_slots = FLUX_IMAGE_SLOTS_ON;
  c.image_encoding = FLUX_IMAGE_NV12;
  c.image_width = 1920;
  c.image_height = 1200;
  const std::string name = unique_name("image_fmt");
  auto pub = flux::detail::Channel::create_config(name, c, flux::kNoSchema);
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  const auto l = w.image_layout();
  ASSERT_TRUE(l.has_value());
  EXPECT_EQ(l->planes, 2U);
  EXPECT_EQ(l->pitch[0], 2048U);
  EXPECT_EQ(l->offset[1], 2048U * 1200U);
  EXPECT_GE(w.dmabuf_fd(), 0);
  ASSERT_EQ(w.commit(l->bytes), flux::Published::Ok);
  flux::QoS q(4);
  q.transient_local(4);
  flux::detail::Watch watch(name);
  auto sub = flux::detail::Channel::open(watch, flux::kNoSchema, q);
  flux::Frame v = sub.take();
  ASSERT_TRUE(v);
  ASSERT_TRUE(v.image_layout().has_value());
  EXPECT_EQ(v.image_layout()->bytes, l->bytes);
  EXPECT_GE(v.dmabuf_fd(), 0);
  c.image_encoding = 99;
  EXPECT_THROW(
    flux::detail::Channel::create_config(name + "_bad", c, flux::kNoSchema), flux::Error);
}

// The options carry image_slots to the publisher.
TEST_F(Gpu, PublisherOptionsMakeImageSlots)
{
  if (!platform_.integrated) {
    GTEST_SKIP() << "image slots need an integrated GPU";
  }
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_image_options");
  flux::PublisherOptions o;
  o.alloc = flux::Alloc::Slot;
  o.slot_size = 3 << 20;
  o.image_slots = flux::ImageSlots::On;
  auto pub = flux::create_publisher(*node, "/gpu" + std::to_string(getpid()) + "_image", o);
  flux::Loan w = pub->loan();
  ASSERT_TRUE(w);
  EXPECT_EQ(w.capacity(), std::size_t{4} << 20);
  EXPECT_FALSE(w.image_layout().has_value());
  w.abort();
  o.slot_size = 0;
  o.image_encoding = flux::ImageEncoding::Bgra8;
  o.image_width = 848;
  o.image_height = 480;
  auto bgra = flux::create_publisher(*node, "/gpu" + std::to_string(getpid()) + "_image_bgra", o);
  flux::Loan b = bgra->loan();
  ASSERT_TRUE(b);
  ASSERT_TRUE(b.image_layout().has_value());
  EXPECT_EQ(b.image_layout()->pitch[0], 3584U);
  b.abort();
  o.image_slots = flux::ImageSlots::Off;
  EXPECT_THROW(
    flux::create_publisher(*node, "/gpu" + std::to_string(getpid()) + "_image_off", o),
    flux::Error);
  o.image_slots = flux::ImageSlots::On;
  o.alloc = flux::Alloc::Arena;
  EXPECT_THROW(
    flux::create_publisher(*node, "/gpu" + std::to_string(getpid()) + "_image_arena", o),
    flux::Error);
}

// The options' device declares the stream, as the Device constructor does.
TEST_F(Gpu, PublisherOptionsDeclareTheStreamOfTheirDevice)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_options");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_options";
  flux::PublisherOptions o;
  o.slot_size = 1 << 16;
  o.slot_count = 4;
  o.device = flux::Device::Cuda;
  auto cuda = flux::create_publisher(*node, topic + "_cuda", o);
  flux::Loan w = cuda->loan();
  ASSERT_TRUE(w);
  EXPECT_NE(w.device_ptr(), nullptr);
  w.abort();
  o.device = flux::Device::Cpu;
  auto host = flux::create_publisher(*node, topic + "_host", o);
  flux::Loan h = host->loan();
  ASSERT_TRUE(h);
  EXPECT_EQ(h.device_ptr(), nullptr);
}

// As Python's test_a_stream_of_the_callers_is_declared.
TEST_F(Gpu, AStreamOfTheCallersIsDeclared)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_own_stream");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_own_stream";
  const auto writes = flux::gpu::Stream::create();
  const auto reads = flux::gpu::Stream::create();
  flux::PublisherOptions o;
  o.slot_size = 1 << 16;
  o.slot_count = 4;
  o.stream = flux::gpu::Stream::from_native(writes.native());
  flux::Publisher pub(*node, topic, o);
  EXPECT_EQ(pub.stream(), writes.native());
  flux::SubscriptionOptions so;
  so.stream = flux::gpu::Stream::from_native(reads.native());
  flux::Subscription sub(*node, topic, flux::QoS(4), {}, so);
  EXPECT_EQ(sub.stream(), reads.native());

  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  EXPECT_EQ(w.stream(), writes.native());
  ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x33, 64, writes.native()), 0);
  ASSERT_EQ(w.commit(64), flux::Published::Ok);
  EXPECT_EQ(pub.fence_wait().commit_waits, 1U);
  flux::Frame v = sub.take_blocking(std::chrono::seconds(1));
  ASSERT_TRUE(v);
  EXPECT_EQ(v.stream(), reads.native());
  EXPECT_TRUE(all(read_back(v.device_ptr(), 64), 0x33));

  o.stream = {};
  flux::Publisher host(*node, topic + "_host", o);
  EXPECT_EQ(host.stream(), nullptr);
}

// As Python's test_a_channel_refuses_the_per_thread_stream.
TEST_F(Gpu, AChannelRefusesThePerThreadStream)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_per_thread");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_per_thread";
  const auto current = flux::gpu::Stream::create();  // leaves a context current
  // CUDA defines cudaStreamPerThread as the address 2.
  void * handle = reinterpret_cast<void *>(2);  // NOLINT(*-reinterpret-cast,performance-*)
  const auto per_thread = flux::gpu::Stream::from_native(handle);
  const auto refused = [](const auto & make) {
    try {
      make();
    } catch (const flux::Error & e) {
      return e.status() == flux::Status::InvalidArgument;
    }
    return false;
  };
  flux::PublisherOptions o;
  o.stream = per_thread;
  EXPECT_TRUE(refused([&] { flux::Publisher(*node, topic, o); }));
  // With no publisher up: at once, not when one appears.
  flux::SubscriptionOptions so;
  so.stream = per_thread;
  EXPECT_TRUE(refused([&] { flux::Subscription(*node, topic, flux::QoS(4), {}, so); }));
}

TEST_F(Gpu, ABoundedFenceWaitsForWorkThatEndsInTime)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_bound");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_bound";
  flux::Publisher pub(*node, topic, cuda_slots());
  pub.set_fence_timeout(std::chrono::seconds(5));
  flux::QoS q(4);
  q.transient_local(4);
  flux::Subscription sub(*node, topic, q, {}, cuda_subscription());
  sub.set_fence_timeout(std::chrono::seconds(5));
  flux::Loan w = pub.loan();
  ASSERT_TRUE(w);
  ASSERT_EQ(driver()->memset(addr(w.device_ptr()), 0x22, 64, w.stream()), 0);
  ASSERT_EQ(w.commit(64), flux::Published::Ok);
  flux::Frame v = sub.take_blocking(std::chrono::nanoseconds(1'000'000'000));
  ASSERT_TRUE(v);
  EXPECT_TRUE(all(read_back(v.device_ptr(), 64), 0x22));
  v.release();
  EXPECT_FALSE(sub.take());
  EXPECT_EQ(pub.fence_failed(), 0U);
  EXPECT_EQ(sub.fence_failed(), 0U);
  EXPECT_EQ(sub.fence_wait().release_waits, 1U);
}

TEST_F(Gpu, ADeferredReleaseReturnsTheSlotOnceTheDeviceIsDone)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_deferred");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_deferred";
  flux::Publisher pub(*node, topic, cuda_slots());
  flux::QoS q(4);
  q.transient_local(4);
  q.max_borrow(1);
  flux::Subscription sub(*node, topic, q, {}, cuda_subscription());
  sub.set_release_mode(flux::gpu::ReleaseMode::Deferred);
  for (const unsigned char b : {0x31, 0x32}) {
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    ASSERT_EQ(driver()->memset(addr(w.device_ptr()), b, 64, w.stream()), 0);
    ASSERT_EQ(w.commit(64), flux::Published::Ok);
  }
  flux::Frame v = sub.take_blocking(std::chrono::nanoseconds(1'000'000'000));
  ASSERT_TRUE(v);
  EXPECT_TRUE(all(read_back(v.device_ptr(), 64), 0x31));
  v.release();
  // max_borrow 1: the second take needs the first slot back, which the take reaps once done.
  flux::Frame next = sub.take_blocking(std::chrono::nanoseconds(1'000'000'000));
  ASSERT_TRUE(next);
  EXPECT_TRUE(all(read_back(next.device_ptr(), 64), 0x32));
  EXPECT_EQ(sub.fence_wait().release_waits, 0U);
  EXPECT_EQ(sub.fence_failed(), 0U);
}

// commit_after_callback over GPU memory: four slots, each frame with a block of the GPU arena or,
// without `arena`, in a slot that is device memory itself.
class HeldOnGpu
{
public:
  static constexpr std::size_t kBytes = 1 << 16;

  HeldOnGpu(const std::string & name, bool arena)
  : arena_(arena),
    pub_(flux::detail::Channel::create(
      name, kBytes, 4, type(arena), {}, FLUX_DEFAULT_MAX_SUBSCRIBERS, stream_)),
    watch_(name),
    sub_(flux::detail::Channel::open(watch_, type(arena), depth(), {}, flux::gpu::Stream::create()))
  {
    pub_.set_commit_after_callback(true);
  }

  auto publish(unsigned char fill) -> flux::Published
  {
    flux::Loan w = pub_.loan();
    if (!w) {
      return flux::Published::Backpressure;
    }
    if (arena_) {
      Blob::Builder b(w);
      const auto d = b.alloc_device__data(kBytes);
      EXPECT_EQ(d.size(), kBytes);
      EXPECT_EQ(driver()->memset(addr(d.data()), fill, kBytes, w.stream()), 0);
      return b.commit__();
    }
    EXPECT_EQ(driver()->memset(addr(w.device_ptr()), fill, kBytes, w.stream()), 0);
    return w.commit(kBytes);
  }

  // The fill of every frame there is to take, 0 for one whose bytes differ.
  auto taken() -> std::vector<int>
  {
    std::vector<int> out;
    while (const flux::Frame v = sub_.take()) {
      const void * p = arena_ ? Blob::View(v).data__device().data() : v.device_ptr();
      const std::vector<unsigned char> got = read_back(p, kBytes);
      out.push_back(all(got, got[0]) ? got[0] : 0);
    }
    return out;
  }

  auto channel() -> flux::detail::Channel & { return pub_; }
  auto stream() -> const flux::gpu::Stream & { return stream_; }

private:
  using Blob = flux_test::flux_msg::Blob;

  static auto type(bool arena) -> std::uint64_t
  {
    return arena ? Blob::kFingerprint : flux::kNoSchema;
  }
  static auto depth() -> flux::QoS
  {
    flux::QoS q(4);
    q.transient_local(4);
    return q;
  }

  bool arena_;
  flux::gpu::Stream stream_ = flux::gpu::Stream::create();
  flux::detail::Channel pub_;
  flux::detail::Watch watch_;
  flux::detail::Channel sub_;
};

TEST_F(Gpu, FramesHeldInACallbackReachADeviceSubscriberOnceItReturns)
{
  for (const bool arena : {false, true}) {
    HeldOnGpu ch(unique_name(arena ? "held_arena" : "held_slot"), arena);
    {
      const flux::CallbackScope scope;
      ASSERT_EQ(ch.publish(1), flux::Published::Ok);
      ASSERT_EQ(ch.publish(2), flux::Published::Ok);
      EXPECT_TRUE(ch.taken().empty());
    }
    EXPECT_EQ(ch.taken(), (std::vector<int>{1, 2})) << "arena " << arena;
  }
}

// Every commit past the slots gets the slot of the oldest held frame at once: that frame's device
// work ended before its commit returned.
TEST_F(Gpu, ACallbackPastItsSlotsDropsItsOldestDeviceFrames)
{
  for (const bool arena : {false, true}) {
    HeldOnGpu ch(unique_name(arena ? "past_arena" : "past_slot"), arena);
    {
      const flux::CallbackScope scope;
      for (int i = 1; i <= 10; ++i) {
        ASSERT_EQ(ch.publish(static_cast<unsigned char>(i)), flux::Published::Ok)
          << "arena " << arena << " frame " << i;
      }
    }
    EXPECT_EQ(ch.taken(), (std::vector<int>{7, 8, 9, 10})) << "arena " << arena;
    EXPECT_EQ(ch.channel().dropped(), 6U) << "arena " << arena;
  }
}

// Work of the callback's own, queued on the stream after the commits, does not keep a dropped
// frame's slot.
TEST_F(Gpu, ADroppedDeviceFramesSlotDoesNotWaitForLaterWorkOnTheStream)
{
  HeldOnGpu ch(unique_name("busy"), true);
  const flux::CallbackScope scope;
  for (int i = 0; i < 4; ++i) {
    ASSERT_EQ(ch.publish(0x70), flux::Published::Ok);
  }
  const Gate gate(ch.stream());
  const flux::Loan w = ch.channel().loan();
  EXPECT_TRUE(w);
  EXPECT_EQ(ch.channel().dropped(), 1U);
}

TEST_F(Gpu, AFailedCallbackGivesItsDeviceFramesSlotsBack)
{
  for (const bool arena : {false, true}) {
    HeldOnGpu ch(unique_name(arena ? "failed_arena" : "failed_slot"), arena);
    for (int round = 0; round < 10; ++round) {
      try {
        const flux::CallbackScope scope;
        for (int i = 0; i < 4; ++i) {
          ASSERT_EQ(ch.publish(0x70), flux::Published::Ok) << "arena " << arena << " " << round;
        }
        throw std::runtime_error("callback");
      } catch (const std::runtime_error &) {
      }
      EXPECT_TRUE(ch.taken().empty());
    }
    EXPECT_EQ(ch.channel().dropped(), 0U) << "arena " << arena;
    ASSERT_EQ(ch.publish(3), flux::Published::Ok);
    EXPECT_EQ(ch.taken(), (std::vector<int>{3})) << "arena " << arena;
  }
}

// publish() of host bytes into device slots goes the same way.
TEST_F(Gpu, HostBytesPublishedToTheDeviceInACallbackAreHeld)
{
  HeldOnGpu ch(unique_name("held_bytes"), false);
  const auto publish = [&](unsigned char b) {
    const std::vector<unsigned char> bytes(HeldOnGpu::kBytes, b);
    return ch.channel().publish(bytes.data(), bytes.size());
  };
  try {
    const flux::CallbackScope scope;
    ASSERT_EQ(publish(0x70), flux::Published::Ok);
    throw std::runtime_error("callback");
  } catch (const std::runtime_error &) {
  }
  {
    const flux::CallbackScope scope;
    for (unsigned char i = 1; i <= 6; ++i) {
      ASSERT_EQ(publish(i), flux::Published::Ok) << int{i};
    }
    EXPECT_TRUE(ch.taken().empty());
  }
  EXPECT_EQ(ch.taken(), (std::vector<int>{3, 4, 5, 6}));
}

// The latest input's device frame stays readable through the runs, and the publisher goes on
// meanwhile.
TEST_F(Gpu, AJoinKeepsItsLatestDeviceFrameThroughTheRuns)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("flux_gpu_join");
  const std::string topic = "/gpu" + std::to_string(getpid()) + "_join";
  flux::Publisher image(*node, topic + "_image", cuda_slots());
  flux::Publisher map(*node, topic + "_map", cuda_slots());
  flux::QoS q(4);
  q.transient_local(4);
  flux::Subscription images(*node, topic + "_image", q, {}, cuda_subscription());
  flux::Subscription maps(*node, topic + "_map", q, {}, cuda_subscription());
  const auto publish = [](flux::Publisher & pub, unsigned char fill) {
    flux::Loan w = pub.loan();
    ASSERT_TRUE(w);
    ASSERT_EQ(driver()->memset(addr(w.device_ptr()), fill, 64, w.stream()), 0);
    ASSERT_EQ(w.commit(64), flux::Published::Ok);
  };
  flux::Executor ex;
  std::vector<std::array<int, 2>> runs;
  flux::JoinOptions options;
  options.latest = {maps};
  flux::Join join(
    {images},
    [&](std::vector<flux::Frame> & f) {
      runs.push_back({read_back(f[0].device_ptr(), 64)[0], read_back(f[1].device_ptr(), 64)[63]});
      if (runs.size() == 6) {
        ex.cancel();
        return;
      }
      if (runs.size() == 3) {
        publish(map, 0x52);
      }
      publish(image, static_cast<unsigned char>(runs.size() + 1));
    },
    options);
  ex.add(join);
  publish(map, 0x50);
  publish(map, 0x51);
  publish(image, 1);
  ex.spin();
  EXPECT_EQ(
    runs, (std::vector<std::array<int, 2>>{
            {1, 0x51}, {2, 0x51}, {3, 0x51}, {4, 0x52}, {5, 0x52}, {6, 0x52}}));
  EXPECT_EQ(images.fence_failed() + maps.fence_failed(), 0U);
}

}  // namespace
