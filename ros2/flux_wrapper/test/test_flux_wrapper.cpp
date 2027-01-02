#include "flux_wrapper/flux_wrapper.hpp"
#include "flux_wrapper/message_filters.hpp"

#include <flux_wrapper_test_msgs/msg/bar.hpp>
#include <flux_wrapper_test_msgs/msg/blob.hpp>
#include <flux_wrapper_test_msgs/msg/foo.hpp>
#include <flux_wrapper_test_msgs/msg/one.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>

// A message package's own adapters, as a driver includes them: only in a build with flux.
#ifdef USE_FLUX_ENABLED
#include <flux_wrapper_test_msgs/flux/bar_ros.hpp>
#include <flux_wrapper_test_msgs/flux/blob_ros.hpp>
#include <flux_wrapper_test_msgs/flux/foo_ros.hpp>
#include <flux_wrapper_test_msgs/flux/one_ros.hpp>
#endif

#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>

#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#ifdef FLUX_WRAPPER_CUDA
#include <cuda_runtime_api.h>
#endif

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
// jpeglib.h needs FILE and size_t declared first.
#include <jpeglib.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

// A replacement operator new is malloc and free by definition.
// NOLINTBEGIN(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
namespace
{
// The largest allocation of this thread while it watches, so that a test sees a payload copy.
thread_local bool watching = false;
thread_local std::size_t largest = 0;
}  // namespace

auto operator new(std::size_t n) -> void *
{
  if (watching && n > largest) {
    largest = n;
  }
  if (void * p = std::malloc(n != 0 ? n : 1)) {
    return p;
  }
  throw std::bad_alloc();
}
void operator delete(void * p) noexcept
{
  std::free(p);
}
void operator delete(void * p, std::size_t) noexcept
{
  std::free(p);
}
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)
// NOLINTEND(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)

namespace
{

using flux_wrapper_test_msgs::msg::Bar;
using flux_wrapper_test_msgs::msg::Blob;
using flux_wrapper_test_msgs::msg::Foo;
using flux_wrapper_test_msgs::msg::One;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

auto expect_flux() -> bool
{
  const char * v = std::getenv("FLUX_WRAPPER_EXPECT_FLUX");
  return v != nullptr && std::string_view(v) == "1";
}

class WrapperTest : public ::testing::Test
{
public:
  [[nodiscard]] auto node() const -> rclcpp::Node & { return *node_; }

  // Spins the node while `publish_once` runs every 10 ms, until `done` or 10 s.
  template <class F>
  void run_until(const std::atomic<bool> & done, F publish_once)
  {
    flux_wrapper::Executor ex;
    ex.add_node(node_);
    std::thread spinner([&ex] { ex.spin(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!done && std::chrono::steady_clock::now() < deadline) {
      publish_once();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ex.cancel();
    spinner.join();
  }

protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ =
      std::make_shared<rclcpp::Node>("wrapper", "/flux_wrapper_test_" + std::to_string(::getpid()));
  }
  void TearDown() override
  {
    node_.reset();
    rclcpp::shutdown();
  }

#ifdef USE_FLUX_ENABLED
  // Sends each of `bad` and then `good` (aux bytes) from a raw publisher on MsgT's GPU channel:
  // each bad one is counted in rejected() and none is delivered, and the good one, whose frame_id
  // is "ok", is.
  template <class MsgT>
  void expect_bad_aux_skipped(
    const std::string & topic, const std::vector<std::uint8_t> & good,
    const std::vector<std::vector<std::uint8_t>> & bad)
  {
    std::atomic<int> delivered{0};
    // One view at a time, so the raw publisher's four slots do.
    flux_wrapper::SubscriptionOptions sub_options;
    sub_options.max_borrow = 1;
    flux_wrapper::Subscription<MsgT> sub(
      *node_, topic, rclcpp::QoS(4),
      [&](const flux_wrapper::View<MsgT> & v) {
        EXPECT_EQ(v.frame_id(), "ok");
        ++delivered;
      },
      sub_options);
    // A host channel will do: the subscription parses the aux bytes the same way.
    flux::PublisherOptions options;
    options.slot_size = 4096;
    options.slot_count = 4;
    options.aux_size = flux_wrapper::detail::Gpu<MsgT>::kAuxBytes;
    flux::Publisher raw(*node_, topic, options, flux_wrapper::detail::Gpu<MsgT>::kFingerprint);
    const auto send = [&](const std::vector<std::uint8_t> & a) {
      flux::Loan w = raw.loan();
      if (!w) {
        return;
      }
      std::memcpy(w.aux().data(), a.data(), a.size());
      w.set_aux_len(a.size());
      EXPECT_FALSE(flux::faulted(w.commit(0)));
    };
    for (const auto & aux : bad) {
      const std::uint64_t before = sub.rejected();
      std::atomic<bool> done{false};
      run_until(done, [&] {
        send(aux);
        done = sub.rejected() > before;
      });
      EXPECT_GT(sub.rejected(), before);
      EXPECT_EQ(delivered, 0);
    }
    std::atomic<bool> done{false};
    run_until(done, [&] {
      send(good);
      done = delivered > 0;
    });
    EXPECT_GT(delivered, 0);
  }
#endif

  rclcpp::Node::SharedPtr node_;
};

auto header(std::int32_t sec, const std::string & frame) -> std_msgs::msg::Header
{
  std_msgs::msg::Header h;
  h.stamp.sec = sec;
  h.stamp.nanosec = 7;
  h.frame_id = frame;
  return h;
}

// What the accessors of a View read, as a message.
auto capture(const flux_wrapper::View<Image> & v) -> Image
{
  Image m;
  m.header.stamp = v.stamp();
  m.header.frame_id = std::string(v.frame_id());
  m.height = v.height();
  m.width = v.width();
  m.encoding = std::string(v.encoding());
  m.is_bigendian = v.is_bigendian();
  m.step = v.step();
  m.data.assign(v.data().begin(), v.data().end());
  return m;
}

auto image(std::int32_t sec, std::vector<std::uint8_t> data) -> Image
{
  Image m;
  m.header = header(sec, "camera");
  m.height = 2;
  m.width = 3;
  m.encoding = "mono8";
  m.is_bigendian = 1;
  m.step = 3;
  m.data = std::move(data);
  return m;
}

// `fields` FLOAT32 fields named by `name(i)`, two points.
auto cloud(
  std::int32_t sec, std::size_t fields,
  const std::function<std::string(std::size_t)> & name = [](std::size_t i) {
    return "f" + std::to_string(i);
  }) -> PointCloud2
{
  PointCloud2 c;
  c.header = header(sec, "lidar");
  c.height = 1;
  c.width = 2;
  for (std::size_t i = 0; i < fields; ++i) {
    PointField f;
    f.name = name(i);
    f.offset = static_cast<std::uint32_t>(4 * i);
    f.datatype = PointField::FLOAT32;
    f.count = 1;
    c.fields.push_back(f);
  }
  c.is_bigendian = true;
  c.point_step = static_cast<std::uint32_t>(4 * fields);
  c.row_step = 2 * c.point_step;
  c.data.resize(c.row_step);
  for (std::size_t i = 0; i < c.data.size(); ++i) {
    c.data[i] = static_cast<std::uint8_t>(sec * 16 + static_cast<std::int32_t>(i));
  }
  c.is_dense = true;
  return c;
}

// A custom type with every kind of field the wrapper carries besides its root data.
auto foo(std::int32_t sec, std::vector<std::uint8_t> data) -> Foo
{
  Foo m;
  m.header = header(sec, "foo_frame");
  m.width = 3;
  m.scale = 0.5;
  m.valid = true;
  m.label = "label";
  m.tags = {"a", "bc"};
  m.values = {1.5F, -2.0F};
  m.origin.x = 1.0;
  m.origin.y = 2.0;
  m.origin.z = 3.0;
  m.corners.resize(2);
  m.corners[1].x = 4.0;
  m.data = std::move(data);
  return m;
}

auto without(Foo m) -> Foo
{
  m.data.clear();
  return m;
}

auto bar(std::int32_t sec) -> Bar
{
  Bar m;
  m.header = header(sec, "bar_frame");
  m.value = -4;
  m.name = "bar";
  m.samples = {0.25, 0.5};
  return m;
}

auto imu(std::int32_t sec) -> Imu
{
  Imu m;
  m.header = header(sec, "imu");
  m.orientation.w = 1.0;
  m.angular_velocity.z = 0.5;
  m.linear_acceleration_covariance[4] = 2.0;
  return m;
}

// A one-element array of each kind, as Python's one_elements().
auto one_elements() -> One
{
  One m;
  m.scalar = 0.5F;
  m.value = {1.5F};
  m.pair = {2.5F, 3.5F};
  m.flag = {true};
  m.raw = {7};
  m.letter = {'a'};
  m.big = {-9};
  m.label = {"one"};
  m.part.v = {4.5};
  m.part.k = -2;
  m.part_one[0].v = {5.5};
  m.part_one[0].k = 3;
  m.parts.resize(2);
  m.parts[0].v = {6.5};
  m.parts[1].v = {7.5};
  m.parts[1].k = 5;
  m.items[0].name = "a";
  m.items[0].code = {9};
  m.item_seq.resize(2);
  m.item_seq[0].name = "b";
  m.item_seq[1].code = {11};
  m.seq = {8.5F};
  return m;
}

#ifdef FLUX_WRAPPER_CUDA
auto capture(const flux_wrapper::View<PointCloud2> & v) -> PointCloud2
{
  PointCloud2 m;
  m.header.stamp = v.stamp();
  m.header.frame_id = std::string(v.frame_id());
  m.height = v.height();
  m.width = v.width();
  for (std::size_t i = 0; i < v.fields_size(); ++i) {
    const flux_wrapper::Field f = v.field(i);
    PointField p;
    p.name = std::string(f.name);
    p.offset = f.offset;
    p.datatype = f.datatype;
    p.count = f.count;
    m.fields.push_back(p);
  }
  m.is_bigendian = v.is_bigendian();
  m.point_step = v.point_step();
  m.row_step = v.row_step();
  m.data.assign(v.data().begin(), v.data().end());
  m.is_dense = v.is_dense();
  return m;
}

// Empty when Device::Cuda can be had on this run's path, else why not.
auto no_cuda() -> std::string
{
#ifdef USE_FLUX_ENABLED
  if (flux_wrapper::use_flux()) {
    const flux::gpu::Platform p = flux::gpu::probe();
    return p.route == flux::gpu::Route::None ? "no flux GPU route: " + p.reason : "";
  }
#endif
  int n = 0;
  return cudaGetDeviceCount(&n) == cudaSuccess && n > 0 ? "" : "no CUDA device";
}

class DeviceBytes
{
public:
  explicit DeviceBytes(const std::vector<std::uint8_t> & bytes)
  {
    EXPECT_EQ(cudaMalloc(&p_, bytes.size()), cudaSuccess);
    EXPECT_EQ(cudaMemcpy(p_, bytes.data(), bytes.size(), cudaMemcpyHostToDevice), cudaSuccess);
  }
  ~DeviceBytes() { (void)cudaFree(p_); }
  DeviceBytes(const DeviceBytes &) = delete;
  auto operator=(const DeviceBytes &) -> DeviceBytes & = delete;
  DeviceBytes(DeviceBytes &&) = delete;
  auto operator=(DeviceBytes &&) -> DeviceBytes & = delete;

  [[nodiscard]] auto get() const -> const void * { return p_; }

private:
  void * p_ = nullptr;
};

#define SKIP_WITHOUT_CUDA()                              \
  if (const std::string why = no_cuda(); !why.empty()) { \
    GTEST_SKIP() << why;                                 \
  }
#else
#define SKIP_WITHOUT_CUDA() GTEST_SKIP() << "built without CUDA"
#endif

TEST_F(WrapperTest, RunSwitchPicksThePath)
{
  EXPECT_EQ(flux_wrapper::use_flux(), expect_flux());
  flux_wrapper::Publisher<Image> pub(*node_, "switch", rclcpp::QoS(1));
  EXPECT_EQ(pub.uses_flux(), expect_flux());
}

TEST_F(WrapperTest, CancelEndsASpinAndTheExecutorSpinsAgain)
{
  std::atomic<int> ticks{0};
  auto timer = node_->create_wall_timer(std::chrono::milliseconds(5), [&] { ++ticks; });
  flux_wrapper::Executor ex;
  ex.add_node(node_);
  for (int spin = 0; spin < 2; ++spin) {
    const int seen = ticks;
    std::thread t([&ex] { ex.spin(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (ticks == seen && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const bool ran = ticks > seen;
    ex.cancel();
    t.join();
    EXPECT_TRUE(ran) << "spin " << spin << " ran no callback";
  }
}

// As Python's: the next spin runs none of a removed node's callbacks. A node never added is
// rclcpp's error; rclpy leaves it as it is.
TEST_F(WrapperTest, RemoveNodeStopsItsCallbacks)
{
  std::atomic<int> ticks{0};
  auto timer = node_->create_wall_timer(std::chrono::milliseconds(5), [&] { ++ticks; });
  flux_wrapper::Executor ex;
  EXPECT_THROW(ex.remove_node(node_), std::runtime_error);
  ex.add_node(node_);
  std::thread first([&ex] { ex.spin(); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ticks == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ex.cancel();
  first.join();
  ASSERT_GT(ticks, 0);
  ex.remove_node(node_);
  const int seen = ticks;
  std::thread second([&ex] { ex.spin(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ex.cancel();
  second.join();
  EXPECT_EQ(ticks, seen) << "a removed node's timer ran";
}

// As Python's on both paths: the future a callback completes ends it, one done already returns at
// once, a timeout ends it, and so does a cancel() sent before it.
TEST_F(WrapperTest, SpinUntilFutureCompleteEndsAtTheFutureTheTimeoutOrACancel)
{
  using rclcpp::FutureReturnCode;
  std::promise<void> promise;
  const std::shared_future<void> done = promise.get_future().share();
  std::atomic<bool> set{false};
  auto timer = node_->create_wall_timer(std::chrono::milliseconds(5), [&] {
    if (!set.exchange(true)) {
      promise.set_value();
    }
  });
  flux_wrapper::Executor ex;
  ex.add_node(node_);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(
    ex.spin_until_future_complete(done, std::chrono::seconds(5)), FutureReturnCode::SUCCESS);
  EXPECT_EQ(ex.spin_until_future_complete(done), FutureReturnCode::SUCCESS);
  std::promise<void> unset;
  const std::shared_future<void> never = unset.get_future().share();
  EXPECT_EQ(
    ex.spin_until_future_complete(never, std::chrono::milliseconds(50)), FutureReturnCode::TIMEOUT);
  ex.cancel();
  EXPECT_EQ(ex.spin_until_future_complete(never), FutureReturnCode::INTERRUPTED);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(4));
}

#ifdef USE_FLUX_ENABLED
// As Python's: the hook runs each callback of a flux subscription, given its frame; a ROS callback,
// which is every callback on the ROS path, runs without it.
TEST_F(WrapperTest, OnCallbackWrapsEachFluxCallbackAndNoRosOne)
{
  std::atomic<bool> done{false};
  std::vector<std::uint8_t> got;
  flux_wrapper::Subscription<Image> sub(
    *node_, "hooked", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got.assign(v.data().begin(), v.data().end());
      done = true;
    });
  flux_wrapper::Publisher<Image> pub(*node_, "hooked", rclcpp::QoS(4));
  flux_wrapper::Executor ex;
  EXPECT_THROW(ex.on_callback(nullptr), flux::Error);
  std::atomic<int> hooked{0};
  std::atomic<int> other{0};
  ex.on_callback([&](
                   const flux::Frame *, std::size_t count, std::size_t latest,
                   const std::function<void()> & run) {
    ++(count == 1 && latest == 0 ? hooked : other);
    run();
  });
  ex.add_node(node_);
  std::thread spinner([&ex] { ex.spin(); });
  Image m;
  m.height = 1;
  m.width = 2;
  m.step = 2;
  m.encoding = "mono8";
  m.data = {5, 6};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!done && std::chrono::steady_clock::now() < deadline) {
    (void)pub.publish(m);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ex.cancel();
  spinner.join();
  EXPECT_EQ(got, (std::vector<std::uint8_t>{5, 6}));
  EXPECT_EQ(hooked > 0, expect_flux());
  EXPECT_EQ(other, 0);
}
#endif

TEST_F(WrapperTest, SubscriptionCountSeesASubscriber)
{
  flux_wrapper::Publisher<Image> pub(*node_, "counted", rclcpp::QoS(1));
  EXPECT_EQ(pub.get_subscription_count(), 0u);
  flux_wrapper::Subscription<Image> sub(
    *node_, "counted", rclcpp::QoS(1), [](const flux_wrapper::View<Image> &) {});
  // The ROS graph learns of a subscriber through discovery, so it may take a moment.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub.get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(pub.get_subscription_count(), 1u);
}

TEST_F(WrapperTest, ImageThroughALoan)
{
  struct Got
  {
    std::int32_t sec;
    std::string frame, encoding;
    std::uint32_t height, width, step;
    std::vector<std::uint8_t> data;
  };
  std::optional<Got> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "image", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got = Got{v.stamp().sec,
                std::string(v.frame_id()),
                std::string(v.encoding()),
                v.height(),
                v.width(),
                v.step(),
                {v.data().begin(), v.data().end()}};
      done = true;
    });
  EXPECT_EQ(sub.uses_flux(), expect_flux());
  flux_wrapper::Publisher<Image> pub(*node_, "image", rclcpp::QoS(4));

  run_until(done, [&] {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_header(header(42, "camera"));
    loan.set_height(2);
    loan.set_width(3);
    loan.set_encoding("mono8");
    loan.set_is_bigendian(0);
    loan.set_step(3);
    auto data = loan.alloc_data(6);
    ASSERT_EQ(data.size(), 6u);
    for (std::size_t i = 0; i < data.size(); ++i) {
      data[i] = static_cast<std::uint8_t>(i + 1);
    }
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });

  ASSERT_TRUE(got);
  EXPECT_EQ(got->sec, 42);
  EXPECT_EQ(got->frame, "camera");
  EXPECT_EQ(got->encoding, "mono8");
  EXPECT_EQ(got->height, 2u);
  EXPECT_EQ(got->width, 3u);
  EXPECT_EQ(got->step, 3u);
  EXPECT_EQ(got->data, (std::vector<std::uint8_t>{1, 2, 3, 4, 5, 6}));
}

// As on an rclcpp publisher, two threads loan and publish on one publisher at once and every
// message goes out, on both paths. As Python's test_two_threads_publish_on_one_publisher.
TEST_F(WrapperTest, TwoThreadsPublishOnOnePublisher)
{
  constexpr int kEach = 2000;
  flux_wrapper::Publisher<Image> pub(*node_, "two_threads", rclcpp::QoS(4));
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  std::atomic<int> failed{0};
  const auto send = [&](std::uint8_t thread) {
    Image msg;
    msg.height = 1;
    msg.width = 2;
    msg.step = 2;
    msg.encoding = "mono8";
    msg.data = {thread, 0};
    ++ready;
    while (!go) {
      std::this_thread::yield();
    }
    for (int n = 0; n < kEach; ++n) {
      if (n % 2 == 0) {
        failed += !pub.publish(msg);
        continue;
      }
      auto loan = pub.loan();
      if (!loan) {
        ++failed;
        continue;
      }
      loan.set_height(1);
      loan.set_width(2);
      loan.set_step(2);
      loan.set_encoding("mono8");
      const auto data = loan.alloc_data(2);
      if (data.size() == 2) {
        data[0] = thread;
      }
      failed += !pub.publish(std::move(loan));
    }
  };
  std::thread a(send, 0);
  std::thread b(send, 1);
  while (ready != 2) {
    std::this_thread::yield();
  }
  go = true;
  a.join();
  b.join();
  EXPECT_EQ(failed, 0);
}

TEST_F(WrapperTest, PointCloudFromARosMessage)
{
  std::optional<PointCloud2> got;
  std::atomic<bool> done{false};
  const auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  flux_wrapper::Subscription<PointCloud2> sub(
    *node_, "points", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      ASSERT_EQ(v.fields_size(), 2u);
      EXPECT_EQ(v.field(1).name, "y");
      EXPECT_EQ(v.field(1).offset, 4u);
      got = v.to_msg();
      done = true;
    },
    {group});
  flux_wrapper::Publisher<PointCloud2> pub(*node_, "points", rclcpp::QoS(4));

  PointCloud2 cloud;
  cloud.header = header(5, "lidar");
  cloud.height = 1;
  cloud.width = 2;
  for (const char * name : {"x", "y"}) {
    PointField f;
    f.name = name;
    f.offset = cloud.fields.size() * 4;
    f.datatype = PointField::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
  }
  cloud.point_step = 8;
  cloud.row_step = 16;
  cloud.data.assign(16, 9);
  cloud.is_dense = true;
  run_until(done, [&] { EXPECT_TRUE(pub.publish(std::make_unique<PointCloud2>(cloud))); });

  ASSERT_TRUE(got);
  EXPECT_EQ(*got, cloud);

  // The same message again, kept by the caller.
  got.reset();
  done = false;
  cloud.header = header(6, "lidar");
  run_until(done, [&] { EXPECT_TRUE(pub.publish(cloud)); });

  ASSERT_TRUE(got);
  EXPECT_EQ(*got, cloud);
}

// A message far larger than its slot goes out: its data field goes to the publisher's arena.
TEST_F(WrapperTest, AMessageLargerThanItsSlotGoesOut)
{
  constexpr std::size_t kBytes = 9u << 20;
  std::atomic<bool> done{false};
  // One view at a time, so the publisher's two slots do.
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.max_borrow = 1;
  flux_wrapper::Subscription<Image> sub(
    *node_, "large", rclcpp::QoS(1),
    [&](const flux_wrapper::View<Image> & v) {
      EXPECT_EQ(v.data().size(), kBytes);
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.slot_count = 2;
  flux_wrapper::Publisher<Image> pub(*node_, "large", rclcpp::QoS(1), options);

  run_until(done, [&] {
    auto loan = pub.loan();
    if (loan && loan.alloc_data(kBytes).size() == kBytes) {
      (void)pub.publish(std::move(loan));
    }
  });
  EXPECT_TRUE(done);
}

// A plain ROS subscriber, as rviz2 and ros2 bag are, gets a flux publisher's messages only
// through the mirror; on the ROS path it gets them directly.
TEST_F(WrapperTest, RosSubscriberReceives)
{
  std::atomic<bool> done{false};
  auto ros_sub = node_->create_subscription<Image>(
    "mirrored", rclcpp::SensorDataQoS(), [&](const Image::ConstSharedPtr & m) {
      EXPECT_EQ(m->encoding, "rgb8");
      done = true;
    });
  flux_wrapper::PublisherOptions options;
  options.mirror_to_ros = true;
  flux_wrapper::Publisher<Image> pub(*node_, "mirrored", rclcpp::QoS(4), options);

  run_until(done, [&] {
    auto loan = pub.loan();
    loan.set_header(header(1, "camera"));
    loan.set_encoding("rgb8");
    loan.alloc_data(3);
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });
  EXPECT_TRUE(done);
}

// The mirror publishes with the driver's QoS, as the ROS path does: a reliable ROS subscriber, the
// rclcpp default, gets it too.
TEST_F(WrapperTest, AReliableRosSubscriberReceivesTheMirror)
{
  std::atomic<bool> done{false};
  auto ros_sub = node_->create_subscription<Image>(
    "mirrored_reliable", rclcpp::QoS(10), [&](const Image::ConstSharedPtr &) { done = true; });
  flux_wrapper::PublisherOptions options;
  options.mirror_to_ros = true;
  flux_wrapper::Publisher<Image> pub(*node_, "mirrored_reliable", rclcpp::QoS(4), options);
  run_until(done, [&] {
    auto loan = pub.loan();
    loan.set_header(header(1, "camera"));
    loan.set_encoding("rgb8");
    loan.alloc_data(3);
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });
  EXPECT_TRUE(done);
}

// Kept Views still read their own frame after the ring went round many times past them.
TEST_F(WrapperTest, HeldViewsOutliveTheirCallback)
{
  std::vector<std::shared_ptr<const flux_wrapper::View<Image>>> kept;
  std::vector<Image> seen;
  int after = 0;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.max_borrow = 3;
  flux_wrapper::Subscription<Image> sub(
    *node_, "held", rclcpp::QoS(4),
    [&](std::shared_ptr<const flux_wrapper::View<Image>> v) {
      if (kept.size() < 2) {
        seen.push_back(capture(*v));
        kept.push_back(std::move(v));
      } else if (++after == 12) {
        done = true;
      }
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.slot_count = 4;
  flux_wrapper::Publisher<Image> pub(*node_, "held", rclcpp::QoS(4), options);

  std::int32_t sec = 0;
  run_until(done, [&] {
    ++sec;
    EXPECT_TRUE(
      pub.publish(image(sec, std::vector<std::uint8_t>(6, static_cast<std::uint8_t>(sec)))));
  });
  ASSERT_TRUE(done);
  ASSERT_EQ(kept.size(), 2u);
  for (std::size_t i = 0; i < kept.size(); ++i) {
    EXPECT_EQ(capture(*kept[i]), seen[i]);
  }
}

// Kept Views still read their frame once their executor and subscription are gone, and give its
// slot back when let go. Another subscription of this process keeps the subscriber number, so a
// borrow left behind would leave the four slots too few for three more kept Views.
TEST_F(WrapperTest, HeldViewsOutliveTheirSubscription)
{
  flux_wrapper::PublisherOptions options;
  options.slot_count = 4;
  flux_wrapper::Publisher<Image> pub(*node_, "outlive", rclcpp::QoS(4), options);
  // In a group no executor serves: it takes nothing, so the four slots are the other's.
  flux_wrapper::SubscriptionOptions keeper_options;
  keeper_options.max_borrow = 1;
  keeper_options.callback_group =
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  const flux_wrapper::Subscription<Image> keeper(
    *node_, "outlive", rclcpp::QoS(4), [](const flux_wrapper::View<Image> &) {}, keeper_options);
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.max_borrow = 3;
  std::vector<std::shared_ptr<const flux_wrapper::View<Image>>> kept;
  std::vector<Image> seen;
  std::atomic<bool> done{false};
  const auto hold = [&](std::shared_ptr<const flux_wrapper::View<Image>> v) {
    if (kept.size() < 3) {
      seen.push_back(capture(*v));
      kept.push_back(std::move(v));
    }
    done = kept.size() == 3;
  };
  std::int32_t sec = 0;
  int refused = 0;
  const auto publish = [&] {
    ++sec;
    if (!pub.publish(image(sec, std::vector<std::uint8_t>(6, static_cast<std::uint8_t>(sec))))) {
      ++refused;
    }
  };
  {
    const flux_wrapper::Subscription<Image> sub(
      *node_, "outlive", rclcpp::QoS(4), hold, sub_options);
    run_until(done, publish);
  }
  ASSERT_TRUE(done);
  for (int i = 0; i < 8; ++i) {
    publish();
  }
  for (std::size_t i = 0; i < kept.size(); ++i) {
    EXPECT_EQ(capture(*kept[i]), seen[i]);
  }
  kept.clear();
  done = false;
  const flux_wrapper::Subscription<Image> again(
    *node_, "outlive", rclcpp::QoS(4), hold, sub_options);
  run_until(done, publish);
  EXPECT_TRUE(done) << "three Views could not be kept again";
  publish();
  EXPECT_EQ(refused, 0);
}

TEST_F(WrapperTest, APublisherWithNoMoreSlotsThanMaxBorrowIsRefused)
{
  const auto ignore = [](const flux_wrapper::View<Image> &) {};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.max_borrow = 0;
  EXPECT_THROW(
    flux_wrapper::Subscription<Image>(*node_, "few_slots", rclcpp::QoS(4), ignore, sub_options),
    std::invalid_argument);
#ifdef USE_FLUX_ENABLED
  if (!expect_flux()) {
    GTEST_SKIP() << "slots are a flux publisher's";
  }
  flux_wrapper::PublisherOptions options;
  options.slot_count = 4;
  flux_wrapper::Publisher<Image> pub(*node_, "few_slots", rclcpp::QoS(4), options);
  sub_options.max_borrow = 4;
  try {
    flux_wrapper::Subscription<Image> sub(*node_, "few_slots", rclcpp::QoS(4), ignore, sub_options);
    FAIL() << "attached to 4 slots for max_borrow 4";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
  }
  sub_options.max_borrow = 3;
  const flux_wrapper::Subscription<Image> sub(
    *node_, "few_slots", rclcpp::QoS(4), ignore, sub_options);
  EXPECT_TRUE(sub.uses_flux());
#endif
}

// A Cuda publisher's frames come on a channel of their own, whose subscription refuses a publisher
// of max_borrow slots or fewer as well. As Python's
// test_a_cuda_publisher_with_no_more_slots_than_max_borrow_is_refused.
TEST_F(WrapperTest, ACudaPublisherWithNoMoreSlotsThanMaxBorrowIsRefused)
{
#ifdef USE_FLUX_ENABLED
  if (!expect_flux()) {
    GTEST_SKIP() << "slots are a flux publisher's";
  }
  SKIP_WITHOUT_CUDA();
  const auto ignore = [](const flux_wrapper::View<Image> &) {};
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  options.slot_count = 4;
  flux_wrapper::Publisher<Image> pub(*node_, "few_gpu_slots", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.max_borrow = 4;
  try {
    flux_wrapper::Subscription<Image> sub(
      *node_, "few_gpu_slots", rclcpp::QoS(4), ignore, sub_options);
    FAIL() << "attached to 4 GPU slots for max_borrow 4";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
  }
  sub_options.max_borrow = 3;
  const flux_wrapper::Subscription<Image> sub(
    *node_, "few_gpu_slots", rclcpp::QoS(4), ignore, sub_options);
  EXPECT_TRUE(sub.uses_flux());
#else
  GTEST_SKIP() << "slots are a flux publisher's";
#endif
}

// flux has no keep-all: its depth of 0 is refused over flux, and taken over ROS.
TEST_F(WrapperTest, AKeepAllSubscriptionIsRefusedOverFlux)
{
  const auto ignore = [](const flux_wrapper::View<Image> &) {};
  const rclcpp::QoS all{rclcpp::KeepAll()};
  ASSERT_EQ(all.depth(), 0U);
#ifdef USE_FLUX_ENABLED
  if (expect_flux()) {
    try {
      const flux_wrapper::Subscription<Image> sub(*node_, "keep_all", all, ignore);
      FAIL() << "a keep-all subscription was made over flux";
    } catch (const flux::Error & e) {
      EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
      EXPECT_NE(std::string(e.what()).find("depth must be >= 1"), std::string::npos) << e.what();
    }
    return;
  }
#endif
  const flux_wrapper::Subscription<Image> sub(*node_, "keep_all", all, ignore);
  EXPECT_FALSE(sub.uses_flux());
}

// On both paths: made after five publishes, a TRANSIENT_LOCAL subscription of depth 3 gets the
// last three first, and a VOLATILE one made at the same point gets only frames published after it.
// As Python's test_a_transient_local_subscription_gets_the_frames_already_published.
TEST_F(WrapperTest, ATransientLocalSubscriptionGetsTheFramesAlreadyPublished)
{
  const rclcpp::QoS latched = rclcpp::QoS(3).transient_local();
  // Over ROS the publisher's history of 3 is what a late subscriber gets; over flux the ring of 8
  // keeps all five and the subscription's depth picks the last three.
  flux_wrapper::PublisherOptions options;
  options.slot_count = 8;
  flux_wrapper::Publisher<Image> pub(*node_, "latched", latched, options);
  const auto publish = [&pub](std::int32_t sec) {
    return pub.publish(image(sec, std::vector<std::uint8_t>(6, static_cast<std::uint8_t>(sec))));
  };
  for (std::int32_t sec = 1; sec <= 5; ++sec) {
    ASSERT_TRUE(publish(sec));
  }
  std::mutex m;
  std::vector<std::int32_t> late;
  std::vector<std::int32_t> fresh;
  const auto into = [&m](std::vector<std::int32_t> & seen) {
    return [&m, &seen](const flux_wrapper::View<Image> & v) {
      const std::lock_guard<std::mutex> lock(m);
      seen.push_back(v.stamp().sec);
    };
  };
  const flux_wrapper::Subscription<Image> late_sub(*node_, "latched", latched, into(late));
  const flux_wrapper::Subscription<Image> fresh_sub(*node_, "latched", rclcpp::QoS(3), into(fresh));
  const auto count = [&m](const std::vector<std::int32_t> & seen) {
    const std::lock_guard<std::mutex> lock(m);
    return seen.size();
  };
  flux_wrapper::Executor ex;
  ex.add_node(node_);
  std::thread spinner([&ex] { ex.spin(); });
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (count(late) < 3 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::vector<std::int32_t> replayed;
  {
    const std::lock_guard<std::mutex> lock(m);
    replayed = late;
  }
  // A frame published once both are matched is the event after which the VOLATILE one has had the
  // chance to get an earlier frame.
  std::int32_t sec = 5;
  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (count(fresh) == 0 && std::chrono::steady_clock::now() < deadline) {
    EXPECT_TRUE(publish(++sec));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ex.cancel();
  spinner.join();
  EXPECT_EQ(replayed, (std::vector<std::int32_t>{3, 4, 5}));
  for (std::size_t i = 3; i < late.size(); ++i) {
    EXPECT_GT(late[i], 5) << "the TRANSIENT_LOCAL subscription's frame " << i;
  }
  ASSERT_FALSE(fresh.empty()) << "the VOLATILE subscription got none of the later frames";
  EXPECT_GT(*std::min_element(fresh.begin(), fresh.end()), 5);
}

// Written through a device buffer from host and from device memory, read by a host subscription:
// over flux a GPU channel, over ROS the publisher's device buffer copied into the message.
TEST_F(WrapperTest, CudaImageFromHostAndDeviceSources)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  // Frames left from an earlier phase have another stamp and are passed over.
  std::atomic<std::int32_t> want_sec{1};
  std::optional<Image> got;
  bool got_on_device = true;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "cuda_image", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      if (v.stamp().sec != want_sec) {
        return;
      }
      got = capture(v);
      got_on_device = v.on_device();
      done = true;
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "cuda_image", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  EXPECT_EQ(pub.uses_flux(), expect_flux());

  Image want = image(1, {1, 2, 3, 4, 5, 6});
  const auto write = [&](const void * src) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_header(want.header);
    loan.set_height(want.height);
    loan.set_width(want.width);
    loan.set_encoding(want.encoding);
    loan.set_is_bigendian(want.is_bigendian);
    loan.set_step(want.step);
    const flux_wrapper::Buffer buf = loan.alloc_buffer(want.data.size());
    ASSERT_TRUE(buf);
    EXPECT_TRUE(buf.on_device());
    EXPECT_NE(buf.device_ptr(), nullptr);
    EXPECT_NE(buf.stream(), nullptr);
    EXPECT_FALSE(buf.copy_from(src, want.data.size() + 1));
    ASSERT_TRUE(buf.copy_from(src, want.data.size()));
    EXPECT_TRUE(pub.publish(std::move(loan)));
  };
  run_until(done, [&] { write(want.data.data()); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
  EXPECT_FALSE(got_on_device);

  got.reset();
  done = false;
  want = image(2, {9, 8, 7, 6, 5, 4});
  want_sec = 2;
  const DeviceBytes source(want.data);
  run_until(done, [&] { write(source.get()); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
#endif
}

// Two loans of one Cuda publisher held at once, the second no larger than the first or larger: each
// sends the bytes written through its own buffer.
TEST_F(WrapperTest, CudaLoansHeldAtOnceKeepTheirOwnBytes)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  const std::vector<std::uint8_t> first(4096, 0xA1);
  for (const std::size_t second_size : {std::size_t{4096}, std::size_t{1} << 20}) {
    SCOPED_TRACE("the second loan's size " + std::to_string(second_size));
    const std::vector<std::uint8_t> second(second_size, 0xB2);
    const std::string topic = "cuda_two_loans_" + std::to_string(second_size);
    std::vector<std::uint8_t> got_first;
    std::vector<std::uint8_t> got_second;
    std::atomic<bool> done{false};
    flux_wrapper::Subscription<Image> sub(
      *node_, topic, rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
        (v.stamp().sec == 1 ? got_first : got_second).assign(v.data().begin(), v.data().end());
        done = !got_first.empty() && !got_second.empty();
      });
    flux_wrapper::PublisherOptions options;
    options.device = flux_wrapper::Device::Cuda;
    flux_wrapper::Publisher<Image> pub(*node_, topic, rclcpp::QoS(4), options);
    ASSERT_TRUE(pub.uses_device());

    const auto fill = [](flux_wrapper::Loan<Image> & loan, std::int32_t sec, const auto & bytes) {
      std_msgs::msg::Header h;
      h.stamp.sec = sec;
      loan.set_header(h);
      const flux_wrapper::Buffer buf = loan.alloc_buffer(bytes.size());
      ASSERT_TRUE(buf);
      ASSERT_TRUE(buf.copy_from(bytes.data(), bytes.size()));
    };
    run_until(done, [&] {
      auto a = pub.loan();
      auto b = pub.loan();
      ASSERT_TRUE(a);
      ASSERT_TRUE(b);
      fill(a, 1, first);
      fill(b, 2, second);
      EXPECT_TRUE(pub.publish(std::move(a)));
      EXPECT_TRUE(pub.publish(std::move(b)));
    });
    ASSERT_TRUE(done);
    EXPECT_TRUE(got_first == first)
      << "the first loan sent " << got_first.size() << " bytes starting with " << int{got_first[0]};
    EXPECT_TRUE(got_second == second) << "the second loan sent " << got_second.size()
                                      << " bytes starting with " << int{got_second[0]};
  }
#endif
}

// As TwoThreadsPublishOnOnePublisher, through device buffers: no message has the other's bytes.
TEST_F(WrapperTest, TwoThreadsPublishCudaLoansOnOnePublisher)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  constexpr int kEach = 500;
  std::atomic<int> mixed{0};
  std::array<std::atomic<bool>, 2> seen{};
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "two_cuda_threads", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      const std::int32_t thread = v.stamp().sec;
      const auto d = v.data();
      mixed += d.size() != 4096 ||
               std::any_of(d.begin(), d.end(), [&](std::uint8_t b) { return b != thread + 1; });
      seen.at(static_cast<std::size_t>(thread)) = true;
      done = seen[0] && seen[1];
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "two_cuda_threads", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  std::atomic<int> failed{0};
  const auto send = [&](int thread) {
    const std::vector<std::uint8_t> bytes(4096, static_cast<std::uint8_t>(thread + 1));
    std_msgs::msg::Header h;
    h.stamp.sec = thread;
    for (int n = 0; n < kEach; ++n) {
      auto loan = pub.loan();
      loan.set_header(h);
      const flux_wrapper::Buffer buf = loan.alloc_buffer(bytes.size());
      failed += !buf || !buf.copy_from(bytes.data(), bytes.size()) || !pub.publish(std::move(loan));
    }
  };
  run_until(done, [&] {
    std::thread a(send, 0);
    std::thread b(send, 1);
    a.join();
    b.join();
  });
  EXPECT_TRUE(done);
  EXPECT_EQ(failed, 0);
  EXPECT_EQ(mixed, 0);
#endif
}

// A Loan's device buffer is memory of the Loan's: its publisher may go first.
TEST_F(WrapperTest, ACudaLoanOutlivesItsPublisher)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  auto pub = std::make_unique<flux_wrapper::Publisher<Image>>(
    *node_, "cuda_outlived", rclcpp::QoS(4), options);
  auto loan = pub->loan();
  const flux_wrapper::Buffer buf = loan.alloc_buffer(4096);
  ASSERT_TRUE(buf);
  pub.reset();
  const std::vector<std::uint8_t> bytes(4096, 0xC3);
  std::vector<std::uint8_t> back(4096);
  ASSERT_TRUE(buf.copy_from(bytes.data(), bytes.size()));
  ASSERT_EQ(
    cudaMemcpyAsync(back.data(), buf.device_ptr(), 4096, cudaMemcpyDeviceToHost, buf.stream()),
    cudaSuccess);
  ASSERT_EQ(cudaStreamSynchronize(buf.stream()), cudaSuccess);
  EXPECT_EQ(back, bytes);
#endif
}

// Loans held one at a time, sent or dropped, get the same device buffer again on the ROS path.
TEST_F(WrapperTest, CudaLoansOneAtATimeReuseOneBuffer)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  if (expect_flux()) {
    GTEST_SKIP() << "the slots are flux's";
  }
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "cuda_reuse", rclcpp::QoS(4), options);
  const std::vector<std::uint8_t> bytes(4096, 1);
  std::set<const void *> addresses;
  // The Loans stay in scope: a published one has given its buffer back all the same.
  std::vector<flux_wrapper::Loan<Image>> published;
  for (int n = 0; n < 6; ++n) {
    auto loan = pub.loan();
    const flux_wrapper::Buffer buf = loan.alloc_buffer(bytes.size());
    ASSERT_TRUE(buf);
    addresses.insert(buf.device_ptr());
    if (n % 2 == 0) {
      ASSERT_TRUE(buf.copy_from(bytes.data(), bytes.size()));
      EXPECT_TRUE(pub.publish(std::move(loan)));
      published.push_back(std::move(loan));  // NOLINT(bugprone-use-after-move)
    }
  }
  EXPECT_EQ(addresses.size(), 1U);
#endif
}

TEST_F(WrapperTest, CudaImageFromARosMessage)
{
  SKIP_WITHOUT_CUDA();
  std::atomic<std::int32_t> want_sec{1};
  std::optional<Image> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "cuda_message", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      if (v.stamp().sec == want_sec) {
        got = v.to_msg();
        done = true;
      }
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "cuda_message", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());

  const Image kept = image(1, {4, 5, 6, 7, 8, 9});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(kept)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, kept);

  got.reset();
  done = false;
  want_sec = 2;
  const Image owned = image(2, {3, 2, 1, 0, 1, 2});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(std::make_unique<Image>(owned))); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, owned);
}

// A Cuda subscription gets the frame's device memory, and over flux no host copy on a discrete GPU.
TEST_F(WrapperTest, CudaSubscriptionKeepsFramesOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  struct Got
  {
    bool on_device = false;
    std::size_t host_bytes = 0;
    std::size_t size = 0;
    bool stream = false;
    std::vector<std::uint8_t> device_bytes;
    Image fields;
    Image msg;
  };
  std::optional<Got> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<Image> sub(
    *node_, "on_device", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      Got g;
      g.on_device = v.on_device();
      g.host_bytes = v.data().size();
      g.size = v.size();
      g.stream = v.stream() != nullptr;
      g.device_bytes.resize(v.size());
      EXPECT_EQ(
        cudaMemcpyAsync(
          g.device_bytes.data(), v.device_ptr(), v.size(), cudaMemcpyDeviceToHost, v.stream()),
        cudaSuccess);
      EXPECT_EQ(cudaStreamSynchronize(v.stream()), cudaSuccess);
      g.fields = capture(v);
      g.msg = v.to_msg();
      got = std::move(g);
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "on_device", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());

  const Image want = image(3, {10, 20, 30, 40, 50, 60});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });

  ASSERT_TRUE(got);
  EXPECT_TRUE(got->on_device);
#ifdef USE_FLUX_ENABLED
  if (expect_flux() && flux::gpu::probe().route == flux::gpu::Route::DeviceHandle) {
    EXPECT_EQ(got->host_bytes, 0u);
  }
#endif
  EXPECT_TRUE(got->stream);
  EXPECT_EQ(got->size, want.data.size());
  EXPECT_EQ(got->device_bytes, want.data);
  Image fields = want;
  fields.data = got->fields.data;
  EXPECT_EQ(got->fields, fields);
  EXPECT_EQ(got->msg, want);
#endif
}

// encoding and frame_id travel in the frame's aux bytes, 4096 of them; the ROS path has no cap.
TEST_F(WrapperTest, CudaFieldsOverTheAuxFailTheLoan)
{
  SKIP_WITHOUT_CUDA();
  if (!expect_flux()) {
    GTEST_SKIP() << "the aux is a flux GPU frame's";
  }
  std::optional<Image> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "capped", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got = capture(v);
      done = true;
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "capped", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());

  auto long_frame = pub.loan();
  ASSERT_TRUE(long_frame);
  long_frame.set_header(header(1, std::string(5000, 'f')));
  EXPECT_FALSE(long_frame);
  EXPECT_FALSE(pub.publish(std::move(long_frame)));

  // Data larger than the slot fails the loan the same way, not an empty frame.
  auto too_large = pub.loan();
  ASSERT_TRUE(too_large);
  EXPECT_FALSE(too_large.alloc_buffer(std::size_t{1} << 40).size());
  EXPECT_FALSE(too_large);
  EXPECT_FALSE(pub.publish(std::move(too_large)));

  Image msg = image(1, {1});
  msg.header.frame_id = std::string(5000, 'f');
  EXPECT_FALSE(pub.publish(msg));

  // Past the old caps (a 256-byte frame_id, a 32-byte encoding) a frame goes out whole.
  msg.header.frame_id = std::string(300, 'f');
  msg.encoding = std::string(40, 'e');
  run_until(done, [&] { EXPECT_TRUE(pub.publish(msg)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, msg);
}

#ifdef FLUX_WRAPPER_CUDA
// What a Cuda subscription got: the data field read back from the device, and the host fields.
template <class MsgT>
struct OnDevice
{
  bool on_device = false;
  bool stream = false;
  std::size_t size = 0;
  std::vector<std::uint8_t> device_bytes;
  MsgT msg;
};

template <class MsgT>
auto read_device(const flux_wrapper::View<MsgT> & v) -> OnDevice<MsgT>
{
  OnDevice<MsgT> g;
  g.on_device = v.on_device();
  g.stream = v.stream() != nullptr;
  g.size = v.size();
  g.device_bytes.resize(v.size());
  if (v.on_device()) {
    EXPECT_EQ(
      cudaMemcpyAsync(
        g.device_bytes.data(), v.device_ptr(), v.size(), cudaMemcpyDeviceToHost, v.stream()),
      cudaSuccess);
    EXPECT_EQ(cudaStreamSynchronize(v.stream()), cudaSuccess);
  }
  g.msg = v.to_msg();
  return g;
}
#endif

// A Cuda subscription gets device memory from a Host publisher too: over flux the frame's copy on
// the device, over ROS the subscription's device buffer.
TEST_F(WrapperTest, CudaSubscriptionGetsAHostImageOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::optional<OnDevice<Image>> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<Image> sub(
    *node_, "host_image", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      got = read_device(v);
      done = true;
    },
    sub_options);
  flux_wrapper::Publisher<Image> pub(*node_, "host_image", rclcpp::QoS(4));
  ASSERT_FALSE(pub.uses_device());
  ASSERT_TRUE(sub.uses_device());

  const Image want = image(4, {11, 22, 33, 44, 55, 66});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });

  ASSERT_TRUE(got);
  EXPECT_TRUE(got->on_device);
  EXPECT_TRUE(got->stream);
  EXPECT_EQ(got->size, want.data.size());
  EXPECT_EQ(got->device_bytes, want.data);
  EXPECT_EQ(got->msg, want);
#endif
}

// Alloc::Slot keeps the data in the slot, which an integrated GPU reads in place.
// On the flux path a publisher that allocs on subscriber sends nothing before one attaches.
TEST_F(WrapperTest, ASlotPublisherThatAllocsOnSubscriberPublishesOnceOneAttaches)
{
  flux_wrapper::PublisherOptions options;
  options.alloc = flux_wrapper::Alloc::Slot;
  options.alloc_on_subscriber = true;
  auto pub = flux_wrapper::create_publisher<Image>(*node_, "on_sub", rclcpp::QoS(4), options);
  const Image want = image(4, {1, 2, 3});
  if (expect_flux()) {
    EXPECT_FALSE(pub->publish(want));
  }
  std::atomic<bool> done{false};
  auto sub = flux_wrapper::create_subscription<Image>(
    *node_, "on_sub", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> &) { done = true; });
  run_until(done, [&] { (void)pub->publish(want); });
  EXPECT_TRUE(done);
}

// On the flux path an Alloc::Slot publisher left at its default slot refuses an image past the
// slot, then grows the slot for the next one: past it in the data, and in a field set_from() wrote.
TEST_F(WrapperTest, ASlotPublisherGrowsPastAnImageThatDidNotFit)
{
  flux_wrapper::PublisherOptions options;
  options.alloc = flux_wrapper::Alloc::Slot;
  auto pub = flux_wrapper::create_publisher<Image>(*node_, "grow", rclcpp::QoS(4), options);
  std::atomic<std::size_t> got{0};
  std::atomic<bool> done{false};
  auto sub = flux_wrapper::create_subscription<Image>(
    *node_, "grow", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got = v.to_msg().data.size();
      done = true;
    });
  const Image big = image(4, std::vector<std::uint8_t>(std::size_t{5} << 20, 7));
  if (expect_flux()) {
    EXPECT_FALSE(pub->publish(big));
  }
  run_until(done, [&] { (void)pub->publish(big); });
  EXPECT_EQ(got.load(), big.data.size());

  Image named = image(5, {1, 2, 3});
  named.header.frame_id.assign(std::size_t{9} << 20, 'f');
  done = false;
  if (expect_flux()) {
    EXPECT_FALSE(pub->publish(named));
  }
  run_until(done, [&] { (void)pub->publish(named); });
  EXPECT_EQ(got.load(), named.data.size());
}

// A Cuda publisher with an image format puts the data at the start of an image slot.
TEST_F(WrapperTest, ACudaImagePublisherWithAFormatReachesASubscriber)
{
  SKIP_WITHOUT_CUDA();
#if defined(FLUX_WRAPPER_CUDA) && defined(USE_FLUX_ENABLED)
  if (!expect_flux() || !flux::gpu::probe().integrated) {
    GTEST_SKIP() << "image slots are flux's, on an integrated GPU";
  }
  std::atomic<bool> done{false};
  std::vector<std::uint8_t> got;
  auto sub = flux_wrapper::create_subscription<Image>(
    *node_, "image_fmt", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got.assign(v.data().begin(), v.data().end());
      done = true;
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  options.image_slots = flux_wrapper::ImageSlots::On;
  options.image_encoding = "mono8";
  options.image_width = 256;
  options.image_height = 2;
  auto pub = flux_wrapper::create_publisher<Image>(*node_, "image_fmt", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub->uses_device());
  Image want = image(4, std::vector<std::uint8_t>(512, 7));
  want.width = 256;
  want.step = 256;
  run_until(done, [&] { EXPECT_TRUE(pub->publish(want)); });
  ASSERT_TRUE(done);
  EXPECT_EQ(got, want.data);
  want.width = 200;
  want.step = 200;
  want.data.resize(400);
  EXPECT_FALSE(pub->publish(want)) << "rows 200 B apart in a slot of a 256 B pitch";
  options.image_encoding = "rgb8";
  EXPECT_THROW(
    flux_wrapper::create_publisher<Image>(*node_, "image_rgb8", rclcpp::QoS(4), options),
    flux::Error);
  options.image_encoding = "mono8";
  options.image_slots = flux_wrapper::ImageSlots::Off;
  EXPECT_THROW(
    flux_wrapper::create_publisher<Image>(*node_, "image_off", rclcpp::QoS(4), options),
    flux::Error);
  options.image_slots = flux_wrapper::ImageSlots::Auto;
  EXPECT_THROW(
    flux_wrapper::create_publisher<Image>(*node_, "image_auto", rclcpp::QoS(4), options),
    flux::Error);
  options.image_slots = flux_wrapper::ImageSlots::On;
  options.device = flux_wrapper::Device::Cpu;
  options.alloc = flux_wrapper::Alloc::Slot;
  EXPECT_THROW(
    flux_wrapper::create_publisher<Image>(*node_, "image_host", rclcpp::QoS(4), options),
    flux::Error);
#endif
}

TEST_F(WrapperTest, CudaSubscriptionGetsASlotHostImageOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::optional<OnDevice<Image>> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  auto sub = flux_wrapper::create_subscription<Image>(
    *node_, "slot_host_image", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      got = read_device(v);
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.alloc = flux_wrapper::Alloc::Slot;
  auto pub =
    flux_wrapper::create_publisher<Image>(*node_, "slot_host_image", rclcpp::QoS(4), options);
  ASSERT_FALSE(pub->uses_device());

  const Image want = image(4, {11, 22, 33, 44, 55, 66});
  run_until(done, [&] { EXPECT_TRUE(pub->publish(want)); });

  ASSERT_TRUE(got);
  EXPECT_TRUE(got->on_device);
  EXPECT_EQ(got->device_bytes, want.data);
  EXPECT_EQ(got->msg, want);
#endif
}

TEST_F(WrapperTest, CudaSubscriptionGetsAHostPointCloudOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::optional<OnDevice<PointCloud2>> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<PointCloud2> sub(
    *node_, "host_cloud", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      got = read_device(v);
      done = true;
    },
    sub_options);
  flux_wrapper::Publisher<PointCloud2> pub(*node_, "host_cloud", rclcpp::QoS(4));

  const PointCloud2 want = cloud(4, 3);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });

  ASSERT_TRUE(got);
  EXPECT_TRUE(got->on_device);
  EXPECT_TRUE(got->stream);
  EXPECT_EQ(got->device_bytes, want.data);
  EXPECT_EQ(got->msg, want);
#endif
}

// Data past a small slot goes to the publisher's arena; a Cuda subscription reads it on the device
// as it reads data in the slot.
TEST_F(WrapperTest, CudaSubscriptionGetsHostDataPastItsSlotOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::optional<OnDevice<Image>> image_got;
  std::optional<OnDevice<PointCloud2>> cloud_got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<Image> image_sub(
    *node_, "big_image", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      image_got = read_device(v);
      done = image_got && cloud_got;
    },
    sub_options);
  flux_wrapper::Subscription<PointCloud2> cloud_sub(
    *node_, "big_cloud", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      cloud_got = read_device(v);
      done = image_got && cloud_got;
    },
    sub_options);
  flux_wrapper::Publisher<Image> image_pub(*node_, "big_image", rclcpp::QoS(4));
  flux_wrapper::Publisher<PointCloud2> cloud_pub(*node_, "big_cloud", rclcpp::QoS(4));

  std::vector<std::uint8_t> pixels(64 * 1024);
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    pixels[i] = static_cast<std::uint8_t>(i * 7);
  }
  const Image image_want = image(5, pixels);
  PointCloud2 cloud_want = cloud(5, 3);
  cloud_want.width = 8192;
  cloud_want.row_step = cloud_want.width * cloud_want.point_step;
  cloud_want.data.assign(pixels.begin(), pixels.end());
  cloud_want.data.resize(cloud_want.row_step);
  run_until(done, [&] {
    EXPECT_TRUE(image_pub.publish(image_want));
    EXPECT_TRUE(cloud_pub.publish(cloud_want));
  });

  ASSERT_TRUE(image_got && cloud_got);
  EXPECT_TRUE(image_got->on_device);
  EXPECT_EQ(image_got->device_bytes, image_want.data);
  EXPECT_EQ(image_got->msg, image_want);
  EXPECT_TRUE(cloud_got->on_device);
  EXPECT_EQ(cloud_got->device_bytes, cloud_want.data);
  EXPECT_EQ(cloud_got->msg, cloud_want);
#endif
}

// Held Views keep their device bytes: over flux their slots, over ROS their device buffers. Read
// on another stream, after() holds them back until that read is done.
TEST_F(WrapperTest, CudaHeldViewsKeepTheirDeviceBytes)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::vector<std::shared_ptr<const flux_wrapper::View<Image>>> kept;
  std::vector<std::vector<std::uint8_t>> seen;
  int after = 0;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  sub_options.max_borrow = 3;
  flux_wrapper::Subscription<Image> sub(
    *node_, "cuda_held", rclcpp::QoS(4),
    [&](std::shared_ptr<const flux_wrapper::View<Image>> v) {
      if (kept.size() < 2) {
        seen.push_back(read_device(*v).device_bytes);
        kept.push_back(std::move(v));
      } else if (++after == 12) {
        done = true;
      }
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.slot_count = 4;
  flux_wrapper::Publisher<Image> pub(*node_, "cuda_held", rclcpp::QoS(4), options);

  std::int32_t sec = 0;
  run_until(done, [&] {
    ++sec;
    EXPECT_TRUE(
      pub.publish(image(sec, std::vector<std::uint8_t>(6, static_cast<std::uint8_t>(sec)))));
  });
  ASSERT_TRUE(done);
  ASSERT_EQ(kept.size(), 2u);

  cudaStream_t own = nullptr;
  ASSERT_EQ(cudaStreamCreateWithFlags(&own, cudaStreamNonBlocking), cudaSuccess);
  std::vector<std::vector<std::uint8_t>> read(kept.size());
  for (std::size_t i = 0; i < kept.size(); ++i) {
    ASSERT_TRUE(kept[i]->on_device());
    read[i].resize(kept[i]->size());
    EXPECT_EQ(
      cudaMemcpyAsync(
        read[i].data(), kept[i]->device_ptr(), read[i].size(), cudaMemcpyDeviceToHost, own),
      cudaSuccess);
    EXPECT_TRUE(kept[i]->after(own));
  }
  kept.clear();
  EXPECT_EQ(cudaStreamSynchronize(own), cudaSuccess);
  EXPECT_EQ(cudaStreamDestroy(own), cudaSuccess);
  EXPECT_EQ(read, seen);
#endif
}

// Over ROS a message has nowhere to wait: with its one device buffer held, the next are skipped.
TEST_F(WrapperTest, CudaRosPathSkipsMessagesWhileItsBuffersAreHeld)
{
  SKIP_WITHOUT_CUDA();
  if (expect_flux()) {
    GTEST_SKIP() << "over flux a frame past max_borrow waits in the ring";
  }
#ifdef FLUX_WRAPPER_CUDA
  std::shared_ptr<const flux_wrapper::View<Image>> kept;
  std::atomic<int> calls{0};
  std::atomic<int> sent{0};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  sub_options.max_borrow = 1;  // one device buffer, which the kept view holds
  flux_wrapper::Subscription<Image> sub(
    *node_, "cuda_skip", rclcpp::QoS(4),
    [&](std::shared_ptr<const flux_wrapper::View<Image>> v) {
      ++calls;
      kept = std::move(v);
    },
    sub_options);
  auto counter = node_->create_subscription<Image>(
    "cuda_skip", rclcpp::QoS(4), [&](const Image::ConstSharedPtr &) { ++sent; });
  flux_wrapper::Publisher<Image> pub(*node_, "cuda_skip", rclcpp::QoS(4));
  const Image want = image(5, {1, 2, 3, 4, 5, 6});

  std::atomic<bool> done{false};
  run_until(done, [&] {
    EXPECT_TRUE(pub.publish(want));
    done = calls > 0 && sent >= 10;
  });
  EXPECT_EQ(calls, 1);
  ASSERT_TRUE(kept);
  EXPECT_EQ(kept->to_msg(), want);

  kept.reset();
  done = false;
  run_until(done, [&] {
    EXPECT_TRUE(pub.publish(want));
    done = calls > 1;
  });
  EXPECT_GT(calls, 1);
#endif
}

// A Cuda publisher's cloud, written from host and device memory and sent as ROS messages, reaches
// a Host subscription in host memory and a Cuda one in device memory.
TEST_F(WrapperTest, CudaPointCloudReachesHostAndCudaSubscriptions)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  // Frames left from an earlier phase have another stamp and are passed over.
  std::atomic<std::int32_t> want_sec{1};
  std::optional<PointCloud2> host_got;
  std::optional<PointCloud2> host_msg;
  bool host_on_device = true;
  std::optional<OnDevice<PointCloud2>> device_got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<PointCloud2> host_sub(
    *node_, "cuda_cloud", rclcpp::QoS(4), [&](const flux_wrapper::View<PointCloud2> & v) {
      if (v.stamp().sec == want_sec) {
        host_got = capture(v);
        host_msg = v.to_msg();
        host_on_device = v.on_device();
        done = device_got.has_value();
      }
    });
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<PointCloud2> device_sub(
    *node_, "cuda_cloud", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      if (v.stamp().sec == want_sec) {
        device_got = read_device(v);
        done = host_got.has_value();
      }
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<PointCloud2> pub(*node_, "cuda_cloud", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());

  PointCloud2 want;
  const auto phase = [&](std::int32_t sec, const std::function<void()> & publish_once) {
    want = cloud(sec, 3);
    want_sec = sec;
    host_got.reset();
    host_msg.reset();
    device_got.reset();
    done = false;
    run_until(done, publish_once);
    ASSERT_TRUE(host_got && device_got) << "phase " << sec;
    EXPECT_EQ(*host_got, want);
    EXPECT_EQ(*host_msg, want);
    EXPECT_FALSE(host_on_device);
    EXPECT_TRUE(device_got->on_device);
    EXPECT_EQ(device_got->device_bytes, want.data);
    EXPECT_EQ(device_got->msg, want);
  };
  const auto write = [&](const void * src) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_header(want.header);
    loan.set_height(want.height);
    loan.set_width(want.width);
    loan.set_fields(want.fields);
    loan.set_is_bigendian(want.is_bigendian);
    loan.set_point_step(want.point_step);
    loan.set_row_step(want.row_step);
    loan.set_is_dense(want.is_dense);
    const flux_wrapper::Buffer buf = loan.alloc_buffer(want.data.size());
    ASSERT_TRUE(buf);
    EXPECT_TRUE(buf.on_device());
    ASSERT_TRUE(buf.copy_from(src, want.data.size()));
    EXPECT_TRUE(pub.publish(std::move(loan)));
  };
  phase(1, [&] { write(want.data.data()); });
  std::optional<DeviceBytes> source;
  phase(2, [&] {
    if (!source) {
      source.emplace(want.data);
    }
    write(source->get());
  });
  phase(3, [&] { EXPECT_TRUE(pub.publish(want)); });
  phase(4, [&] { EXPECT_TRUE(pub.publish(std::make_unique<PointCloud2>(want))); });
#endif
}

// The header and fields travel in the frame's aux bytes, 4096 of them; the ROS path has no cap.
TEST_F(WrapperTest, CudaPointCloudOverItsAuxFailsTheLoan)
{
  SKIP_WITHOUT_CUDA();
  if (!expect_flux()) {
    GTEST_SKIP() << "the aux is a flux GPU frame's";
  }
  std::optional<PointCloud2> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<PointCloud2> sub(
    *node_, "capped_cloud", rclcpp::QoS(4), [&](const flux_wrapper::View<PointCloud2> & v) {
      got = v.to_msg();
      done = true;
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<PointCloud2> pub(*node_, "capped_cloud", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());

  auto long_frame = pub.loan();
  ASSERT_TRUE(long_frame);
  long_frame.set_header(header(1, std::string(5000, 'f')));
  EXPECT_FALSE(long_frame);
  EXPECT_FALSE(pub.publish(std::move(long_frame)));

  // Past the old caps (32 fields, 32-byte names, a 256-byte frame_id) a cloud goes out whole.
  PointCloud2 msg =
    cloud(1, 40, [](std::size_t i) { return std::string(40, 'n') + std::to_string(10 + i); });
  msg.header.frame_id = std::string(300, 'f');
  run_until(done, [&] { EXPECT_TRUE(pub.publish(msg)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, msg);
}

// Where Cuda cannot be had (a build without CUDA, no device, no flux GPU route), a Cuda publisher
// and subscription work as Host ones.
TEST_F(WrapperTest, CudaThatCannotBeHadIsHost)
{
#ifdef FLUX_WRAPPER_CUDA
  const bool cuda = no_cuda().empty();
#else
  const bool cuda = false;
#endif
  std::optional<PointCloud2> got;
  bool got_on_device = !cuda;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<PointCloud2> sub(
    *node_, "fallback", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      got = v.to_msg();
      got_on_device = v.on_device();
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<PointCloud2> pub(*node_, "fallback", rclcpp::QoS(4), options);
  EXPECT_EQ(pub.uses_device(), cuda);
  EXPECT_EQ(sub.uses_device(), cuda);

  const PointCloud2 want = cloud(1, 2);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
  EXPECT_EQ(got_on_device, cuda);
}

// Warnings this process logged, while a Logs is alive.
class Logs
{
public:
  Logs() : previous_(rcutils_logging_get_output_handler())
  {
    lines().clear();
    rcutils_logging_set_output_handler(&Logs::keep);
  }
  ~Logs() { rcutils_logging_set_output_handler(previous_); }
  Logs(const Logs &) = delete;
  auto operator=(const Logs &) -> Logs & = delete;
  Logs(Logs &&) = delete;
  auto operator=(Logs &&) -> Logs & = delete;

  [[nodiscard]] static auto count(std::string_view text) -> int
  {
    int n = 0;
    for (const std::string & l : lines()) {
      n += static_cast<int>(l.find(text) != std::string::npos);
    }
    return n;
  }

private:
  static auto lines() -> std::vector<std::string> &
  {
    static std::vector<std::string> l;
    return l;
  }
  static void keep(
    const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
    const char * format, va_list * args)
  {
    if (severity < RCUTILS_LOG_SEVERITY_WARN) {
      return;
    }
    std::array<char, 1024> buf{};
    va_list copy;
    va_copy(copy, *args);
    (void)std::vsnprintf(buf.data(), buf.size(), format, copy);
    va_end(copy);
    lines().emplace_back(buf.data());
  }

  rcutils_logging_output_handler_t previous_;
};

#if defined(FLUX_WRAPPER_CUDA) && defined(USE_FLUX_ENABLED)
// Sends `want` from a Cuda publisher through test_flux_wrapper.py's echo(), which reads it in
// Python and publishes it again with the Python flux_wrapper, and reads that with a Cuda
// subscription.
template <class MsgT>
auto echo_through_python(
  WrapperTest & t, const rclcpp::Node & node, const char * script, const char * type,
  const MsgT & want) -> std::optional<OnDevice<MsgT>>
{
  const std::string in = std::string(node.get_namespace()) + "/py_in_" + type;
  const std::string out = std::string(node.get_namespace()) + "/py_out_" + type;
  std::optional<OnDevice<MsgT>> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<MsgT> sub(
    t.node(), out, rclcpp::QoS(4),
    [&](const flux_wrapper::View<MsgT> & v) {
      got = read_device(v);
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<MsgT> pub(t.node(), in, rclcpp::QoS(4), options);

  std::vector<std::string> args = {"python3", script, type, in, out};
  std::vector<char *> argv;
  for (std::string & a : args) {
    argv.push_back(a.data());
  }
  argv.push_back(nullptr);
  pid_t pid = 0;
  const int spawned = posix_spawnp(&pid, "python3", nullptr, nullptr, argv.data(), environ);
  EXPECT_EQ(spawned, 0);
  // Without a child, pid 0 would signal this process group.
  if (spawned != 0) {
    return got;
  }
  t.run_until(done, [&] { (void)pub.publish(want); });
  EXPECT_EQ(::kill(pid, SIGINT), 0);
  int status = 0;
  EXPECT_EQ(::waitpid(pid, &status, 0), pid);
  return got;
}

// A header past the aux is logged once per publisher, with its field and the message's stamp, so
// the aux can be sized by it.
TEST_F(WrapperTest, AHeaderPastTheAuxIsLoggedOnceWithItsField)
{
  SKIP_WITHOUT_CUDA();
  if (!expect_flux()) {
    GTEST_SKIP() << "the aux is a flux GPU frame's";
  }
  const Logs logs;
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Image> pub(*node_, "over_logged", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  for (int i = 0; i < 3; ++i) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_header(header(5, std::string(5000, 'f')));
    EXPECT_FALSE(pub.publish(std::move(loan)));
  }
  flux_wrapper::Publisher<PointCloud2> clouds(*node_, "over_logged_cloud", rclcpp::QoS(4), options);
  EXPECT_FALSE(clouds.publish(
    cloud(1, 200, [](std::size_t i) { return std::string(40, 'n') + std::to_string(i); })));
  EXPECT_EQ(
    Logs::count(
      "over_logged: a message did not go out on Device::Cuda: header.frame_id (5000 B) did not "
      "fit the aux (4096 B, 60 B used before it); header.stamp 5.000000007"),
    1);
  EXPECT_EQ(
    Logs::count("over_logged_cloud: a message did not go out on Device::Cuda: fields (200 entries, "
                "names 8490 B)"),
    1);
}

// On Host the message's own strings go after its fixed fields in the slot. One past the slot fails
// the message, set by hand or copied from a ROS message, and is logged once per publisher.
TEST_F(WrapperTest, AStringPastTheSlotIsLoggedOnceWithItsField)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "the slot is a flux one";
  }
  const Logs logs;
  flux_wrapper::Publisher<Image> pub(*node_, "slot_over_logged", rclcpp::QoS(4));
  for (int i = 0; i < 2; ++i) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_header(header(5, std::string(9000, 'f')));
    EXPECT_FALSE(loan);
    EXPECT_FALSE(pub.publish(std::move(loan)));
  }
  Image msg = image(5, {1, 2, 3});
  msg.header.frame_id = std::string(9000, 'f');
  EXPECT_FALSE(pub.publish(msg));
  EXPECT_EQ(
    Logs::count(
      "slot_over_logged: a message did not go out: header.frame_id (9000 B) did not fit the slot "
      "(8192 B, 60 B used before it); header.stamp 5.000000007"),
    1);
  msg.header.frame_id = std::string(4096, 'f');
  std::optional<Image> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Image> sub(
    *node_, "slot_over_logged", rclcpp::QoS(4), [&](const flux_wrapper::View<Image> & v) {
      got = v.to_msg();
      done = true;
    });
  run_until(done, [&] { EXPECT_TRUE(pub.publish(msg)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, msg);
}

// Data past a Cuda publisher's slot is logged once as too large, not as fields over the aux.
TEST_F(WrapperTest, CudaDataPastTheSlotIsLoggedAsTooLarge)
{
  SKIP_WITHOUT_CUDA();
  if (!expect_flux()) {
    GTEST_SKIP() << "the slot is a flux GPU channel's";
  }
  const Logs logs;
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  options.slot_size = 4096;
  flux_wrapper::Publisher<Image> pub(*node_, "data_over_logged", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  for (int i = 0; i < 2; ++i) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    EXPECT_FALSE(loan.alloc_buffer(8192));
    EXPECT_FALSE(pub.publish(std::move(loan)));
  }
  EXPECT_FALSE(pub.publish(image(1, std::vector<std::uint8_t>(8192, 1))));
  EXPECT_EQ(Logs::count("data_over_logged failed: too large"), 1);
  EXPECT_EQ(Logs::count("over the aux"), 0);
}

// Each publisher and subscription that cannot have Cuda says so, with its topic.
TEST_F(WrapperTest, EveryCudaFallbackIsLoggedWithItsTopic)
{
#ifdef FLUX_WRAPPER_CUDA
  if (no_cuda().empty()) {
    GTEST_SKIP() << "Cuda can be had here: run with CUDA_VISIBLE_DEVICES= or build without CUDA";
  }
#endif
  const Logs logs;
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  const flux_wrapper::Publisher<Image> first(*node_, "fallback_first", rclcpp::QoS(1), options);
  const flux_wrapper::Publisher<Image> second(*node_, "fallback_second", rclcpp::QoS(1), options);
  const flux_wrapper::Subscription<Image> sub(
    *node_, "fallback_sub", rclcpp::QoS(1), [](const flux_wrapper::View<Image> &) {}, sub_options);
  EXPECT_EQ(Logs::count("fallback_first"), 1);
  EXPECT_EQ(Logs::count("fallback_second"), 1);
  EXPECT_EQ(Logs::count("fallback_sub"), 1);
}

// A C++ GPU frame read and written again by the Python flux_wrapper: each side reads the other's
// aux layout, of the standard types and of a custom one.
TEST_F(WrapperTest, GpuFramesGoThroughPython)
{
  SKIP_WITHOUT_CUDA();
  const char * script = std::getenv("FLUX_WRAPPER_PY_TEST");
  if (!expect_flux() || script == nullptr) {
    GTEST_SKIP() << "flux path, with FLUX_WRAPPER_PY_TEST set (ctest sets it)";
  }
  const Image image_want = image(5, {5, 6, 7, 8, 9, 10});
  const auto image_got = echo_through_python(*this, *node_, script, "Image", image_want);
  ASSERT_TRUE(image_got);
  EXPECT_TRUE(image_got->on_device);
  EXPECT_EQ(image_got->device_bytes, image_want.data);
  EXPECT_EQ(image_got->msg, image_want);

  const PointCloud2 cloud_want = cloud(5, 3);
  const auto cloud_got = echo_through_python(*this, *node_, script, "PointCloud2", cloud_want);
  ASSERT_TRUE(cloud_got);
  EXPECT_TRUE(cloud_got->on_device);
  EXPECT_EQ(cloud_got->device_bytes, cloud_want.data);
  EXPECT_EQ(cloud_got->msg, cloud_want);

  const Foo foo_want = foo(5, {7, 7, 8});
  const auto foo_got = echo_through_python(*this, *node_, script, "Foo", foo_want);
  ASSERT_TRUE(foo_got);
  EXPECT_TRUE(foo_got->on_device);
  EXPECT_EQ(foo_got->device_bytes, foo_want.data);
  EXPECT_EQ(foo_got->msg, foo_want);
}
#endif

#ifdef USE_FLUX_ENABLED
// The aux bytes come from another process. A frame whose aux does not parse is not delivered.
// A good aux is a frame of the type with data empty, written by its Builder.
auto aux_of_image(std::string_view frame_id) -> std::vector<std::uint8_t>
{
  std::vector<std::uint8_t> buf(512);
  sensor_msgs::flux_msg::Image::Builder b(buf.data(), buf.size());
  b.set__header__frame_id(frame_id);
  b.set__encoding("rgb8");
  buf.resize(b.size__());
  return buf;
}

auto aux_of_cloud(std::string_view frame_id) -> std::vector<std::uint8_t>
{
  std::vector<std::uint8_t> buf(512);
  sensor_msgs::flux_msg::PointCloud2::Builder b(buf.data(), buf.size());
  b.set__header__frame_id(frame_id);
  auto f = b.alloc__fields(1);
  f[0].set__name("x");
  buf.resize(b.size__());
  return buf;
}

// The same aux with its first descriptor (frame_id) pointed past it.
auto past_the_end(std::vector<std::uint8_t> aux) -> std::vector<std::uint8_t>
{
  const std::uint32_t far = 1U << 20;
  std::memcpy(aux.data() + 8, &far, sizeof(far));
  return aux;
}

TEST_F(WrapperTest, GpuImageFrameWithABadAuxIsSkipped)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "flux path only";
  }
  const auto good = aux_of_image("ok");
  expect_bad_aux_skipped<Image>(
    "bad_aux", good,
    {std::vector<std::uint8_t>(good.begin(), good.begin() + 10), past_the_end(good)});
}

TEST_F(WrapperTest, GpuPointCloudFrameWithABadAuxIsSkipped)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "flux path only";
  }
  const auto good = aux_of_cloud("ok");
  expect_bad_aux_skipped<PointCloud2>(
    "bad_cloud_aux", good,
    {std::vector<std::uint8_t>(good.begin(), good.end() - 1), past_the_end(good)});
}

// The C ABI, the C++ constant and the Python module agree; a split would leave a channel unread.
TEST(GpuChannel, FingerprintsAreTheTypesGpuFingerprint)
{
  EXPECT_EQ(
    flux_wrapper::detail::Gpu<Image>::kFingerprint,
    flux_gpu_fingerprint(sensor_msgs::flux_msg::Image::kFingerprint));
  EXPECT_EQ(
    flux_wrapper::detail::Gpu<PointCloud2>::kFingerprint,
    flux_gpu_fingerprint(sensor_msgs::flux_msg::PointCloud2::kFingerprint));
}
#endif

// A type without accessors of its own is set from its ROS message and read as one, and its root
// data is written and read in place, on either path.
TEST_F(WrapperTest, AnyTypeThroughALoanWithItsDataInPlace)
{
  static_assert(flux_wrapper::detail::kRootData<Foo> && flux_wrapper::detail::kRootHeader<Foo>);
  struct Got
  {
    std::int32_t sec;
    std::string frame;
    Foo fields;
    std::vector<std::uint8_t> data;
    std::size_t size;
    Foo msg;
  };
  std::optional<Got> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Foo> sub(
    *node_, "foo", rclcpp::QoS(4), [&](const flux_wrapper::View<Foo> & v) {
      got = Got{v.stamp().sec,    std::string(v.frame_id()),
                v.without_data(), {v.data().begin(), v.data().end()},
                v.size(),         v.to_msg()};
      done = true;
    });
  flux_wrapper::Publisher<Foo> pub(*node_, "foo", rclcpp::QoS(4));
  EXPECT_EQ(pub.uses_flux(), expect_flux());

  // set_from() leaves data alone: what alloc_data() wrote goes out, not the message's data.
  const Foo fields = foo(8, {1, 2, 3});
  run_until(done, [&] {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    const auto data = loan.alloc_data(4);
    ASSERT_EQ(data.size(), 4u);
    std::fill(data.begin(), data.end(), std::uint8_t{9});
    loan.set_from(fields);
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });

  ASSERT_TRUE(got);
  EXPECT_EQ(got->sec, 8);
  EXPECT_EQ(got->frame, "foo_frame");
  EXPECT_EQ(got->fields, without(fields));
  EXPECT_EQ(got->data, (std::vector<std::uint8_t>{9, 9, 9, 9}));
  EXPECT_EQ(got->size, 4u);
  Foo whole = fields;
  whole.data = {9, 9, 9, 9};
  EXPECT_EQ(got->msg, whole);
}

TEST_F(WrapperTest, AnyTypeFromARosMessage)
{
  std::atomic<std::int32_t> want_sec{1};
  std::optional<Foo> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Foo> sub(
    *node_, "foo_message", rclcpp::QoS(4), [&](const flux_wrapper::View<Foo> & v) {
      if (v.stamp().sec == want_sec) {
        got = v.to_msg();
        done = true;
      }
    });
  flux_wrapper::Publisher<Foo> pub(*node_, "foo_message", rclcpp::QoS(4));
  const Foo kept = foo(1, {4, 5, 6});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(kept)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, kept);

  got.reset();
  done = false;
  want_sec = 2;
  const Foo owned = foo(2, {});
  run_until(done, [&] { EXPECT_TRUE(pub.publish(std::make_unique<Foo>(owned))); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, owned);
}

// T[1] reaches the subscriber as the array of one it was sent as, on either path. The Python test
// of the same name checks the same.
TEST_F(WrapperTest, OneElementArraysAreCarriedAsArrays)
{
  std::optional<One> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<One> sub(
    *node_, "one", rclcpp::QoS(4), [&](const flux_wrapper::View<One> & v) {
      got = v.to_msg();
      done = true;
    });
  flux_wrapper::Publisher<One> pub(*node_, "one", rclcpp::QoS(4));
  const One want = one_elements();
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
}

#ifdef USE_FLUX_ENABLED
// The generated adapter reads and writes T[1] as a span of one, and its bridge copies it to and
// from the rosidl array. The Python test of the same name checks the same.
TEST(GeneratedAdapter, OneElementArraysAreSpansOfOne)
{
  namespace fm = flux_wrapper_test_msgs::flux_msg;
  const One want = one_elements();
  std::vector<std::uint8_t> buf(4096);
  fm::One::Builder b(buf.data(), buf.size());
  fm::msg_to_frame(want, b);
  ASSERT_TRUE(b.ok__());
  const fm::One::View v(buf.data(), b.size__());
  static_assert(std::is_same_v<decltype(v.scalar()), float>);
  static_assert(std::is_same_v<decltype(v.value()), flux::wire::Span<const float>>);
  static_assert(std::is_same_v<decltype(b.value()), flux::wire::Span<float>>);
  ASSERT_EQ(v.value().size(), 1U);
  EXPECT_EQ(v.value()[0], 1.5F);
  EXPECT_EQ(v.big()[0], -9);
  EXPECT_EQ(v.part_one__0__v()[0], 5.5);
  EXPECT_EQ(v.parts(1).v()[0], 7.5);
  EXPECT_EQ(v.item_seq(1).code()[0], 11);
  EXPECT_EQ(fm::frame_to_msg(v), want);
  EXPECT_TRUE(v.ok__());
}
#endif

// Without a root data the loan sets and the view reads every field; a root header still has
// set_header(), stamp() and frame_id().
TEST_F(WrapperTest, ATypeWithoutDataIsSetAndReadWhole)
{
  static_assert(!flux_wrapper::detail::kRootData<Bar>);
  std::optional<Bar> got;
  std::optional<Bar> fields;
  std::string frame;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Bar> sub(
    *node_, "bar", rclcpp::QoS(4), [&](const flux_wrapper::View<Bar> & v) {
      got = v.to_msg();
      fields = v.without_data();
      frame = std::string(v.frame_id());
      done = v.stamp().sec == 9;
    });
  flux_wrapper::Publisher<Bar> pub(*node_, "bar", rclcpp::QoS(4));
  Bar want = bar(3);
  run_until(done, [&] {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_from(want);
    loan.set_header(header(9, "late"));
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });
  ASSERT_TRUE(got);
  want.header = header(9, "late");
  EXPECT_EQ(*got, want);
  EXPECT_EQ(*fields, want);
  EXPECT_EQ(frame, "late");
}

// A field the loan does not set is the type's default, not the last loan's. The Python test of the
// same name checks the same.
TEST_F(WrapperTest, ALoanStartsFromAnEmptyMessage)
{
  for (const flux_wrapper::Device device :
       {flux_wrapper::Device::Cpu, flux_wrapper::Device::Cuda}) {
    const bool cuda = device == flux_wrapper::Device::Cuda;
    const std::string topic = cuda ? "foo_fresh_cuda" : "foo_fresh_host";
    std::optional<Foo> got;
    std::atomic<bool> done{false};
    flux_wrapper::Subscription<Foo> sub(
      *node_, topic, rclcpp::QoS(4), [&](const flux_wrapper::View<Foo> & v) {
        if (v.stamp().sec == 2) {
          got = v.without_data();
          done = true;
        }
      });
    flux_wrapper::PublisherOptions options;
    options.device = device;
    flux_wrapper::Publisher<Foo> pub(*node_, topic, rclcpp::QoS(4), options);
    run_until(done, [&] {
      auto whole = pub.loan();
      whole.set_from(foo(1, {}));
      EXPECT_TRUE(pub.publish(std::move(whole)));
      auto header_only = pub.loan();
      header_only.set_header(header(2, "only_header"));
      EXPECT_TRUE(pub.publish(std::move(header_only)));
    });
    ASSERT_TRUE(got) << topic;
    Foo want;
    want.header = header(2, "only_header");
    EXPECT_EQ(*got, want) << topic;
  }
}

// A standard type flux_std_adapters generates needs no include of the driver's.
TEST_F(WrapperTest, AStandardTypeIsCarried)
{
  std::optional<Imu> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Imu> sub(
    *node_, "imu", rclcpp::QoS(4), [&](const flux_wrapper::View<Imu> & v) {
      got = v.to_msg();
      done = true;
    });
  flux_wrapper::Publisher<Imu> pub(*node_, "imu", rclcpp::QoS(4));
  EXPECT_EQ(pub.uses_flux(), expect_flux());
  const Imu want = imu(4);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
}

// A root data of byte[] is written in place as uint8[] is; a type without a header has no stamp().
TEST_F(WrapperTest, AByteDataWithoutAHeader)
{
  static_assert(flux_wrapper::detail::kRootData<Blob> && !flux_wrapper::detail::kRootHeader<Blob>);
  std::optional<Blob> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Blob> sub(
    *node_, "blob", rclcpp::QoS(4), [&](const flux_wrapper::View<Blob> & v) {
      got = v.to_msg();
      done = v.size() == 3;
    });
  flux_wrapper::Publisher<Blob> pub(*node_, "blob", rclcpp::QoS(4));
  Blob want;
  want.seq = 11;
  run_until(done, [&] {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_from(want);
    const auto data = loan.alloc_data(3);
    ASSERT_EQ(data.size(), 3u);
    data[0] = 1;
    data[1] = 2;
    data[2] = 3;
    EXPECT_TRUE(pub.publish(std::move(loan)));
  });
  ASSERT_TRUE(got);
  want.data = {1, 2, 3};
  EXPECT_EQ(*got, want);
}

// set_from() and without_data() copy the other fields and never the payload: no allocation the
// size of data, on either path, where to_msg() makes one.
TEST_F(WrapperTest, WithoutDataAndSetFromDoNotCopyThePayload)
{
  const std::size_t payload = std::size_t{4} << 20;
  const Foo big = foo(6, std::vector<std::uint8_t>(payload, 7));
  flux_wrapper::Publisher<Foo> pub(*node_, "foo_big", rclcpp::QoS(4));
  {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    largest = 0;
    watching = true;
    loan.set_from(big);
    watching = false;
    EXPECT_LT(largest, payload / 4);
  }

  struct Got
  {
    Foo fields;
    std::size_t fields_alloc = 0;
    Foo msg;
    std::size_t msg_alloc = 0;
  };
  std::optional<Got> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<Foo> sub(
    *node_, "foo_big", rclcpp::QoS(4), [&](const flux_wrapper::View<Foo> & v) {
      Got g;
      largest = 0;
      watching = true;
      g.fields = v.without_data();
      g.fields_alloc = largest;
      largest = 0;
      g.msg = v.to_msg();
      g.msg_alloc = largest;
      watching = false;
      got = std::move(g);
      done = true;
    });
  run_until(done, [&] { EXPECT_TRUE(pub.publish(big)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(got->fields, without(big));
  EXPECT_LT(got->fields_alloc, payload / 4);
  EXPECT_EQ(got->msg, big);
  EXPECT_GE(got->msg_alloc, payload);
}

// Device::Cuda needs a root data: without one the publisher and the subscription are Host, each
// saying so with its topic.
TEST_F(WrapperTest, CudaOnATypeWithoutDataIsHost)
{
  const Logs logs;
  std::optional<Bar> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions sub_options;
  sub_options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<Bar> sub(
    *node_, "bar_cuda", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Bar> & v) {
      got = v.to_msg();
      done = true;
    },
    sub_options);
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Bar> pub(*node_, "bar_cuda", rclcpp::QoS(4), options);
  EXPECT_FALSE(pub.uses_device());
  const Bar want = bar(2);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(want)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(*got, want);
  EXPECT_EQ(Logs::count("bar_cuda: Device::Cuda, but the type has no root uint8[] data"), 2);
}

#ifdef FLUX_WRAPPER_CUDA
// What a subscription of a Foo got: as read_device(), and the host bytes and the other fields.
struct FooGot
{
  OnDevice<Foo> device;
  std::vector<std::uint8_t> host;
  Foo fields;
};
#endif

// A custom type's data in each pairing of publisher and subscription devices: a Cuda subscription
// has it in device memory, a Host one in host memory (of a Cuda publisher on a discrete GPU, the
// copy flux makes at take).
TEST_F(WrapperTest, CudaAnyTypeInEveryDevicePairing)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  using flux_wrapper::Device;
  std::int32_t sec = 0;
  for (const Device pub_device : {Device::Cpu, Device::Cuda}) {
    for (const Device sub_device : {Device::Cpu, Device::Cuda}) {
      ++sec;
      const std::string topic = "foo_pair" + std::to_string(sec);
      const Foo want = foo(sec, {3, 1, 4, 1, 5, static_cast<std::uint8_t>(sec)});
      std::optional<FooGot> got;
      std::atomic<bool> done{false};
      flux_wrapper::SubscriptionOptions sub_options;
      sub_options.device = sub_device;
      flux_wrapper::Subscription<Foo> sub(
        *node_, topic, rclcpp::QoS(4),
        [&](const flux_wrapper::View<Foo> & v) {
          got = FooGot{read_device(v), {v.data().begin(), v.data().end()}, v.without_data()};
          done = true;
        },
        sub_options);
      flux_wrapper::PublisherOptions options;
      options.device = pub_device;
      flux_wrapper::Publisher<Foo> pub(*node_, topic, rclcpp::QoS(4), options);
      const bool cuda_pub = pub_device == Device::Cuda;
      ASSERT_EQ(pub.uses_device(), cuda_pub);
      const DeviceBytes source(want.data);
      run_until(done, [&] {
        auto loan = pub.loan();
        ASSERT_TRUE(loan);
        loan.set_from(want);
        const flux_wrapper::Buffer buf = loan.alloc_buffer(want.data.size());
        ASSERT_TRUE(buf);
        EXPECT_EQ(buf.on_device(), cuda_pub);
        ASSERT_TRUE(buf.copy_from(cuda_pub ? source.get() : want.data.data(), want.data.size()));
        EXPECT_TRUE(pub.publish(std::move(loan)));
      });
      const std::string pairing = (cuda_pub ? "Cuda->" : "Host->") +
                                  std::string(sub_device == Device::Cuda ? "Cuda" : "Host");
      ASSERT_TRUE(got) << pairing;
      if (sub_device == Device::Cuda) {
        EXPECT_TRUE(got->device.on_device) << pairing;
        EXPECT_EQ(got->device.device_bytes, want.data) << pairing;
      } else {
        EXPECT_FALSE(got->device.on_device) << pairing;
        EXPECT_EQ(got->host, want.data) << pairing;
      }
      EXPECT_EQ(got->device.msg, want) << pairing;
      EXPECT_EQ(got->fields, without(want)) << pairing;
    }
  }
#endif
}

// Of a type without accessors the log cannot name the field that did not fit, only the size.
TEST_F(WrapperTest, AnyTypePastTheSlotIsLoggedOnceWithItsSize)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "the slot is a flux one";
  }
  const Logs logs;
  flux_wrapper::Publisher<Foo> pub(*node_, "foo_over_logged", rclcpp::QoS(4));
  Foo m = foo(5, {1});
  m.label = std::string(9000, 'l');
  for (int i = 0; i < 2; ++i) {
    auto loan = pub.loan();
    ASSERT_TRUE(loan);
    loan.set_from(m);
    EXPECT_FALSE(loan);
    EXPECT_FALSE(pub.publish(std::move(loan)));
  }
  EXPECT_FALSE(pub.publish(m));
  EXPECT_EQ(
    Logs::count("foo_over_logged: a message did not go out: the fields set from it did not fit "
                "the slot ("),
    1);
  EXPECT_EQ(Logs::count("B used before them); header.stamp 5.000000007. Later ones"), 1);
#ifdef FLUX_WRAPPER_CUDA
  if (!no_cuda().empty()) {
    return;
  }
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Publisher<Foo> gpu(*node_, "foo_over_aux", rclcpp::QoS(4), options);
  ASSERT_TRUE(gpu.uses_device());
  m.label = std::string(5000, 'l');
  EXPECT_FALSE(gpu.publish(m));
  EXPECT_EQ(
    Logs::count("foo_over_aux: a message did not go out on Device::Cuda: the fields set from it "
                "did not fit the aux (4096 B, "),
    1);
#ifdef USE_FLUX_ENABLED
  // The header set alone is named; the Python test checks the same line.
  flux_wrapper::Publisher<Foo> header_gpu(*node_, "foo_header_aux", rclcpp::QoS(4), options);
  auto loan = header_gpu.loan();
  loan.set_header(header(5, std::string(5000, 'f')));
  EXPECT_FALSE(loan);
  EXPECT_FALSE(header_gpu.publish(std::move(loan)));
  const std::string used = std::to_string(flux_wrapper_test_msgs::flux_msg::Foo::kScalarBytes);
  EXPECT_EQ(
    Logs::count(
      "foo_header_aux: a message did not go out on Device::Cuda: header.frame_id (5000 B) did not "
      "fit the aux (4096 B, " +
      used + " B used before it); header.stamp 5.000000007. Later ones are not logged"),
    1);
#endif
#endif
}

// A Loan that found no free slot is false, and filling it anyway is harmless: publish() sends
// nothing. On Device::Cuda it has no aux to write the fields to.
TEST_F(WrapperTest, ALoanWithNoFreeSlotIsHarmlessToFill)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "the slots are flux's";
  }
  for (const flux_wrapper::Device device :
       {flux_wrapper::Device::Cpu, flux_wrapper::Device::Cuda}) {
    flux_wrapper::PublisherOptions options;
    options.device = device;
    options.slot_count = 2;
    const std::string suffix = device == flux_wrapper::Device::Cuda ? "_cuda" : "_host";
    flux_wrapper::Publisher<Image> images(*node_, "full_image" + suffix, rclcpp::QoS(1), options);
    flux_wrapper::Publisher<Foo> foos(*node_, "full_foo" + suffix, rclcpp::QoS(1), options);
    std::vector<flux_wrapper::Loan<Image>> held_images;
    std::vector<flux_wrapper::Loan<Foo>> held_foos;
    for (int i = 0; i < 2; ++i) {
      held_images.push_back(images.loan());
      held_foos.push_back(foos.loan());
    }
    auto image_loan = images.loan();
    image_loan.set_from(image(1, {1}));
    EXPECT_FALSE(image_loan.alloc_buffer(1));
    EXPECT_FALSE(image_loan);
    const flux_wrapper::PublishResult r = images.publish(std::move(image_loan));
    EXPECT_FALSE(r);
    EXPECT_EQ(r.status(), flux_wrapper::Published::Backpressure);
    auto foo_loan = foos.loan();
    foo_loan.set_from(foo(1, {1}));
    EXPECT_FALSE(foo_loan.alloc_buffer(1));
    EXPECT_FALSE(foo_loan);
    EXPECT_FALSE(foos.publish(std::move(foo_loan)));
  }
}

// A false Loan hands out no data to write, as Python's None: publish() would drop it.
template <class MsgT>
void expect_no_data(flux_wrapper::Loan<MsgT> & loan, const std::string & what)
{
  EXPECT_FALSE(loan) << what;
  EXPECT_TRUE(loan.alloc_data(64).empty()) << what;
  EXPECT_FALSE(loan.alloc_buffer(64)) << what;
  EXPECT_FALSE(loan) << what;
}

// A Loan made without a publisher has no message: false on every path.
TEST_F(WrapperTest, ALoanWithoutAMessageHandsOutNoData)
{
  flux_wrapper::Loan<Image> image_loan;
  expect_no_data(image_loan, "Image");
  flux_wrapper::Loan<PointCloud2> cloud_loan;
  expect_no_data(cloud_loan, "PointCloud2");
  flux_wrapper::Loan<Foo> foo_loan;
  expect_no_data(foo_loan, "Foo");
}

// After a field past the slot (Host) or the aux (Cuda), or data past where it goes, the Loan is
// false and the data asked of it after is empty.
TEST_F(WrapperTest, AFalseLoanHandsOutNoData)
{
  if (!expect_flux()) {
    GTEST_SKIP() << "the slots are flux's";
  }
  std::vector<flux_wrapper::Device> devices{flux_wrapper::Device::Cpu};
#ifdef FLUX_WRAPPER_CUDA
  if (no_cuda().empty()) {
    devices.push_back(flux_wrapper::Device::Cuda);
  }
#endif
  for (const flux_wrapper::Device device : devices) {
    flux_wrapper::PublisherOptions options;
    options.device = device;
    const bool cuda = device == flux_wrapper::Device::Cuda;
    const std::string suffix = cuda ? "_cuda" : "_host";
    // Past the 8192-byte slot of a Host publisher and the 4096-byte aux of a Cuda one.
    const std::size_t over = 9000;
    flux_wrapper::Publisher<Image> images(*node_, "false_image" + suffix, rclcpp::QoS(1), options);
    flux_wrapper::Publisher<PointCloud2> clouds(
      *node_, "false_cloud" + suffix, rclcpp::QoS(1), options);
    flux_wrapper::Publisher<Foo> foos(*node_, "false_foo" + suffix, rclcpp::QoS(1), options);
    ASSERT_EQ(images.uses_device(), cuda);

    auto image_loan = images.loan();
    ASSERT_TRUE(image_loan);
    image_loan.set_header(header(1, std::string(over, 'f')));
    expect_no_data(image_loan, "Image header" + suffix);
    EXPECT_FALSE(images.publish(std::move(image_loan)));

    auto cloud_loan = clouds.loan();
    ASSERT_TRUE(cloud_loan);
    cloud_loan.set_header(header(1, std::string(over, 'f')));
    expect_no_data(cloud_loan, "PointCloud2 header" + suffix);
    EXPECT_FALSE(clouds.publish(std::move(cloud_loan)));

    Foo m = foo(1, {1});
    m.label = std::string(over, 'l');
    auto foo_loan = foos.loan();
    ASSERT_TRUE(foo_loan);
    foo_loan.set_from(m);
    expect_no_data(foo_loan, "Foo set_from" + suffix);
    EXPECT_FALSE(foos.publish(std::move(foo_loan)));

    // Data past the arena (Host) or the slot (Cuda) fails the Loan; smaller data after is empty.
    auto too_large = images.loan();
    ASSERT_TRUE(too_large);
    EXPECT_FALSE(too_large.alloc_buffer(std::size_t{1} << 40));
    expect_no_data(too_large, "Image data" + suffix);
    EXPECT_FALSE(images.publish(std::move(too_large)));
  }
}

}  // namespace

// The same code pairs two topics by stamp over flux and over ROS: each pair's Views read the
// frames they came from, and a View the synchronizer queued still reads after its callback.
TEST_F(WrapperTest, AMessageFiltersSynchronizerPairsTwoTopicsByStamp)
{
  using flux_wrapper::message_filters::Stamped;
  using flux_wrapper::message_filters::Subscriber;
  using Policy = ::message_filters::sync_policies::ApproximateTime<Stamped<Image>, Stamped<Image>>;
  const rclcpp::QoS qos(10);
  flux_wrapper::Publisher<Image> lpub(node(), "sync_left", qos);
  flux_wrapper::Publisher<Image> rpub(node(), "sync_right", qos);
  Subscriber<Image> left(node(), "sync_left", 10, qos);
  Subscriber<Image> right(node(), "sync_right", 10, qos);
  ::message_filters::Synchronizer<Policy> sync(Policy(10), left, right);
  std::vector<std::pair<std::int32_t, std::uint8_t>> got;
  std::atomic<bool> done{false};
  using Ptr = std::shared_ptr<const Stamped<Image>>;
  const auto on_pair = [&](const Ptr & l, const Ptr & r) {
    EXPECT_EQ(l->header.stamp, r->header.stamp);
    EXPECT_EQ(l->header.frame_id, "camera");
    EXPECT_EQ(l->view->stamp(), l->header.stamp);
    EXPECT_EQ(l->view->data()[0] + 100, r->view->data()[0]);
    got.emplace_back(l->header.stamp.sec, l->view->data()[0]);
    done = got.size() >= 3;
  };
  sync.registerCallback(std::bind(on_pair, std::placeholders::_1, std::placeholders::_2));
  std::int32_t sec = 0;
  run_until(done, [&] {
    ++sec;
    const auto v = static_cast<std::uint8_t>(sec);
    EXPECT_TRUE(lpub.publish(image(sec, {v, v, v, v, v, v})));
    EXPECT_TRUE(rpub.publish(image(sec, std::vector<std::uint8_t>(6, v + 100))));
  });
  ASSERT_GE(got.size(), 3U);
  for (const auto & [s, v] : got) {
    EXPECT_EQ(static_cast<std::uint8_t>(s), v);
  }
  EXPECT_EQ(left.subscription().uses_flux(), expect_flux());
  EXPECT_GE(left.forwarded(), 3U);
  EXPECT_EQ(left.unreadable(), 0U);
}

namespace
{
// The user's work on a pair in the message_filters example of docs/ros2_tools.md.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic<bool> paired{false};

template <class L, class R>
void use(const L &, const R &)
{
  paired = true;
}
}  // namespace

// The message_filters example of docs/ros2_tools.md, as written there.
TEST_F(WrapperTest, TheDocumentedSynchronizerPairsTwoTopics)
{
  const rclcpp::Node::SharedPtr node = node_;
  // [doc:wrapper_message_filters]
  using flux_wrapper::message_filters::Stamped;
  using Policy = message_filters::sync_policies::ApproximateTime<Stamped<Image>, Stamped<Image>>;
  using Ptr = std::shared_ptr<const Stamped<Image>>;

  flux_wrapper::message_filters::Subscriber<Image> left(*node, "left", 10, rclcpp::QoS(10));
  flux_wrapper::message_filters::Subscriber<Image> right(*node, "right", 10, rclcpp::QoS(10));
  message_filters::Synchronizer<Policy> sync(Policy(10), left, right);
  const auto on_pair = [](const Ptr & l, const Ptr & r) { use(l->view->data(), r->view->data()); };
  sync.registerCallback(std::bind(on_pair, std::placeholders::_1, std::placeholders::_2));
  // [doc:/wrapper_message_filters]
  flux_wrapper::Publisher<Image> lpub(*node, "left", rclcpp::QoS(10));
  flux_wrapper::Publisher<Image> rpub(*node, "right", rclcpp::QoS(10));
  std::int32_t sec = 0;
  run_until(paired, [&] {
    ++sec;
    EXPECT_TRUE(lpub.publish(image(sec, {1, 2, 3})));
    EXPECT_TRUE(rpub.publish(image(sec, {4, 5, 6})));
  });
  EXPECT_TRUE(paired);
}

// A negative stamp is no ROS time: the filter counts it instead of forwarding it to a synchronizer
// that would throw on it.
TEST_F(WrapperTest, AMessageFiltersInputDropsANegativeStamp)
{
  const rclcpp::QoS qos(10);
  flux_wrapper::Publisher<Image> pub(node(), "sync_negative", qos);
  flux_wrapper::message_filters::Subscriber<Image> in(node(), "sync_negative", 4, qos);
  std::atomic<bool> done{false};
  run_until(done, [&] {
    EXPECT_TRUE(pub.publish(image(-1, {1, 2, 3, 4, 5, 6})));
    done = in.unreadable() > 0;
  });
  EXPECT_GT(in.unreadable(), 0U);
  EXPECT_EQ(in.forwarded(), 0U);
}

namespace
{
struct Decoded
{
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  int components = 0;
  std::vector<std::uint8_t> pixels;  // RGB, or gray for one component
};

auto decode_jpeg(const std::uint8_t * data, std::size_t n) -> Decoded
{
  jpeg_decompress_struct c{};
  jpeg_error_mgr err{};
  c.err = jpeg_std_error(&err);
  jpeg_create_decompress(&c);
  jpeg_mem_src(&c, data, n);
  jpeg_read_header(&c, TRUE);
  c.out_color_space = c.jpeg_color_space == JCS_GRAYSCALE ? JCS_GRAYSCALE : JCS_RGB;
  jpeg_start_decompress(&c);
  Decoded d{c.output_width, c.output_height, c.output_components, {}};
  d.pixels.resize(static_cast<std::size_t>(d.width) * d.height * d.components);
  while (c.output_scanline < c.output_height) {
    JSAMPROW row = d.pixels.data() + static_cast<std::size_t>(c.output_scanline) * d.width *
                                       static_cast<std::size_t>(d.components);
    jpeg_read_scanlines(&c, &row, 1);
  }
  jpeg_finish_decompress(&c);
  jpeg_destroy_decompress(&c);
  return d;
}

constexpr std::uint32_t kJpegW = 64;
constexpr std::uint32_t kJpegH = 48;

// A smooth RGB gradient, which JPEG at quality 95 keeps within a few levels.
auto gradient_rgb() -> std::vector<std::uint8_t>
{
  std::vector<std::uint8_t> rgb;
  for (std::uint32_t y = 0; y < kJpegH; ++y) {
    for (std::uint32_t x = 0; x < kJpegW; ++x) {
      rgb.push_back(static_cast<std::uint8_t>(x * 255 / (kJpegW - 1)));
      rgb.push_back(static_cast<std::uint8_t>(y * 255 / (kJpegH - 1)));
      rgb.push_back(128);
    }
  }
  return rgb;
}

// The gradient in `encoding`, rows `pad` bytes longer than the pixels.
auto gradient_image(const std::string & encoding, std::uint32_t pad) -> Image
{
  const std::vector<std::uint8_t> rgb = gradient_rgb();
  const bool mono = encoding == "mono8";
  const std::size_t c = mono ? 1 : encoding.size() == 5 ? 4 : 3;
  const bool bgr = encoding[0] == 'b';
  Image m;
  m.header = header(5, "camera");
  m.height = kJpegH;
  m.width = kJpegW;
  m.encoding = encoding;
  m.step = static_cast<std::uint32_t>(kJpegW * c + pad);
  m.data.assign(static_cast<std::size_t>(m.step) * kJpegH, 0);
  for (std::uint32_t y = 0; y < kJpegH; ++y) {
    for (std::uint32_t x = 0; x < kJpegW; ++x) {
      const std::uint8_t * p = &rgb[(static_cast<std::size_t>(y) * kJpegW + x) * 3];
      std::uint8_t * q = &m.data[static_cast<std::size_t>(y) * m.step + x * c];
      if (mono) {
        q[0] = p[0];
      } else {
        q[0] = bgr ? p[2] : p[0];
        q[1] = p[1];
        q[2] = bgr ? p[0] : p[2];
        if (c == 4) {
          q[3] = 255;
        }
      }
    }
  }
  return m;
}

// The largest difference from the gradient (its red channel for gray).
auto jpeg_error(const Decoded & d) -> int
{
  const std::vector<std::uint8_t> rgb = gradient_rgb();
  int worst = 0;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kJpegW) * kJpegH; ++i) {
    for (int k = 0; k < d.components; ++k) {
      const int want = rgb[i * 3 + static_cast<std::size_t>(d.components == 1 ? 0 : k)];
      const int got = d.pixels[i * static_cast<std::size_t>(d.components) + k];
      worst = std::max(worst, std::abs(want - got));
    }
  }
  return worst;
}

auto image_ref(const Image & m, const void * device = nullptr) -> flux_wrapper::detail::ImageRef
{
  flux_wrapper::detail::ImageRef ref;
  ref.data = device != nullptr ? static_cast<const std::uint8_t *>(device) : m.data.data();
  ref.size = m.data.size();
  ref.on_device = device != nullptr;
  ref.width = m.width;
  ref.height = m.height;
  ref.step = m.step;
  ref.encoding = m.encoding;
  return ref;
}

auto encode(flux_wrapper::detail::JpegEncoder & e, const Image & m, const void * device = nullptr)
  -> std::vector<std::uint8_t>
{
  std::vector<std::uint8_t> out;
  EXPECT_TRUE(e.encode(image_ref(m, device), 95, out)) << m.encoding << ": " << e.error();
  return out;
}

// One byte fewer than height x step, and a step one byte short of the width: neither is read.
void expect_short_images_refused(
  flux_wrapper::detail::JpegEncoder & e, const Image & m, const void * device = nullptr)
{
  std::vector<std::uint8_t> out;
  flux_wrapper::detail::ImageRef ref = image_ref(m, device);
  --ref.size;
  EXPECT_FALSE(e.encode(ref, 95, out)) << m.encoding;
  EXPECT_NE(e.error().find("do not hold"), std::string::npos) << e.error();
  ref = image_ref(m, device);
  ref.step = static_cast<std::uint32_t>(ref.size / ref.height) - 1;
  EXPECT_FALSE(e.encode(ref, 95, out)) << m.encoding;
}
}  // namespace

TEST(Jpeg, FormatIsImageTransports)
{
  EXPECT_EQ(flux_wrapper::detail::jpeg_format("rgb8"), "rgb8; jpeg compressed bgr8");
  EXPECT_EQ(flux_wrapper::detail::jpeg_format("bgra8"), "bgra8; jpeg compressed bgr8");
  EXPECT_EQ(flux_wrapper::detail::jpeg_format("mono8"), "mono8; jpeg compressed mono8");
  EXPECT_EQ(flux_wrapper::detail::jpeg_format("yuyv"), "");
}

TEST(Jpeg, TheCpuEncoderTakesEachEightBitEncoding)
{
  std::string why;
  auto e = flux_wrapper::detail::JpegEncoder::create(flux_wrapper::JpegBackend::Cpu, why);
  ASSERT_TRUE(e) << why;
  for (const char * enc : {"rgb8", "bgr8", "rgba8", "bgra8", "mono8"}) {
    const std::vector<std::uint8_t> jpeg = encode(*e, gradient_image(enc, 8));
    const Decoded d = decode_jpeg(jpeg.data(), jpeg.size());
    EXPECT_EQ(d.width, kJpegW) << enc;
    EXPECT_EQ(d.height, kJpegH) << enc;
    EXPECT_EQ(d.components, std::string(enc) == "mono8" ? 1 : 3) << enc;
    EXPECT_LE(jpeg_error(d), 8) << enc;
    expect_short_images_refused(*e, gradient_image(enc, 0));
  }
  flux_wrapper::detail::ImageRef yuyv;
  const Image m = gradient_image("rgb8", 0);
  yuyv.data = m.data.data();
  yuyv.width = m.width;
  yuyv.height = m.height;
  yuyv.step = m.step;
  yuyv.encoding = "yuyv";
  std::vector<std::uint8_t> out;
  EXPECT_FALSE(e->encode(yuyv, 95, out));
  EXPECT_NE(e->error().find("yuyv"), std::string::npos);
}

TEST(Jpeg, TheGpuEncoderTakesHostAndDeviceImages)
{
  SKIP_WITHOUT_CUDA();
  std::string why;
  auto e = flux_wrapper::detail::JpegEncoder::create(flux_wrapper::JpegBackend::Gpu, why);
  if (!e) {
    GTEST_SKIP() << why;
  }
#ifdef FLUX_WRAPPER_CUDA
  for (const char * enc : {"rgb8", "bgr8", "mono8"}) {
    const Image m = gradient_image(enc, 8);
    const DeviceBytes on_device(m.data);
    for (const void * device : {static_cast<const void *>(nullptr), on_device.get()}) {
      const std::vector<std::uint8_t> jpeg = encode(*e, m, device);
      const Decoded d = decode_jpeg(jpeg.data(), jpeg.size());
      EXPECT_EQ(d.width, kJpegW) << enc;
      EXPECT_LE(jpeg_error(d), 8) << enc << (device != nullptr ? " on the device" : "");
      const Image tight = gradient_image(enc, 0);
      expect_short_images_refused(*e, tight, device);
    }
  }
#endif
}

TEST_F(WrapperTest, CompressedPublishesTheJpegOnItsOwnTopic)
{
  std::optional<sensor_msgs::msg::CompressedImage> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<sensor_msgs::msg::CompressedImage> sub(
    node(), "jpeg/compressed", rclcpp::QoS(4),
    [&](const flux_wrapper::View<sensor_msgs::msg::CompressedImage> & v) {
      if (!done) {
        got = v.to_msg();
        done = true;
      }
    });
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "jpeg", rclcpp::QoS(4), options);
  const Image m = gradient_image("rgb8", 0);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(got->format, "rgb8; jpeg compressed bgr8");
  EXPECT_EQ(got->header.stamp.sec, 5);
  EXPECT_EQ(got->header.frame_id, "camera");
  const Decoded d = decode_jpeg(got->data.data(), got->data.size());
  EXPECT_EQ(d.width, kJpegW);
  EXPECT_LE(jpeg_error(d), 8);
  ASSERT_NE(pub.compressor(), nullptr);
  EXPECT_GT(pub.compressor()->encoded(), 0U);

  // Off stops it: the compressed topic loses its publisher.
  pub.set_compressed(flux_wrapper::Compressed::Off);
  EXPECT_EQ(pub.compressor(), nullptr);
  EXPECT_THROW(pub.set_jpeg_quality(0), std::invalid_argument);
}

// As in Python. Good images alternate with the bad ones, so their output shows that the bad ones
// were reached.
TEST_F(WrapperTest, CompressedRefusesAnImageWithoutAllItsRows)
{
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "short_image", rclcpp::QoS(4), options);
  const Image m = gradient_image("rgb8", 0);
  Image few_rows = m;
  few_rows.height = 8000;
  few_rows.header.stamp.sec = 6;
  Image narrow = m;
  narrow.step = 1;
  narrow.header.stamp.sec = 6;
  std::atomic<int> good{0};
  std::atomic<int> bad{0};
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<sensor_msgs::msg::CompressedImage> sub(
    node(), "short_image/compressed", rclcpp::QoS(4),
    [&](const flux_wrapper::View<sensor_msgs::msg::CompressedImage> & v) {
      ++(v.stamp().sec == 5 ? good : bad);
      done = good >= 10 || bad > 0;
    });
  const Image * sent[] = {&few_rows, &m, &narrow, &m};
  std::size_t i = 0;
  run_until(done, [&] { EXPECT_TRUE(pub.publish(*sent[i++ % 4])); });
  EXPECT_GE(good, 10);
  EXPECT_EQ(bad, 0);
}

TEST_F(WrapperTest, OnDemandEncodesOnlyWhileTheCompressedTopicHasASubscriber)
{
  flux_wrapper::Publisher<Image> pub(node(), "on_demand", rclcpp::QoS(4));
  flux_wrapper::ImageCompressor::Options o;
  o.mode = flux_wrapper::Compressed::OnDemand;
  o.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::ImageCompressor compressor(node(), "on_demand", o);
  const Image m = gradient_image("mono8", 0);
  std::atomic<bool> never{false};
  int sent = 0;
  // run_until stops at 10 s; 30 images at 10 ms apart is enough to see nothing encoded.
  run_until(never, [&] {
    EXPECT_TRUE(pub.publish(m));
    never = ++sent >= 30;
  });
  EXPECT_EQ(compressor.encoded(), 0U);
  EXPECT_FALSE(compressor.encoding());

  std::atomic<bool> done{false};
  flux_wrapper::Subscription<sensor_msgs::msg::CompressedImage> sub(
    node(), "on_demand/compressed", rclcpp::SensorDataQoS(),
    [&](const flux_wrapper::View<sensor_msgs::msg::CompressedImage> & v) {
      done = !v.data().empty();
    });
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  EXPECT_TRUE(done);
  EXPECT_GT(compressor.encoded(), 0U);
}

TEST_F(WrapperTest, CompressedTakesOnlyImages)
{
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  EXPECT_THROW(
    flux_wrapper::Publisher<Imu>(node(), "not_an_image", rclcpp::QoS(1), options),
    std::invalid_argument);
}

// A Device::Cuda publisher's images are compressed as they are, on the device where nvJPEG is.
TEST_F(WrapperTest, CudaImagesAreCompressed)
{
  SKIP_WITHOUT_CUDA();
  std::optional<sensor_msgs::msg::CompressedImage> got;
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<sensor_msgs::msg::CompressedImage> sub(
    node(), "cuda_jpeg/compressed", rclcpp::QoS(4),
    [&](const flux_wrapper::View<sensor_msgs::msg::CompressedImage> & v) {
      if (!done) {
        got = v.to_msg();
        done = true;
      }
    });
  flux_wrapper::PublisherOptions options;
  options.device = flux_wrapper::Device::Cuda;
  options.compressed = flux_wrapper::Compressed::Always;
  flux_wrapper::Publisher<Image> pub(node(), "cuda_jpeg", rclcpp::QoS(4), options);
  ASSERT_TRUE(pub.uses_device());
  const Image m = gradient_image("bgr8", 0);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(got->format, "bgr8; jpeg compressed bgr8");
  const Decoded d = decode_jpeg(got->data.data(), got->data.size());
  EXPECT_EQ(d.width, kJpegW);
  EXPECT_LE(jpeg_error(d), 8);
}

namespace
{
// A decoded image as RGB (gray for mono8), for jpeg_error().
auto as_decoded(
  const std::uint8_t * data, std::uint32_t width, std::uint32_t height, std::uint32_t step,
  const std::string & encoding) -> Decoded
{
  const bool mono = encoding == "mono8";
  const std::size_t c = mono ? 1 : encoding.size() == 5 ? 4 : 3;
  const bool bgr = encoding[0] == 'b';
  Decoded d{width, height, mono ? 1 : 3, {}};
  for (std::uint32_t y = 0; y < height; ++y) {
    for (std::uint32_t x = 0; x < width; ++x) {
      const std::uint8_t * p = data + static_cast<std::size_t>(y) * step + x * c;
      if (mono) {
        d.pixels.push_back(p[0]);
      } else {
        d.pixels.push_back(bgr ? p[2] : p[0]);
        d.pixels.push_back(p[1]);
        d.pixels.push_back(bgr ? p[0] : p[2]);
      }
    }
  }
  return d;
}
}  // namespace

TEST(Jpeg, TheDecoderGivesTheEncodingTheFormatNames)
{
  std::string why;
  auto e = flux_wrapper::detail::JpegEncoder::create(flux_wrapper::JpegBackend::Cpu, why);
  ASSERT_TRUE(e) << why;
  flux_wrapper::detail::JpegDecoder decoder;
  for (const std::string enc : {"rgb8", "bgr8", "rgba8", "bgra8", "mono8"}) {
    const std::vector<std::uint8_t> jpeg = encode(*e, gradient_image(enc, 8));
    flux_wrapper::detail::DecodedImage image;
    std::vector<std::uint8_t> out;
    ASSERT_TRUE(
      decoder.decode(jpeg.data(), jpeg.size(), flux_wrapper::detail::jpeg_format(enc), image, out))
      << enc << ": " << decoder.error();
    EXPECT_EQ(image.encoding, enc);
    EXPECT_EQ(image.width, kJpegW);
    EXPECT_EQ(image.height, kJpegH);
    const std::size_t c = enc == "mono8" ? 1 : enc.size() == 5 ? 4 : 3;
    EXPECT_EQ(image.step, kJpegW * c) << enc;
    ASSERT_EQ(out.size(), static_cast<std::size_t>(image.step) * kJpegH) << enc;
    EXPECT_LE(jpeg_error(as_decoded(out.data(), kJpegW, kJpegH, image.step, enc)), 8) << enc;
    if (c == 4) {
      EXPECT_EQ(out[3], 255) << enc << ": alpha";
    }
  }
  // A format that names no encoding (an old publisher's "jpeg") gives bgr8 for color.
  const std::vector<std::uint8_t> jpeg = encode(*e, gradient_image("rgb8", 0));
  flux_wrapper::detail::DecodedImage image;
  std::vector<std::uint8_t> out;
  ASSERT_TRUE(decoder.decode(jpeg.data(), jpeg.size(), "jpeg", image, out)) << decoder.error();
  EXPECT_EQ(image.encoding, "bgr8");
  EXPECT_LE(jpeg_error(as_decoded(out.data(), kJpegW, kJpegH, image.step, "bgr8")), 8);
  // Damaged bytes and a PNG fail with why, and the decoder goes on.
  const std::vector<std::uint8_t> junk(100, 7);
  EXPECT_FALSE(decoder.decode(junk.data(), junk.size(), "rgb8; jpeg compressed bgr8", image, out));
  EXPECT_FALSE(decoder.error().empty());
  EXPECT_FALSE(decoder.decode(jpeg.data(), jpeg.size(), "rgb8; png compressed rgb8", image, out));
  EXPECT_NE(decoder.error().find("not JPEG"), std::string::npos);
  EXPECT_TRUE(decoder.decode(jpeg.data(), jpeg.size(), "rgb8; jpeg compressed bgr8", image, out));
}

TEST_F(WrapperTest, CompressedTransportGivesTheDecodedImage)
{
  std::optional<Image> got;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  flux_wrapper::Subscription<Image> sub(
    node(), "decoded", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      if (!done) {
        got = v.to_msg();
        done = true;
      }
    },
    so);
  EXPECT_EQ(sub.uses_flux(), expect_flux());
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "decoded", rclcpp::QoS(4), options);
  const Image m = gradient_image("bgra8", 4);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  ASSERT_TRUE(got);
  EXPECT_EQ(got->encoding, "bgra8");
  EXPECT_EQ(got->width, kJpegW);
  EXPECT_EQ(got->height, kJpegH);
  EXPECT_EQ(got->step, kJpegW * 4);
  EXPECT_EQ(got->header.stamp.sec, 5);
  EXPECT_EQ(got->header.frame_id, "camera");
  EXPECT_LE(jpeg_error(as_decoded(got->data.data(), kJpegW, kJpegH, got->step, "bgra8")), 8);
  EXPECT_EQ(sub.rejected(), 0U);
}

// Each image is encoded once however many subscribe to the compressed topic.
TEST_F(WrapperTest, FourDecodingSubscribersShareOneEncode)
{
  flux_wrapper::Publisher<Image> pub(node(), "shared", rclcpp::QoS(4));
  flux_wrapper::ImageCompressor::Options o;
  o.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::ImageCompressor compressor(node(), "shared", o);
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  std::array<std::atomic<int>, 4> got{};
  std::vector<std::unique_ptr<flux_wrapper::Subscription<Image>>> subs;
  for (auto & g : got) {
    subs.push_back(std::make_unique<flux_wrapper::Subscription<Image>>(
      node(), "shared", rclcpp::QoS(4),
      [&g](const flux_wrapper::View<Image> & v) {
        EXPECT_EQ(v.encoding(), "mono8");
        ++g;
      },
      so));
  }
  const Image m = gradient_image("mono8", 0);
  std::atomic<bool> done{false};
  int sent = 0;
  run_until(done, [&] {
    EXPECT_TRUE(pub.publish(m));
    ++sent;
    done = std::all_of(got.begin(), got.end(), [](const auto & g) { return g >= 3; });
  });
  ASSERT_TRUE(done);
  EXPECT_LE(compressor.encoded(), static_cast<std::uint64_t>(sent));
  EXPECT_GE(compressor.encoded(), 3U);
}

// A held View keeps its image while the next ones are decoded into another.
TEST_F(WrapperTest, AHeldDecodedImageIsNotWrittenOver)
{
  std::vector<std::shared_ptr<const flux_wrapper::View<Image>>> held;
  std::mutex mu;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  flux_wrapper::Subscription<Image> sub(
    node(), "held", rclcpp::QoS(4),
    flux_wrapper::Subscription<Image>::HeldCallback(
      [&](std::shared_ptr<const flux_wrapper::View<Image>> v) {
        const std::lock_guard<std::mutex> lock(mu);
        if (held.size() < 2) {
          held.push_back(std::move(v));
        }
        done = held.size() == 2;
      }),
    so);
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "held", rclcpp::QoS(4), options);
  Image m = gradient_image("rgb8", 0);
  run_until(done, [&] {
    ++m.header.stamp.sec;
    EXPECT_TRUE(pub.publish(m));
  });
  ASSERT_TRUE(done);
  EXPECT_LT(held[0]->stamp().sec, held[1]->stamp().sec);
  EXPECT_NE(held[0]->data().data(), held[1]->data().data());
  EXPECT_LE(
    jpeg_error(as_decoded(held[0]->data().data(), kJpegW, kJpegH, held[0]->step(), "rgb8")), 8);
}

TEST_F(WrapperTest, CompressedTransportTakesOnlyImages)
{
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  EXPECT_THROW(
    flux_wrapper::Subscription<Imu>(
      node(), "not_an_image", rclcpp::QoS(1), [](const flux_wrapper::View<Imu> &) {}, so),
    std::invalid_argument);
}

TEST_F(WrapperTest, ACudaDecodingSubscriptionGetsTheImageOnTheDevice)
{
  SKIP_WITHOUT_CUDA();
#ifdef FLUX_WRAPPER_CUDA
  std::vector<std::uint8_t> host;
  std::atomic<bool> done{false};
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  so.device = flux_wrapper::Device::Cuda;
  flux_wrapper::Subscription<Image> sub(
    node(), "cuda_decoded", rclcpp::QoS(4),
    [&](const flux_wrapper::View<Image> & v) {
      if (done || !v.on_device()) {
        return;
      }
      host.resize(static_cast<std::size_t>(v.step()) * v.height());
      EXPECT_EQ(
        cudaMemcpyAsync(
          host.data(), v.device_ptr(), host.size(), cudaMemcpyDeviceToHost, v.stream()),
        cudaSuccess);
      EXPECT_EQ(cudaStreamSynchronize(v.stream()), cudaSuccess);
      done = true;
    },
    so);
  EXPECT_TRUE(sub.uses_device());
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "cuda_decoded", rclcpp::QoS(4), options);
  const Image m = gradient_image("rgb8", 0);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  ASSERT_TRUE(done);
  EXPECT_LE(jpeg_error(as_decoded(host.data(), kJpegW, kJpegH, kJpegW * 3, "rgb8")), 8);
#endif
}

namespace
{
// A 10 x 10 x 10 lattice 0.05 m apart, x y z intensity FLOAT32 with intensity the point's index,
// in `rows` rows, then one point of NaN x.
auto lattice(std::uint32_t rows = 1) -> PointCloud2
{
  PointCloud2 c;
  c.header = header(9, "lidar");
  for (const char * n : {"x", "y", "z", "intensity"}) {
    PointField f;
    f.name = n;
    f.offset = static_cast<std::uint32_t>(4 * c.fields.size());
    f.datatype = PointField::FLOAT32;
    f.count = 1;
    c.fields.push_back(f);
  }
  std::vector<std::array<float, 4>> pts;
  for (int i = 0; i < 1000; ++i) {
    pts.push_back(
      {0.05F * static_cast<float>(i % 10) + 0.01F, 0.05F * static_cast<float>(i / 10 % 10) + 0.01F,
       0.05F * static_cast<float>(i / 100) + 0.01F, static_cast<float>(i)});
  }
  pts.push_back({std::nanf(""), 0, 0, -1});
  c.point_step = 16;
  c.height = rows;
  c.width = static_cast<std::uint32_t>(pts.size() / rows);
  c.row_step = c.width * c.point_step + 8;  // padded rows
  c.data.assign(static_cast<std::size_t>(c.row_step) * rows, 0);
  for (std::size_t i = 0; i < static_cast<std::size_t>(c.width) * rows; ++i) {
    std::memcpy(&c.data[i / c.width * c.row_step + i % c.width * 16], pts[i].data(), 16);
  }
  c.is_dense = false;
  return c;
}

auto ref_of(const PointCloud2 & c) -> flux_wrapper::detail::CloudRef
{
  return {c.data.data(), c.width, c.height, c.point_step, c.row_step, 0, 4, 8};
}

auto point(const std::vector<std::uint8_t> & bytes, std::size_t i) -> std::array<float, 4>
{
  std::array<float, 4> p{};
  std::memcpy(p.data(), &bytes[i * 16], 16);
  return p;
}
}  // namespace

TEST(PointSampler, AVoxelKeepsItsFirstPoint)
{
  flux_wrapper::detail::PointSampler s;
  std::vector<std::uint8_t> out;
  for (std::uint32_t rows : {1U, 7U}) {
    const PointCloud2 c = lattice(rows);
    // 0.1 m cells hold 2 x 2 x 2 lattice points; the NaN point is dropped.
    ASSERT_EQ(s.voxel(ref_of(c), 0.1F, out), 125U) << rows;
    ASSERT_EQ(out.size(), 125U * 16);
    // The first point of the first cell is point 0, of the next cell along x point 2.
    EXPECT_EQ(point(out, 0)[3], 0.0F);
    EXPECT_EQ(point(out, 1)[3], 2.0F);
    for (std::size_t i = 0; i < 125; ++i) {
      const auto p = point(out, i);
      const int k = static_cast<int>(p[3]);
      EXPECT_TRUE(k % 2 == 0 && k / 10 % 2 == 0 && k / 100 % 2 == 0) << k;
    }
  }
  // The same sampler again, on a smaller cloud: the cells of the last one do not carry over.
  PointCloud2 c = lattice();
  c.width = 10;
  EXPECT_EQ(s.voxel(ref_of(c), 0.1F, out), 5U);
}

TEST(PointSampler, AStrideKeepsEveryNthFinitePoint)
{
  flux_wrapper::detail::PointSampler s;
  std::vector<std::uint8_t> out;
  const PointCloud2 c = lattice(7);
  ASSERT_EQ(s.stride(ref_of(c), 10, out), 100U);
  for (std::size_t i = 0; i < 100; ++i) {
    EXPECT_EQ(point(out, i)[3], static_cast<float>(i * 10));
  }
  EXPECT_EQ(s.stride(ref_of(c), 1, out), 1000U);
}

TEST_F(WrapperTest, DecimatedPublishesFewerPointsOnItsOwnTopic)
{
  for (const auto method : {flux_wrapper::Decimation::Voxel, flux_wrapper::Decimation::Stride}) {
    const std::string topic =
      method == flux_wrapper::Decimation::Voxel ? "voxel_cloud" : "stride_cloud";
    std::optional<PointCloud2> got;
    std::atomic<bool> done{false};
    flux_wrapper::Subscription<PointCloud2> sub(
      node(), topic + "/decimated", rclcpp::QoS(4), [&](const flux_wrapper::View<PointCloud2> & v) {
        if (!done) {
          got = v.to_msg();
          done = true;
        }
      });
    flux_wrapper::PublisherOptions options;
    options.decimated = flux_wrapper::Decimated::Always;
    options.decimation = method;
    options.voxel_size = 0.1F;
    options.decimation_stride = 10;
    flux_wrapper::Publisher<PointCloud2> pub(node(), topic, rclcpp::QoS(4), options);
    const PointCloud2 m = lattice(7);
    run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
    ASSERT_TRUE(got) << topic;
    const std::uint32_t want = method == flux_wrapper::Decimation::Voxel ? 125 : 100;
    EXPECT_EQ(got->width, want);
    EXPECT_EQ(got->height, 1U);
    EXPECT_EQ(got->point_step, 16U);
    EXPECT_EQ(got->row_step, want * 16);
    EXPECT_TRUE(got->is_dense);
    ASSERT_EQ(got->fields.size(), 4U);
    EXPECT_EQ(got->fields[3].name, "intensity");
    EXPECT_EQ(got->header.stamp.sec, 9);
    EXPECT_EQ(got->header.frame_id, "lidar");
    ASSERT_EQ(got->data.size(), static_cast<std::size_t>(want) * 16);
    ASSERT_NE(pub.decimator(), nullptr);
    EXPECT_GT(pub.decimator()->decimated(), 0U);
    pub.set_decimated(flux_wrapper::Decimated::Off);
    EXPECT_EQ(pub.decimator(), nullptr);
  }
}

TEST_F(WrapperTest, OnDemandDecimatesOnlyWhileTheDecimatedTopicHasASubscriber)
{
  flux_wrapper::Publisher<PointCloud2> pub(node(), "dec_on_demand", rclcpp::QoS(4));
  flux_wrapper::CloudDecimator::Options o;
  o.mode = flux_wrapper::Decimated::OnDemand;
  flux_wrapper::CloudDecimator decimator(node(), "dec_on_demand", o);
  const PointCloud2 m = lattice();
  std::atomic<bool> never{false};
  int sent = 0;
  run_until(never, [&] {
    EXPECT_TRUE(pub.publish(m));
    never = ++sent >= 30;
  });
  EXPECT_EQ(decimator.decimated(), 0U);
  EXPECT_FALSE(decimator.decimating());
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<PointCloud2> sub(
    node(), "dec_on_demand/decimated", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) { done = v.width() == 125; });
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  EXPECT_TRUE(done);
}

TEST_F(WrapperTest, DecimatedTakesOnlyPointCloudsWithAnXyz)
{
  flux_wrapper::PublisherOptions options;
  options.decimated = flux_wrapper::Decimated::Always;
  EXPECT_THROW(
    flux_wrapper::Publisher<Image>(node(), "not_a_cloud", rclcpp::QoS(1), options),
    std::invalid_argument);
  options.voxel_size = 0;
  EXPECT_THROW(
    flux_wrapper::Publisher<PointCloud2>(node(), "bad_voxel", rclcpp::QoS(1), options),
    std::invalid_argument);
  // A cloud without x, y, z is logged and not decimated.
  options.voxel_size = 0.1F;
  flux_wrapper::Publisher<PointCloud2> pub(node(), "no_xyz", rclcpp::QoS(4), options);
  std::atomic<int> got{0};
  flux_wrapper::Subscription<PointCloud2> sub(
    node(), "no_xyz/decimated", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> &) { ++got; });
  const PointCloud2 m = cloud(3, 2);
  std::atomic<bool> never{false};
  int sent = 0;
  run_until(never, [&] {
    EXPECT_TRUE(pub.publish(m));
    never = ++sent >= 20;
  });
  EXPECT_EQ(got, 0);
  EXPECT_EQ(pub.decimator()->decimated(), 0U);
}

// An offset whose end wraps past 32 bits is outside the point, as in Python. Good clouds alternate
// with the bad ones, so their output shows that the bad ones were reached.
TEST_F(WrapperTest, DecimatedRefusesAnOffsetThatWraps)
{
  flux_wrapper::PublisherOptions options;
  options.decimated = flux_wrapper::Decimated::Always;
  flux_wrapper::Publisher<PointCloud2> pub(node(), "wrapped_offset", rclcpp::QoS(4), options);
  std::atomic<int> good{0};
  std::atomic<int> bad{0};
  std::atomic<bool> done{false};
  flux_wrapper::Subscription<PointCloud2> sub(
    node(), "wrapped_offset/decimated", rclcpp::QoS(4),
    [&](const flux_wrapper::View<PointCloud2> & v) {
      ++(v.field(2).offset == 8 ? good : bad);
      done = good >= 10 || bad > 0;
    });
  const PointCloud2 m = lattice();
  PointCloud2 wrapped = m;
  wrapped.fields[2].offset = 0xFFFFFFFC;
  bool turn = false;
  run_until(done, [&] { EXPECT_TRUE(pub.publish((turn = !turn) ? wrapped : m)); });
  EXPECT_GE(good, 10);
  EXPECT_EQ(bad, 0);
}

TEST(Jpeg, TheGpuDecoderGivesWhatTheCpuDecoderGives)
{
  SKIP_WITHOUT_CUDA();
  std::string why;
  auto gpu = flux_wrapper::detail::GpuJpegDecoder::create(why);
  if (!gpu) {
    GTEST_SKIP() << why;
  }
  auto e = flux_wrapper::detail::JpegEncoder::create(flux_wrapper::JpegBackend::Cpu, why);
  ASSERT_TRUE(e) << why;
  for (const std::string enc : {"rgb8", "bgr8", "mono8"}) {
    const std::vector<std::uint8_t> jpeg = encode(*e, gradient_image(enc, 8));
    const std::string format = flux_wrapper::detail::jpeg_format(enc);
    ASSERT_TRUE(flux_wrapper::detail::GpuJpegDecoder::takes(format));
    flux_wrapper::detail::DecodedImage image;
    ASSERT_TRUE(gpu->start(jpeg.data(), jpeg.size(), format, image)) << gpu->error();
    EXPECT_EQ(image.encoding, enc);
    EXPECT_EQ(image.width, kJpegW);
    std::vector<std::uint8_t> out(static_cast<std::size_t>(image.step) * image.height);
    ASSERT_TRUE(gpu->finish(out.data())) << gpu->error();
    EXPECT_LE(jpeg_error(as_decoded(out.data(), kJpegW, kJpegH, image.step, enc)), 8) << enc;
  }
  EXPECT_FALSE(flux_wrapper::detail::GpuJpegDecoder::takes("bgra8; jpeg compressed bgr8"));
  const std::vector<std::uint8_t> junk(100, 7);
  flux_wrapper::detail::DecodedImage image;
  EXPECT_FALSE(gpu->start(junk.data(), junk.size(), "rgb8; jpeg compressed bgr8", image));
}

// jpeg_backend Gpu decodes host images with nvJPEG; bgra8, which it does not write, on the CPU.
TEST_F(WrapperTest, AGpuDecodingSubscriptionGivesTheImage)
{
  SKIP_WITHOUT_CUDA();
  std::string why;
  if (!flux_wrapper::detail::GpuJpegDecoder::create(why)) {
    GTEST_SKIP() << why;
  }
  for (const std::string enc : {"rgb8", "bgra8"}) {
    std::optional<Image> got;
    std::atomic<bool> done{false};
    flux_wrapper::SubscriptionOptions so;
    so.transport = flux_wrapper::Transport::Compressed;
    so.jpeg_backend = flux_wrapper::JpegBackend::Gpu;
    const std::string topic = "gpu_decoded_" + enc;
    flux_wrapper::Subscription<Image> sub(
      node(), topic, rclcpp::QoS(4),
      [&](const flux_wrapper::View<Image> & v) {
        if (!done) {
          got = v.to_msg();
          done = true;
        }
      },
      so);
    EXPECT_TRUE(sub.decodes_on_gpu());
    flux_wrapper::PublisherOptions options;
    options.compressed = flux_wrapper::Compressed::Always;
    options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
    flux_wrapper::Publisher<Image> pub(node(), topic, rclcpp::QoS(4), options);
    const Image m = gradient_image(enc, 0);
    run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
    ASSERT_TRUE(got) << enc;
    EXPECT_EQ(got->encoding, enc);
    EXPECT_LE(jpeg_error(as_decoded(got->data.data(), kJpegW, kJpegH, got->step, enc)), 8) << enc;
    EXPECT_EQ(sub.rejected(), 0U);
  }
}

// A message_filters input takes the SubscriptionOptions as a Subscription does, max_borrow raised
// to queue_size + 1. As Python's test_a_message_filters_input_takes_the_subscription_options.
TEST_F(WrapperTest, AMessageFiltersInputTakesTheSubscriptionOptions)
{
  using flux_wrapper::message_filters::Stamped;
  using flux_wrapper::message_filters::Subscriber;
  flux_wrapper::SubscriptionOptions so;
  so.transport = flux_wrapper::Transport::Compressed;
  EXPECT_THROW(
    Subscriber<PointCloud2>(node(), "mf_cloud", 2, rclcpp::QoS(4), so), std::invalid_argument);
  so.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  Subscriber<Image> decoded(node(), "mf_decoded", 2, rclcpp::QoS(4), so);
  EXPECT_FALSE(decoded.subscription().decodes_on_gpu());
  std::optional<std::string> encoding;
  std::atomic<bool> done{false};
  decoded.registerCallback([&](const std::shared_ptr<const Stamped<Image>> & m) {
    if (!done) {
      encoding = std::string(m->view->encoding());
      done = true;
    }
  });
  flux_wrapper::PublisherOptions options;
  options.compressed = flux_wrapper::Compressed::Always;
  options.jpeg_backend = flux_wrapper::JpegBackend::Cpu;
  flux_wrapper::Publisher<Image> pub(node(), "mf_decoded", rclcpp::QoS(4), options);
  const Image m = gradient_image("rgb8", 0);
  run_until(done, [&] { EXPECT_TRUE(pub.publish(m)); });
  EXPECT_EQ(encoding, "rgb8");
  EXPECT_GE(decoded.forwarded(), 1U);
#ifdef USE_FLUX_ENABLED
  if (expect_flux()) {
    flux_wrapper::PublisherOptions five;
    five.slot_count = 5;
    flux_wrapper::Publisher<Image> slots(node(), "mf_slots", rclcpp::QoS(4), five);
    flux_wrapper::SubscriptionOptions mo;
    mo.max_borrow = 5;
    EXPECT_THROW(Subscriber<Image>(node(), "mf_slots", 2, rclcpp::QoS(4), mo), flux::Error);
    mo.max_borrow = 1;
    EXPECT_THROW(Subscriber<Image>(node(), "mf_slots", 5, rclcpp::QoS(4), mo), flux::Error);
    mo.max_borrow = 4;
    const Subscriber<Image> fits(node(), "mf_slots", 2, rclcpp::QoS(4), mo);
    EXPECT_TRUE(fits.subscription().uses_flux());
  }
#endif
}
