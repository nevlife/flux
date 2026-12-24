// The examples of the user documents, between [doc:<id>] and [doc:/<id>] anchors.
// scripts/check_doc_examples.py holds every docs/ fence tagged doc:<id> equal to its region.
#include "flux/channel.hpp"
#include "flux/executor.hpp"
#include "flux/join.hpp"
#include "flux/message_filters/subscriber.hpp"
#include "flux/partitioned_executor.hpp"
#include "flux/publisher.hpp"
#include "flux/subscription.hpp"
#include "flux/topics.hpp"

#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <rclcpp/rclcpp.hpp>

#include "sensor_msgs/flux/image.hpp"
#include "sensor_msgs/flux/image_ros.hpp"
#include <sensor_msgs/msg/image.hpp>

#include <dlfcn.h>
#include <gtest/gtest.h>
#include <pthread.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace std::chrono_literals;
using sensor_msgs::flux_msg::Image;

using MemsetAsync = int (*)(std::uint64_t, unsigned char, std::size_t, void *);

auto cu_memset() -> MemsetAsync
{
  static const MemsetAsync f = [] {
    void * lib = dlopen("libcuda.so.1", RTLD_LAZY | RTLD_LOCAL);
    // NOLINTNEXTLINE(*-reinterpret-cast): dlsym hands back an untyped address.
    return lib == nullptr ? nullptr : reinterpret_cast<MemsetAsync>(dlsym(lib, "cuMemsetD8Async"));
  }();
  return f;
}

// Stands in for the reader's own kernels.
void launch_my_kernel(void * device, std::size_t n, void * stream)
{
  ASSERT_EQ(cu_memset()(reinterpret_cast<std::uintptr_t>(device), 1, n, stream), 0);  // NOLINT
}

void read_on_device(const void * device, std::size_t n, void * stream)
{
  EXPECT_NE(device, nullptr);
  EXPECT_GT(n, 0U);
  EXPECT_NE(stream, nullptr);
}

class Doc : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("doc", "/doc" + std::to_string(getpid()));
  }
  void TearDown() override
  {
    node.reset();
    rclcpp::shutdown();
  }

  // Publishes on `topic` from another thread until the context is shut down, which ends a spin.
  auto feed(const std::string & topic, std::uint64_t fingerprint = flux::kNoSchema) -> std::thread
  {
    return std::thread([this, topic, fingerprint] {
      flux::PublisherOptions options;
      options.slot_size = 1U << 20U;
      options.slot_count = 16;
      flux::Publisher pub(*node, topic, options, fingerprint);
      for (int i = 0; i < 50 && rclcpp::ok(); ++i) {
        std::this_thread::sleep_for(10ms);
        if (fingerprint == flux::kNoSchema) {
          const std::vector<std::uint8_t> bytes(64, 1);
          (void)pub.publish(bytes.data(), flux::DType::U8, {8, 8});
        } else {
          Image::Builder b = Image::build__(pub);
          b.set__header__stamp(i, 0);
          b.set__width(640);
          (void)b.commit__();
        }
      }
      rclcpp::shutdown();
    });
  }

  std::shared_ptr<rclcpp::Node> node;
};

TEST_F(Doc, PublishAndLoan)
{
  // [doc:cpp_publish]
  auto pub = flux::create_publisher(*node, "image");

  constexpr std::size_t kHeight = 480;
  constexpr std::size_t kWidth = 640;
  std::vector<std::uint8_t> pixels(kHeight * kWidth * 3);
  const flux::Published p = pub->publish(pixels.data(), flux::DType::U8, {kHeight, kWidth, 3});
  if (flux::faulted(p)) {
    RCLCPP_ERROR(node->get_logger(), "publish: %s", flux::to_string(p));
  }
  // [doc:/cpp_publish]
  EXPECT_EQ(p, flux::Published::Ok);
  flux::Subscription image(*node, "image", flux::QoS(1).transient_local(1), {}, {});
  const flux::Frame sent = image.take();
  ASSERT_TRUE(sent);
  EXPECT_EQ(sent.meta().shape[2], 3U);

  flux::PublisherOptions points_options;
  points_options.slot_size = 1U << 20U;
  points_options.slot_count = 4;
  const auto points_pub = flux::create_publisher(*node, "points", points_options);
  flux::Subscription check(*node, "points", flux::QoS{}, {}, {});
  {
    const std::shared_ptr<flux::Publisher> & pub = points_pub;
    // [doc:cpp_loan]
    constexpr std::size_t kPoints = 1024;
    flux::Loan slot = pub->loan({kPoints, 3}, flux::DType::F32);
    if (slot) {
      auto * xyz = static_cast<float *>(slot.data());
      std::fill_n(xyz, kPoints * 3, 0.0F);
      if (flux::faulted(slot.commit())) {
        RCLCPP_ERROR(node->get_logger(), "commit failed");
      }
    }
    // [doc:/cpp_loan]
  }
  const flux::Frame v = check.take();
  ASSERT_TRUE(v);
  EXPECT_EQ(v.size(), std::size_t{1024} * 3 * sizeof(float));
}

TEST_F(Doc, ReadmeLoan)
{
  // [doc:readme_loan]
  auto pub = flux::create_publisher(*node, "image");

  constexpr std::size_t kHeight = 480;
  constexpr std::size_t kWidth = 640;
  flux::Loan slot = pub->loan({kHeight, kWidth, 3}, flux::DType::U8);
  if (slot) {
    auto * pixels = static_cast<std::uint8_t *>(slot.data());
    std::fill_n(pixels, kHeight * kWidth * 3, std::uint8_t{0});
    if (flux::faulted(slot.commit())) {
      RCLCPP_ERROR(node->get_logger(), "commit failed");
    }
  }
  // [doc:/readme_loan]
  flux::Subscription image(*node, "image", flux::QoS(1).transient_local(1), {}, {});
  const flux::Frame sent = image.take();
  ASSERT_TRUE(sent);
  EXPECT_EQ(sent.meta().shape[0], kHeight);
  EXPECT_EQ(sent.size(), kHeight * kWidth * 3);
}

TEST_F(Doc, SubscribeWithAnExecutor)
{
  std::thread publisher = feed("image");
  testing::internal::CaptureStdout();

  // [doc:cpp_subscribe]
  auto sub = flux::create_subscription(*node, "image", flux::QoS{}, [](const flux::Frame & frame) {
    std::cout << frame.size() << " bytes, " << unsigned{frame.meta().ndim} << " dimensions\n";
  });

  flux::Executor ex;
  ex.add(*sub);
  ex.add_node(node);
  ex.spin();
  // [doc:/cpp_subscribe]

  publisher.join();
  EXPECT_NE(
    testing::internal::GetCapturedStdout().find("64 bytes, 2 dimensions"), std::string::npos);
}

TEST_F(Doc, ACallbackHook)
{
  std::thread publisher = feed("image", Image::kFingerprint);
  testing::internal::CaptureStdout();

  auto sub = flux::create_subscription(
    *node, "image", flux::QoS{}, [](const flux::Frame &) {}, {}, Image::kFingerprint);
  // [doc:cpp_on_callback]
  flux::Executor ex;
  ex.add(*sub);
  ex.on_callback([](
                   const flux::Frame * frames, std::size_t count, std::size_t latest,
                   const std::function<void()> & run) {
    std::optional<std::uint64_t> oldest;
    for (std::size_t i = 0; i < count - latest; ++i) {  // a Join's latest inputs left out
      if (const auto stamp = frames[i].stamp_ns(); stamp && (!oldest || *stamp < *oldest)) {
        oldest = stamp;
      }
    }
    std::cout << "oldest stamp " << oldest.value_or(0) << " ns\n";
    run();  // the callback, once
  });
  ex.spin();
  // [doc:/cpp_on_callback]

  publisher.join();
  EXPECT_NE(
    testing::internal::GetCapturedStdout().find("oldest stamp 1000000000 ns"), std::string::npos);
}

TEST_F(Doc, TakeWithoutAnExecutor)
{
  flux::PublisherOptions options;
  options.slot_size = 4096;
  options.slot_count = 4;
  flux::Publisher pub(*node, "image", options);
  testing::internal::CaptureStdout();
  // [doc:cpp_take]
  auto sub = flux::create_subscription(*node, "image", flux::QoS{}, {});
  // [doc:/cpp_take]
  ASSERT_EQ(pub.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(pub.publish("b", 1), flux::Published::Ok);
  // [doc:cpp_take_frames]
  while (flux::Frame frame = sub->take()) {
    std::cout << "frame " << frame.ticket() << ", " << frame.size() << " bytes\n";
  }
  if (flux::Frame frame = sub->take_blocking(std::chrono::milliseconds(100))) {
    std::cout << "one more, " << frame.size() << " bytes\n";
  }
  // [doc:/cpp_take_frames]
  EXPECT_NE(testing::internal::GetCapturedStdout().find("frame 2, 1 bytes"), std::string::npos);
}

TEST_F(Doc, Qos)
{
  flux::PublisherOptions options;
  options.slot_size = 4096;
  options.slot_count = 8;
  flux::Publisher pub(*node, "cmd", options);
  for (const char * c : {"a", "b", "c"}) {
    ASSERT_EQ(pub.publish(c, 1), flux::Published::Ok);
  }
  // [doc:cpp_qos]
  const flux::QoS qos = flux::QoS(4).transient_local(2).max_borrow(2);
  auto sub = flux::create_subscription(*node, "cmd", qos, {});
  // [doc:/cpp_qos]
  const flux::Frame first = sub->take();
  ASSERT_TRUE(first);
  EXPECT_EQ(*static_cast<const char *>(first.data()), 'b');
}

TEST_F(Doc, Adapter)
{
  // [doc:cpp_adapter_publish]
  auto pub = flux::create_publisher(*node, "image", flux::PublisherOptions(), Image::kFingerprint);

  constexpr std::uint32_t kHeight = 480;
  constexpr std::uint32_t kWidth = 640;

  Image::Builder b = Image::build__(*pub);
  if (b) {
    const builtin_interfaces::msg::Time stamp = node->now();
    b.set__header__stamp(stamp.sec, stamp.nanosec);
    b.set__header__frame_id("camera");
    b.set__height(kHeight);
    b.set__width(kWidth);
    b.set__encoding("rgb8");
    b.set__step(kWidth * 3);
    flux::wire::Span<std::uint8_t> data = b.alloc__data(std::size_t{kHeight} * kWidth * 3);
    std::fill(data.begin(), data.end(), 0);
    if (flux::faulted(b.commit__())) {
      RCLCPP_ERROR(node->get_logger(), "image not published");
    }
  }
  // [doc:/cpp_adapter_publish]
  flux::Subscription sub(
    *node, "image", flux::QoS(1).transient_local(1), {}, {}, Image::kFingerprint);
  testing::internal::CaptureStdout();
  if (flux::Frame frame = sub.take()) {
    // [doc:cpp_adapter_read]
    const Image::View img(frame);
    const std::string_view encoding = img.encoding();
    const flux::wire::Span<const std::uint8_t> data = img.data();
    if (img.ok__()) {
      std::cout << img.width() << 'x' << img.height() << ' ' << encoding << ", " << data.size()
                << " bytes\n";
    }
    // [doc:/cpp_adapter_read]
  }
  EXPECT_NE(
    testing::internal::GetCapturedStdout().find("640x480 rgb8, 921600 bytes"), std::string::npos);
}

TEST_F(Doc, RosMessageBridge)
{
  const auto pub =
    flux::create_publisher(*node, "image", flux::PublisherOptions(), Image::kFingerprint);
  flux::Subscription sub(*node, "image", flux::QoS{}, {}, {}, Image::kFingerprint);
  sensor_msgs::msg::Image msg;
  msg.width = 2;
  msg.height = 1;
  msg.encoding = "mono8";
  msg.data = {7, 9};
  {
    // [doc:cpp_ros_bridge_publish]
    Image::Builder b = Image::build__(*pub);
    sensor_msgs::flux_msg::msg_to_frame(msg, b);
    if (flux::faulted(b.commit__())) {
      RCLCPP_ERROR(node->get_logger(), "image not published");
    }
    // [doc:/cpp_ros_bridge_publish]
  }
  const flux::Frame frame = sub.take();
  ASSERT_TRUE(frame);
  // [doc:cpp_ros_bridge_read]
  const sensor_msgs::msg::Image copy = sensor_msgs::flux_msg::frame_to_msg(Image::View(frame));
  // [doc:/cpp_ros_bridge_read]
  EXPECT_EQ(copy.data, msg.data);
  EXPECT_EQ(copy.encoding, "mono8");
}

TEST_F(Doc, Partitioned)
{
  std::thread publisher = feed("image");
  testing::internal::CaptureStdout();

  // [doc:cpp_partitioned]
  auto camera = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto sub = flux::create_subscription(*node, "image", flux::QoS{}, [](const flux::Frame & frame) {
    std::array<char, 16> name{};
    pthread_getname_np(pthread_self(), name.data(), name.size());
    std::cout << name.data() << ": " << frame.size() << " bytes\n";
  });

  flux::PartitionedExecutor ex;
  ex.add(*sub, camera);
  ex.add_node(node);
  ex.on_thread_start(camera, [] { pthread_setname_np(pthread_self(), "camera"); });
  ex.spin();
  // [doc:/cpp_partitioned]

  publisher.join();
  const std::string out = testing::internal::GetCapturedStdout();
  EXPECT_NE(out.find("camera: 64 bytes"), std::string::npos) << out;
}

// [doc:cpp_component]
class Camera : public rclcpp::Node
{
public:
  explicit Camera(const rclcpp::NodeOptions & options)
  : Node("camera", options),
    group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  {
    sub_ = flux::create_subscription(*this, "image", flux::QoS{}, [](const flux::Frame & frame) {
      std::cout << "camera: " << frame.size() << " bytes\n";
    });
    sub_->add_to_callback_group(*this, group_);
  }

private:
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<flux::Subscription> sub_;
};
// [doc:/cpp_component]

// A container serves it the same way; this one never names the subscription.
TEST_F(Doc, AComponentsSubscriptionIsServedThroughItsGroup)
{
  std::thread publisher = feed("image");
  testing::internal::CaptureStdout();
  const auto camera = std::make_shared<Camera>(
    rclcpp::NodeOptions().arguments({"--ros-args", "-r", "__ns:=/doc" + std::to_string(getpid())}));
  flux::PartitionedExecutor ex;
  ex.add_node(camera);
  ex.spin();
  publisher.join();
  EXPECT_NE(testing::internal::GetCapturedStdout().find("camera: 64 bytes"), std::string::npos);
}

TEST_F(Doc, JoinByKey)
{
  std::thread left_pub = feed("left/image", Image::kFingerprint);
  testing::internal::CaptureStdout();

  // [doc:cpp_join_by_key]
  flux::Subscription left(*node, "left/image", 4, nullptr, {}, Image::kFingerprint);
  flux::Subscription right(*node, "right/image", 4, nullptr, {}, Image::kFingerprint);
  const auto print = [](const char * name, const flux::Frame & frame) {
    if (frame) {
      std::cout << name << ": width " << Image::View(frame).width() << '\n';
    } else {
      std::cout << name << ": missing\n";
    }
  };
  const auto on_images = [&print](std::vector<flux::Frame> & frames) {
    print("left", frames[0]);
    print("right", frames[1]);
  };

  flux::JoinOptions options;
  options.key = flux::stamp_of<Image>;
  options.tolerance = 10ms;
  options.timeout = 50ms;
  flux::Join join({&left, &right}, on_images, options);

  flux::Executor ex;
  ex.add(join);
  ex.spin();
  // [doc:/cpp_join_by_key]

  left_pub.join();
  EXPECT_NE(
    testing::internal::GetCapturedStdout().find("left: width 640\nright: missing"),
    std::string::npos);
}

TEST_F(Doc, JoinByCount)
{
  // [doc:cpp_join_count]
  const auto count_of = [](const flux::Frame & frame) -> std::optional<std::uint64_t> {
    std::uint64_t count = 0;
    if (frame.aux().size() != sizeof(count)) {
      return std::nullopt;
    }
    std::memcpy(&count, frame.aux().data(), sizeof(count));
    return count;
  };

  flux::JoinOptions options;
  options.key = count_of;
  options.timeout = 50ms;
  // [doc:/cpp_join_count]

  flux::PublisherOptions with_aux;
  with_aux.aux_size = sizeof(std::uint64_t);
  const auto pub = flux::create_publisher(*node, "count", with_aux);
  const auto other = flux::create_publisher(*node, "other", with_aux);
  flux::Subscription sub(*node, "count", 4, nullptr, {}, flux::kNoSchema);
  flux::Subscription other_sub(*node, "other", 4, nullptr, {}, flux::kNoSchema);
  const auto send = [](flux::Publisher & p, std::uint64_t count) {
    flux::Loan slot = p.loan({1}, flux::DType::U8);
    ASSERT_TRUE(slot);
    std::memcpy(slot.aux().data(), &count, sizeof(count));
    slot.set_aux_len(sizeof(count));
    ASSERT_FALSE(flux::faulted(slot.commit()));
  };
  send(*pub, 1);
  send(*pub, 2);
  send(*other, 2);

  std::vector<std::string> sets;
  flux::Executor ex;
  flux::Join join(
    {&sub, &other_sub},
    [&](std::vector<flux::Frame> & frames) {
      std::string set;
      for (const flux::Frame & f : frames) {
        set += f ? std::to_string(*count_of(f)) : "-";
      }
      sets.push_back(set);
      if (sets.size() == 2) {
        ex.cancel();
      }
    },
    options);
  ex.add(join);
  ex.spin();
  EXPECT_EQ(sets, (std::vector<std::string>{"1-", "22"}));
}

// The empty result completes its set at once: the join's timeout is longer than the wait here.
TEST_F(Doc, JoinNoResult)
{
  const auto left_pub =
    flux::create_publisher(*node, "left/image", flux::PublisherOptions(), Image::kFingerprint);
  const auto pub =
    flux::create_publisher(*node, "right/image", flux::PublisherOptions(), Image::kFingerprint);
  flux::Subscription left(*node, "left/image", 4, nullptr, {}, Image::kFingerprint);
  flux::Subscription right(*node, "right/image", 4, nullptr, {}, Image::kFingerprint);
  {
    Image::Builder b = Image::build__(*left_pub);
    b.set__header__stamp(7, 8);
    ASSERT_EQ(b.alloc__data(4).size(), 4U);
    ASSERT_FALSE(flux::faulted(b.commit__()));
  }
  {
    flux::Subscription in(
      *node, "left/image", flux::QoS(1).transient_local(1), {}, {}, Image::kFingerprint);
    const flux::Frame frame = in.take();
    ASSERT_TRUE(frame);
    // [doc:cpp_publish_no_result]
    const Image::View input(frame);
    Image::Builder b = Image::build__(*pub);
    b.set__header__stamp(input.header__sec(), input.header__nanosec());
    if (flux::faulted(b.commit__())) {
      RCLCPP_ERROR(node->get_logger(), "image not published");
    }
    // [doc:/cpp_publish_no_result]
  }

  // [doc:cpp_join_no_result]
  const auto state = [](const flux::Frame & frame) {
    if (!frame) {
      return "missing";
    }
    return Image::View(frame).data().empty() ? "no result" : "result";
  };
  // [doc:/cpp_join_no_result]

  flux::JoinOptions options;
  options.key = flux::stamp_of<Image>;
  options.timeout = 60s;
  std::vector<std::string> states;
  flux::Executor ex;
  flux::Join join(
    {&left, &right},
    [&](std::vector<flux::Frame> & frames) {
      for (const flux::Frame & f : frames) {
        states.emplace_back(state(f));
      }
      ex.cancel();
    },
    options);
  ex.add(join);
  const auto start = std::chrono::steady_clock::now();
  ex.spin();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 10s);
  EXPECT_EQ(states, (std::vector<std::string>{"result", "no result"}));
  EXPECT_STREQ(state(flux::Frame()), "missing");
}

TEST_F(Doc, MessageFilters)
{
  std::thread left_pub = feed("left/image", Image::kFingerprint);
  std::thread right_pub = feed("right/image", Image::kFingerprint);
  testing::internal::CaptureStdout();

  // [doc:cpp_message_filters]
  using Input = flux::message_filters::Subscriber<Image>;
  using Frame = std::shared_ptr<const Input::Message>;
  using Policy = message_filters::sync_policies::ApproximateTime<Input::Message, Input::Message>;

  Input left(*node, "left/image", 10);
  Input right(*node, "right/image", 10);
  message_filters::Synchronizer<Policy> sync(Policy(10), left, right);
  const auto on_pair = [](const Frame & l, const Frame & r) {
    std::cout << "pair at " << l->header.stamp.sec << " s: " << l->view().width() << ", "
              << r->view().width() << '\n';
  };
  sync.registerCallback(std::bind(on_pair, std::placeholders::_1, std::placeholders::_2));

  flux::Executor ex;
  ex.add(left);
  ex.add(right);
  ex.spin();
  // [doc:/cpp_message_filters]

  left_pub.join();
  right_pub.join();
  EXPECT_NE(testing::internal::GetCapturedStdout().find(": 640, 640"), std::string::npos);
}

TEST_F(Doc, Enumerate)
{
  flux::PublisherOptions options;
  options.slot_size = 4096;
  options.slot_count = 4;
  flux::Publisher pub(*node, "image", options);
  testing::internal::CaptureStdout();
  // [doc:cpp_enumerate]
  for (const flux::Topic & t : flux::enumerate_topics()) {
    const flux::ChannelStats s = flux::read_channel_stats(t.signpost);
    std::cout << t.key << ": " << (s.live ? "up" : "down") << ", " << t.endpoints.size()
              << " endpoints\n";
  }
  // [doc:/cpp_enumerate]
  const std::string key = "/doc" + std::to_string(getpid()) + "/image: up";
  EXPECT_NE(testing::internal::GetCapturedStdout().find(key), std::string::npos);
}

TEST_F(Doc, Gpu)
{
  if (flux::gpu::probe().route == flux::gpu::Route::None || cu_memset() == nullptr) {
    GTEST_SKIP() << "no GPU route on this host";
  }
  // [doc:cpp_gpu_publish]
  flux::PublisherOptions options;
  options.slot_size = 4U << 20U;
  options.slot_count = 4;
  options.device = flux::Device::Cuda;
  auto pub = flux::create_publisher(*node, "depth", options);

  flux::Loan slot = pub->loan({480, 640}, flux::DType::F32);
  if (slot) {
    launch_my_kernel(slot.device_ptr(), slot.capacity(), slot.stream());
    if (flux::faulted(slot.commit())) {
      RCLCPP_ERROR(node->get_logger(), "commit: the stream could not be waited for");
    }
  }
  // [doc:/cpp_gpu_publish]
  flux::SubscriptionOptions sub_options;
  sub_options.device = flux::Device::Cuda;
  auto sub =
    flux::create_subscription(*node, "depth", flux::QoS(1).transient_local(1), {}, sub_options);
  // [doc:cpp_gpu_read]
  if (flux::Frame frame = sub->take()) {
    read_on_device(frame.device_ptr(), frame.size(), frame.stream());
  }
  // [doc:/cpp_gpu_read]
  EXPECT_EQ(sub->lost(), 0U);
}

}  // namespace
