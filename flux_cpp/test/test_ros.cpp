#include "flux/executor.hpp"
#include "flux/join.hpp"
#include "flux/publisher.hpp"
#include "flux/schemas.hpp"
#include "flux/subscription.hpp"
#include "flux/topics.hpp"
#include "flux/trace.h"
#include "flux_test/flux/stamped.hpp"

#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "sensor_msgs/flux/image_ros.hpp"
#include <std_msgs/msg/string.hpp>

#include <dlfcn.h>
#include <gtest/gtest.h>
#include <rcl/time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// Each endpoint_init call, recorded in place of libflux_ffi's (an executable's definition comes
// first in the lookup the calls from libflux_cpp make).
struct EndpointInit
{
  const void * endpoint;
  std::string node, key, signpost;
  std::uint64_t fingerprint;
  std::int32_t role, lang;
};
auto endpoint_inits() -> std::vector<EndpointInit> &
{
  static std::vector<EndpointInit> v;
  return v;
}

extern "C" void flux_trace_endpoint_init(
  const void * endpoint, const char * node, const char * key, const char * signpost,
  std::uint64_t fingerprint, std::int32_t role, std::int32_t lang)
{
  endpoint_inits().push_back({endpoint, node, key, signpost, fingerprint, role, lang});
}

// Runs once, at the next flux_channel_slot_count call from libflux_cpp, which comes here first:
// between an attach that turns out refused (too few slots) and its refusal.
auto in_refusal_window() -> std::function<void()> &
{
  static std::function<void()> f;
  return f;
}

extern "C" auto flux_channel_slot_count(const flux_channel * ch) -> std::uint32_t
{
  using Real = std::uint32_t (*)(const flux_channel *);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): dlsym gives a function this way.
  static const auto real = reinterpret_cast<Real>(dlsym(RTLD_NEXT, "flux_channel_slot_count"));
  const std::uint32_t n = real(ch);
  if (const auto f = std::exchange(in_refusal_window(), nullptr)) {
    f();
  }
  return n;
}

// The frames traced as a join callback's inputs on this thread, since last asked.
using Inputs = std::vector<std::pair<const void *, std::uint64_t>>;
auto callback_inputs() -> Inputs &
{
  thread_local Inputs v;
  return v;
}

extern "C" void flux_trace_callback_input(const void * channel, std::uint64_t ticket)
{
  callback_inputs().emplace_back(channel, ticket);
}

namespace
{

using namespace std::chrono_literals;

// Small, so a test fits a container's 64 MB /dev/shm.
constexpr std::uint32_t kSlot = 4096;
constexpr std::uint32_t kSlots = 4;

auto slots(std::uint32_t size, std::uint32_t count) -> flux::PublisherOptions
{
  flux::PublisherOptions o;
  o.slot_size = size;
  o.slot_count = count;
  return o;
}

auto topic(const char * name) -> std::string
{
  return "/t" + std::to_string(getpid()) + "_" + name;
}

template <class P>
auto eventually(P done, std::chrono::milliseconds limit = 2000ms) -> bool
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (!done()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

// Each return from a blocking wait is one voluntary context switch of the waiting thread.
auto wakeups(pid_t tid) -> long
{
  std::ifstream f("/proc/self/task/" + std::to_string(tid) + "/status");
  const std::string key = "voluntary_ctxt_switches:";
  for (std::string line; std::getline(f, line);) {
    if (line.rfind(key, 0) == 0) {
      return std::stol(line.substr(key.size()));
    }
  }
  return -1;
}

struct Window
{
  double seconds;
  long n;
};

// How often `tid` woke in each of a few windows, once a spin that started just now has settled. A
// thread's waits for a lock and, on PREEMPT_RT, for a contended kernel spinlock count too, and load
// adds those to a window now and then: a bound is asked of the best window, per second it took.
auto idle_wakeups(pid_t tid) -> std::vector<Window>
{
  std::this_thread::sleep_for(300ms);
  std::vector<Window> got;
  for (int i = 0; i < 4; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const long before = wakeups(tid);
    std::this_thread::sleep_for(500ms);
    const long n = wakeups(tid) - before;
    got.push_back(
      {std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), n});
  }
  return got;
}

// Whether one window has at most most(its seconds) wake-ups.
template <class Most>
auto fewest(const std::vector<Window> & windows, Most most) -> bool
{
  return std::any_of(
    windows.begin(), windows.end(), [&](const Window & w) { return w.n <= most(w.seconds); });
}

auto operator<<(std::ostream & os, const std::vector<Window> & windows) -> std::ostream &
{
  for (const auto & w : windows) {
    os << ' ' << w.n << " in " << w.seconds << " s";
  }
  return os;
}

constexpr double kTickS = static_cast<double>(FLUX_DEFAULT_TICK_NS) / 1e9;

// From a call to the first time `ran` is set, with the spin left idle long enough before it that a
// periodic wake-up would have to be waited for. An idle executor has none: without the wake the
// call makes, `ran` is never set, which the caller checks; the time is only printed.
template <class Make>
auto first_run_after(Make make, const std::atomic<bool> & ran) -> std::chrono::milliseconds
{
  std::this_thread::sleep_for(150ms);
  const auto t0 = std::chrono::steady_clock::now();
  [[maybe_unused]] const auto made = make();
  while (!ran && std::chrono::steady_clock::now() - t0 < 10s) {
    std::this_thread::sleep_for(100us);
  }
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0);
}

auto text(const flux::Frame & v) -> std::string
{
  return std::string(static_cast<const char *>(v.data()), v.size());
}

class Ros : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  // Left to the default context's destructor at exit, the shutdown would use rclcpp's
  // thread_local `g_contexts_in_shutdown` after it is destroyed, and crash now and then.
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    callback_inputs().clear();
    node_ = std::make_shared<rclcpp::Node>("flux_test");
    ex_.emplace();
  }

  // Spins on a thread until the test body returns.
  class Spinning
  {
  public:
    explicit Spinning(flux::Executor & ex)
    : ex_(ex), t_([this] {
        tid_ = gettid();
        ex_.spin();
      })
    {
    }
    Spinning(const Spinning &) = delete;
    auto operator=(const Spinning &) -> Spinning & = delete;
    Spinning(Spinning &&) = delete;
    auto operator=(Spinning &&) -> Spinning & = delete;
    ~Spinning()
    {
      ex_.cancel();
      t_.join();
    }
    [[nodiscard]] auto tid() const -> pid_t
    {
      const auto end = std::chrono::steady_clock::now() + 3s;
      while (tid_ == 0) {
        if (std::chrono::steady_clock::now() > end) {
          throw std::runtime_error("the spinning thread had not started after 3 s");
        }
        std::this_thread::yield();
      }
      return tid_;
    }

  private:
    flux::Executor & ex_;
    std::atomic<pid_t> tid_{0};
    std::thread t_;
  };

  std::shared_ptr<rclcpp::Node> node_;
  std::optional<flux::Executor> ex_;
};

TEST(RosTypeOf, NamesTheInstalledTypeOfAChannelsFingerprint)
{
  using Image = sensor_msgs::flux_msg::Image;
  EXPECT_EQ(flux::ros_type_of(Image::kFingerprint), "sensor_msgs/msg/Image");
  EXPECT_EQ(
    flux::ros_type_of(flux::gpu::fingerprint(Image::kFingerprint)), "sensor_msgs/msg/Image");
  EXPECT_EQ(flux::ros_type_of(0xB21D6E), std::nullopt);
}

TEST_F(Ros, AFrameReachesTheCallback)
{
  flux::Publisher pub(*node_, topic("cb"), slots(kSlot, kSlots));
  std::atomic<int> got{0};
  flux::Subscription sub(
    *node_, topic("cb"), 4,
    [&](const flux::Frame & v) {
      if (text(v) == "frame") {
        ++got;
      }
    },
    {});
  ex_->add(sub);
  const Spinning spin{*ex_};
  ASSERT_EQ(pub.publish("frame", 5), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return got == 1; }));
}

TEST_F(Ros, CreateFunctionsTakeTheirOptions)
{
  constexpr std::uint64_t kFp = 0x51a7;
  flux::PublisherOptions po;
  po.slot_size = kSlot;
  po.slot_count = kSlots;
  auto pub = flux::create_publisher(*node_, topic("create"), po, kFp);
  EXPECT_EQ(pub->slot_size(), kSlot);
  std::atomic<int> got{0};
  auto sub = flux::create_subscription(
    *node_, topic("create"), 4, [&](const flux::Frame & v) { got += text(v) == "frame"; },
    flux::SubscriptionOptions(), kFp);
  ex_->add(*sub);
  const Spinning spin{*ex_};
  ASSERT_EQ(pub->publish("frame", 5), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return got == 1; }));
}

// cancel() ends spin() at the next callback boundary: the frames behind the callback that called
// it stay for the next spin.
TEST_F(Ros, ACancelFromACallbackEndsTheSpinAfterThatCallback)
{
  flux::PublisherOptions po;
  po.slot_size = kSlot;
  po.slot_count = kSlots;
  auto pub = flux::create_publisher(*node_, topic("cancel_mid"), po);
  std::atomic<int> got{0};
  auto sub = flux::create_subscription(*node_, topic("cancel_mid"), 4, [&](const flux::Frame &) {
    if (++got == 1) {
      ex_->cancel();
    }
  });
  ex_->add(*sub);
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(pub->publish("frame", 5), flux::Published::Ok);
  }
  // The time limit ends the spin if no callback does.
  std::promise<void> never;
  ex_->spin_until_future_complete(never.get_future(), 10s);
  EXPECT_EQ(got, 1);
  const Spinning spin{*ex_};
  EXPECT_TRUE(eventually([&] { return got == 3; }));
}

// The same for ROS work: the timers due behind the one that called cancel() run in the next spin.
TEST_F(Ros, ACancelFromARosCallbackEndsTheSpinAfterThatCallback)
{
  ex_->add_node(node_);
  std::atomic<int> ran{0};
  std::vector<rclcpp::TimerBase::SharedPtr> timers;
  timers.reserve(5);
  for (int i = 0; i < 5; ++i) {
    timers.push_back(node_->create_wall_timer(1ms, [&] {
      if (++ran == 1) {
        ex_->cancel();
      }
    }));
  }
  ASSERT_TRUE(eventually([&] {
    return std::all_of(timers.begin(), timers.end(), [](const auto & t) { return t->is_ready(); });
  }));
  std::promise<void> never;
  ex_->spin_until_future_complete(never.get_future(), 10s);
  EXPECT_EQ(ran, 1);
  for (const auto & t : timers) {
    t->cancel();
  }
}

// PublisherOptions::concurrent_publish: two threads publish and loan on one publisher at once,
// neither is refused, and every frame arrives, each thread's in the order it sent them. As
// Python's test_two_threads_publish_on_one_publisher_and_neither_is_refused.
TEST_F(Ros, TwoThreadsPublishOnOnePublisherAndNeitherIsRefused)
{
  constexpr std::uint8_t kEach = 12;
  flux::PublisherOptions po = slots(kSlot, 32);
  po.concurrent_publish = true;
  auto pub = flux::create_publisher(*node_, topic("concurrent"), po);
  flux::Subscription sub(*node_, topic("concurrent"), flux::QoS(32), {}, {});
  ASSERT_FALSE(sub.take());
  std::vector<std::uint8_t> in_order(kEach);
  for (std::uint8_t n = 0; n < kEach; ++n) {
    in_order[n] = n;
  }
  for (int round = 0; round < 100; ++round) {
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    std::atomic<int> refused{0};
    const auto send = [&](std::uint8_t thread) {
      ++ready;
      while (!go) {
        std::this_thread::yield();
      }
      for (std::uint8_t n = 0; n < kEach; ++n) {
        const std::array<std::uint8_t, 2> frame{thread, n};
        if (n % 2 == 0) {
          refused += pub->publish(frame.data(), frame.size()) != flux::Published::Ok;
          continue;
        }
        flux::Loan loan = pub->loan();
        if (!loan) {
          ++refused;
          continue;
        }
        std::memcpy(loan.data(), frame.data(), frame.size());
        refused += loan.commit(frame.size()) != flux::Published::Ok;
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
    std::array<std::vector<std::uint8_t>, 2> got;
    for (flux::Frame f = sub.take(); f; f = sub.take()) {
      const auto * bytes = static_cast<const std::uint8_t *>(f.data());
      got.at(bytes[0]).push_back(bytes[1]);
    }
    ASSERT_EQ(refused, 0) << "round " << round;
    ASSERT_EQ(got[0], in_order) << "round " << round;
    ASSERT_EQ(got[1], in_order) << "round " << round;
  }
  EXPECT_EQ(sub.lost(), 0U);
}

TEST_F(Ros, ASlotPublisherThatAllocsOnSubscriberPublishesOnceOneAttaches)
{
  flux::PublisherOptions po;
  po.alloc = flux::Alloc::Slot;
  po.alloc_on_subscriber = true;
  auto pub = flux::create_publisher(*node_, topic("on_sub"), po);
  EXPECT_NE(pub->publish("frame", 5), flux::Published::Ok);
  std::atomic<int> got{0};
  auto sub = flux::create_subscription(
    *node_, topic("on_sub"), 4, [&](const flux::Frame & v) { got += text(v) == "frame"; });
  ex_->add(*sub);
  const Spinning spin{*ex_};
  EXPECT_TRUE(eventually([&] { return pub->publish("frame", 5) == flux::Published::Ok; }));
  EXPECT_TRUE(eventually([&] { return got >= 1; }));
}

// A generated frame past a slot left to flux is refused, and the frames after it go to larger
// slots, which the subscription follows.
TEST_F(Ros, AGeneratedFramePastASlotLeftToFluxMovesThePublisherToLargerSlots)
{
  using Image = sensor_msgs::flux_msg::Image;
  flux::PublisherOptions po;
  po.alloc = flux::Alloc::Slot;
  po.slot_count = kSlots;
  auto pub = flux::create_publisher(*node_, topic("grow"), po, Image::kFingerprint);
  flux::Subscription sub(*node_, topic("grow"), flux::QoS(4), {}, {}, Image::kFingerprint);
  const std::uint32_t slot = pub->slot_size();
  const auto publish = [&] {
    Image::Builder b = Image::build__(*pub);
    const flux::wire::Span<std::uint8_t> data = b.alloc__data(slot);
    std::fill(data.begin(), data.end(), 7);
    return b.commit__();
  };
  EXPECT_EQ(publish(), flux::Published::TooLarge);
  EXPECT_TRUE(eventually([&] { return publish() == flux::Published::Ok; }));
  EXPECT_EQ(pub->slot_size(), 2 * slot);
  flux::Frame f;
  EXPECT_TRUE(eventually([&] { return static_cast<bool>(f = sub.take()); }));
  const Image::View img(f);
  ASSERT_TRUE(img.ok__());
  EXPECT_EQ(img.data().size(), slot);
  EXPECT_EQ(img.data()[slot - 1], 7);
  EXPECT_EQ(sub.resizes(), 1U);
}

// Seven frames after the kept one go through a ring of four around its slot.
TEST_F(Ros, AFrameMovedOutOfTheCallbackKeepsItsSlot)
{
  flux::Publisher pub(*node_, topic("kept"), slots(kSlot, kSlots));
  std::optional<flux::Frame> kept;
  int seen = 0;
  flux::Subscription sub(
    *node_, topic("kept"), flux::QoS(8).max_borrow(2),
    [&](flux::Frame && v) {
      ++seen;
      if (!kept) {
        kept = std::move(v);
      }
    },
    {});
  for (const char c : std::string("abcdefgh")) {
    ASSERT_EQ(pub.publish(&c, 1), flux::Published::Ok);
    ASSERT_TRUE(static_cast<flux::detail::Source &>(sub).deliver_one({}));
  }
  EXPECT_EQ(seen, 8);
  ASSERT_TRUE(kept);
  EXPECT_EQ(text(*kept), "a");
}

TEST_F(Ros, NoFrameIsDeliveredWhileMaxBorrowFramesAreKept)
{
  flux::Publisher pub(*node_, topic("full"), slots(kSlot, kSlots));
  std::vector<flux::Frame> kept;
  flux::Subscription sub(
    *node_, topic("full"), flux::QoS(8).max_borrow(2),
    [&](flux::Frame && v) { kept.push_back(std::move(v)); }, {});
  for (const char c : std::string("abc")) {
    ASSERT_EQ(pub.publish(&c, 1), flux::Published::Ok);
  }
  ASSERT_TRUE(static_cast<flux::detail::Source &>(sub).deliver_one({}));
  ASSERT_TRUE(static_cast<flux::detail::Source &>(sub).deliver_one({}));
  EXPECT_FALSE(static_cast<flux::detail::Source &>(sub).deliver_one({}));
  EXPECT_EQ(kept.size(), 2U);
  kept.erase(kept.begin());
  ASSERT_TRUE(static_cast<flux::detail::Source &>(sub).deliver_one({}));
  ASSERT_EQ(kept.size(), 2U);
  EXPECT_EQ(text(kept.back()), "c");
}

// Frames kept past their executor, subscription, node and context give their slots back once let
// go. Another subscription of this process keeps its subscriber number meanwhile, so only the
// releases can give them back.
TEST_F(Ros, FramesKeptPastTheirSubscriptionAndContextGiveTheirSlotsBack)
{
  flux::Publisher pub(*node_, topic("outlive"), slots(kSlot, 2));
  flux::Subscription other(*node_, topic("outlive"), flux::QoS{}, {}, {});
  std::vector<flux::Frame> kept;
  std::atomic<std::size_t> got{0};
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("flux_outlive", rclcpp::NodeOptions().context(ctx));
    flux::Subscription sub(
      *node, topic("outlive"), flux::QoS(2).max_borrow(2),
      [&](flux::Frame && v) {
        kept.push_back(std::move(v));
        ++got;
      },
      {});
    ex_->add(sub);
    {
      const Spinning spin{*ex_};
      for (const char c : std::string("ab")) {
        ASSERT_EQ(pub.publish(&c, 1), flux::Published::Ok);
      }
      ASSERT_TRUE(eventually([&] { return got == 2; }));
    }
    ex_.reset();
  }
  ctx->shutdown("test");
  EXPECT_EQ(pub.publish("c", 1), flux::Published::Backpressure);
  ASSERT_EQ(kept.size(), 2U);
  EXPECT_EQ(text(kept[0]) + text(kept[1]), "ab");
  kept.clear();
  EXPECT_EQ(pub.publish("c", 1), flux::Published::Ok);
  EXPECT_EQ(pub.publish("d", 1), flux::Published::Ok);
}

TEST_F(Ros, APublisherWithFewerSlotsThanRequiredIsRefused)
{
  flux::Publisher pub(*node_, topic("few"), slots(kSlot, kSlots));
  flux::Subscription sub(*node_, topic("few"), flux::QoS{}, {}, {});
  sub.require_publisher_slots(kSlots);
  try {
    sub.require_publisher_slots(kSlots + 1);
    FAIL() << "attached to " << kSlots << " slots where " << kSlots + 1 << " are required";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
  }
}

// A take the publisher refuses is empty and says why, as under an executor; it throws only on
// misuse.
TEST_F(Ros, ATakeThePublisherRefusesIsEmptyAndSaysWhy)
{
  flux::Subscription sub(*node_, topic("refused"), flux::QoS{}, {}, {});
  sub.require_publisher_slots(kSlots + 1);
  flux::Publisher pub(*node_, topic("refused"), slots(kSlot, kSlots));
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  EXPECT_TRUE(sub.refusal().empty());
  EXPECT_FALSE(sub.take());
  EXPECT_NE(sub.refusal().find("slots"), std::string::npos) << sub.refusal();
  EXPECT_FALSE(sub.take_blocking(std::chrono::nanoseconds(10'000'000)));
}

// The refusal keeps the epoch its attach armed, so a publisher that restarts between the refused
// attempt and the refusal is tried, not left out until it restarts again.
TEST_F(Ros, APublisherRestartingAsItsAttachIsRefusedIsTried)
{
  flux::Subscription sub(*node_, topic("refused_window"), flux::QoS{}, {}, {});
  sub.require_publisher_slots(kSlots + 1);
  std::optional<flux::Publisher> pub;
  pub.emplace(*node_, topic("refused_window"), slots(kSlot, kSlots));
  in_refusal_window() = [&] {
    pub.reset();
    pub.emplace(*node_, topic("refused_window"), slots(kSlot, kSlots + 1));
  };
  EXPECT_FALSE(sub.take());
  EXPECT_FALSE(in_refusal_window()) << "no attach reached the window";
  EXPECT_NE(sub.refusal().find("slots"), std::string::npos) << sub.refusal();
  EXPECT_TRUE(eventually(
    [&] {
      (void)pub->publish("x", 1);
      return static_cast<bool>(sub.take());
    },
    1000ms));
}

TEST_F(Ros, ASubscriptionInAGroupIsServedWithItsNode)
{
  flux::Publisher pub(*node_, topic("member"), slots(kSlot, kSlots));
  std::atomic<int> got{0};
  flux::Subscription sub(*node_, topic("member"), 4, [&](const flux::Frame &) { ++got; }, {});
  sub.add_to_callback_group(*node_);
  // Made after the spin starts, but it outlives the executor serving it, as `sub` does.
  std::atomic<int> late{0};
  std::optional<flux::Subscription> later;
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return got == 1; }));

  // Found by the next rescan.
  later.emplace(
    *node_, topic("member"), 4, [&](const flux::Frame &) { ++late; }, flux::SubscriptionOptions());
  later->add_to_callback_group(*node_);
  EXPECT_TRUE(eventually([&] {
    (void)pub.publish("x", 1);
    return late > 0;
  }));
}

auto logged() -> std::vector<std::string> &
{
  static std::vector<std::string> lines;
  return lines;
}

TEST_F(Ros, AnRclcppExecutorServingAFluxSubscriptionSaysSoOnce)
{
  flux::Subscription sub(*node_, topic("stock"), 4, [](const flux::Frame &) {}, {});
  sub.add_to_callback_group(*node_);
  logged().clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler([](
                                       const rcutils_log_location_t *, int, const char *,
                                       rcutils_time_point_value_t, const char * format,
                                       va_list * args) {
    std::array<char, 512> line{};
    std::vsnprintf(line.data(), line.size(), format, *args);
    logged().emplace_back(line.data());
  });
  rclcpp::executors::SingleThreadedExecutor stock;
  stock.add_node(node_);
  stock.spin_some(10ms);
  stock.spin_some(10ms);
  rcutils_logging_set_output_handler(previous);
  const auto said = std::count_if(logged().begin(), logged().end(), [](const std::string & l) {
    return l.find(topic("stock")) != std::string::npos &&
           l.find("no frame of it is delivered") != std::string::npos;
  });
  EXPECT_EQ(said, 1);
}

TEST_F(Ros, TopicsAreResolvedAgainstTheNode)
{
  auto in_ns = std::make_shared<rclcpp::Node>("n", "/ns" + std::to_string(getpid()));
  flux::Publisher pub(*in_ns, "cam", slots(kSlot, kSlots));
  EXPECT_EQ(pub.topic_name(), "/ns" + std::to_string(getpid()) + "/cam");
  flux::Subscription sub(*node_, pub.topic_name(), flux::QoS{}, {}, {});
  EXPECT_EQ(sub.signpost_name(), pub.signpost_name());
}

TEST_F(Ros, EachEndpointIsTracedOnceWithItsNode)
{
  auto in_ns = std::make_shared<rclcpp::Node>("traced", "/ns" + std::to_string(getpid()));
  endpoint_inits().clear();
  flux::Publisher pub(*in_ns, topic("traced"), slots(kSlot, kSlots), 9);
  const flux::Subscription sub(*in_ns, topic("traced"), flux::QoS{}, {}, {}, 9);
  ASSERT_EQ(endpoint_inits().size(), 2U);
  for (const EndpointInit & e : endpoint_inits()) {
    EXPECT_EQ(e.node, in_ns->get_fully_qualified_name());
    EXPECT_EQ(e.key, pub.topic_name());
    EXPECT_EQ(e.signpost, pub.signpost_name());
    EXPECT_EQ(e.fingerprint, 9U);
    EXPECT_EQ(e.lang, FLUX_TRACE_LANG_CPP);
  }
  EXPECT_EQ(endpoint_inits()[0].endpoint, &pub);
  EXPECT_EQ(endpoint_inits()[0].role, FLUX_TRACE_ROLE_PUBLISHER);
  EXPECT_EQ(endpoint_inits()[1].endpoint, &sub);
  EXPECT_EQ(endpoint_inits()[1].role, FLUX_TRACE_ROLE_SUBSCRIPTION);
  EXPECT_EQ(static_cast<const flux::detail::Source &>(sub).endpoint(), &sub);
}

TEST_F(Ros, EndpointsAreListedWithTheirNode)
{
  flux::Publisher pub(*node_, topic("listed"), slots(kSlot, kSlots), 7);
  const flux::Subscription sub(*node_, topic("listed"), flux::QoS{}, {}, {}, 7);
  const std::vector<flux::Topic> all = flux::enumerate_topics();
  const auto it = std::find_if(all.begin(), all.end(), [&](const flux::Topic & t) {
    return t.signpost == pub.signpost_name();
  });
  ASSERT_NE(it, all.end());
  EXPECT_EQ(it->key, pub.topic_name());
  EXPECT_TRUE(it->key_exact);
  EXPECT_EQ(it->fingerprint, 7U);
  ASSERT_EQ(it->endpoints.size(), 2U);
  for (const flux::Endpoint & e : it->endpoints) {
    EXPECT_EQ(e.pid, static_cast<std::uint32_t>(getpid()));
    EXPECT_EQ(e.label, node_->get_fully_qualified_name());
  }
  const flux::ChannelStats s = flux::read_channel_stats(pub.signpost_name());
  EXPECT_TRUE(s.live);
  EXPECT_EQ(s.slot_size, kSlot);
  EXPECT_FALSE(flux::read_channel_stats(pub.signpost_name() + "x").live);
}

TEST_F(Ros, TakeBlockingWaitsForALatePublisher)
{
  flux::Subscription sub(*node_, topic("late"), flux::QoS().max_borrow(2), {}, {});
  EXPECT_FALSE(sub.attached());
  EXPECT_FALSE(sub.take());
  std::optional<flux::Publisher> pub;
  std::thread late([&] {
    std::this_thread::sleep_for(150ms);
    pub.emplace(*node_, topic("late"), slots(kSlot, kSlots));
    std::this_thread::sleep_for(150ms);
    (void)pub->publish("hi", 2);
  });
  const flux::Frame v = sub.take_blocking(std::chrono::nanoseconds(2'000'000'000));
  late.join();
  ASSERT_TRUE(v);
  EXPECT_EQ(text(v), "hi");
  EXPECT_TRUE(sub.attached());

  // Attached, the publish itself ends the wait: a poll would show as a median of tens of ms.
  std::array<std::chrono::nanoseconds, 9> lat{};
  for (auto & l : lat) {
    std::chrono::steady_clock::time_point sent;
    std::thread later([&] {
      std::this_thread::sleep_for(20ms);
      sent = std::chrono::steady_clock::now();
      (void)pub->publish("w", 1);
    });
    const flux::Frame w = sub.take_blocking(std::chrono::nanoseconds(2'000'000'000));
    const auto got = std::chrono::steady_clock::now();
    later.join();
    ASSERT_TRUE(w);
    l = got - sent;
  }
  std::sort(lat.begin(), lat.end());
  EXPECT_LT(lat[lat.size() / 2], 10ms);
}

// As rclcpp::wait_for_message: a shut down context ends the wait, attached or not.
TEST_F(Ros, TakeBlockingEndsWhenTheContextShutsDown)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);
  auto other = std::make_shared<rclcpp::Node>("flux_ctx", rclcpp::NodeOptions().context(ctx));
  flux::Publisher pub(*node_, topic("ctx_on"), slots(kSlot, kSlots));
  flux::Subscription attached(*other, topic("ctx_on"), flux::QoS{}, {}, {});
  flux::Subscription waiting(*other, topic("ctx_off"), flux::QoS{}, {}, {});
  ASSERT_TRUE(attached.attached());
  auto a = std::async(std::launch::async, [&] { return attached.take_blocking(); });
  auto w = std::async(std::launch::async, [&] {
    return waiting.take_blocking(std::chrono::nanoseconds(3'000'000'000));
  });
  std::this_thread::sleep_for(150ms);
  ctx->shutdown("test");
  EXPECT_EQ(a.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(w.wait_for(1s), std::future_status::ready);
  // Ends the wait if the shutdown did not.
  (void)pub.publish("x", 1);
  EXPECT_FALSE(a.get());
  EXPECT_FALSE(w.get());
}

// rclcpp's handler shuts the context down on SIGINT and SIGTERM.
TEST_F(Ros, ASignalEndsATakeBlockingLoop)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  for (const int sig : {SIGINT, SIGTERM}) {
    EXPECT_EXIT(
      {
        alarm(10);
        {
          flux::Subscription sub(*node_, topic("signal"), flux::QoS{}, {}, {});
          std::thread([sig] {
            std::this_thread::sleep_for(200ms);
            std::raise(sig);
          }).detach();
          while (rclcpp::ok()) {
            (void)sub.take_blocking();
          }
        }
        // exit() unloads the rmw under the threads of a participant still there.
        ex_.reset();
        node_.reset();
        rclcpp::shutdown();
        std::exit(0);
      },
      ::testing::ExitedWithCode(0), "")
      << strsignal(sig);
  }
}

TEST_F(Ros, TakeBlockingIsEmptyAtOnceWhileMaxBorrowViewsAreHeld)
{
  flux::Publisher pub(*node_, topic("held"), slots(kSlot, kSlots));
  flux::Subscription sub(*node_, topic("held"), flux::QoS(4).max_borrow(1), {}, {});
  ASSERT_EQ(pub.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(pub.publish("b", 1), flux::Published::Ok);
  const flux::Frame held = sub.take();
  ASSERT_TRUE(held);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(sub.take_blocking());
  EXPECT_FALSE(sub.take_blocking(std::chrono::nanoseconds(2'000'000'000)));
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
}

TEST_F(Ros, SubscriberCountFollowsTheSubscribingProcesses)
{
  flux::Publisher pub(*node_, topic("count"), slots(kSlot, kSlots));
  EXPECT_EQ(pub.subscriber_count(), 0U);
  std::optional<flux::Subscription> a;
  a.emplace(
    *node_, topic("count"), flux::QoS{}, flux::Subscription::Callback(),
    flux::SubscriptionOptions());
  EXPECT_EQ(pub.subscriber_count(), 1U);
  flux::Subscription b(*node_, topic("count"), flux::QoS{}, {}, {});
  EXPECT_EQ(pub.subscriber_count(), 1U);
}

TEST_F(Ros, LostCountsOverTheSubscriptionsLife)
{
  std::optional<flux::Publisher> pub;
  pub.emplace(*node_, topic("lost"), slots(kSlot, kSlots));
  flux::Subscription sub(*node_, topic("lost"), flux::QoS(1), {}, {});
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(pub->publish("a", 1), flux::Published::Ok);
  }
  ASSERT_TRUE(sub.take());
  ASSERT_EQ(sub.lost(), 2U);
  pub.reset();
  ASSERT_TRUE(eventually([&] {
    (void)sub.take();
    return !sub.attached();
  }));
  EXPECT_EQ(sub.lost(), 2U);
  pub.emplace(*node_, topic("lost"), slots(kSlot, kSlots));
  ASSERT_TRUE(eventually([&] {
    (void)sub.take();
    return sub.attached();
  }));
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(pub->publish("b", 1), flux::Published::Ok);
  }
  ASSERT_TRUE(sub.take());
  EXPECT_EQ(sub.lost(), 4U);
}

TEST_F(Ros, ASubscriptionFollowsARestartedPublisher)
{
  std::optional<flux::Publisher> pub;
  pub.emplace(*node_, topic("restart"), slots(kSlot, kSlots));
  std::atomic<int> got{0};
  flux::Subscription sub(*node_, topic("restart"), 4, [&](const flux::Frame &) { ++got; }, {});
  const std::uint32_t first = sub.attach_generation();
  ex_->add(sub);
  const Spinning spin{*ex_};
  ASSERT_EQ(pub->publish("a", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return got == 1; }));
  pub.reset();
  pub.emplace(*node_, topic("restart"), slots(kSlot, kSlots));
  // Republished until the re-attach catches one.
  EXPECT_TRUE(eventually([&] {
    (void)pub->publish("b", 1);
    return got >= 2;
  }));
  EXPECT_NE(sub.attach_generation(), first);
}

TEST_F(Ros, RosAndFluxShareOneSpin)
{
  flux::Publisher pub(*node_, topic("mixed"), slots(kSlot, kSlots));
  std::atomic<int> frames{0};
  std::atomic<int> msgs{0};
  std::atomic<int> ticks{0};
  flux::Subscription sub(*node_, topic("mixed"), 4, [&](const flux::Frame &) { ++frames; }, {});
  auto ros_sub = node_->create_subscription<std_msgs::msg::String>(
    topic("ros"), 10, [&](const std_msgs::msg::String &) { ++msgs; });
  auto ros_pub = node_->create_publisher<std_msgs::msg::String>(topic("ros"), 10);
  // Far shorter than the 100 ms rescan: only the timer deadline can wake for it in time.
  auto timer = node_->create_wall_timer(10ms, [&] { ++ticks; });
  ex_->add(sub);
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  ros_pub->publish(std_msgs::msg::String());
  EXPECT_TRUE(eventually([&] { return frames == 1 && msgs == 1; }));
  const int before = ticks;
  std::this_thread::sleep_for(300ms);
  EXPECT_GE(ticks - before, 15);
}

// Every rclcpp node subscribes to /parameter_events, so a process making nodes on the same domain
// gives an idle executor real work. The count is taken in a child on a domain of its own, which
// _Exit leaves without unloading the rmw under its threads.
template <class Body>
void on_a_quiet_domain(const Body & body)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  const char * was = std::getenv("ROS_DOMAIN_ID");
  const std::string saved = was != nullptr ? was : "";
  setenv("ROS_DOMAIN_ID", std::to_string(101 + getpid() % 100).c_str(), 1);
  EXPECT_EXIT(
    {
      alarm(20);
      const bool ok = body();
      std::cout.flush();
      std::_Exit(ok ? 0 : 1);
    },
    ::testing::ExitedWithCode(0), "");
  if (was != nullptr) {
    setenv("ROS_DOMAIN_ID", saved.c_str(), 1);
  } else {
    unsetenv("ROS_DOMAIN_ID");
  }
}

// ROS entities wake the executor through their ready hooks, and nothing else does while idle.
TEST_F(Ros, AnIdleExecutorSleepsUntilThereIsWork)
{
  on_a_quiet_domain([&] {
    std::atomic<int> msgs{0};
    auto ros_sub = node_->create_subscription<std_msgs::msg::String>(
      topic("idle"), 10, [&](const std_msgs::msg::String &) { ++msgs; });
    auto ros_pub = node_->create_publisher<std_msgs::msg::String>(topic("idle"), 10);
    ex_->add_node(node_);
    std::optional<Spinning> spin;
    spin.emplace(*ex_);
    const auto windows = idle_wakeups(spin->tid());
    std::cout << "idle flux::Executor, one node, wake-ups:" << windows << '\n';
    ros_pub->publish(std_msgs::msg::String());
    const bool got = eventually([&] { return msgs == 1; });
    const auto t0 = std::chrono::steady_clock::now();
    // With no tick, a stop that did not wake the spin would never end it: alarm() fails that.
    spin.reset();
    const auto stop = std::chrono::steady_clock::now() - t0;
    std::cout << "message " << (got ? "came" : "lost") << ", stopped after "
              << std::chrono::duration_cast<std::chrono::microseconds>(stop).count() << " us"
              << '\n';
    return fewest(windows, [](double) { return 1; }) && got;
  });
}

// An attached subscription is still looked at once per tick: no word tells of a publisher that
// died and came back.
TEST_F(Ros, AnIdleExecutorLooksAtAnAttachedSubscriptionOncePerTick)
{
  on_a_quiet_domain([&] {
    flux::Publisher pub(*node_, topic("idle_flux"), slots(kSlot, kSlots));
    flux::Subscription sub(*node_, topic("idle_flux"), 4, [](const flux::Frame &) {}, {});
    ex_->add(sub);
    ex_->add_node(node_);
    const Spinning spin{*ex_};
    const auto windows = idle_wakeups(spin.tid());
    std::cout << "idle flux::Executor, one node and an attached subscription, wake-ups:" << windows
              << '\n';
    return fewest(windows, [](double s) { return s / kTickS + 3; });
  });
}

// A subscription its live publisher refused may be tried again without a new epoch, so it is looked
// at once per tick; once that publisher is gone, only a new one can change the answer.
TEST_F(Ros, AnIdleExecutorLooksAtARefusedSubscriptionOnlyWhileItsPublisherIsUp)
{
  on_a_quiet_domain([&] {
    flux::Subscription sub(*node_, topic("idle_refused"), 4, [](const flux::Frame &) {}, {});
    sub.require_publisher_slots(kSlots + 1);
    std::optional<flux::Publisher> pub;
    pub.emplace(*node_, topic("idle_refused"), slots(kSlot, kSlots));
    ex_->add(sub);
    const Spinning spin{*ex_};
    const auto up = idle_wakeups(spin.tid());
    pub.reset();
    const auto gone = idle_wakeups(spin.tid());
    std::cout << "idle flux::Executor, a refused subscription, wake-ups with its publisher up:"
              << up << ", once it is gone:" << gone << '\n';
    return fewest(up, [](double s) { return s / kTickS + 3; }) &&
           fewest(gone, [](double) { return 1; });
  });
}

TEST_F(Ros, ATimerCreatedWhileSpinningRunsWithinItsPeriod)
{
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  std::atomic<bool> ran{false};
  const auto ms =
    first_run_after([&] { return node_->create_wall_timer(2ms, [&] { ran = true; }); }, ran);
  std::cout << "timer created while spinning: first run after " << ms.count() << " ms\n";
  EXPECT_TRUE(ran);
}

TEST_F(Ros, AGroupCreatedWhileSpinningIsServedAtOnce)
{
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  std::atomic<bool> ran{false};
  rclcpp::CallbackGroup::SharedPtr group;
  const auto ms = first_run_after(
    [&] {
      group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
      return node_->create_wall_timer(2ms, [&] { ran = true; }, group);
    },
    ran);
  std::cout << "group created while spinning: first run after " << ms.count() << " ms\n";
  EXPECT_TRUE(ran);
}

TEST_F(Ros, ANodeAddedWhileSpinningIsServedAtOnce)
{
  const Spinning spin{*ex_};
  auto other = std::make_shared<rclcpp::Node>("flux_test_added");
  std::atomic<bool> ran{false};
  auto timer = other->create_wall_timer(2ms, [&] { ran = true; });
  const auto ms = first_run_after(
    [&] {
      ex_->add_node(other);
      return 0;
    },
    ran);
  std::cout << "node added while spinning: first run after " << ms.count() << " ms\n";
  EXPECT_TRUE(ran);
  ex_->remove_node(other);
}

TEST_F(Ros, ASubscriptionPutInAGroupWhileSpinningIsServedAtOnce)
{
  flux::Publisher pub(*node_, topic("member_late"), slots(kSlot, kSlots));
  std::atomic<bool> ran{false};
  // Outlives the executor that finds it, as add() asks.
  std::optional<flux::Subscription> later;
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  std::this_thread::sleep_for(150ms);
  const auto t0 = std::chrono::steady_clock::now();
  later.emplace(
    *node_, topic("member_late"), 4, [&](const flux::Frame &) { ran = true; },
    flux::SubscriptionOptions());
  later->add_to_callback_group(*node_);
  // Republished until one lands after the attach.
  ASSERT_TRUE(eventually([&] {
    (void)pub.publish("x", 1);
    return ran.load();
  }));
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0);
  std::cout << "subscription put in a group while spinning: first frame after " << ms.count()
            << " ms\n";
}

// The message comes once, so the pass its hook starts must run it, and not only find the
// subscription for rclcpp's next wait set.
TEST_F(Ros, ARosSubscriptionMadeWhileSpinningGetsAMessageSentOnce)
{
  auto ros_pub = node_->create_publisher<std_msgs::msg::String>(topic("made_late"), 10);
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  std::this_thread::sleep_for(150ms);
  std::atomic<int> got{0};
  auto ros_sub = node_->create_subscription<std_msgs::msg::String>(
    topic("made_late"), 10, [&](const std_msgs::msg::String &) { ++got; });
  ASSERT_TRUE(eventually([&] { return ros_pub->get_subscription_count() == 1; }));
  std::this_thread::sleep_for(150ms);
  ros_pub->publish(std_msgs::msg::String());
  EXPECT_TRUE(eventually([&] { return got == 1; }, 1000ms));
}

TEST_F(Ros, ACanceledTimerResetWhileIdleRunsWithinItsPeriod)
{
  std::atomic<bool> ran{false};
  auto timer = node_->create_wall_timer(2ms, [&] { ran = true; });
  timer->cancel();
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  const auto ms = first_run_after(
    [&] {
      timer->reset();
      return 0;
    },
    ran);
  std::cout << "canceled timer reset while idle: first run after " << ms.count() << " ms" << '\n';
  EXPECT_TRUE(ran);
}

TEST_F(Ros, AFutureCompletedOnAnotherThreadEndsTheSpinWithinATick)
{
  ex_->add_node(node_);
  std::promise<void> done;
  std::thread t([&] {
    std::this_thread::sleep_for(150ms);
    done.set_value();
  });
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(
    ex_->spin_until_future_complete(done.get_future(), 5s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 400ms);
  t.join();
}

// rclcpp's handler shuts the context down on SIGINT and SIGTERM; an idle spin ends with it.
TEST_F(Ros, ASignalEndsAnIdleSpin)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  for (const int sig : {SIGINT, SIGTERM}) {
    EXPECT_EXIT(
      {
        alarm(10);
        ex_->add_node(node_);
        std::thread([sig] {
          std::this_thread::sleep_for(200ms);
          std::raise(sig);
        }).detach();
        const auto t0 = std::chrono::steady_clock::now();
        ex_->spin();
        const bool prompt = std::chrono::steady_clock::now() - t0 < 1s;
        ex_.reset();
        node_.reset();
        rclcpp::shutdown();
        std::exit(prompt ? 0 : 1);
      },
      ::testing::ExitedWithCode(0), "")
      << strsignal(sig);
  }
}

TEST_F(Ros, OverloadedRosWorkDoesNotStarveFlux)
{
  flux::Publisher pub(*node_, topic("starve"), slots(kSlot, kSlots));
  std::atomic<int> frames{0};
  std::atomic<int> busy_runs{0};
  // The busy callbacks begun when the last frame came.
  std::atomic<int> runs_at_frame{0};
  flux::Subscription sub(
    *node_, topic("starve"), 1,
    [&](const flux::Frame &) {
      runs_at_frame = busy_runs.load();
      ++frames;
    },
    {});
  // Always behind: a 5 ms callback on a 1 ms timer keeps ROS work ready for the whole test.
  auto busy = node_->create_wall_timer(1ms, [&] {
    ++busy_runs;
    std::this_thread::sleep_for(5ms);
  });
  ex_->add(sub);
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_TRUE(eventually([&] {
    (void)pub.publish("x", 1);
    return sub.attached();
  }));
  // Counted in busy callbacks, not time: one frame at a time, each after the last came.
  for (int i = 0; i < 20; ++i) {
    const int seen = frames.load();
    const int before = busy_runs.load();
    ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
    ASSERT_TRUE(eventually([&] { return frames.load() > seen; })) << "frame " << i;
    // Each frame waits out at most the ROS callback under way, and one begun as it came, not a
    // run of them.
    EXPECT_LE(runs_at_frame.load() - before, 2) << "frame " << i;
  }
}

TEST_F(Ros, OverloadedFluxWorkDoesNotStarveRos)
{
  flux::Publisher pub(*node_, topic("busyflux"), slots(kSlot, kSlots));
  std::atomic<int> ticks{0};
  std::mutex m;
  // `ticks` as each flux callback began.
  std::vector<int> at_frame;
  flux::Subscription sub(
    *node_, topic("busyflux"), 1,
    [&](const flux::Frame &) {
      {
        const std::lock_guard<std::mutex> l(m);
        at_frame.push_back(ticks.load());
      }
      std::this_thread::sleep_for(20ms);
    },
    {});
  // Three cheap entities due every 10 ms, all due again after each 20 ms flux callback.
  std::vector<rclcpp::TimerBase::SharedPtr> timers;
  timers.reserve(3);
  for (int i = 0; i < 3; ++i) {
    timers.push_back(node_->create_wall_timer(10ms, [&] { ++ticks; }));
  }
  ex_->add(sub);
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_TRUE(eventually([&] {
    (void)pub.publish("x", 1);
    return sub.attached();
  }));
  {
    const std::lock_guard<std::mutex> l(m);
    at_frame.clear();
  }
  const auto count = [&] {
    const std::lock_guard<std::mutex> l(m);
    return at_frame.size();
  };
  ASSERT_TRUE(eventually(
    [&] {
      (void)pub.publish("x", 1);
      std::this_thread::sleep_for(5ms);
      return count() > 20;
    },
    10s));
  std::vector<int> between;
  {
    const std::lock_guard<std::mutex> l(m);
    for (std::size_t i = 1; i < at_frame.size(); ++i) {
      between.push_back(at_frame[i] - at_frame[i - 1]);
    }
  }
  // ROS runs between any two flux callbacks. A turn runs all three unless its 1 ms is up, which
  // a preemption can make it: all three in one turn at least.
  EXPECT_GE(*std::min_element(between.begin(), between.end()), 1)
    << ::testing::PrintToString(between);
  EXPECT_GE(*std::max_element(between.begin(), between.end()), 3)
    << ::testing::PrintToString(between);
}

TEST_F(Ros, ACallbackExceptionLeavesTheSpin)
{
  flux::Publisher pub(*node_, topic("throw"), slots(kSlot, kSlots));
  flux::Subscription sub(
    *node_, topic("throw"), 4, [](const flux::Frame &) { throw std::logic_error("callback"); }, {});
  ex_->add(sub);
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::logic_error);
  EXPECT_FALSE(ex_->is_spinning());
}

auto held_options() -> flux::PublisherOptions
{
  flux::PublisherOptions o = slots(kSlot, kSlots);
  o.commit_after_callback = true;
  return o;
}

auto take_all(flux::Subscription & sub) -> std::vector<std::string>
{
  std::vector<std::string> got;
  while (const flux::Frame f = sub.take()) {
    got.push_back(text(f));
  }
  return got;
}

TEST_F(Ros, ACommitInsideAFluxCallbackIsPublishedOnceItReturns)
{
  flux::Publisher in(*node_, topic("held_in"), slots(kSlot, kSlots));
  flux::Publisher out(*node_, topic("held_out"), held_options());
  flux::Subscription seen(*node_, topic("held_out"), 8, nullptr, {});
  std::atomic<int> ran{0};
  std::atomic<bool> visible_inside{true};
  flux::Subscription stage(
    *node_, topic("held_in"), 4,
    [&](const flux::Frame &) {
      ASSERT_EQ(out.publish("a", 1), flux::Published::Ok);
      flux::Loan l = out.loan();
      static_cast<char *>(l.data())[0] = 'b';
      ASSERT_EQ(l.commit(1), flux::Published::Ok);
      ASSERT_EQ(out.publish("c", 1), flux::Published::Ok);
      visible_inside = static_cast<bool>(seen.take());
      ++ran;
    },
    {});
  ex_->add(stage);
  const Spinning spin{*ex_};
  ASSERT_EQ(in.publish("x", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return ran == 1; }));
  EXPECT_FALSE(visible_inside);
  EXPECT_TRUE(eventually([&] { return seen.attached(); }));
  EXPECT_EQ(take_all(seen), (std::vector<std::string>{"a", "b", "c"}));
}

// A ROS callback the flux executor runs is a callback too.
TEST_F(Ros, ACommitInsideARosCallbackIsPublishedOnceItReturns)
{
  flux::Publisher out(*node_, topic("held_ros"), held_options());
  flux::Subscription seen(*node_, topic("held_ros"), 8, nullptr, {});
  std::atomic<int> ran{0};
  std::atomic<bool> visible_inside{true};
  auto timer = node_->create_wall_timer(1ms, [&] {
    if (ran > 0) {
      return;
    }
    ASSERT_EQ(out.publish("t", 1), flux::Published::Ok);
    visible_inside = static_cast<bool>(seen.take());
    ++ran;
  });
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_TRUE(eventually([&] { return ran == 1; }));
  EXPECT_FALSE(visible_inside);
  EXPECT_TRUE(eventually([&] { return seen.attached() && seen.take(); }));
}

TEST_F(Ros, ACallbackThatThrowsPublishesNothingItHeld)
{
  flux::Publisher in(*node_, topic("held_throw_in"), slots(kSlot, kSlots));
  flux::Publisher out(*node_, topic("held_throw"), held_options());
  flux::Subscription seen(*node_, topic("held_throw"), 8, nullptr, {});
  flux::Subscription stage(
    *node_, topic("held_throw_in"), 4,
    [&](const flux::Frame &) {
      (void)out.publish("a", 1);
      throw std::logic_error("callback");
    },
    {});
  ex_->add(stage);
  ASSERT_EQ(in.publish("x", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::logic_error);
  EXPECT_TRUE(take_all(seen).empty());
  ASSERT_EQ(out.publish("b", 1), flux::Published::Ok);
  EXPECT_EQ(take_all(seen), std::vector<std::string>{"b"});
}

// A callback flux does not run, such as a thread of one's own, opens its own scope.
TEST_F(Ros, AnExplicitScopeCommitsOnReturnAndDropsOnAnException)
{
  flux::Publisher out(*node_, topic("scope"), held_options());
  flux::Subscription seen(*node_, topic("scope"), 8, nullptr, {});
  {
    const flux::CallbackScope scope;
    ASSERT_EQ(out.publish("a", 1), flux::Published::Ok);
    EXPECT_FALSE(seen.take());
  }
  EXPECT_EQ(take_all(seen), std::vector<std::string>{"a"});
  try {
    const flux::CallbackScope scope;
    ASSERT_EQ(out.publish("b", 1), flux::Published::Ok);
    throw std::runtime_error("callback");
  } catch (const std::runtime_error &) {
  }
  EXPECT_TRUE(take_all(seen).empty());
  ASSERT_EQ(out.publish("c", 1), flux::Published::Ok);
  EXPECT_EQ(take_all(seen), std::vector<std::string>{"c"});
}

// The inner scope adds to the callback's: nothing goes out until the callback returns.
TEST_F(Ros, AnExplicitScopeInsideAFluxCallbackJoinsItsScope)
{
  flux::Publisher in(*node_, topic("scope_in"), slots(kSlot, kSlots));
  flux::Publisher out(*node_, topic("scope_out"), held_options());
  flux::Subscription seen(*node_, topic("scope_out"), 8, nullptr, {});
  std::atomic<int> ran{0};
  std::atomic<bool> visible_inside{true};
  flux::Subscription stage(
    *node_, topic("scope_in"), 4,
    [&](const flux::Frame &) {
      {
        const flux::CallbackScope inner;
        ASSERT_EQ(out.publish("a", 1), flux::Published::Ok);
      }
      visible_inside = static_cast<bool>(seen.take());
      ++ran;
    },
    {});
  ex_->add(stage);
  const Spinning spin{*ex_};
  ASSERT_EQ(in.publish("x", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return ran == 1; }));
  EXPECT_FALSE(visible_inside);
  EXPECT_EQ(take_all(seen), std::vector<std::string>{"a"});
}

// In a join's callback: its inputs were traced as the frames it got, and nothing else was.
void expect_traced(const std::vector<flux::Frame> & frames)
{
  Inputs got;
  for (const flux::Frame & f : frames) {
    if (f) {
      got.emplace_back(f.trace_channel(), f.ticket());
    }
  }
  EXPECT_EQ(std::exchange(callback_inputs(), {}), got);
}

// Records each run's frames as text, under a lock: the test reads them on its own thread.
struct Runs
{
  std::mutex m;
  std::vector<std::vector<std::string>> runs;

  auto callback() -> flux::Join::Callback
  {
    return [this](std::vector<flux::Frame> & frames) {
      expect_traced(frames);
      std::vector<std::string> run;
      run.reserve(frames.size());
      for (const flux::Frame & f : frames) {
        run.push_back(text(f));
      }
      const std::lock_guard<std::mutex> l(m);
      runs.push_back(run);
    };
  }
  auto count() -> std::size_t
  {
    const std::lock_guard<std::mutex> l(m);
    return runs.size();
  }
  auto get() -> std::vector<std::vector<std::string>>
  {
    const std::lock_guard<std::mutex> l(m);
    return runs;
  }
};

using Pairs = std::vector<std::vector<std::string>>;
using Counts = std::array<std::uint64_t, 5>;

auto counts(const flux::JoinStats & s) -> Counts
{
  return {s.sets, s.timed_out, s.without_publisher, s.late, s.no_key};
}

TEST_F(Ros, AJoinRunsOnceEveryInputHasAFrameAndTakesTheOldest)
{
  flux::Publisher pa(*node_, topic("join_a"), slots(kSlot, kSlots));
  flux::Publisher pb(*node_, topic("join_b"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("join_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join_b"), 4, nullptr, {});
  Runs runs;
  flux::Join join({a, b}, runs.callback());
  ex_->add(join);
  const Spinning spin{*ex_};
  ASSERT_EQ(pa.publish("a1", 2), flux::Published::Ok);
  ASSERT_EQ(pa.publish("a2", 2), flux::Published::Ok);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(runs.count(), 0U);
  ASSERT_EQ(pb.publish("b1", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 1; }));
  ASSERT_EQ(pb.publish("b2", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 2; }));
  EXPECT_EQ(runs.get(), (Pairs{{"a1", "b1"}, {"a2", "b2"}}));
}

// Both sets are there before any wait: the run that completes one set goes on to the next
// without a new frame to wake it.
TEST_F(Ros, AJoinRunsForEveryCompleteSetWaitingAtOnce)
{
  flux::Publisher pa(*node_, topic("join2_a"), slots(kSlot, kSlots));
  flux::Publisher pb(*node_, topic("join2_b"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("join2_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join2_b"), 4, nullptr, {});
  Runs runs;
  flux::Join join({a, b}, runs.callback());
  ex_->add(join);
  for (const char * f : {"1", "2"}) {
    ASSERT_EQ(pa.publish(f, 1), flux::Published::Ok);
    ASSERT_EQ(pb.publish(f, 1), flux::Published::Ok);
  }
  const Spinning spin{*ex_};
  EXPECT_TRUE(eventually([&] { return runs.count() == 2; }));
  EXPECT_EQ(runs.get(), (Pairs{{"1", "1"}, {"2", "2"}}));
}

TEST_F(Ros, AJoinInAGroupIsServedWithItsNode)
{
  flux::Publisher pa(*node_, topic("join3_a"), slots(kSlot, kSlots));
  flux::Publisher pb(*node_, topic("join3_b"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("join3_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join3_b"), 4, nullptr, {});
  Runs runs;
  flux::Join join({a, b}, runs.callback());
  join.add_to_callback_group(*node_);
  EXPECT_THROW(join.add_to_callback_group(*node_), std::logic_error);
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  ASSERT_EQ(pa.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("b", 1), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return runs.count() == 1; }));
}

// The frames of a run whose callback threw are used: the next run has the next ones.
TEST_F(Ros, AJoinWhoseCallbackThrowsStartsFromTheNextFrames)
{
  flux::Publisher pa(*node_, topic("join4_a"), slots(kSlot, kSlots));
  flux::Publisher pb(*node_, topic("join4_b"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("join4_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join4_b"), 4, nullptr, {});
  Runs runs;
  bool thrown = false;
  const flux::Join::Callback record = runs.callback();
  flux::Join join({a, b}, [&](std::vector<flux::Frame> & frames) {
    if (!thrown) {
      thrown = true;
      throw std::logic_error("callback");
    }
    record(frames);
  });
  ex_->add(join);
  ASSERT_EQ(pa.publish("1", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("1", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::logic_error);
  ASSERT_EQ(pa.publish("2", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("2", 1), flux::Published::Ok);
  const Spinning spin{*ex_};
  EXPECT_TRUE(eventually([&] { return runs.count() == 1; }));
  EXPECT_EQ(runs.get(), (Pairs{{"2", "2"}}));
  EXPECT_EQ(counts(join.stats()), (Counts{2, 0, 0, 0, 0}));
}

// A pose at 100 Hz beside a camera at 30 Hz: each image runs once, with the newest pose, which may
// come again; nothing runs before the pose has a first frame.
auto with_latest(std::vector<std::reference_wrapper<flux::Subscription>> latest)
  -> flux::JoinOptions
{
  flux::JoinOptions o;
  o.latest = std::move(latest);
  return o;
}

TEST_F(Ros, AJoinWithALatestInputRunsOnEveryFrameOfTheOthers)
{
  flux::Publisher pa(*node_, topic("joinl_a"), slots(kSlot, kSlots));
  flux::Publisher pp(*node_, topic("joinl_p"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("joinl_a"), 4, nullptr, {});
  flux::Subscription pose(*node_, topic("joinl_p"), 4, nullptr, {});
  Runs runs;
  // Designated initializers, as a caller writes them: leaving `key` out must not warn.
  flux::Join join({a}, runs.callback(), {.latest = {pose}});
  ex_->add(join);
  const Spinning spin{*ex_};
  ASSERT_EQ(pa.publish("a0", 2), flux::Published::Ok);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(runs.count(), 0U);
  ASSERT_EQ(pp.publish("p1", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 1; }));
  ASSERT_EQ(pp.publish("p2", 2), flux::Published::Ok);
  ASSERT_EQ(pp.publish("p3", 2), flux::Published::Ok);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(runs.count(), 1U);
  ASSERT_EQ(pa.publish("a1", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 2; }));
  ASSERT_EQ(pa.publish("a2", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 3; }));
  EXPECT_EQ(runs.get(), (Pairs{{"a0", "p1"}, {"a1", "p3"}, {"a2", "p3"}}));
}

auto paired(
  decltype(flux::JoinOptions::key) key, std::chrono::nanoseconds timeout,
  std::chrono::nanoseconds tolerance = 0ns) -> flux::JoinOptions
{
  flux::JoinOptions o;
  o.key = std::move(key);
  o.tolerance = tolerance;
  o.timeout = timeout;
  return o;
}

TEST_F(Ros, AJoinRefusesInputsItCannotServe)
{
  flux::Subscription a(*node_, topic("join5_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join5_b"), 4, nullptr, {});
  flux::Subscription with_cb(*node_, topic("join5_c"), 4, [](const flux::Frame &) {}, {});
  const auto none = [](std::vector<flux::Frame> &) {};
  EXPECT_THROW(flux::Join({a}, none), flux::Error);
  EXPECT_THROW(flux::Join({a, a}, none), flux::Error);
  EXPECT_THROW(flux::Join({a, with_cb}, none), flux::Error);
  EXPECT_THROW(flux::Join({}, none, with_latest({a, b})), flux::Error);
  EXPECT_THROW(flux::Join({a, b}, none, with_latest({b})), flux::Error);
  EXPECT_THROW(flux::Join({a}, none, with_latest({with_cb})), flux::Error);
  EXPECT_NO_THROW(flux::Join({a, b}, none));
  const auto key = [](const flux::Frame &) { return std::uint64_t{0}; };
  EXPECT_THROW(flux::Join({a}, none, paired(key, 1ms)), flux::Error);
  EXPECT_THROW(flux::Join({a, b}, none, paired(nullptr, 1ms)), flux::Error);
  EXPECT_THROW(flux::Join({a, b}, none, paired(nullptr, -1ms, 1ms)), flux::Error);
  EXPECT_THROW(flux::Join({a, b}, none, paired(key, 1ms, -1ms)), flux::Error);
  EXPECT_NO_THROW(flux::Join({a, b}, none, paired(key, 0ms)));
}

// As many inputs as a join takes, one of them silent; one more is refused.
TEST_F(Ros, AJoinTakesSixteenInputs)
{
  std::vector<std::unique_ptr<flux::Publisher>> pubs;
  std::vector<std::unique_ptr<flux::Subscription>> subs;
  // Made at run time, as a caller's list of inputs would be.
  std::vector<std::reference_wrapper<flux::Subscription>> each;
  for (std::size_t i = 0; i < 17; ++i) {
    const std::string t = topic(("join16_" + std::to_string(i)).c_str());
    pubs.push_back(std::make_unique<flux::Publisher>(*node_, t, slots(kSlot, kSlots)));
    subs.push_back(
      std::make_unique<flux::Subscription>(*node_, t, 4, nullptr, flux::SubscriptionOptions{}));
    each.emplace_back(*subs.back());
  }
  const flux::JoinOptions by = paired([](const flux::Frame &) { return std::uint64_t{1}; }, 30ms);
  Runs runs;
  EXPECT_THROW(flux::Join(each, runs.callback()), flux::Error);
  EXPECT_THROW(flux::Join(each, runs.callback(), by), flux::Error);
  each.pop_back();
  flux::Join join(each, runs.callback(), by);
  ex_->add(join);
  const Spinning spin{*ex_};
  std::vector<std::string> sent(16);
  for (std::size_t i = 0; i < 15; ++i) {
    sent[i] = std::to_string(i);
    ASSERT_EQ(pubs[i]->publish(sent[i].data(), sent[i].size()), flux::Published::Ok);
  }
  ASSERT_TRUE(eventually([&] { return runs.count() == 1; }));
  EXPECT_EQ(runs.get(), Pairs{sent});
}

// Two inputs whose frames are a number, paired by it; a missing frame records as "-".
class JoinByKey : public Ros
{
protected:
  void join(
    const char * name, std::chrono::milliseconds timeout, std::chrono::nanoseconds tolerance = 0ns)
  {
    const std::string a = topic((std::string(name) + "_a").c_str());
    const std::string b = topic((std::string(name) + "_b").c_str());
    pa_ = std::make_unique<flux::Publisher>(*node_, a, slots(kSlot, 8));
    pb_ = std::make_unique<flux::Publisher>(*node_, b, slots(kSlot, 8));
    a_ = std::make_unique<flux::Subscription>(*node_, a, 4, nullptr, flux::SubscriptionOptions{});
    b_ = std::make_unique<flux::Subscription>(*node_, b, 4, nullptr, flux::SubscriptionOptions{});
    join_ = std::make_unique<flux::Join>(
      std::vector<std::reference_wrapper<flux::Subscription>>{*a_, *b_},
      [this](std::vector<flux::Frame> & frames) {
        expect_traced(frames);
        const std::lock_guard<std::mutex> l(m_);
        runs_.push_back({name_of(frames[0]), name_of(frames[1])});
        at_.push_back(std::chrono::steady_clock::now());
        if (runs_.back()[0] == throw_on_) {
          throw std::logic_error("callback");
        }
      },
      paired(
        [](const flux::Frame & f) -> std::optional<std::uint64_t> {
          const std::string t = text(f);
          return t == "?" ? std::nullopt : std::optional<std::uint64_t>(std::stoull(t));
        },
        timeout, tolerance));
    ex_->add(*join_);
  }
  void TearDown() override { ex_.reset(); }

  static auto name_of(const flux::Frame & f) -> std::string { return f ? text(f) : "-"; }
  static void send(const std::unique_ptr<flux::Publisher> & p, const std::string & n)
  {
    ASSERT_EQ(p->publish(n.data(), n.size()), flux::Published::Ok);
  }
  auto runs() -> Pairs
  {
    const std::lock_guard<std::mutex> l(m_);
    return runs_;
  }
  auto ran(std::size_t n, std::chrono::milliseconds limit = 2000ms) -> bool
  {
    return eventually([&] { return runs().size() >= n; }, limit);
  }

  std::unique_ptr<flux::Publisher> pa_, pb_;
  std::unique_ptr<flux::Subscription> a_, b_;
  std::unique_ptr<flux::Join> join_;
  std::mutex m_;
  Pairs runs_;
  std::vector<std::chrono::steady_clock::time_point> at_;
  std::string throw_on_;
  // The executor looks again every 100 ms: a run in less was woken for.
  static constexpr auto kNoRescan = 80ms;
};

// b never sends 2: its 3 says so, long before the timeout.
TEST_F(JoinByKey, StaysPairedPastAMissingFrame)
{
  join("jk1", 60s);
  const Spinning spin{*ex_};
  for (const char * n : {"1", "2", "3"}) {
    send(pa_, n);
  }
  send(pb_, "1");
  send(pb_, "3");
  ASSERT_TRUE(ran(3));
  EXPECT_EQ(runs(), (Pairs{{"1", "1"}, {"2", "-"}, {"3", "3"}}));
  EXPECT_EQ(counts(join_->stats()), (Counts{3, 0, 0, 0, 0}));
}

TEST_F(JoinByKey, RunsWithWhatCameAtTheTimeoutAndDropsTheLateFrame)
{
  join("jk2", 30ms);
  const Spinning spin{*ex_};
  const auto sent = std::chrono::steady_clock::now();
  send(pa_, "1");
  ASSERT_TRUE(ran(1));
  EXPECT_GE(at_[0] - sent, 30ms);
  EXPECT_LT(at_[0] - sent, kNoRescan);
  send(pb_, "1");
  send(pa_, "2");
  send(pb_, "2");
  ASSERT_TRUE(ran(2));
  EXPECT_EQ(runs(), (Pairs{{"1", "-"}, {"2", "2"}}));
  EXPECT_EQ(counts(join_->stats()), (Counts{2, 1, 0, 1, 0}));
}

// b's 3 completes the set of 2 and is then itself what waits, with no publish left to wake for.
TEST_F(JoinByKey, TheFrameThatPassedASetIsTimedNext)
{
  join("jk7", 30ms);
  send(pa_, "1");
  send(pa_, "2");
  send(pb_, "1");
  send(pb_, "3");
  const Spinning spin{*ex_};
  ASSERT_TRUE(ran(3));
  EXPECT_LT(at_[2] - at_[0], kNoRescan);
  EXPECT_EQ(runs(), (Pairs{{"1", "1"}, {"2", "-"}, {"-", "3"}}));
}

// The timeout counts from the publish, so sets that waited together are not timed one by one.
TEST_F(JoinByKey, FramesAlreadyPastTheTimeoutRunAtOnce)
{
  join("jk3", 500ms);
  for (const char * n : {"1", "2", "3", "4"}) {
    send(pa_, n);
  }
  std::this_thread::sleep_for(500ms);
  const Spinning spin{*ex_};
  EXPECT_TRUE(ran(4, 400ms));
}

TEST_F(JoinByKey, DoesNotWaitForAnInputWithNoPublisher)
{
  join("jk4", 60s);
  const Spinning spin{*ex_};
  send(pa_, "1");
  send(pb_, "1");
  ASSERT_TRUE(ran(1));
  pb_.reset();
  send(pa_, "2");
  ASSERT_TRUE(ran(2, kNoRescan));
  pb_ = std::make_unique<flux::Publisher>(*node_, b_->topic_name(), slots(kSlot, 8));
  ASSERT_TRUE(eventually([&] { return pb_->subscriber_count() == 1; }));
  send(pb_, "3");
  send(pa_, "3");
  ASSERT_TRUE(ran(3));
  EXPECT_EQ(runs(), (Pairs{{"1", "1"}, {"2", "-"}, {"3", "3"}}));
  EXPECT_EQ(counts(join_->stats()), (Counts{3, 0, 1, 0, 0}));
}

// Both start over: frames that come while the other input is still ahead are taken as late.
TEST_F(JoinByKey, FollowsNumbersThatStartOver)
{
  join("jk5", 200ms);
  const Spinning spin{*ex_};
  send(pa_, "1000000");
  send(pb_, "1000000");
  ASSERT_TRUE(ran(1));
  int n = 0;
  ASSERT_TRUE(eventually([&] {
    ++n;
    send(pa_, std::to_string(n));
    send(pb_, std::to_string(n));
    const Pairs r = runs();
    return r.size() > 1 && r.back()[0] == r.back()[1];
  }));
}

// Sets are 100 apart and the inputs up to 10: b first, a first, one side missing, then a frame
// late for the set its key is near.
TEST_F(JoinByKey, PairsKeysWithinTheTolerance)
{
  join("jk8", 30ms, 10ns);
  const Spinning spin{*ex_};
  send(pa_, "100");
  send(pb_, "93");
  ASSERT_TRUE(ran(1));
  send(pa_, "200");
  send(pb_, "210");
  ASSERT_TRUE(ran(2));
  send(pa_, "300");
  send(pb_, "311");
  ASSERT_TRUE(ran(4));
  send(pa_, "400");
  ASSERT_TRUE(ran(5));
  send(pb_, "408");
  send(pa_, "500");
  send(pb_, "500");
  ASSERT_TRUE(ran(6));
  EXPECT_EQ(
    runs(),
    (Pairs{
      {"100", "93"}, {"200", "210"}, {"300", "-"}, {"-", "311"}, {"400", "-"}, {"500", "500"}}));
}

TEST_F(JoinByKey, AFrameWithNoKeyIsDropped)
{
  join("jk9", 60s);
  const Spinning spin{*ex_};
  send(pa_, "?");
  send(pa_, "1");
  send(pb_, "1");
  ASSERT_TRUE(ran(1));
  EXPECT_EQ(runs(), (Pairs{{"1", "1"}}));
  EXPECT_EQ(counts(join_->stats()), (Counts{1, 0, 0, 0, 1}));
}

// With no timeout a set waits for a live input, and not for one whose publisher goes meanwhile.
TEST_F(JoinByKey, WithNoTimeoutItWaitsAsLongAsThePublisherIsThere)
{
  join("jk10", -1ms);
  const Spinning spin{*ex_};
  send(pa_, "1");
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(runs().empty());
  pb_.reset();
  ASSERT_TRUE(ran(1));
  EXPECT_EQ(runs(), (Pairs{{"1", "-"}}));
  EXPECT_EQ(counts(join_->stats()), (Counts{1, 0, 1, 0, 0}));
}

TEST_F(JoinByKey, ACallbackThatThrowsUsedItsFrames)
{
  join("jk6", 60s);
  throw_on_ = "1";
  send(pa_, "1");
  send(pb_, "1");
  EXPECT_THROW(ex_->spin(), std::logic_error);
  send(pa_, "2");
  send(pb_, "2");
  const Spinning spin{*ex_};
  ASSERT_TRUE(ran(2));
  EXPECT_EQ(runs(), (Pairs{{"1", "1"}, {"2", "2"}}));
}

TEST_F(Ros, FutureCompletionServesFluxAndSpinOnceIsRefused)
{
  flux::Publisher pub(*node_, topic("once"), slots(kSlot, kSlots));
  std::promise<std::string> first;
  flux::Subscription sub(
    *node_, topic("once"), 4, [&](const flux::Frame & v) { first.set_value(text(v)); }, {});
  ex_->add(sub);
  ASSERT_EQ(pub.publish("one", 3), flux::Published::Ok);
  auto f = first.get_future();
  EXPECT_EQ(ex_->spin_until_future_complete(f, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(f.get(), "one");
  EXPECT_THROW(ex_->spin_some(), flux::Error);
  EXPECT_THROW(ex_->spin_once(), flux::Error);
  // A future nothing completes runs out its timeout.
  std::promise<void> never;
  EXPECT_EQ(
    ex_->spin_until_future_complete(never.get_future(), 50ms), rclcpp::FutureReturnCode::TIMEOUT);
}

TEST_F(Ros, AZeroTimeoutFutureSpinRunsTheReadyWork)
{
  flux::Publisher pub(*node_, topic("zero"), slots(kSlot, kSlots));
  std::promise<void> got;
  flux::Subscription sub(
    *node_, topic("zero"), 4, [&](const flux::Frame &) { got.set_value(); }, {});
  ex_->add(sub);
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  // As rclcpp: one pass of work before the timeout is looked at.
  EXPECT_EQ(
    ex_->spin_until_future_complete(got.get_future(), 0s), rclcpp::FutureReturnCode::SUCCESS);
}

TEST_F(Ros, AZeroTimeoutFutureSpinRunsAReadyRosTimer)
{
  std::atomic<int> ticks{0};
  auto timer = node_->create_wall_timer(1ms, [&] { ++ticks; });
  ex_->add_node(node_);
  ASSERT_TRUE(eventually([&] { return timer->time_until_trigger() <= 0ns; }))
    << "the timer never came due";
  std::promise<void> never;
  EXPECT_EQ(
    ex_->spin_until_future_complete(never.get_future(), 0s), rclcpp::FutureReturnCode::TIMEOUT);
  EXPECT_GE(ticks.load(), 1) << "the ready timer did not run";
}

// The future is done before the spin starts: the spin, and the reset of the cancel, never run.
TEST_F(Ros, ACancelHeldAcrossAFutureSpinThatReturnsAtOnceEndsTheNextSpin)
{
  for (const bool with_node : {false, true}) {
    flux::Executor ex;
    if (with_node) {
      ex.add_node(node_);
    }
    ex.cancel();
    std::promise<void> done;
    done.set_value();
    EXPECT_EQ(ex.spin_until_future_complete(done.get_future()), rclcpp::FutureReturnCode::SUCCESS);
    auto spin = std::async(std::launch::async, [&] { ex.spin(); });
    const bool ended = spin.wait_for(5s) == std::future_status::ready;
    if (!ended) {
      ex.cancel();
    }
    spin.get();
    EXPECT_TRUE(ended) << "with_node " << with_node << ": the cancel() was dropped";
    if (with_node) {
      ex.remove_node(node_);
    }
  }
}

TEST_F(Ros, ARosTimeTimerFollowsTheRosClock)
{
  const rclcpp::Clock::SharedPtr clock = node_->get_clock();
  rcl_clock_t * rcl = clock->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(rcl), RCL_RET_OK);
  rcl_time_point_value_t now = 1'000'000'000;
  const auto set = [&](rcl_time_point_value_t t) {
    const std::lock_guard<std::mutex> lk(clock->get_clock_mutex());
    ASSERT_EQ(rcl_set_ros_time_override(rcl, t), RCL_RET_OK);
  };
  set(now);
  std::atomic<int> ticks{0};
  auto timer = rclcpp::create_timer(node_, clock, 50ms, [&] { ++ticks; });
  ex_->add_node(node_);
  const Spinning spin{*ex_};
  // As /clock in 10 ms steps: the timer runs once each 50 ms of ROS time comes due, and without
  // the clock's jump an idle spin would never look at it. The clock keeps stepping, as /clock
  // does: a step that came before the spin waited is followed by one that comes after.
  const rcl_time_point_value_t start = now;
  for (int i = 0; i < 20; ++i) {
    const bool ran = eventually([&] {
      now += 10'000'000;
      set(now);
      return ticks.load() > i;
    });
    ASSERT_TRUE(ran) << "period " << i;
    ASSERT_LE(ticks.load(), (now - start) / 50'000'000) << "the timer ran ahead of the ROS clock";
  }
}

// The timer comes due before the spin starts and the clock is not stepped again: only the look
// the executor takes at the timer as it hooks it can run it. The timer's group alone is added, so
// no other entity of the node (parameter services, on rclcpp 28 the parameter event subscription)
// wakes the spin.
TEST_F(Ros, ARosTimeTimerTheClockMadeDueBeforeTheSpinRuns)
{
  const auto node = std::make_shared<rclcpp::Node>(
    "flux_due_timer", rclcpp::NodeOptions().start_parameter_event_publisher(false));
  const rclcpp::Clock::SharedPtr clock = node->get_clock();
  rcl_clock_t * rcl = clock->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(rcl), RCL_RET_OK);
  rcl_time_point_value_t now = 1'000'000'000;
  const auto set = [&](rcl_time_point_value_t t) {
    const std::lock_guard<std::mutex> lk(clock->get_clock_mutex());
    ASSERT_EQ(rcl_set_ros_time_override(rcl, t), RCL_RET_OK);
  };
  set(now);
  const auto group =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  std::atomic<int> ticks{0};
  auto timer = rclcpp::create_timer(node, clock, 50ms, [&] { ++ticks; }, group);
  ex_->add_callback_group(group, node->get_node_base_interface());
  for (int i = 0; i < 5; ++i) {
    now += 10'000'000;
    set(now);
  }
  ASSERT_TRUE(timer->is_ready());
  const Spinning spin{*ex_};
  EXPECT_TRUE(eventually([&] { return ticks.load() > 0; })) << "the due timer did not run";
}

TEST_F(Ros, MisuseIsRefusedUpFront)
{
  flux::Publisher pub(*node_, topic("misuse"), slots(kSlot, kSlots));
  try {
    flux::Publisher second(*node_, topic("misuse"), slots(kSlot, kSlots));
    FAIL() << "a second publisher was accepted";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::PublisherExists);
  }
  EXPECT_THROW(
    flux::Subscription(*node_, topic("misuse"), flux::QoS(2).transient_local(3), {}, {}),
    flux::Error);
  flux::Subscription pull(*node_, topic("misuse"), flux::QoS{}, {}, {});
  EXPECT_THROW(ex_->add(pull), flux::Error);
}

TEST_F(Ros, ASecondThreadInOneSubscriptionIsRefused)
{
  flux::Subscription sub(*node_, topic("two"), flux::QoS{}, {}, {});
  // With no publisher, take_blocking stays inside the subscription until its timeout.
  std::thread parked(
    [&] { EXPECT_FALSE(sub.take_blocking(std::chrono::nanoseconds(300'000'000))); });
  std::this_thread::sleep_for(100ms);
  EXPECT_THROW((void)sub.take(), std::logic_error);
  parked.join();
  EXPECT_FALSE(sub.take());
}

TEST_F(Ros, ASubscriptionAnExecutorServesRefusesTake)
{
  flux::Publisher pub(*node_, topic("served"), slots(kSlot, kSlots));
  std::atomic<int> got{0};
  flux::Subscription sub(*node_, topic("served"), 4, [&](const auto &) { ++got; }, {});
  ex_->add(sub);
  {
    const Spinning spin{*ex_};
    ASSERT_EQ(pub.publish("a", 1), flux::Published::Ok);
    ASSERT_TRUE(eventually([&] { return got == 1; }));
  }
  EXPECT_THROW((void)sub.take(), std::logic_error);
  EXPECT_THROW((void)sub.take_blocking(std::chrono::nanoseconds(0)), std::logic_error);
}

// Another executor hooks a node this one let go; dropping this one must leave those hooks alone.
TEST_F(Ros, ANodeMovedToAnotherExecutorKeepsItsHooks)
{
  std::atomic<int> got{0};
  auto sub = node_->create_subscription<std_msgs::msg::String>(
    topic("moved"), 10, [&](const std_msgs::msg::String &) { ++got; });
  auto pub = node_->create_publisher<std_msgs::msg::String>(topic("moved"), 10);
  ex_->add_node(node_);
  {
    const Spinning spin{*ex_};
    pub->publish(std_msgs::msg::String());
    ASSERT_TRUE(eventually([&] { return got == 1; }));
  }
  ex_->remove_node(node_);

  rclcpp::experimental::executors::EventsExecutor other;
  other.add_node(node_);
  std::thread t([&] { other.spin(); });
  pub->publish(std_msgs::msg::String());
  EXPECT_TRUE(eventually([&] { return got == 2; }));
  ex_.reset();
  pub->publish(std_msgs::msg::String());
  EXPECT_TRUE(eventually([&] { return got == 3; }));
  other.cancel();
  t.join();
}

TEST_F(Ros, AFrameGivesItsHeaderStamp)
{
  using Stamped = flux_test::flux_msg::Stamped;
  flux::Publisher pub(*node_, topic("stamp"), slots(kSlot, kSlots), Stamped::kFingerprint);
  flux::Subscription sub(*node_, topic("stamp"), 4, nullptr, {}, Stamped::kFingerprint);
  for (const std::int32_t sec : {7, -1}) {
    auto b = Stamped::build__(pub);
    b.set__header__stamp(sec, 8);
    ASSERT_EQ(b.commit__(), flux::Published::Ok);
  }
  const flux::Frame f = sub.take();
  EXPECT_EQ(f.stamp_ns(), std::optional<std::uint64_t>(7'000'000'008U));
  EXPECT_EQ(flux::stamp_of<Stamped>(f), f.stamp_ns());
  EXPECT_EQ(sub.take().stamp_ns(), std::nullopt) << "a negative stamp";
  flux::Publisher bare(*node_, topic("nostamp"), slots(kSlot, kSlots));
  flux::Subscription untyped(*node_, topic("nostamp"), 4, nullptr, {});
  ASSERT_EQ(bare.publish("x", 1), flux::Published::Ok);
  EXPECT_EQ(untyped.take().stamp_ns(), std::nullopt) << "a type without a header";
  EXPECT_EQ(flux::Frame().stamp_ns(), std::nullopt);
}

// Each hook call, with its frames as text ("-" for an empty one), and the callbacks it ran.
struct Hooked
{
  std::mutex m;
  std::vector<std::vector<std::string>> calls;
  std::vector<std::string> order;
  std::vector<std::size_t> latest;
  std::thread::id thread;

  auto hook() -> flux::CallbackHook
  {
    return [this](
             const flux::Frame * frames, std::size_t count, std::size_t last,
             const std::function<void()> & run) {
      std::vector<std::string> call;
      call.reserve(count);
      for (std::size_t i = 0; i < count; ++i) {
        call.push_back(frames[i] ? text(frames[i]) : "-");
      }
      {
        const std::lock_guard<std::mutex> l(m);
        calls.push_back(call);
        latest.push_back(last);
        order.emplace_back("hook");
        thread = std::this_thread::get_id();
      }
      run();
    };
  }
  void ran(const std::string & what)
  {
    const std::lock_guard<std::mutex> l(m);
    order.push_back(what);
  }
  auto get() -> std::vector<std::vector<std::string>>
  {
    const std::lock_guard<std::mutex> l(m);
    return calls;
  }
};

TEST_F(Ros, ACallbackHookRunsEachSubscriptionCallbackWithItsFrame)
{
  flux::Publisher pub(*node_, topic("hook_sub"), slots(kSlot, kSlots));
  Hooked hooked;
  std::atomic<std::thread::id> cb_thread{};
  std::atomic<int> ran{0};
  flux::Subscription sub(
    *node_, topic("hook_sub"), 4,
    [&](const flux::Frame & f) {
      hooked.ran(text(f));
      cb_thread = std::this_thread::get_id();
      ++ran;
    },
    {});
  ex_->add(sub);
  ex_->on_callback(hooked.hook());
  const Spinning spin{*ex_};
  ASSERT_EQ(pub.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(pub.publish("b", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return ran == 2; }));
  EXPECT_EQ(hooked.get(), (Pairs{{"a"}, {"b"}}));
  const std::lock_guard<std::mutex> l(hooked.m);
  EXPECT_EQ(hooked.order, (std::vector<std::string>{"hook", "a", "hook", "b"}));
  EXPECT_EQ(hooked.latest, (std::vector<std::size_t>{0, 0}));
  EXPECT_EQ(hooked.thread, cb_thread.load());
}

TEST_F(Ros, ACallbackHookIsGivenAJoinsFramesInItsOrder)
{
  flux::Publisher pa(*node_, topic("hook_join_a"), slots(kSlot, kSlots));
  flux::Publisher pb(*node_, topic("hook_join_b"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("hook_join_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("hook_join_b"), 4, nullptr, {});
  Runs runs;
  flux::Join join({a, b}, runs.callback());
  ex_->add(join);
  Hooked hooked;
  ex_->on_callback(hooked.hook());
  const Spinning spin{*ex_};
  ASSERT_EQ(pb.publish("b1", 2), flux::Published::Ok);
  ASSERT_EQ(pa.publish("a1", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 1; }));
  EXPECT_EQ(hooked.get(), (Pairs{{"a1", "b1"}}));
  EXPECT_EQ(runs.get(), (Pairs{{"a1", "b1"}}));
}

TEST_F(Ros, ACallbackHookIsGivenAJoinsLatestInputAfterTheOthers)
{
  flux::Publisher pa(*node_, topic("hook_latest_a"), slots(kSlot, kSlots));
  flux::Publisher pp(*node_, topic("hook_latest_p"), slots(kSlot, kSlots));
  flux::Subscription a(*node_, topic("hook_latest_a"), 4, nullptr, {});
  flux::Subscription pose(*node_, topic("hook_latest_p"), 4, nullptr, {});
  Runs runs;
  flux::JoinOptions o;
  o.latest = {pose};
  flux::Join join({a}, runs.callback(), o);
  ex_->add(join);
  Hooked hooked;
  ex_->on_callback(hooked.hook());
  const Spinning spin{*ex_};
  ASSERT_EQ(pp.publish("p1", 2), flux::Published::Ok);
  ASSERT_EQ(pa.publish("a1", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 1; }));
  ASSERT_EQ(pa.publish("a2", 2), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return runs.count() == 2; }));
  EXPECT_EQ(hooked.get(), (Pairs{{"a1", "p1"}, {"a2", "p1"}}));
  const std::lock_guard<std::mutex> l(hooked.m);
  EXPECT_EQ(hooked.latest, (std::vector<std::size_t>{1, 1}));
}

TEST_F(Ros, AHookThatDoesNotRunSkipsTheCallbackAndReleasesTheFrames)
{
  flux::Publisher pub(*node_, topic("hook_skip"), slots(kSlot, kSlots));
  std::atomic<int> ran{0};
  std::atomic<int> hooked{0};
  // One frame at a time: a frame the hook left held would stop every later one.
  flux::Subscription sub(
    *node_, topic("hook_skip"), flux::QoS(4).max_borrow(1), [&](const flux::Frame &) { ++ran; },
    {});
  ex_->add(sub);
  ex_->on_callback(
    [&](const flux::Frame *, std::size_t, std::size_t, const std::function<void()> &) {
      ++hooked;
    });
  const Spinning spin{*ex_};
  for (int i = 1; i <= 3; ++i) {
    ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
    ASSERT_TRUE(eventually([&] { return hooked == i; }));
  }
  EXPECT_EQ(ran, 0);
}

TEST_F(Ros, AnExceptionFromTheHookOrFromRunLeavesTheSpin)
{
  flux::Publisher pub(*node_, topic("hook_throw"), slots(kSlot, kSlots));
  std::atomic<int> ran{0};
  bool throw_in_callback = false;
  flux::Subscription sub(
    *node_, topic("hook_throw"), 4,
    [&](const flux::Frame &) {
      ++ran;
      if (throw_in_callback) {
        throw std::logic_error("callback");
      }
    },
    {});
  bool throw_in_hook = true;
  ex_->add(sub);
  ex_->on_callback(
    [&](const flux::Frame *, std::size_t, std::size_t, const std::function<void()> & run) {
      if (throw_in_hook) {
        throw std::runtime_error("hook");
      }
      run();
    });
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::runtime_error);
  EXPECT_EQ(ran, 0);
  throw_in_hook = false;
  throw_in_callback = true;
  ASSERT_EQ(pub.publish("y", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::logic_error);
  EXPECT_EQ(ran, 1);
}

TEST_F(Ros, ARunCalledTwiceThrowsAndTheCallbackRunsOnce)
{
  flux::Publisher pub(*node_, topic("hook_twice"), slots(kSlot, kSlots));
  std::atomic<int> ran{0};
  flux::Subscription sub(*node_, topic("hook_twice"), 4, [&](const flux::Frame &) { ++ran; }, {});
  ex_->add(sub);
  ex_->on_callback(
    [](const flux::Frame *, std::size_t, std::size_t, const std::function<void()> & run) {
      run();
      run();
    });
  ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::logic_error);
  EXPECT_EQ(ran, 1);
}

// A copy of run() outlives the hook's call: calling it then throws, as a second call does.
TEST_F(Ros, ARunKeptPastItsHookThrows)
{
  flux::Publisher pub(*node_, topic("hook_kept"), slots(kSlot, kSlots));
  std::atomic<int> ran{0};
  flux::Subscription sub(*node_, topic("hook_kept"), 4, [&](const flux::Frame &) { ++ran; }, {});
  ex_->add(sub);
  std::function<void()> kept;
  std::atomic<bool> hooked{false};
  ex_->on_callback(
    [&](const flux::Frame *, std::size_t, std::size_t, const std::function<void()> & run) {
      kept = run;
      hooked = true;
    });
  {
    const Spinning spin{*ex_};
    ASSERT_EQ(pub.publish("x", 1), flux::Published::Ok);
    ASSERT_TRUE(eventually([&] { return hooked.load(); }));
  }
  EXPECT_THROW(kept(), std::logic_error);
  std::thread([&] { EXPECT_THROW(kept(), std::logic_error); }).join();
  EXPECT_EQ(ran, 0);
}

// The hook runs inside the callback's commit scope: what the callback held is published once the
// hook returns, and dropped when the hook throws after run().
TEST_F(Ros, ACallbackHookRunsInsideTheCommitScope)
{
  flux::Publisher in(*node_, topic("hook_held_in"), slots(kSlot, kSlots));
  flux::Publisher out(*node_, topic("hook_held_out"), held_options());
  flux::Subscription seen(*node_, topic("hook_held_out"), 8, nullptr, {});
  flux::Subscription stage(
    *node_, topic("hook_held_in"), 4,
    [&](const flux::Frame & f) { ASSERT_EQ(out.publish(f.data(), 1), flux::Published::Ok); }, {});
  std::atomic<bool> visible_in_hook{true};
  std::atomic<bool> throw_after_run{false};
  std::atomic<int> hooked{0};
  ex_->add(stage);
  ex_->on_callback(
    [&](const flux::Frame *, std::size_t, std::size_t, const std::function<void()> & run) {
      run();
      visible_in_hook = static_cast<bool>(seen.take());
      ++hooked;
      if (throw_after_run) {
        throw std::runtime_error("hook");
      }
    });
  ASSERT_EQ(in.publish("a", 1), flux::Published::Ok);
  {
    const Spinning spin{*ex_};
    ASSERT_TRUE(eventually([&] { return hooked == 1; }));
  }
  EXPECT_FALSE(visible_in_hook);
  EXPECT_EQ(take_all(seen), std::vector<std::string>{"a"});
  throw_after_run = true;
  ASSERT_EQ(in.publish("b", 1), flux::Published::Ok);
  EXPECT_THROW(ex_->spin(), std::runtime_error);
  EXPECT_EQ(take_all(seen), std::vector<std::string>{});
}

TEST_F(JoinByKey, ACallbackHookIsGivenAnEmptyFrameForAMissingInput)
{
  join("jkhook", 30ms);
  Hooked hooked;
  ex_->on_callback(hooked.hook());
  const Spinning spin{*ex_};
  send(pa_, "1");
  ASSERT_TRUE(ran(1));
  EXPECT_EQ(hooked.get(), (Pairs{{"1", "-"}}));
}

TEST_F(Ros, OnCallbackIsRefusedTwiceEmptyAndWhileSpinning)
{
  EXPECT_THROW(ex_->on_callback({}), flux::Error);
  const flux::CallbackHook run = [](const flux::Frame *, std::size_t, std::size_t, const auto & r) {
    r();
  };
  ex_->on_callback(run);
  EXPECT_THROW(ex_->on_callback(run), flux::Error);
  flux::Executor other;
  std::thread t([&] { other.spin(); });
  ASSERT_TRUE(eventually([&] { return other.is_spinning(); }));
  EXPECT_THROW(other.on_callback(run), std::logic_error);
  other.cancel();
  t.join();
}

// A generated bridge names its adapter for its ROS type; a type without one has no `type`.
template <class T, class = void>
struct HasAdapter : std::false_type
{
};
template <class T>
struct HasAdapter<T, std::void_t<typename flux::RosAdapter<T>::type>> : std::true_type
{
};
static_assert(
  std::is_same_v<flux::RosAdapter<sensor_msgs::msg::Image>::type, sensor_msgs::flux_msg::Image>);
static_assert(!HasAdapter<std_msgs::msg::String>::value);

}  // namespace
