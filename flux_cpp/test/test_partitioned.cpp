#include "flux/partitioned_executor.hpp"
#include "flux/publisher.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <std_msgs/msg/string.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace std::chrono_literals;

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
  return "/p" + std::to_string(getpid()) + "_" + name;
}

auto threads() -> std::size_t
{
  const std::filesystem::directory_iterator tasks("/proc/self/task");
  return static_cast<std::size_t>(std::distance(begin(tasks), end(tasks)));
}

template <class P>
auto eventually(P done, std::chrono::milliseconds limit = 3000ms) -> bool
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

class Partitioned : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  // rmw_zenoh aborts a process that exits with its context still up.
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("flux_part_test");
    a_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    b_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  }

  auto pub(const char * name) -> flux::Publisher
  {
    return flux::Publisher(*node_, topic(name), slots(kSlot, kSlots));
  }

  // Spins on a thread until the test body returns, then rethrows nothing: failures are asserted.
  class Spinning
  {
  public:
    explicit Spinning(flux::PartitionedExecutor & ex)
    : ex_(ex), t_([this] {
        try {
          ex_.spin();
        } catch (const std::exception & e) {
          error_ = e.what();
        }
      })
    {
    }
    Spinning(const Spinning &) = delete;
    auto operator=(const Spinning &) -> Spinning & = delete;
    Spinning(Spinning &&) = delete;
    auto operator=(Spinning &&) -> Spinning & = delete;
    ~Spinning() { stop(); }
    auto stop() -> std::string
    {
      if (t_.joinable()) {
        ex_.cancel();
        t_.join();
      }
      return error_;
    }

  private:
    flux::PartitionedExecutor & ex_;
    std::string error_;
    std::thread t_;
  };

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::CallbackGroup::SharedPtr a_;
  rclcpp::CallbackGroup::SharedPtr b_;
};

TEST_F(Partitioned, ABlockedGroupDoesNotStallAnother)
{
  auto pa = pub("blocka");
  auto pb = pub("blockb");
  std::atomic<bool> release{false};
  std::atomic<int> a_in{0};
  std::atomic<int> b_got{0};
  flux::Subscription sa(
    *node_, topic("blocka"), 4,
    [&](const flux::Frame &) {
      ++a_in;
      while (!release) {
        std::this_thread::sleep_for(1ms);
      }
    },
    {});
  flux::Subscription sb(*node_, topic("blockb"), 4, [&](const flux::Frame &) { ++b_got; }, {});
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add(sb, b_);
  ex.add_node(node_);
  Spinning spin(ex);
  ASSERT_EQ(pa.publish("x", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return a_in == 1; }));
  ASSERT_EQ(pb.publish("y", 1), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return b_got == 1; }));
  release = true;
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AGroupRunsItsFluxAndRosCallbacksOnItsOwnThread)
{
  auto pa = pub("threads");
  std::atomic<std::thread::id> flux_thread{};
  std::atomic<std::thread::id> ros_thread{};
  std::atomic<std::thread::id> default_thread{};
  flux::Subscription sa(
    *node_, topic("threads"), 4,
    [&](const flux::Frame &) { flux_thread = std::this_thread::get_id(); }, {});
  rclcpp::SubscriptionOptions in_a;
  in_a.callback_group = a_;
  auto ros_a = node_->create_subscription<std_msgs::msg::String>(
    topic("ros_a"), 10,
    [&](const std_msgs::msg::String &) { ros_thread = std::this_thread::get_id(); }, in_a);
  // The node's default group is served too, on a thread of its own.
  auto timer = node_->create_wall_timer(5ms, [&] { default_thread = std::this_thread::get_id(); });
  auto ros_pub = node_->create_publisher<std_msgs::msg::String>(topic("ros_a"), 10);
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add_node(node_);
  Spinning spin(ex);
  const std::thread::id none{};
  EXPECT_TRUE(eventually([&] {
    (void)pa.publish("x", 1);
    ros_pub->publish(std_msgs::msg::String());
    return flux_thread.load() != none && ros_thread.load() != none && default_thread.load() != none;
  }));
  EXPECT_EQ(flux_thread.load(), ros_thread.load());
  EXPECT_NE(flux_thread.load(), default_thread.load());
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, ALifecycleNodeCarriesFrames)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("flux_part_lifecycle");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  flux::Publisher p(*node, topic("lifecycle"), slots(kSlot, kSlots));
  std::atomic<int> got{0};
  flux::Subscription s(*node, topic("lifecycle"), 4, [&](const flux::Frame &) { ++got; }, {});
  flux::PartitionedExecutor ex;
  ex.add(s, group);
  ex.add_node(node);
  Spinning spin(ex);
  ASSERT_EQ(p.publish("x", 1), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return got == 1; }));
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AGroupCreatedWhileSpinningIsServed)
{
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  Spinning spin(ex);
  std::this_thread::sleep_for(50ms);
  auto late = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
  std::atomic<int> ticks{0};
  auto timer = node_->create_wall_timer(5ms, [&] { ++ticks; }, late);
  EXPECT_TRUE(eventually([&] { return ticks > 0; }));
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AThreadStartHookRunsOnTheGroupsThread)
{
  auto pa = pub("hook");
  std::atomic<std::thread::id> hook_thread{};
  std::atomic<std::thread::id> cb_thread{};
  flux::Subscription sa(
    *node_, topic("hook"), 4, [&](const flux::Frame &) { cb_thread = std::this_thread::get_id(); },
    {});
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add_node(node_);
  ex.on_thread_start(a_, [&] { hook_thread = std::this_thread::get_id(); });
  EXPECT_THROW(ex.on_thread_start(a_, [] {}), flux::Error);
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] {
    (void)pa.publish("x", 1);
    return cb_thread.load() != std::thread::id{};
  }));
  EXPECT_EQ(hook_thread.load(), cb_thread.load());
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, TheThreadOfADroppedGroupEnds)
{
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  Spinning spin(ex);
  std::this_thread::sleep_for(200ms);
  const std::size_t before = threads();
  std::atomic<int> ticks{0};
  for (int i = 0; i < 5; ++i) {
    ticks = 0;
    auto g = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
    auto timer = node_->create_wall_timer(1ms, [&] { ++ticks; }, g);
    ASSERT_TRUE(eventually([&] { return ticks > 0; }));
  }
  EXPECT_TRUE(eventually([&] { return threads() <= before; }));
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AThreadStartHookKeepsItsGroup)
{
  std::atomic<int> ran{0};
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  {
    auto g = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
    ex.on_thread_start(g, [&] { ++ran; });
  }
  Spinning spin(ex);
  EXPECT_TRUE(eventually([&] { return ran == 1; }));
  EXPECT_EQ(spin.stop(), "");
}

// A signal handler calling cancel() can interrupt spin() while it holds its lock, as here.
TEST_F(Partitioned, CancelTakesNoLockSpinMayHold)
{
  flux::PartitionedExecutor ex;
  struct CancelsWhileAdded
  {
    flux::PartitionedExecutor * ex;
    auto getSubscriber() -> rclcpp::SubscriptionBase::SharedPtr
    {
      ex->cancel();
      return nullptr;
    }
  };
  CancelsWhileAdded a{&ex};
  CancelsWhileAdded b{&ex};
  ex.add_sync_group(a, b);
}

TEST_F(Partitioned, AnErrorOnOneThreadStopsAllAndReachesSpin)
{
  auto pa = pub("throw");
  flux::Subscription sa(
    *node_, topic("throw"), 4, [](const flux::Frame &) { throw std::logic_error("in group a"); },
    {});
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add_node(node_);
  ASSERT_EQ(pa.publish("x", 1), flux::Published::Ok);
  EXPECT_THROW(ex.spin(), std::logic_error);
  ex.cancel();
  ex.spin();
}

TEST_F(Partitioned, ASubscriptionInAGroupIsServedOnThatGroupsThread)
{
  auto pa = pub("member");
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<std::thread::id> hook_thread{};
  std::atomic<std::thread::id> cb_thread{};
  flux::Subscription sa(
    *node_, topic("member"), 4,
    [&](const flux::Frame &) { cb_thread = std::this_thread::get_id(); }, {});
  sa.add_to_callback_group(*node_, group);
  EXPECT_THROW(sa.add_to_callback_group(*node_, group), std::logic_error);
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.on_thread_start(group, [&] { hook_thread = std::this_thread::get_id(); });
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] {
    (void)pa.publish("x", 1);
    return cb_thread.load() != std::thread::id{};
  }));
  EXPECT_EQ(hook_thread.load(), cb_thread.load());
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AJoinAddedToAGroupRunsOnItsThread)
{
  auto pa = pub("join_a");
  auto pb = pub("join_b");
  flux::Subscription a(*node_, topic("join_a"), 4, nullptr, {});
  flux::Subscription b(*node_, topic("join_b"), 4, nullptr, {});
  std::atomic<int> runs{0};
  flux::Join join({&a, &b}, [&](std::vector<flux::Frame> & frames) {
    if (frames.size() == 2 && frames[0] && frames[1]) {
      ++runs;
    }
  });
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.add(join, a_);
  Spinning spin(ex);
  ASSERT_EQ(pa.publish("a", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("b", 1), flux::Published::Ok);
  EXPECT_TRUE(eventually([&] { return runs == 1; }));
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AHookForEveryThreadGetsItsNodeAndGroup)
{
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<int> ticks{0};
  auto timer = node_->create_wall_timer(5ms, [&] { ++ticks; }, group);
  std::mutex m;
  std::set<const rclcpp::CallbackGroup *> hooked;
  std::thread::id group_thread{};
  std::thread::id specific_after{};
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.on_thread_start([&](const auto & node, const auto & g) {
    // Walking the node's groups here must not deadlock against the walk that spawned this thread.
    node->for_each_callback_group([](const auto &) {});
    const std::lock_guard<std::mutex> lk(m);
    EXPECT_EQ(node, node_->get_node_base_interface());
    hooked.insert(g.get());
    if (g == group) {
      group_thread = std::this_thread::get_id();
    }
  });
  ex.on_thread_start(group, [&] {
    const std::lock_guard<std::mutex> lk(m);
    if (hooked.count(group.get()) != 0) {
      specific_after = std::this_thread::get_id();
    }
  });
  EXPECT_THROW(ex.on_thread_start([](const auto &, const auto &) {}), flux::Error);
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] { return ticks > 0; }));
  // Each group's thread starts on its own: the default group's may reach its hook after the timer
  // has run on the other.
  const auto * default_group = node_->get_node_base_interface()->get_default_callback_group().get();
  ASSERT_TRUE(eventually([&] {
    const std::lock_guard<std::mutex> lk(m);
    return hooked.count(default_group) != 0;
  }));
  const std::lock_guard<std::mutex> lk(m);
  EXPECT_EQ(hooked.count(group.get()), 1u);
  EXPECT_EQ(hooked.count(default_group), 1u);
  EXPECT_EQ(specific_after, group_thread);
}

TEST_F(Partitioned, ANodeAddedWhileSpinningHasItsThreadsOnReturn)
{
  flux::PartitionedExecutor ex;
  Spinning spin(ex);
  auto other = std::make_shared<rclcpp::Node>("flux_part_added");
  auto g = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::this_thread::sleep_for(50ms);
  const std::size_t before = threads();
  ex.add_node(other);
  EXPECT_EQ(threads(), before + 2);

  auto refused = std::make_shared<rclcpp::Node>("flux_part_refused");
  auto r = refused->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  EXPECT_THROW(ex.add_node(refused), flux::Error);
  EXPECT_EQ(threads(), before + 2);
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, RemoveNodeEndsItsThreadsBeforeItReturns)
{
  auto other = std::make_shared<rclcpp::Node>("flux_part_removed");
  auto g = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<int> ticks{0};
  std::atomic<bool> exited{false};
  struct OnExit
  {
    std::atomic<bool> * flag = nullptr;
    OnExit() = default;
    OnExit(const OnExit &) = delete;
    auto operator=(const OnExit &) -> OnExit & = delete;
    OnExit(OnExit &&) = delete;
    auto operator=(OnExit &&) -> OnExit & = delete;
    ~OnExit()
    {
      if (flag != nullptr) {
        *flag = true;
      }
    }
  };
  auto timer = other->create_wall_timer(
    1ms,
    [&] {
      thread_local OnExit mark;
      mark.flag = &exited;
      ++ticks;
    },
    g);
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.add_node(other);
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] { return ticks > 0; }));
  const std::size_t before = threads();
  ex.remove_node(other);
  EXPECT_TRUE(exited) << "the group's thread was still running when remove_node returned";
  // The kernel lists a joined thread in /proc/self/task until it has finished exiting, a moment
  // after the join returns (seen under load, 2026-12-19).
  EXPECT_TRUE(eventually([&] { return threads() == before - 2; }));
  const int after = ticks;
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(ticks, after);
  ex.add_node(other);
  EXPECT_TRUE(eventually([&] { return ticks > after; }));
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AGroupAnotherExecutorServesIsLeftToIt)
{
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<std::thread::id> tick_thread{};
  auto timer =
    node_->create_wall_timer(5ms, [&] { tick_thread = std::this_thread::get_id(); }, group);
  rclcpp::executors::SingleThreadedExecutor own;
  own.add_callback_group(group, node_->get_node_base_interface());
  std::thread own_thread([&] { own.spin(); });
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] { return tick_thread.load() != std::thread::id{}; }));
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(spin.stop(), "");
  EXPECT_EQ(tick_thread.load(), own_thread.get_id());
  own.cancel();
  own_thread.join();
}

TEST_F(Partitioned, ACallbackHookRunsOnlyTheCallbacksOfItsGroup)
{
  auto pa = pub("cbhook_a");
  auto pb = pub("cbhook_b");
  std::atomic<int> a_got{0};
  std::atomic<int> b_got{0};
  std::atomic<std::thread::id> a_thread{};
  flux::Subscription sa(
    *node_, topic("cbhook_a"), 4,
    [&](const flux::Frame &) {
      a_thread = std::this_thread::get_id();
      ++a_got;
    },
    {});
  flux::Subscription sb(*node_, topic("cbhook_b"), 4, [&](const flux::Frame &) { ++b_got; }, {});
  std::atomic<int> hooked{0};
  std::atomic<std::thread::id> hook_thread{};
  const flux::CallbackHook hook =
    [&](const flux::Frame *, std::size_t count, std::size_t, const auto & run) {
      EXPECT_EQ(count, 1U);
      hook_thread = std::this_thread::get_id();
      ++hooked;
      run();
    };
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add(sb, b_);
  ex.add_node(node_);
  ex.on_callback(a_, hook);
  EXPECT_THROW(ex.on_callback(a_, hook), flux::Error);
  EXPECT_THROW(ex.on_callback(nullptr, hook), flux::Error);
  EXPECT_THROW(ex.on_callback(b_, {}), flux::Error);
  Spinning spin(ex);
  ASSERT_EQ(pa.publish("x", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("y", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return a_got == 1 && b_got == 1; }));
  EXPECT_THROW(ex.on_callback(b_, hook), std::logic_error);
  EXPECT_EQ(hooked, 1);
  EXPECT_EQ(hook_thread.load(), a_thread.load());
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, ACallbackHookForAGroupNoThreadServesIsRefused)
{
  auto other = std::make_shared<rclcpp::Node>("flux_part_other");
  auto stray = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.on_callback(
    stray, [](const flux::Frame *, std::size_t, std::size_t, const auto & run) { run(); });
  EXPECT_THROW(ex.spin(), flux::Error);
}

// Asked for each group without a hook of its own, on that group's thread; its hook then runs the
// group's callbacks.
TEST_F(Partitioned, AHookForEveryGroupIsAskedOnItsThread)
{
  auto pa = pub("cbmake_a");
  auto pb = pub("cbmake_b");
  std::atomic<int> got{0};
  flux::Subscription sa(*node_, topic("cbmake_a"), 4, [&](const flux::Frame &) { ++got; }, {});
  flux::Subscription sb(*node_, topic("cbmake_b"), 4, [&](const flux::Frame &) { ++got; }, {});
  std::mutex m;
  std::set<const rclcpp::CallbackGroup *> asked;
  std::atomic<int> by_made{0};
  std::atomic<int> by_own{0};
  flux::PartitionedExecutor ex;
  ex.add(sa, a_);
  ex.add(sb, b_);
  ex.add_node(node_);
  ex.on_callback(b_, [&](const flux::Frame *, std::size_t, std::size_t, const auto & run) {
    ++by_own;
    run();
  });
  ex.on_callback([&](const auto & node, const auto & group) -> flux::CallbackHook {
    EXPECT_EQ(node, node_->get_node_base_interface());
    const std::lock_guard<std::mutex> lk(m);
    asked.insert(group.get());
    if (group != a_) {
      return {};
    }
    return [&](const flux::Frame *, std::size_t, std::size_t, const auto & run) {
      ++by_made;
      run();
    };
  });
  EXPECT_THROW(
    ex.on_callback([](const auto &, const auto &) { return flux::CallbackHook(); }), flux::Error);
  Spinning spin(ex);
  ASSERT_EQ(pa.publish("x", 1), flux::Published::Ok);
  ASSERT_EQ(pb.publish("y", 1), flux::Published::Ok);
  ASSERT_TRUE(eventually([&] { return got == 2; }));
  EXPECT_EQ(by_made, 1);
  EXPECT_EQ(by_own, 1);
  EXPECT_EQ(spin.stop(), "");
  const std::lock_guard<std::mutex> lk(m);
  EXPECT_EQ(asked.count(a_.get()), 1U);
  EXPECT_EQ(asked.count(b_.get()), 0U);
}

TEST_F(Partitioned, MisuseIsRefused)
{
  flux::Subscription pull(*node_, topic("misuse"), flux::QoS{}, {}, {});
  flux::PartitionedExecutor ex;
  EXPECT_THROW(ex.add(pull, a_), flux::Error);

  flux::Subscription sa(*node_, topic("misuse"), 4, [](const flux::Frame &) {}, {});
  ex.add(sa, a_);
  EXPECT_THROW(ex.add(sa, b_), flux::Error);
  EXPECT_THROW(ex.spin(), flux::Error);  // a_ belongs to no added node

  flux::PartitionedExecutor reentrant;
  auto r = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant, true);
  reentrant.add_node(node_);
  EXPECT_THROW(reentrant.spin(), flux::Error);
}

}  // namespace
