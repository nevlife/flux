#include "flux/partitioned_executor.hpp"
#include "flux/publisher.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <std_msgs/msg/string.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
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

// {tid: name} of this process's threads. The RMW starts and ends threads of its own, so a test
// counts flux's by name, and prints this on failure.
auto task_names() -> std::map<std::string, std::string>
{
  std::map<std::string, std::string> found;
  for (const auto & task : std::filesystem::directory_iterator("/proc/self/task")) {
    std::ifstream comm(task.path() / "comm");
    std::string name;
    std::getline(comm, name);
    found[task.path().filename().string()] = name;
  }
  return found;
}

auto listing(const std::map<std::string, std::string> & tasks) -> std::string
{
  std::string out;
  for (const auto & [tid, name] : tasks) {
    out += ' ' + tid + ':' + name;
  }
  return out;
}

// Each return from a blocking wait is one voluntary context switch of the waiting thread.
auto wakeups(const std::string & tid) -> long
{
  std::ifstream f("/proc/self/task/" + tid + "/status");
  const std::string key = "voluntary_ctxt_switches:";
  for (std::string line; std::getline(f, line);) {
    if (line.rfind(key, 0) == 0) {
      return std::stol(line.substr(key.size()));
    }
  }
  return -1;
}

// The threads of this process whose name starts with `prefix`.
auto tasks_named(const std::string & prefix) -> std::vector<std::string>
{
  std::vector<std::string> found;
  for (const auto & task : std::filesystem::directory_iterator("/proc/self/task")) {
    std::ifstream comm(task.path() / "comm");
    std::string name;
    std::getline(comm, name);
    if (name.rfind(prefix, 0) == 0) {
      found.push_back(task.path().filename().string());
    }
  }
  return found;
}

// The name a thread this one starts has until it names itself.
auto own_name() -> std::string
{
  std::ifstream comm("/proc/thread-self/comm");
  std::string name;
  std::getline(comm, name);
  return name;
}

// The tids of the threads that were not in `before`.
auto new_tasks(const std::map<std::string, std::string> & before) -> std::vector<std::string>
{
  std::vector<std::string> made;
  for (const auto & [tid, name] : task_names()) {
    if (before.count(tid) == 0) {
      made.push_back(tid);
    }
  }
  return made;
}

// How many of `tids` are still there and have a name starting with `prefix`.
auto named_among(const std::vector<std::string> & tids, const std::string & prefix) -> std::size_t
{
  std::size_t n = 0;
  for (const auto & tid : tids) {
    std::ifstream comm("/proc/self/task/" + tid + "/comm");
    std::string name;
    n += std::getline(comm, name) && name.rfind(prefix, 0) == 0;
  }
  return n;
}

// As a thread_local, sets `flag` once its thread has ended.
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
        tid_ = gettid();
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
    [[nodiscard]] auto tid() const -> std::string
    {
      const auto end = std::chrono::steady_clock::now() + 3s;
      while (tid_ == 0) {
        if (std::chrono::steady_clock::now() > end) {
          throw std::runtime_error("the spinning thread had not started after 3 s");
        }
        std::this_thread::yield();
      }
      return std::to_string(tid_);
    }

  private:
    flux::PartitionedExecutor & ex_;
    std::string error_;
    std::atomic<pid_t> tid_{0};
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

// A group's thread wakes for its own work alone. The thread that spins still looks for groups
// their owners dropped once per tick: nothing tells of that.
TEST_F(Partitioned, IdleGroupThreadsSleepUntilThereIsWork)
{
  on_a_quiet_domain([&] {
    std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs;
    std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
    subs.reserve(3);
    groups.reserve(3);
    for (int i = 0; i < 3; ++i) {
      groups.push_back(
        node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true));
      rclcpp::SubscriptionOptions o;
      o.callback_group = groups.back();
      subs.push_back(node_->create_subscription<std_msgs::msg::String>(
        topic("idle") + std::to_string(i), 10, [](const std_msgs::msg::String &) {}, o));
    }
    flux::PartitionedExecutor ex;
    ex.add_node(node_);
    Spinning spin(ex);
    if (!eventually([&] { return tasks_named("flux-g").size() == 4; })) {
      return false;
    }
    // The group threads, then the spinning thread.
    auto watched = tasks_named("flux-g");
    watched.push_back(spin.tid());
    // A thread's waits for a lock and, on PREEMPT_RT, for a contended kernel spinlock count too,
    // and load adds those to a window now and then: a bound is asked of the best window, per
    // second it took.
    const double poll_s = static_cast<double>(flux::detail::kPollNs) / 1e9;
    std::this_thread::sleep_for(300ms);
    std::vector<bool> quiet(watched.size(), false);
    for (int w = 0; w < 4; ++w) {
      const auto t0 = std::chrono::steady_clock::now();
      std::vector<long> before;
      before.reserve(watched.size());
      for (const auto & t : watched) {
        before.push_back(wakeups(t));
      }
      std::this_thread::sleep_for(500ms);
      std::vector<long> n;
      n.reserve(watched.size());
      for (std::size_t i = 0; i < watched.size(); ++i) {
        n.push_back(wakeups(watched[i]) - before[i]);
      }
      const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      std::cout << "idle PartitionedExecutor, wake-ups of the group threads and the spinning thread"
                << " in " << s << " s:";
      for (std::size_t i = 0; i < watched.size(); ++i) {
        std::cout << ' ' << n[i];
        const bool spinning = i + 1 == watched.size();
        const double most = spinning ? s / poll_s + 3 : 1;
        quiet[i] = quiet[i] || static_cast<double>(n[i]) <= most;
      }
      std::cout << '\n';
    }
    return std::all_of(quiet.begin(), quiet.end(), [](bool q) { return q; }) && spin.stop().empty();
  });
}

TEST_F(Partitioned, AnEntityAddedToAServedGroupWhileSpinningRunsAtOnce)
{
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  Spinning spin(ex);
  ASSERT_TRUE(eventually([&] { return tasks_named("flux-g").size() == 2; }));
  std::this_thread::sleep_for(150ms);
  std::atomic<bool> ran{false};
  const auto t0 = std::chrono::steady_clock::now();
  auto timer = node_->create_wall_timer(2ms, [&] { ran = true; }, group);
  // A group's idle thread has no periodic wake-up: without the one this makes, it never runs.
  ASSERT_TRUE(eventually([&] { return ran.load(); }));
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0);
  std::cout << "timer added to a served group while spinning: first run after " << ms.count()
            << " ms\n";
  EXPECT_EQ(spin.stop(), "");
}

// rclcpp's handler shuts the context down on SIGINT and SIGTERM; an idle spin ends with it.
TEST_F(Partitioned, ASignalEndsAnIdleSpin)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  for (const int sig : {SIGINT, SIGTERM}) {
    EXPECT_EXIT(
      {
        alarm(10);
        {
          flux::PartitionedExecutor ex;
          ex.add_node(node_);
          std::thread([sig] {
            std::this_thread::sleep_for(200ms);
            std::raise(sig);
          }).detach();
          const auto t0 = std::chrono::steady_clock::now();
          ex.spin();
          if (std::chrono::steady_clock::now() - t0 > 1s) {
            std::exit(1);
          }
        }
        a_.reset();
        b_.reset();
        node_.reset();
        rclcpp::shutdown();
        std::exit(0);
      },
      ::testing::ExitedWithCode(0), "")
      << strsignal(sig);
  }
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
  // The default group's thread, once it has named itself.
  ASSERT_TRUE(eventually([&] { return tasks_named("flux-g").size() == 1; }))
    << listing(task_names());
  const auto at_start = task_names();
  const auto before = tasks_named("flux-g");
  std::atomic<int> ticks{0};
  for (int i = 0; i < 5; ++i) {
    ticks = 0;
    auto g = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
    auto timer = node_->create_wall_timer(1ms, [&] { ++ticks; }, g);
    ASSERT_TRUE(eventually([&] { return ticks > 0; }));
  }
  EXPECT_TRUE(eventually([&] { return tasks_named("flux-g") == before; }))
    << "at the start:" << listing(at_start) << "\nnow:" << listing(task_names());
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
  flux::Join join({a, b}, [&](std::vector<flux::Frame> & frames) {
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
  ex.add_node(node_);
  Spinning spin(ex);
  // Serving once the first node's group has its thread: before, add_node() only notes the node.
  ASSERT_TRUE(eventually([&] { return tasks_named("flux-g").size() == 1; }))
    << listing(task_names());
  auto other = std::make_shared<rclcpp::Node>("flux_part_added");
  auto g = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto before = task_names();
  ex.add_node(other);
  // Started by the time add_node() returns, and named by themselves once they run.
  const auto made = new_tasks(before);
  EXPECT_TRUE(eventually([&] { return named_among(made, "flux-g") == 2; }))
    << "before:" << listing(before) << "\nnow:" << listing(task_names());

  auto refused = std::make_shared<rclcpp::Node>("flux_part_refused");
  auto r = refused->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  const auto before_refused = task_names();
  EXPECT_THROW(ex.add_node(refused), flux::Error);
  // A thread it started would name itself; one the RMW started meanwhile keeps a name of its own.
  const auto made_refused = new_tasks(before_refused);
  (void)eventually([&] { return named_among(made_refused, own_name()) == 0; }, 1000ms);
  EXPECT_EQ(named_among(made_refused, "flux-g"), 0u)
    << "before:" << listing(before_refused) << "\nnow:" << listing(task_names());
  EXPECT_EQ(spin.stop(), "");
}

TEST_F(Partitioned, AReentrantGroupMadeWhileSpinningFailsTheSpin)
{
  flux::PartitionedExecutor ex;
  std::atomic<bool> serving{false};
  ex.on_thread_start([&](const auto &, const auto &) { serving = true; });
  ex.add_node(node_);
  auto spin = std::async(std::launch::async, [&] { ex.spin(); });
  ASSERT_TRUE(eventually([&] { return serving.load(); })) << "the node's group was not served";
  auto r = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  const bool ended = spin.wait_for(3s) == std::future_status::ready;
  if (!ended) {
    ex.cancel();
  }
  std::string error;
  try {
    spin.get();
  } catch (const flux::Error & e) {
    error = e.what();
  }
  EXPECT_TRUE(ended) << "spin() ran on with a Reentrant group";
  EXPECT_NE(error.find("Reentrant"), std::string::npos) << error;
  EXPECT_NE(error.find("/flux_part_test"), std::string::npos) << error;
}

TEST_F(Partitioned, RemoveNodeEndsItsThreadsBeforeItReturns)
{
  auto other = std::make_shared<rclcpp::Node>("flux_part_removed");
  auto g = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<int> ticks{0};
  std::atomic<bool> exited{false};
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
  ASSERT_TRUE(eventually([&] { return ticks > 0 && tasks_named("flux-g").size() == 3; }))
    << listing(task_names());
  ex.remove_node(other);
  EXPECT_TRUE(exited) << "the group's thread was still running when remove_node returned";
  // The kernel lists a joined thread in /proc/self/task until it has finished exiting, a moment
  // after the join returns (seen under load, 2026-12-19).
  EXPECT_TRUE(eventually([&] { return tasks_named("flux-g").size() == 1; }))
    << listing(task_names());
  const int after = ticks;
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(ticks, after);
  ex.add_node(other);
  EXPECT_TRUE(eventually([&] { return ticks > after; }));
  EXPECT_EQ(spin.stop(), "");
}

// spin() takes the threads off its table before it joins them; remove_node() meanwhile still
// returns only once the node's threads have ended.
TEST_F(Partitioned, RemoveNodeWhileSpinStopsWaitsForTheNodesThreads)
{
  auto other = std::make_shared<rclcpp::Node>("flux_part_stopping");
  auto g = other->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic<bool> in_callback{false};
  std::atomic<bool> release{false};
  std::atomic<bool> other_exited{false};
  auto held = other->create_wall_timer(
    1ms,
    [&] {
      thread_local OnExit mark;
      mark.flag = &other_exited;
      in_callback = true;
      while (!release) {
        std::this_thread::sleep_for(1ms);
      }
    },
    g);
  std::atomic<int> ticks{0};
  std::atomic<bool> first_exited{false};
  auto tick = node_->create_wall_timer(1ms, [&] {
    thread_local OnExit mark;
    mark.flag = &first_exited;
    ++ticks;
  });
  flux::PartitionedExecutor ex;
  ex.add_node(node_);
  ex.add_node(other);
  auto spin = std::async(std::launch::async, [&] { ex.spin(); });
  // Destroyed ahead of `spin`, whose destructor waits for spin() to return.
  const std::shared_ptr<void> unblock(nullptr, [&](void *) {
    release = true;
    ex.cancel();
  });
  ASSERT_TRUE(eventually([&] { return in_callback && ticks > 0; }));
  ex.cancel();
  // Cancelled only once spin() took every thread off its table.
  ASSERT_TRUE(eventually([&] { return first_exited.load(); })) << "spin() did not stop";
  std::atomic<bool> calling{false};
  std::atomic<bool> removed{false};
  bool exited_on_return = false;
  auto remover = std::async(std::launch::async, [&] {
    calling = true;
    ex.remove_node(other);
    exited_on_return = other_exited;
    removed = true;
  });
  // Destroyed ahead of `remover`, whose destructor waits for remove_node() to return.
  const std::shared_ptr<void> let_go(nullptr, [&](void *) { release = true; });
  // A future's destructor waits too: a hung one ends the process, not the test.
  const auto returns = [](std::future<void> & f, const char * what) {
    if (f.wait_for(20s) != std::future_status::ready) {
      std::cerr << what << " did not return within 20 s\n";
      std::_Exit(1);
    }
    f.get();
  };
  ASSERT_TRUE(eventually([&] { return calling.load(); })) << "the remover did not start";
  // Not returning cannot be waited for: the call gets this long to return early.
  static_cast<void>(eventually([&] { return removed.load(); }, 200ms));
  release = true;
  returns(remover, "remove_node()");
  returns(spin, "spin()");
  EXPECT_TRUE(exited_on_return) << "remove_node returned while the node's thread ran a callback";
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
