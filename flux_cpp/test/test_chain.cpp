#include "flux/chain.hpp"
#include "flux/executor.hpp"
#include "flux/publisher.hpp"
#include "flux/subscription.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace std::chrono_literals;

auto topic(const std::string & name) -> std::string
{
  return "/chain" + std::to_string(getpid()) + "_" + name;
}

auto slots() -> flux::PublisherOptions
{
  flux::PublisherOptions o;
  o.alloc = flux::Alloc::Slot;
  o.slot_size = 4096;
  o.slot_count = 8;
  o.growth = flux::Growth::Static;
  return o;
}

auto send(flux::Publisher & pub, std::uint64_t v) -> bool
{
  return pub.publish(&v, sizeof v) == flux::Published::Ok;
}

auto value(const void * p) -> std::uint64_t
{
  std::uint64_t v = 0;
  std::memcpy(&v, p, sizeof v);
  return v;
}

auto value(const flux::Input & in) -> std::uint64_t
{
  return value(in.data);
}

// Writes v into the stage's output.
auto put(flux::Step & s, std::uint64_t v) -> bool
{
  void * p = s.out(sizeof v);
  if (p == nullptr) {
    return false;
  }
  std::memcpy(p, &v, sizeof v);
  return true;
}

auto mono_ns() -> std::uint64_t
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

class Chain : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    static int n = 0;
    prefix_ = std::to_string(n++) + "_";
    node_ = std::make_shared<rclcpp::Node>("chain_test");
  }

  auto name(const char * t) const -> std::string { return topic(prefix_ + t); }
  auto pub(const char * t) -> std::unique_ptr<flux::Publisher>
  {
    return std::make_unique<flux::Publisher>(*node_, name(t), slots());
  }
  auto sub(const char * t) -> std::unique_ptr<flux::Subscription>
  {
    return std::make_unique<flux::Subscription>(
      *node_, name(t), flux::QoS(8), nullptr, flux::SubscriptionOptions());
  }

  std::string prefix_;
  std::shared_ptr<rclcpp::Node> node_;
};

// root -> a -> b -> c: one root frame runs the three in order, on the thread that delivers it.
TEST_F(Chain, StagesRunInTopologicalOrderOnTheDeliveringThread)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto b_pub = pub("b");
  auto c_pub = pub("c");
  auto root = sub("root");
  auto a_in = sub("a");
  auto b_in = sub("b");
  auto c_out = sub("c");
  std::vector<std::string> order;
  std::vector<std::thread::id> threads;
  flux::Chain chain(*root);
  chain.stage("a", {root.get()}, a_pub.get(), [&](flux::Step & s) {
    order.emplace_back("a");
    threads.push_back(std::this_thread::get_id());
    ASSERT_TRUE(put(s, value(s.input()) + 1));
  });
  chain.stage("b", {a_in.get()}, b_pub.get(), [&](flux::Step & s) {
    order.emplace_back("b");
    threads.push_back(std::this_thread::get_id());
    ASSERT_TRUE(put(s, value(s.input()) * 10));
  });
  chain.stage("c", {b_in.get()}, c_pub.get(), [&](flux::Step & s) {
    order.emplace_back("c");
    threads.push_back(std::this_thread::get_id());
    ASSERT_TRUE(put(s, value(s.input()) + 7));
  });

  flux::Executor ex;
  ex.add(chain);
  std::thread spinner([&] { ex.spin(); });
  ASSERT_TRUE(send(*root_pub, 4));
  flux::Frame out;
  const auto end = std::chrono::steady_clock::now() + 2s;
  while (!(out = c_out->take()) && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(1ms);
  }
  ex.cancel();
  spinner.join();
  ASSERT_TRUE(out);
  EXPECT_EQ(value(out.data()), (4 + 1) * 10 + 7U);
  EXPECT_EQ(order, (std::vector<std::string>{"a", "b", "c"}));
  ASSERT_EQ(threads.size(), 3U);
  EXPECT_EQ(threads[0], threads[1]);
  EXPECT_EQ(threads[1], threads[2]);
  EXPECT_NE(threads[0], std::this_thread::get_id());
  EXPECT_EQ(chain.stats().activations, 1U);
}

// A fan-out and a join: d reads a and b of the same activation.
TEST_F(Chain, AJoinSeesBothBranchesOfTheSameRootFrame)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto b_pub = pub("b");
  auto root = sub("root");
  auto a_in = sub("a");
  auto b_in = sub("b");
  std::vector<std::uint64_t> joined;
  flux::Chain chain(*root);
  chain.stage(
    "a", {root.get()}, a_pub.get(), [](flux::Step & s) { (void)put(s, value(s.input()) + 100); });
  chain.stage(
    "b", {root.get()}, b_pub.get(), [](flux::Step & s) { (void)put(s, value(s.input()) + 200); });
  chain.stage("d", {a_in.get(), b_in.get()}, nullptr, [&](flux::Step & s) {
    joined.push_back(value(s.input(0)));
    joined.push_back(value(s.input(1)));
  });
  for (std::uint64_t v : {1, 2}) {
    ASSERT_TRUE(send(*root_pub, v));
    ASSERT_TRUE(chain.deliver_one());
  }
  EXPECT_FALSE(chain.deliver_one());
  EXPECT_EQ(joined, (std::vector<std::uint64_t>{101, 201, 102, 202}));
}

TEST_F(Chain, ATriggerThatIsNeitherTheRootNorAnEarlierOutputIsRefused)
{
  auto root = sub("root");
  auto other = sub("other");
  flux::Chain chain(*root);
  try {
    chain.stage("x", {other.get()}, nullptr, [](flux::Step &) {});
    FAIL() << "accepted";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
  }
  flux::Subscription with_cb(*node_, name("cb"), flux::QoS(4), [](const flux::Frame &) {}, {});
  EXPECT_THROW(flux::Chain{with_cb}, flux::Error);
}

// A read-only input does not run the chain, and a stage sees its newest frame, kept across
// activations until a newer one comes.
TEST_F(Chain, AReadOnlyInputGivesTheNewestFrameAndTriggersNothing)
{
  auto root_pub = pub("root");
  auto side_pub = pub("side");
  auto root = sub("root");
  auto side = sub("side");
  std::vector<std::uint64_t> seen;
  flux::Chain chain(*root);
  const int s = chain.stage("s", {root.get()}, nullptr, [&](flux::Step & st) {
    const auto & r = st.reads(0);
    seen.push_back(r.empty() ? 0 : value(r.back()));
  });
  chain.read(s, *side, {flux::Keep::Latest, 1, false});
  ASSERT_TRUE(send(*side_pub, 1));
  ASSERT_TRUE(send(*side_pub, 2));
  ASSERT_TRUE(send(*side_pub, 3));
  EXPECT_FALSE(chain.deliver_one());
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  ASSERT_TRUE(send(*side_pub, 4));
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  EXPECT_EQ(seen, (std::vector<std::uint64_t>{3, 3, 4}));
}

TEST_F(Chain, AQueuedInputGivesTheFramesSinceTheLastActivation)
{
  auto root_pub = pub("root");
  auto side_pub = pub("side");
  auto root = sub("root");
  auto side = sub("side");
  std::vector<std::vector<std::uint64_t>> seen;
  flux::Chain chain(*root);
  const int s = chain.stage("s", {root.get()}, nullptr, [&](flux::Step & st) {
    std::vector<std::uint64_t> v;
    for (const flux::Input & in : st.reads(0)) {
      v.push_back(value(in));
    }
    seen.push_back(v);
  });
  chain.read(s, *side, {flux::Keep::Queue, 2, false});
  for (std::uint64_t v : {1, 2, 3}) {
    ASSERT_TRUE(send(*side_pub, v));
  }
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  ASSERT_TRUE(send(*side_pub, 4));
  ASSERT_TRUE(send(*root_pub, 0));
  ASSERT_TRUE(chain.deliver_one());
  ASSERT_EQ(seen.size(), 3U);
  EXPECT_EQ(seen[0], (std::vector<std::uint64_t>{2, 3}));
  EXPECT_TRUE(seen[1].empty());
  EXPECT_EQ(seen[2], (std::vector<std::uint64_t>{4}));
}

// Stamps are the payload's first word here: the side frame picked is the newest at or before the
// root's stamp, not the newest one.
TEST_F(Chain, AByStampInputPicksTheNewestFrameNotAfterTheRoot)
{
  auto root_pub = pub("root");
  auto side_pub = pub("side");
  auto root = sub("root");
  auto side = sub("side");
  std::vector<std::uint64_t> seen;
  flux::ChainOptions o;
  o.stamp = [](const flux::Frame & f) { return value(f.data()); };
  flux::Chain chain(*root, o);
  const int s = chain.stage("s", {root.get()}, nullptr, [&](flux::Step & st) {
    const auto & r = st.reads(0);
    seen.push_back(r.empty() ? 0 : r[0].stamp_ns);
  });
  chain.read(s, *side, {flux::Keep::ByStamp, 3, false});
  for (std::uint64_t v : {10, 20, 30}) {
    ASSERT_TRUE(send(*side_pub, v));
  }
  for (std::uint64_t r : {25, 5, 30}) {
    ASSERT_TRUE(send(*root_pub, r));
    ASSERT_TRUE(chain.deliver_one());
  }
  EXPECT_EQ(seen, (std::vector<std::uint64_t>{20, 0, 30}));
}

TEST_F(Chain, ADepthPastMaxBorrowIsRefused)
{
  auto root = sub("root");
  flux::Subscription side(*node_, name("side"), flux::QoS(8).max_borrow(2), nullptr, {});
  flux::Chain chain(*root);
  const int s = chain.stage("s", {root.get()}, nullptr, [](flux::Step &) {});
  EXPECT_THROW(chain.read(s, side, {flux::Keep::ByStamp, 2, false}), flux::Error);
  EXPECT_NO_THROW(chain.read(s, side, {flux::Keep::ByStamp, 1, false}));
}

// A stage that writes no output leaves its dependents out of the activation; so does an empty
// required read.
TEST_F(Chain, AMissingInputSkipsTheStagesThatNeedIt)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto side_pub = pub("side");
  auto root = sub("root");
  auto a_in = sub("a");
  auto side = sub("side");
  int b_runs = 0;
  int c_runs = 0;
  flux::Chain chain(*root);
  chain.stage("a", {root.get()}, a_pub.get(), [](flux::Step & s) {
    if (value(s.input()) % 2 == 0) {
      (void)put(s, 1);
    }
  });
  const int b = chain.stage("b", {a_in.get()}, nullptr, [&](flux::Step &) { ++b_runs; });
  const int c = chain.stage("c", {root.get()}, nullptr, [&](flux::Step &) { ++c_runs; });
  chain.read(c, *side, {flux::Keep::Latest, 1, true});
  for (std::uint64_t v : {1, 2}) {
    ASSERT_TRUE(send(*root_pub, v));
    ASSERT_TRUE(chain.deliver_one());
  }
  EXPECT_EQ(b_runs, 1);
  EXPECT_EQ(chain.stage_stats(b).skipped, 1U);
  EXPECT_EQ(c_runs, 0);
  EXPECT_EQ(chain.stage_stats(c).skipped, 2U);
  ASSERT_TRUE(send(*side_pub, 9));
  ASSERT_TRUE(send(*root_pub, 3));
  ASSERT_TRUE(chain.deliver_one());
  EXPECT_EQ(c_runs, 1);
  EXPECT_EQ(b_runs, 1);
}

TEST_F(Chain, AThrowingStageStopsTheActivationAndLeavesTheSpin)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto b_pub = pub("b");
  auto root = sub("root");
  auto a_in = sub("a");
  auto b_out = sub("b");
  int c_runs = 0;
  flux::Chain chain(*root);
  chain.stage("a", {root.get()}, a_pub.get(), [](flux::Step & s) {
    (void)put(s, 1);
    throw std::runtime_error("stage a failed");
  });
  chain.stage("b", {a_in.get()}, b_pub.get(), [](flux::Step & s) { (void)put(s, 2); });
  chain.stage("c", {root.get()}, nullptr, [&](flux::Step &) { ++c_runs; });
  flux::Executor ex;
  ex.add(chain);
  ASSERT_TRUE(send(*root_pub, 1));
  EXPECT_THROW(ex.spin(), std::runtime_error);
  EXPECT_EQ(c_runs, 0);
  EXPECT_EQ(chain.stats().stage_failed, 1U);
  // a's output was written but not published.
  EXPECT_FALSE(a_in->take());
  EXPECT_FALSE(b_out->take());
}

TEST_F(Chain, AThrowingStageCanSkipOnlyItsDependents)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto root = sub("root");
  auto a_in = sub("a");
  int b_runs = 0;
  int c_runs = 0;
  flux::ChainOptions o;
  o.on_throw = flux::OnThrow::SkipDependents;
  flux::Chain chain(*root, o);
  const int a = chain.stage("a", {root.get()}, a_pub.get(), [](flux::Step & s) {
    (void)put(s, 1);
    if (value(s.input()) == 1) {
      throw std::runtime_error("stage a failed");
    }
  });
  chain.stage("b", {a_in.get()}, nullptr, [&](flux::Step &) { ++b_runs; });
  chain.stage("c", {root.get()}, nullptr, [&](flux::Step &) { ++c_runs; });
  for (std::uint64_t v : {1, 2}) {
    ASSERT_TRUE(send(*root_pub, v));
    ASSERT_TRUE(chain.deliver_one());
  }
  EXPECT_EQ(chain.stage_stats(a).failed, 1U);
  EXPECT_EQ(b_runs, 1);
  EXPECT_EQ(c_runs, 2);
}

// LET: a tick reads the newest root frame and holds the outputs; the next tick publishes them.
// Within one tick a stage reads the unpublished output of the one before it.
TEST_F(Chain, LetPublishesATicksOutputsAtTheNextTick)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto b_pub = pub("b");
  auto root = sub("root");
  auto a_in = sub("a");
  auto b_out = sub("b");
  std::vector<std::uint64_t> b_saw;
  std::vector<int> committed;
  flux::ChainOptions o;
  o.mode = flux::ChainMode::Let;
  o.on_commit = [&](int stage) { committed.push_back(stage); };
  flux::Chain chain(*root, o);
  chain.stage(
    "a", {root.get()}, a_pub.get(), [](flux::Step & s) { (void)put(s, value(s.input()) + 1); });
  chain.stage("b", {a_in.get()}, b_pub.get(), [&](flux::Step & s) {
    b_saw.push_back(value(s.input()));
    (void)put(s, value(s.input()) * 2);
  });
  EXPECT_FALSE(chain.tick());
  EXPECT_EQ(chain.stats().idle_ticks, 1U);
  ASSERT_TRUE(send(*root_pub, 5));
  ASSERT_TRUE(send(*root_pub, 6));
  // An arrival does not run a LET chain.
  EXPECT_FALSE(chain.deliver_one());
  ASSERT_TRUE(chain.tick());
  EXPECT_EQ(chain.stats().root_skipped, 1U);
  EXPECT_EQ(b_saw, (std::vector<std::uint64_t>{7}));
  EXPECT_FALSE(b_out->take());
  EXPECT_TRUE(committed.empty());
  std::this_thread::sleep_for(5ms);
  const std::uint64_t before = mono_ns();
  EXPECT_FALSE(chain.tick());
  flux::Frame out = b_out->take();
  ASSERT_TRUE(out);
  EXPECT_EQ(value(out.data()), 14U);
  EXPECT_GE(out.publish_ns(), before);
  EXPECT_EQ(committed, (std::vector<int>{0, 1}));
}

TEST_F(Chain, LetDropsATicksOutputsWhenAStageThrows)
{
  auto root_pub = pub("root");
  auto a_pub = pub("a");
  auto root = sub("root");
  auto a_out = sub("a");
  flux::ChainOptions o;
  o.mode = flux::ChainMode::Let;
  flux::Chain chain(*root, o);
  chain.stage("a", {root.get()}, a_pub.get(), [](flux::Step & s) { (void)put(s, 1); });
  chain.stage("b", {root.get()}, nullptr, [](flux::Step &) { throw std::runtime_error("b"); });
  ASSERT_TRUE(send(*root_pub, 1));
  EXPECT_THROW(chain.tick(), std::runtime_error);
  EXPECT_FALSE(chain.tick());
  EXPECT_FALSE(a_out->take());
}

}  // namespace
