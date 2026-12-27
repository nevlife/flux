// flux::Publisher::mirror_to_ros against an rclcpp subscriber in the same process.

#include "flux/detail/ros_relay_rclcpp.hpp"
#include "flux/publisher.hpp"

#include <rclcpp/rclcpp.hpp>

#include "sensor_msgs/flux/imu.hpp"
#include "sensor_msgs/flux/imu_ros.hpp"

#include <dirent.h>
#include <gtest/gtest.h>
#include <rmw/rmw.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using namespace std::chrono_literals;
using Imu = sensor_msgs::flux_msg::Imu;

constexpr std::uint32_t kSlot = 4096;
constexpr std::uint32_t kSlots = 4;

auto slots() -> flux::PublisherOptions
{
  flux::PublisherOptions o;
  o.slot_size = kSlot;
  o.slot_count = kSlots;
  return o;
}

auto topic(const char * name) -> std::string
{
  return "/m" + std::to_string(getpid()) + "_" + name;
}

class Mirror : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override { node_ = std::make_shared<rclcpp::Node>("flux_mirror_test"); }

  std::shared_ptr<rclcpp::Node> node_;
};

TEST_F(Mirror, AFrameReachesARosSubscriber)
{
  flux::Publisher pub(*node_, topic("imu"), slots(), Imu::kFingerprint);
  pub.mirror_to_ros();
  EXPECT_EQ(node_->count_publishers(pub.topic_name()), 1U);

  std::mutex m;
  std::vector<sensor_msgs::msg::Imu> got;
  auto sub = node_->create_subscription<sensor_msgs::msg::Imu>(
    pub.topic_name(), rclcpp::QoS(10).best_effort(), [&](const sensor_msgs::msg::Imu & msg) {
      const std::lock_guard<std::mutex> lock(m);
      got.push_back(msg);
    });
  sensor_msgs::msg::Imu msg;
  msg.header.frame_id = "imu";
  msg.linear_acceleration.z = 9.8;
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node_);
  const auto end = std::chrono::steady_clock::now() + 10s;
  for (;;) {
    {
      const std::lock_guard<std::mutex> lock(m);
      if (!got.empty() || std::chrono::steady_clock::now() > end) {
        break;
      }
    }
    Imu::Builder b = Imu::build__(pub);
    sensor_msgs::flux_msg::msg_to_frame(msg, b);
    ASSERT_FALSE(flux::faulted(b.commit__()));
    ex.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_FALSE(got.empty());
  EXPECT_EQ(got[0].header.frame_id, "imu");
  EXPECT_EQ(got[0].linear_acceleration.z, 9.8);
}

TEST_F(Mirror, AnUntypedPublisherIsRefused)
{
  flux::Publisher pub(*node_, topic("raw"), slots());
  try {
    pub.mirror_to_ros();
    FAIL() << "an untyped mirror was accepted";
  } catch (const flux::Error & e) {
    EXPECT_EQ(e.status(), flux::Status::InvalidArgument);
  }
}

auto read_line(const std::string & path) -> std::string
{
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);
  return line;
}

// {tid: name} of this process's threads. The RMW starts threads of its own at any time.
auto tasks() -> std::map<std::string, std::string>
{
  std::map<std::string, std::string> found;
  DIR * d = opendir("/proc/self/task");
  while (const dirent * e = readdir(d)) {
    if (e->d_name[0] != '.') {
      found[e->d_name] = read_line(std::string("/proc/self/task/") + e->d_name + "/comm");
    }
  }
  closedir(d);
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

// A joined thread stays listed until it has finished exiting, a moment after the join returns:
// gone, or past the start of its exit (PF_EXITING in its stat flags).
auto gone_or_exiting(const std::string & tid) -> bool
{
  const std::string stat = read_line("/proc/self/task/" + tid + "/stat");
  if (stat.empty()) {
    return true;
  }
  std::istringstream fields(stat.substr(stat.rfind(')') + 2));
  std::string field;
  for (int i = 0; i < 7; ++i) {
    fields >> field;
  }
  constexpr unsigned long kExiting = 0x4;
  return (std::stoul(field) & kExiting) != 0;
}

template <class P>
auto eventually(P done, std::chrono::milliseconds limit = 2000ms) -> bool
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (!done()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

TEST_F(Mirror, DroppingThePublisherStopsItsThread)
{
  const auto before = tasks();
  const std::string unnamed = read_line("/proc/thread-self/comm");
  std::string mirror;
  {
    flux::Publisher pub(*node_, topic("drop"), slots(), Imu::kFingerprint);
    pub.mirror_to_ros();
    // The mirror's thread has the name of the one that started it; flux's and the RMW's have
    // their own.
    const auto with = tasks();
    std::vector<std::string> made;
    for (const auto & [tid, name] : with) {
      if (before.count(tid) == 0 && name == unnamed) {
        made.push_back(tid);
      }
    }
    ASSERT_EQ(made.size(), 1u) << "before:" << listing(before)
                               << "\nwith the mirror:" << listing(with);
    mirror = made[0];
  }
  EXPECT_TRUE(gone_or_exiting(mirror)) << mirror << " runs on:" << listing(tasks());
  EXPECT_TRUE(eventually([&] { return tasks().count(mirror) == 0; }))
    << mirror << " is still there:" << listing(tasks());
}

// The only subscriber place stays free while no ROS 2 subscriber wants the mirror. The place is
// per process, so the subscriber that takes it runs in another one.
TEST_F(Mirror, AnUnwatchedMirrorHoldsNoReader)
{
  flux::PublisherOptions options = slots();
  options.max_subscribers = 1;
  flux::Publisher pub(*node_, topic("idle"), options, Imu::kFingerprint);
  pub.mirror_to_ros();
  std::this_thread::sleep_for(300ms);
  const std::string script =
    "import sys; from flux import _flux as f; "
    "f._Subscription(sys.argv[1], sys.argv[2], '', int(sys.argv[3]), f.QoS(), "
    "f.MemoryPolicy.DEFAULT)";
  std::vector<std::string> args{"python3",        "-c",
                                script,           pub.signpost_name(),
                                pub.topic_name(), std::to_string(Imu::kFingerprint)};
  std::vector<char *> argv;
  argv.reserve(args.size() + 1);
  for (std::string & a : args) {
    argv.push_back(a.data());
  }
  argv.push_back(nullptr);
  pid_t pid = 0;
  ASSERT_EQ(posix_spawnp(&pid, "python3", nullptr, nullptr, argv.data(), environ), 0);
  int status = 0;
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

// A generated type's publisher keeps host slots on a GPU too, so it mirrors as a host one does.
// The device-backed refusal is left for a typed fingerprint whose header this process lacks.
TEST_F(Mirror, ACudaPublisherOfAGeneratedTypeMirrorsItsHostSlots)
{
  if (flux::gpu::probe().route == flux::gpu::Route::None) {
    GTEST_SKIP() << "no GPU route";
  }
  flux::PublisherOptions options = slots();
  options.device = flux::Device::Cuda;
  flux::Publisher pub(*node_, topic("cuda"), options, Imu::kFingerprint);
  EXPECT_FALSE(pub.device_backed());
  EXPECT_NO_THROW(pub.mirror_to_ros());
}

// Received z values of an Imu topic, filled by an rclcpp subscription with `qos`.
class Received
{
public:
  Received(rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos)
  : sub_(node.create_subscription<sensor_msgs::msg::Imu>(
      topic, qos, [this](const sensor_msgs::msg::Imu & m) {
        const std::lock_guard<std::mutex> lock(m_);
        zs_.push_back(m.linear_acceleration.z);
      }))
  {
  }

  auto zs() -> std::vector<double>
  {
    const std::lock_guard<std::mutex> lock(m_);
    return zs_;
  }
  auto has(double z) -> bool
  {
    const std::vector<double> v = zs();
    return std::find(v.begin(), v.end(), z) != v.end();
  }

private:
  std::mutex m_;
  std::vector<double> zs_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

void send(flux::Publisher & pub, double z)
{
  sensor_msgs::msg::Imu msg;
  msg.linear_acceleration.z = z;
  Imu::Builder b = Imu::build__(pub);
  sensor_msgs::flux_msg::msg_to_frame(msg, b);
  ASSERT_FALSE(flux::faulted(b.commit__()));
}

// The DDS rmws do not connect a reliable subscriber to a best-effort publisher; rmw_zenoh does,
// whatever the reliability of either.
auto matches_reliability() -> bool
{
  return std::string(rmw_get_implementation_identifier()) != "rmw_zenoh_cpp";
}

auto reliable_qos() -> rclcpp::QoS
{
  return rclcpp::QoS(10);
}
auto best_effort_qos() -> rclcpp::QoS
{
  return rclcpp::QoS(10).best_effort();
}
auto latched_qos() -> rclcpp::QoS
{
  return rclcpp::QoS(10).transient_local();
}

class MirrorQos : public Mirror
{
protected:
  void SetUp() override
  {
    Mirror::SetUp();
    ex_.add_node(node_);
  }

  // Sends `z` every 10 ms, spinning, until `done` or 10 s.
  template <class P>
  auto sending(flux::Publisher & pub, double z, P done) -> bool
  {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!done() && std::chrono::steady_clock::now() < end) {
      send(pub, z);
      ex_.spin_some();
      std::this_thread::sleep_for(10ms);
    }
    return done();
  }

  template <class P>
  auto spinning(P done, std::chrono::milliseconds limit = 10000ms) -> bool
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {
      ex_.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    return done();
  }

  // The reliability of each publisher of `topic`: two for a moment while one is made again.
  auto offers(const std::string & topic) -> std::vector<rclcpp::ReliabilityPolicy>
  {
    std::vector<rclcpp::ReliabilityPolicy> r;
    for (const auto & info : node_->get_publishers_info_by_topic(topic)) {
      r.push_back(info.qos_profile().reliability());
    }
    return r;
  }

  auto offered(const std::string & topic) -> rclcpp::QoS
  {
    const auto infos = node_->get_publishers_info_by_topic(topic);
    EXPECT_EQ(infos.size(), 1U);
    return infos.empty() ? rclcpp::QoS(0) : infos[0].qos_profile();
  }

  rclcpp::executors::SingleThreadedExecutor ex_;
};

// With no QoS the mirror offers what its subscribers ask for, as flux_bridge's relay does, so a
// reliable subscriber (the rclcpp default) receives as well as a best-effort one.
TEST_F(MirrorQos, ByDefaultAReliableAndABestEffortSubscriberBothReceive)
{
  flux::Publisher pub(*node_, topic("auto"), slots(), Imu::kFingerprint);
  Received reliable(*node_, pub.topic_name(), reliable_qos());
  Received best_effort(*node_, pub.topic_name(), best_effort_qos());
  pub.mirror_to_ros();
  EXPECT_TRUE(sending(pub, 1.0, [&] { return reliable.has(1.0) && best_effort.has(1.0); }));
}

// A mirror made while only a best-effort subscriber exists is made again as reliable once a
// reliable one appears, and stays reliable when that one leaves. It waits for the offer: rmw_zenoh
// hands the reliable subscriber the best-effort mirror's messages before the next look remakes it.
TEST_F(MirrorQos, AReliableSubscriberMakesTheMirrorReliable)
{
  flux::Publisher pub(*node_, topic("upgrade"), slots(), Imu::kFingerprint);
  Received best_effort(*node_, pub.topic_name(), best_effort_qos());
  pub.mirror_to_ros();
  ASSERT_TRUE(sending(pub, 1.0, [&] { return best_effort.has(1.0); }));
  EXPECT_EQ(offered(pub.topic_name()).reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  {
    Received reliable(*node_, pub.topic_name(), reliable_qos());
    const std::vector<rclcpp::ReliabilityPolicy> reliable_only{rclcpp::ReliabilityPolicy::Reliable};
    EXPECT_TRUE(sending(pub, 2.0, [&] { return offers(pub.topic_name()) == reliable_only; }));
    EXPECT_TRUE(sending(pub, 2.5, [&] { return reliable.has(2.5); }));
  }
  EXPECT_TRUE(sending(pub, 3.0, [&] { return best_effort.has(3.0); }));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(offered(pub.topic_name()).reliability(), rclcpp::ReliabilityPolicy::Reliable);
}

// A frame published once before any ROS 2 subscriber existed is still in the ring; a
// transient_local mirror starts from it, so subscribers that come later get it.
TEST_F(MirrorQos, AFramePublishedBeforeAnySubscriberReachesLaterTransientLocalOnes)
{
  flux::Publisher pub(*node_, topic("once"), slots(), Imu::kFingerprint);
  pub.mirror_to_ros();
  send(pub, 42.0);
  std::this_thread::sleep_for(300ms);
  Received first(*node_, pub.topic_name(), latched_qos());
  EXPECT_TRUE(spinning([&] { return first.has(42.0); }));
  Received second(*node_, pub.topic_name(), latched_qos());
  EXPECT_TRUE(spinning([&] { return second.has(42.0); }));
  spinning([] { return false; }, 300ms);
  EXPECT_EQ(first.zs(), std::vector<double>{42.0});
  EXPECT_EQ(second.zs(), std::vector<double>{42.0});
}

// The frames a mirror given `qos` keeps waiting for a conversion, which mirror_to_ros(qos) takes.
auto mirror_depth(const rclcpp::QoS & qos) -> std::size_t
{
  flux::detail::RelayLife life(flux::detail::fixed_policy(qos));
  life.look(flux::detail::RosRequest{});
  return life.qos().depth;
}

// rclcpp's KeepAll has a depth of 0 and rclpy's KEEP_ALL one of 10; a keep-all mirror keeps 10,
// ROS 2's default depth, whatever the depth. As Python's test_a_keep_all_mirror_keeps_ten_frames.
TEST(MirrorDepth, AKeepAllMirrorKeepsTenFrames)
{
  EXPECT_EQ(mirror_depth(rclcpp::QoS(rclcpp::KeepAll())), 10U);
  EXPECT_EQ(mirror_depth(rclcpp::QoS(3).keep_all()), 10U);
  EXPECT_EQ(mirror_depth(rclcpp::QoS(3)), 3U);
}

// A QoS given to mirror_to_ros is the one offered, whatever the subscribers ask. A reliable
// subscriber then gets nothing on the DDS rmws and the messages on rmw_zenoh.
TEST_F(MirrorQos, AnExplicitQosStillWins)
{
  flux::Publisher pub(*node_, topic("explicit"), slots(), Imu::kFingerprint);
  Received reliable(*node_, pub.topic_name(), reliable_qos());
  Received best_effort(*node_, pub.topic_name(), best_effort_qos());
  pub.mirror_to_ros(rclcpp::QoS(1).best_effort());
  EXPECT_TRUE(sending(pub, 1.0, [&] { return best_effort.has(1.0); }));
  spinning([] { return false; }, 300ms);
  EXPECT_EQ(offered(pub.topic_name()).reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  if (matches_reliability()) {
    EXPECT_TRUE(reliable.zs().empty());
  } else {
    EXPECT_TRUE(sending(pub, 1.0, [&] { return reliable.has(1.0); }));
  }
}

}  // namespace
