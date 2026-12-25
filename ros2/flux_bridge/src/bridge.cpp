// The relay: one ROS 2 node that republishes flux channels on demand.
//
// Every poll the bridge lists the live channels on the host and, for each one whose fingerprint
// names an installed message type (or a GPU memory channel of one), asks the ROS graph whether
// anyone other than itself subscribes to a topic of that name while nobody else publishes on it. A
// relay starts when that becomes true and stops when it stops being true, so a channel nobody
// watches costs nothing. The frame path is flux slot -> CDR written by flux -> rmw, which is the
// cost of using stock tools on a flux channel.

#include "flux/schemas.hpp"
#include "flux/subscription.hpp"
#include "flux/topics.hpp"
#include "flux_bridge/tools.hpp"

#include <rclcpp/rclcpp.hpp>

#include <unistd.h>

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace
{

constexpr std::int64_t kWaitNs = 200'000'000;
constexpr const char * kNodePrefix = "flux_bridge_";
constexpr const char * kUsage =
  "usage: ros2 run flux_bridge bridge [-h] [--poll SEC]\n"
  "                                   [--qos-reliability {auto,best_effort,reliable}]\n"
  "                                   [--qos-durability {auto,volatile,transient_local}]\n"
  "                                   [--qos-depth N]\n"
  "\n"
  "Republish flux channels as DDS topics while a ROS 2 subscriber wants them.\n"
  "\n"
  "  --poll SEC            seconds between looks at the channels and the ROS graph (default: 1)\n"
  "  --qos-reliability R   reliability of every relay's DDS publisher (default: auto, reliable\n"
  "                        when a subscriber asks for reliable or the relay is transient_local)\n"
  "  --qos-durability D    durability of every relay's DDS publisher (default: auto,\n"
  "                        transient_local when a subscriber asks for it)\n"
  "  --qos-depth N         history depth of every relay's DDS publisher, and the frames its\n"
  "                        flux subscription may fall behind, 1 to 1000 (default: 1)\n";

// Global: a signal handler reaches nothing else.
std::atomic<bool> g_stop{false};  // NOLINT(*-avoid-non-const-global-variables)

// What a relay offers on the DDS side, and what its flux subscription keeps for it.
struct RelayQos
{
  bool reliable = false;
  bool transient_local = false;
  std::size_t depth = 1;

  [[nodiscard]] auto ros_qos() const -> rclcpp::QoS
  {
    rclcpp::QoS q(depth);
    if (reliable) {
      q.reliable();
    } else {
      q.best_effort();
    }
    if (transient_local) {
      q.transient_local();
    } else {
      q.durability_volatile();
    }
    return q;
  }

  // As in a publisher's ROS 2 mirror, `depth` frames wait for a DDS publish that falls behind.
  // Transient_local starts from the newest `depth` frames still in the flux publisher's ring, so a
  // frame published before the relay existed (a map published once) is relayed and kept.
  [[nodiscard]] auto flux_qos() const -> flux::QoS
  {
    const auto d = static_cast<std::uint32_t>(depth);
    flux::QoS q(d);
    q.replay(transient_local ? d : 0).max_borrow(1);
    return q;
  }

  [[nodiscard]] auto text() const -> std::string
  {
    return std::string(reliable ? "reliable" : "best_effort") + ", " +
           (transient_local ? "transient_local" : "volatile") + ", depth " + std::to_string(depth);
  }

  // Each policy at the stronger of the two.
  [[nodiscard]] auto with(const RelayQos & o) const -> RelayQos
  {
    return {reliable || o.reliable, transient_local || o.transient_local, depth};
  }

  [[nodiscard]] auto same(const RelayQos & o) const -> bool
  {
    return reliable == o.reliable && transient_local == o.transient_local && depth == o.depth;
  }
};

// One channel relayed to one ROS 2 publisher on its own thread. A thread rather than an executor
// because relays come and go while the bridge runs; take_blocking parks on the futex, so an idle
// relay costs no CPU.
class Relay
{
public:
  // The flux subscription holds no frame while the relay publishes, so a publish that waits on a
  // reliable reader never holds back the flux publisher.
  Relay(
    rclcpp::Node & node, const flux::Topic & topic, flux::Schemas::Type type, bool gpu,
    const RelayQos & qos)
  : fingerprint_(topic.fingerprint),
    signpost_(topic.signpost),
    gpu_(gpu),
    type_(type),
    qos_(qos),
    sub_(node, topic.key, qos.flux_qos(), {}, {}, topic.fingerprint),
    pub_(node.create_generic_publisher(topic.key, type.ros_type(), qos.ros_qos())),
    thread_([this] { run(); })
  {
  }
  Relay(const Relay &) = delete;
  auto operator=(const Relay &) -> Relay & = delete;
  Relay(Relay &&) = delete;
  auto operator=(Relay &&) -> Relay & = delete;
  ~Relay() { stop(); }

  // Joins, so the counts read after it are final.
  void stop()
  {
    stop_ = true;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  [[nodiscard]] auto fingerprint() const noexcept -> std::uint64_t { return fingerprint_; }
  [[nodiscard]] auto signpost() const noexcept -> const std::string & { return signpost_; }
  [[nodiscard]] auto qos() const noexcept -> const RelayQos & { return qos_; }
  [[nodiscard]] auto ros_type() const -> std::string { return type_.ros_type(); }
  // What ended the relay's thread early, or null.
  [[nodiscard]] auto failure() const noexcept -> const std::string *
  {
    return failed_.load(std::memory_order_acquire) ? &failure_ : nullptr;
  }
  [[nodiscard]] auto published() const noexcept -> std::uint64_t { return published_; }
  [[nodiscard]] auto unreadable() const noexcept -> std::uint64_t { return unreadable_; }

private:
  void run()
  {
    try {
      relay();
    } catch (const std::exception & e) {
      failure_ = e.what();
      failed_.store(true, std::memory_order_release);
    }
  }

  void relay()
  {
    rclcpp::SerializedMessage msg;
    std::vector<std::uint8_t> bytes;
    while (!stop_) {
      flux::Frame frame = sub_.take_blocking(std::chrono::nanoseconds(kWaitNs));
      if (!frame) {
        continue;
      }
      // Sizing and writing must read the same bytes, and a peer can still write a committed slot.
      // A frame with fields in its publisher's arena is copied with them, while it is held.
      try {
        if (gpu_) {
          // A GPU memory channel: the aux and this subscriber's copy of the payload, one message.
          type_.with_data(frame, bytes);
        } else if (!flux::in_arena(frame)) {
          const auto * data = static_cast<const std::uint8_t *>(frame.data());
          bytes.assign(data, data + frame.size());
        } else {
          type_.inline_arena(frame, bytes);
        }
      } catch (const flux::Error &) {
        ++unreadable_;
        continue;
      }
      frame.release();
      try {
        const std::size_t n = type_.cdr_size(bytes.data(), bytes.size());
        msg.reserve(n);
        auto & raw = msg.get_rcl_serialized_message();
        raw.buffer_length =
          type_.write_cdr(bytes.data(), bytes.size(), raw.buffer, raw.buffer_capacity);
      } catch (const flux::Error &) {
        // A frame that disagrees with its schema is a wrong message, not the end of the channel.
        ++unreadable_;
        continue;
      }
      pub_->publish(msg);
      ++published_;
    }
  }

  std::uint64_t fingerprint_;
  std::string signpost_;
  bool gpu_;
  flux::Schemas::Type type_;
  RelayQos qos_;
  flux::Subscription sub_;
  std::shared_ptr<rclcpp::GenericPublisher> pub_;
  std::atomic<bool> stop_{false};
  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> unreadable_{0};
  std::string failure_;
  std::atomic<bool> failed_{false};
  std::thread thread_;
};

auto own(const rclcpp::Node & node, const rclcpp::TopicEndpointInfo & info) -> bool
{
  return info.node_name() == node.get_name() && info.node_namespace() == node.get_namespace();
}

// What the ROS 2 subscriptions of a topic outside the bridge ask for.
struct Asked
{
  bool reliable = false;
  bool transient_local = false;
};

// Empty unless someone other than the bridge subscribes and nobody else publishes: a publisher's
// own ROS 2 mirror already serves the topic, and a second publisher would hand every frame over
// twice.
auto wanted(const rclcpp::Node & node, const std::string & topic) -> std::optional<Asked>
{
  std::optional<Asked> asked;
  for (const auto & info : node.get_subscriptions_info_by_topic(topic)) {
    if (own(node, info)) {
      continue;
    }
    const rclcpp::QoS & q = info.qos_profile();
    Asked & a = asked ? *asked : asked.emplace();
    a.reliable = a.reliable || q.reliability() == rclcpp::ReliabilityPolicy::Reliable;
    a.transient_local =
      a.transient_local || q.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  }
  if (!asked) {
    return std::nullopt;
  }
  for (const auto & info : node.get_publishers_info_by_topic(topic)) {
    if (!own(node, info)) {
      return std::nullopt;
    }
  }
  return asked;
}

// The policies given on the command line; an empty one follows the subscribers. The names and
// values are those of `ros2 topic pub` and `ros2 topic echo`, with `auto` added.
struct QosOptions
{
  std::optional<bool> reliable;
  std::optional<bool> transient_local;
  std::size_t depth = 1;

  [[nodiscard]] auto choose(const Asked & a) const -> RelayQos
  {
    RelayQos q;
    q.depth = depth;
    q.transient_local = transient_local.value_or(a.transient_local);
    // Cyclone DDS and Fast DDS hand kept messages to a late joiner only over reliable.
    q.reliable = reliable.value_or(a.reliable || q.transient_local);
    return q;
  }
};

class Bridge
{
public:
  Bridge(rclcpp::Node & node, const QosOptions & qos) : node_(&node), qos_(qos) {}

  void tick()
  {
    std::map<std::string, flux::Topic> bridgeable;
    std::set<std::string> seen;
    for (flux::Topic & t : flux::enumerate_topics()) {
      if (!t.key_exact) {
        continue;
      }
      seen.insert(t.signpost);
      const bool valid = flux_bridge::is_ros_topic_name(t.key);
      if (!valid || (!schemas_.contains(t.fingerprint) && !schemas_.contains_gpu(t.fingerprint))) {
        // Reported once while the signpost lasts, and its segment is not looked at again.
        if (!reported_.count(t.signpost) && flux::read_channel_stats(t.signpost).live) {
          reported_.insert(t.signpost);
          report_unrelayable(t, valid);
        }
        continue;
      }
      const flux::ChannelStats stats = flux::read_channel_stats(t.signpost);
      if (!stats.live) {
        continue;
      }
      if (const auto out = left_out_.find(t.signpost); out != left_out_.end()) {
        if (out->second == stats.epoch) {
          continue;
        }
        left_out_.erase(out);  // a new publisher: tried again
      }
      bridgeable.emplace(t.key, std::move(t));
    }
    for (auto it = reported_.begin(); it != reported_.end();) {
      it = seen.count(*it) ? std::next(it) : reported_.erase(it);
    }
    for (auto it = left_out_.begin(); it != left_out_.end();) {
      it = seen.count(it->first) ? std::next(it) : left_out_.erase(it);
    }
    for (auto it = relays_.begin(); it != relays_.end();) {
      if (const std::string * why = it->second->failure()) {
        left_out(it->first, it->second->signpost(), *why);
        it = relays_.erase(it);
        continue;
      }
      const auto now = bridgeable.find(it->first);
      // A publisher that came back under another type within one poll is a new channel.
      const std::optional<Asked> asked =
        now != bridgeable.end() && now->second.fingerprint == it->second->fingerprint()
          ? wanted(*node_, it->first)
          : std::nullopt;
      if (asked) {
        // Never weaker while it has subscribers, so a subscriber that leaves changes nothing.
        const RelayQos q = it->second->qos().with(qos_.choose(*asked));
        if (!q.same(it->second->qos())) {
          // A DDS publisher's QoS is fixed when it is made, so the relay is made anew.
          it->second.reset();
          try {
            it->second = make(now->second, q);
          } catch (const std::exception & e) {
            left_out(it->first, now->second.signpost, e.what());
            it = relays_.erase(it);
            continue;
          }
          RCLCPP_INFO(
            node_->get_logger(), "%s: made anew as %s", it->first.c_str(), q.text().c_str());
        }
        ++it;
        continue;
      }
      it->second->stop();
      RCLCPP_INFO(
        node_->get_logger(), "%s: stopped after %llu frames, %llu unreadable", it->first.c_str(),
        static_cast<unsigned long long>(it->second->published()),    // NOLINT(runtime/int)
        static_cast<unsigned long long>(it->second->unreadable()));  // NOLINT(runtime/int)
      it = relays_.erase(it);
    }
    for (const auto & [key, topic] : bridgeable) {
      if (relays_.count(key) || left_out_.count(topic.signpost)) {
        continue;
      }
      const std::optional<Asked> asked = wanted(*node_, key);
      if (!asked) {
        continue;
      }
      const RelayQos q = qos_.choose(*asked);
      std::unique_ptr<Relay> relay;
      try {
        relay = make(topic, q);
      } catch (const std::exception & e) {
        left_out(key, topic.signpost, e.what());
        continue;
      }
      RCLCPP_INFO(
        node_->get_logger(), "%s: relaying as %s (%s)", key.c_str(), relay->ros_type().c_str(),
        q.text().c_str());
      relays_.emplace(key, std::move(relay));
    }
  }

  [[nodiscard]] auto types() const noexcept -> std::size_t { return schemas_.size(); }

private:
  auto make(const flux::Topic & topic, const RelayQos & q) -> std::unique_ptr<Relay>
  {
    const bool gpu = !schemas_.contains(topic.fingerprint);
    const flux::Schemas::Type type =
      gpu ? schemas_.at_gpu(topic.fingerprint) : schemas_.at(topic.fingerprint);
    return std::make_unique<Relay>(*node_, topic, type, gpu, q);
  }

  // Tried again once its publisher restarts; the other channels keep relaying.
  void left_out(const std::string & key, const std::string & signpost, const std::string & why)
  {
    left_out_[signpost] = flux::read_channel_stats(signpost).epoch;
    RCLCPP_ERROR(
      node_->get_logger(), "%s: not relayed until its publisher restarts: %s", key.c_str(),
      why.c_str());
  }

  void report_unrelayable(const flux::Topic & t, bool valid_name) const
  {
    if (!valid_name) {
      RCLCPP_WARN(
        node_->get_logger(), "a channel whose key is not a ROS topic name is not relayed");
      return;
    }
    RCLCPP_INFO(
      node_->get_logger(), "%s: no installed message type has fingerprint 0x%016llx", t.key.c_str(),
      static_cast<unsigned long long>(t.fingerprint));  // NOLINT(runtime/int)
  }

  rclcpp::Node * node_;
  QosOptions qos_;
  flux::Schemas schemas_;
  std::map<std::string, std::unique_ptr<Relay>> relays_;
  // Signposts of live channels already reported as not relayable.
  std::set<std::string> reported_;
  // Signposts of channels that refused a relay, with the publisher epoch that refused.
  std::map<std::string, std::uint32_t> left_out_;
};

struct Options
{
  std::chrono::duration<double> poll{1.0};
  QosOptions qos;
};

// The value of `name` at args[i], given as `name VALUE` or `name=VALUE`; i moves to the last
// argument read. Empty when args[i] is another argument.
auto value_of(const std::vector<std::string> & args, std::size_t & i, std::string_view name)
  -> std::optional<std::string>
{
  const std::string & a = args[i];
  if (a.size() > name.size() && a.compare(0, name.size(), name) == 0 && a[name.size()] == '=') {
    return a.substr(name.size() + 1);
  }
  if (a != name) {
    return std::nullopt;
  }
  if (i + 1 >= args.size()) {
    throw std::invalid_argument("argument " + std::string(name) + ": expected one argument");
  }
  return args[++i];
}

auto invalid_choice(std::string_view option, const std::string & text, std::string_view choices)
  -> std::invalid_argument
{
  return std::invalid_argument(
    "argument " + std::string(option) + ": invalid choice: '" + text + "' (choose from " +
    std::string(choices) + ")");
}

// A transient_local relay keeps depth messages in the bridge's memory: 1 MiB messages at 1000 hold
// about 1 GiB.
constexpr std::int64_t kMaxDepth = 1000;

// A decimal whole number from 1 to kMaxDepth.
auto depth_of(const std::string & text) -> std::size_t
{
  std::int64_t v = 0;
  const char * end = text.data() + text.size();
  const auto [at, ec] = std::from_chars(text.data(), end, v);
  if (text.empty() || ec == std::errc::invalid_argument || at != end) {
    throw std::invalid_argument("argument --qos-depth: Expects an integer");
  }
  if (ec == std::errc::result_out_of_range || v < 1 || v > kMaxDepth) {
    throw std::invalid_argument(
      "argument --qos-depth: Value must be from 1 to " + std::to_string(kMaxDepth));
  }
  return static_cast<std::size_t>(v);
}

// Empty for -h: the usage goes to stdout and the bridge does not start.
auto parse(const std::vector<std::string> & args) -> std::optional<Options>
{
  Options o;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string & a = args[i];
    if (a == "-h" || a == "--help") {
      return std::nullopt;
    }
    if (const auto v = value_of(args, i, "--poll")) {
      o.poll = std::chrono::duration<double>(flux_bridge::positive_number("--poll", *v));
    } else if (const auto r = value_of(args, i, "--qos-reliability")) {
      if (*r == "auto") {
        o.qos.reliable.reset();
      } else if (*r == "best_effort" || *r == "reliable") {
        o.qos.reliable = *r == "reliable";
      } else {
        throw invalid_choice("--qos-reliability", *r, "'auto', 'best_effort', 'reliable'");
      }
    } else if (const auto d = value_of(args, i, "--qos-durability")) {
      if (*d == "auto") {
        o.qos.transient_local.reset();
      } else if (*d == "volatile" || *d == "transient_local") {
        o.qos.transient_local = *d == "transient_local";
      } else {
        throw invalid_choice("--qos-durability", *d, "'auto', 'volatile', 'transient_local'");
      }
    } else if (const auto n = value_of(args, i, "--qos-depth")) {
      o.qos.depth = depth_of(*n);
    } else {
      throw std::invalid_argument("unknown argument " + a);
    }
  }
  return o;
}

}  // namespace

auto main(int argc, char ** argv) -> int
{
  // Signals are taken here, not by rclcpp, so relays stop before the context they publish on.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { g_stop = true; });
  std::signal(SIGTERM, [](int) { g_stop = true; });
  std::optional<Options> options;
  try {
    options = parse(rclcpp::remove_ros_arguments(argc, argv));
  } catch (const std::exception & e) {
    std::cerr << e.what() << "\n" << kUsage;
    rclcpp::shutdown();
    return 2;
  }
  if (!options) {
    std::cout << kUsage;
    rclcpp::shutdown();
    return 0;
  }

  int rc = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>(kNodePrefix + std::to_string(getpid()));
    Bridge bridge(*node, options->qos);
    RCLCPP_INFO(node->get_logger(), "%zu installed message type(s) can be relayed", bridge.types());
    while (!g_stop) {
      bridge.tick();
      for (auto waited = std::chrono::duration<double>(0); waited < options->poll && !g_stop;
           waited += std::chrono::milliseconds(50)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << "\n";
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
