#include "flux/publisher.hpp"

#include "flux/detail/ros_relay_rclcpp.hpp"
#include "flux/detail/subscriber.hpp"
#include "ros_boundary.hpp"

#include <rclcpp/create_generic_publisher.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node_interfaces/node_graph_interface.hpp>
#include <rclcpp/node_interfaces/node_logging_interface.hpp>
#include <rclcpp/serialized_message.hpp>

#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <optional>
#include <thread>
#include <utility>

namespace flux
{

// A thread rather than an executor source: the mirror must not take a callback group's time,
// and take_blocking parks on the futex, so a mirror with a ROS 2 subscriber but no frames costs
// no CPU. The rules are flux_bridge's relay (detail::RelayLife, detail::RosRelay); what is the
// mirror's own is the thread, the node, and the DDS publisher that exists from mirror_to_ros() on,
// so that flux_bridge leaves the topic to it.
class Publisher::RosMirror
{
public:
  // An empty `qos` follows the topic's ROS 2 subscribers.
  RosMirror(
    const NodeRef & node, const detail::Channel & ch, const std::string & topic,
    const std::string & signpost, std::uint64_t fingerprint, const std::optional<rclcpp::QoS> & qos)
  : topic_(topic),
    node_(node),
    qos_(qos),
    life_(qos_ ? detail::fixed_policy(*qos_) : detail::RelayPolicy{}),
    relay_(
      detail::relay_type(schemas_, ch, fingerprint),
      [signpost, fingerprint](const QoS & q) {
        return std::make_unique<detail::Subscriber>(signpost, fingerprint, q, MemoryPolicy{});
      }),
    logger_(node.logging()->get_logger())
  {
    look();
    thread_ = std::thread([this] { run(); });
  }
  RosMirror(const RosMirror &) = delete;
  auto operator=(const RosMirror &) -> RosMirror & = delete;
  RosMirror(RosMirror &&) = delete;
  auto operator=(RosMirror &&) -> RosMirror & = delete;
  ~RosMirror()
  {
    stop_ = true;
    thread_.join();
  }

private:
  static constexpr std::chrono::milliseconds kPoll{100};

  void look()
  {
    const detail::RelayLife::Step step =
      life_.look(detail::request_of(node_.graph()->get_subscriptions_info_by_topic(topic_)));
    if (step.remake) {
      pub_ = rclcpp::create_generic_publisher(
        node_.topics(), topic_, relay_.ros_type(), qos_ ? *qos_ : detail::ros_qos(life_.qos()));
    }
    relay_.follow(step, life_.qos());
  }

  void run()
  {
    try {
      mirror();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger_, "%s: ROS 2 mirror stopped: %s", topic_.c_str(), e.what());
    }
  }

  void mirror()
  {
    rclcpp::SerializedMessage msg;
    auto & raw = msg.get_rcl_serialized_message();
    const auto stopped = [this] { return stop_.load(); };
    auto due = std::chrono::steady_clock::now() + kPoll;
    while (!stopped()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= due) {
        look();
        due = now + kPoll;
      }
      if (!relay_.attached()) {
        std::this_thread::sleep_until(due);
        continue;
      }
      const std::size_t n = relay_.next(
        std::chrono::duration_cast<std::chrono::nanoseconds>(due - now).count(), stopped,
        [&](std::size_t size) {
          msg.reserve(size);
          return raw.buffer;
        });
      if (n == 0) {
        continue;
      }
      raw.buffer_length = n;
      pub_->publish(msg);
    }
  }

  std::string topic_;
  NodeRef node_;
  std::optional<rclcpp::QoS> qos_;
  Schemas schemas_;
  detail::RelayLife life_;
  detail::RosRelay<detail::Subscriber> relay_;
  std::shared_ptr<rclcpp::GenericPublisher> pub_;
  rclcpp::Logger logger_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

namespace
{

auto config_of(const PublisherOptions & o) -> flux_publisher_config
{
  flux_publisher_config c = flux_publisher_config_default();
  c.alloc = static_cast<std::int32_t>(o.alloc);
  c.slot_size = o.slot_size;
  c.slot_count = o.slot_count;
  c.max_slot_size = o.max_slot_size;
  c.max_slot_count = o.max_slot_count;
  c.max_subscribers = o.max_subscribers;
  c.aux_size = o.aux_size;
  c.alloc_on_subscriber = o.alloc_on_subscriber;
  c.image_slots = static_cast<std::int32_t>(o.image_slots);
  c.image_encoding = static_cast<std::uint32_t>(o.image_encoding);
  c.image_width = o.image_width;
  c.image_height = o.image_height;
  c.growth = static_cast<std::int32_t>(o.growth);
  return c;
}

}  // namespace

Publisher::Publisher(
  const NodeRef & node, const std::string & topic, const PublisherOptions & options,
  std::uint64_t fingerprint)
: node_(node),
  fingerprint_(fingerprint),
  topic_(detail::resolve(node, topic)),
  signpost_(detail::signpost_name(topic_, fingerprint)),
  stream_(options.stream.declared() ? options.stream : gpu::stream_for(options.device)),
  ch_(detail::Channel::create_config(
    signpost_, config_of(options), fingerprint, options.memory, stream_)),
  announced_(detail::announce(node, signpost_, topic_, true))
{
  if (options.commit_after_callback) {
    ch_.set_commit_after_callback(true);
  }
  if (options.concurrent_publish) {
    ch_.set_concurrent_publish(true);
  }
  detail::trace_endpoint(this, node, topic_, signpost_, fingerprint, true);
}

Publisher::~Publisher() = default;

void Publisher::mirror_to_ros(const std::optional<rclcpp::QoS> & qos)
{
  if (!mirror_) {
    mirror_ = std::make_unique<RosMirror>(node_, ch_, topic_, signpost_, fingerprint_, qos);
  }
}

}  // namespace flux
