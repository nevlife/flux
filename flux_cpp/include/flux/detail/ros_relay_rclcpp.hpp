#ifndef FLUX_DETAIL_ROS_RELAY_RCLCPP_HPP
#define FLUX_DETAIL_ROS_RELAY_RCLCPP_HPP

#include "flux/detail/ros_relay.hpp"

#include <rclcpp/node_interfaces/node_graph_interface.hpp>
#include <rclcpp/qos.hpp>

#include <cstddef>
#include <optional>
#include <vector>

// The relay rules of ros_relay.hpp in rclcpp's terms, for the C++ callers.
namespace flux::detail
{

inline auto ros_qos(const RelayQos & q) -> rclcpp::QoS
{
  rclcpp::QoS r(q.depth);
  if (q.reliable) {
    r.reliable();
  } else {
    r.best_effort();
  }
  if (q.transient_local) {
    r.transient_local();
  } else {
    r.durability_volatile();
  }
  return r;
}

// The depth a keep-all QoS is relayed at, ROS 2's default: flux has no keep-all, and rclcpp's
// KeepAll has a depth of 0 where rclpy's has 10. Python's mirror uses the same number.
inline constexpr std::size_t kKeepAllDepth = 10;

// A QoS given by the caller: nothing follows the subscribers.
inline auto fixed_policy(const rclcpp::QoS & q) -> RelayPolicy
{
  RelayPolicy p;
  p.reliable = q.reliability() == rclcpp::ReliabilityPolicy::Reliable;
  p.transient_local = q.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  p.depth = q.history() == rclcpp::HistoryPolicy::KeepAll ? kKeepAllDepth : q.depth();
  return p;
}

// What the subscriptions in `infos` ask for; empty when there are none.
inline auto request_of(const std::vector<rclcpp::TopicEndpointInfo> & infos)
  -> std::optional<RosRequest>
{
  std::optional<RosRequest> r;
  for (const auto & info : infos) {
    const rclcpp::QoS & q = info.qos_profile();
    (r ? *r : r.emplace())
      .add(
        q.reliability() == rclcpp::ReliabilityPolicy::Reliable,
        q.durability() == rclcpp::DurabilityPolicy::TransientLocal);
  }
  return r;
}

}  // namespace flux::detail

#endif  // FLUX_DETAIL_ROS_RELAY_RCLCPP_HPP
