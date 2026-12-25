#ifndef FLUX_NODE_REF_HPP
#define FLUX_NODE_REF_HPP

#include <memory>
#include <utility>

namespace rclcpp::node_interfaces
{
class NodeBaseInterface;
class NodeGraphInterface;
class NodeTopicsInterface;
class NodeLoggingInterface;
class NodeWaitablesInterface;
}  // namespace rclcpp::node_interfaces

namespace flux
{

// rclcpp::Node, rclcpp_lifecycle::LifecycleNode, or any node with their interface getters.
class NodeRef
{
public:
  template <class NodeT, class = decltype(std::declval<NodeT &>().get_node_base_interface())>
  NodeRef(NodeT & node)  // NOLINT(runtime/explicit): Publisher(*this, ...) keeps compiling
  : base_(node.get_node_base_interface()),
    graph_(node.get_node_graph_interface()),
    topics_(node.get_node_topics_interface()),
    logging_(node.get_node_logging_interface()),
    waitables_(node.get_node_waitables_interface())
  {
  }

  [[nodiscard]] auto base() const noexcept
    -> const std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> &
  {
    return base_;
  }
  [[nodiscard]] auto graph() const noexcept
    -> const std::shared_ptr<rclcpp::node_interfaces::NodeGraphInterface> &
  {
    return graph_;
  }
  [[nodiscard]] auto topics() const noexcept
    -> const std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface> &
  {
    return topics_;
  }
  [[nodiscard]] auto logging() const noexcept
    -> const std::shared_ptr<rclcpp::node_interfaces::NodeLoggingInterface> &
  {
    return logging_;
  }
  [[nodiscard]] auto waitables() const noexcept
    -> const std::shared_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> &
  {
    return waitables_;
  }

private:
  std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> base_;
  std::shared_ptr<rclcpp::node_interfaces::NodeGraphInterface> graph_;
  std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface> topics_;
  std::shared_ptr<rclcpp::node_interfaces::NodeLoggingInterface> logging_;
  std::shared_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> waitables_;
};

}  // namespace flux

#endif  // FLUX_NODE_REF_HPP
