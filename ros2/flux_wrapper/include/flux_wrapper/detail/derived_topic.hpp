#ifndef FLUX_WRAPPER_DETAIL_DERIVED_TOPIC_HPP
#define FLUX_WRAPPER_DETAIL_DERIVED_TOPIC_HPP

// Included by publisher.hpp after Publisher, which this uses.
#include "flux_wrapper/executor.hpp"
#include "flux_wrapper/subscription.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

namespace flux_wrapper::detail
{

// A topic made from another on a thread of its own (ImageCompressor, CloudDecimator). The thread
// subscribes to the source with depth 1 and max_borrow 1, so when it falls behind only the latest
// message is used, and each message is used once however many subscribe to the output. On demand,
// it works only while the output topic has a subscriber.
template <class InT, class OutT>
class DerivedTopic
{
public:
  DerivedTopic(const DerivedTopic &) = delete;
  auto operator=(const DerivedTopic &) -> DerivedTopic & = delete;
  DerivedTopic(DerivedTopic &&) = delete;
  auto operator=(DerivedTopic &&) -> DerivedTopic & = delete;

  // Whether messages are being used: always, or on demand while the output has a subscriber.
  [[nodiscard]] auto running() const -> bool
  {
    return !on_demand_.load(std::memory_order_relaxed) || out_->get_subscription_count() != 0;
  }
  [[nodiscard]] auto produced() const noexcept -> std::uint64_t
  {
    return produced_.load(std::memory_order_relaxed);
  }

protected:
  template <class NodeT>
  DerivedTopic(
    NodeT & node, std::string out_topic, const rclcpp::QoS & qos, bool mirror_to_ros,
    bool on_demand)
  : on_demand_(on_demand), topic_(std::move(out_topic)), logger_(node.get_logger())
  {
    PublisherOptions po;
    po.mirror_to_ros = mirror_to_ros;
    out_ = std::make_unique<Publisher<OutT>>(node, topic_, qos, po);
  }
  // The derived class's members are ready: the thread may call use().
  template <class NodeT>
  void start(NodeT & node, const std::string & in_topic, Device input)
  {
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    SubscriptionOptions so;
    so.callback_group = group_;
    so.max_borrow = 1;
    so.device = input;
    in_ = std::make_unique<Subscription<InT>>(
      node, in_topic, rclcpp::QoS(1).best_effort(),
      [this](const View<InT> & v) {
        if (running()) {
          use(v);
        }
      },
      so);
    executor_ = std::make_unique<Executor>();
    executor_->add_callback_group(group_, node.get_node_base_interface());
    thread_ = std::thread([this] { executor_->spin(); });
  }
  // Before the derived class's members go: the thread is joined.
  void stop()
  {
    if (thread_.joinable()) {
      executor_->cancel();
      thread_.join();
    }
  }
  ~DerivedTopic() = default;

  virtual void use(const View<InT> & v) = 0;

  // On the thread: a Loan of the output, published with publish().
  auto loan() -> Loan<OutT> { return out_->loan(); }
  void publish(Loan<OutT> && l)
  {
    if (out_->publish(std::move(l))) {
      produced_.fetch_add(1, std::memory_order_relaxed);
    }
  }
  void set_on_demand(bool on) { on_demand_.store(on, std::memory_order_relaxed); }
  [[nodiscard]] auto on_demand() const noexcept -> bool
  {
    return on_demand_.load(std::memory_order_relaxed);
  }
  [[nodiscard]] auto subscription() const -> const Subscription<InT> & { return *in_; }
  [[nodiscard]] auto topic() const -> const std::string & { return topic_; }
  [[nodiscard]] auto logger() const -> const rclcpp::Logger & { return logger_; }

private:
  std::atomic<bool> on_demand_;
  std::string topic_;
  rclcpp::Logger logger_;
  std::unique_ptr<Publisher<OutT>> out_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::unique_ptr<Subscription<InT>> in_;
  std::unique_ptr<Executor> executor_;
  std::thread thread_;
  std::atomic<std::uint64_t> produced_{0};
};

}  // namespace flux_wrapper::detail

#endif  // FLUX_WRAPPER_DETAIL_DERIVED_TOPIC_HPP
