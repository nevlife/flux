#ifndef FLUX_SUBSCRIPTION_HPP
#define FLUX_SUBSCRIPTION_HPP

#include "flux/channel.hpp"
#include "flux/detail/executor.hpp"
#include "flux/detail/manifest.hpp"
#include "flux/detail/subscriber.hpp"
#include "flux/node_ref.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

namespace rclcpp
{
class CallbackGroup;
class Context;
}  // namespace rclcpp

namespace flux
{
namespace message_filters
{
template <class Adapter>
class Subscriber;
}
namespace detail
{
class GroupMember;
}
class Join;

// A frame moved out of the callback holds its slot until released, on any thread (QoS max_borrow
// at once). One thread at a time: a second thread's call throws std::logic_error. A topic takes as
// many subscribing processes as its publisher allows (16 unless set); the subscriptions of one
// process share one place. Under an executor, a subscription refused when it attaches is logged
// once and left out until its publisher restarts; the other sources keep running.
// Fields as rclcpp::SubscriptionOptions. A declared `stream` takes precedence over `device`.
struct SubscriptionOptions
{
  Device device = Device::Cpu;
  gpu::Stream stream;
  MemoryPolicy memory = {};
};

class Subscription : public detail::Source
{
public:
  using Callback = std::function<void(Frame &&)>;

  // Throws on a QoS or a stream the channel would refuse, before anything is announced.
  Subscription(
    const NodeRef & node, const std::string & topic, const QoS & qos, Callback callback,
    const SubscriptionOptions & options, std::uint64_t fingerprint = kNoSchema);

  auto take() -> Frame { return sub_.take(); }
  // With no publisher yet it also waits for one. A negative timeout waits forever. Empty once the
  // node's context is shut down, as rclcpp::wait_for_message, and at once while max_borrow views
  // are held.
  auto take_blocking(std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1)) -> Frame;

  // Served by the executor serving `group` (null: default group), which it outlives. Not add()ed.
  void add_to_callback_group(
    const NodeRef & node, const std::shared_ptr<rclcpp::CallbackGroup> & group = nullptr,
    std::int32_t priority = 0);

  [[nodiscard]] auto has_callback() const noexcept -> bool { return static_cast<bool>(cb_); }
  [[nodiscard]] auto attached() const noexcept -> bool { return sub_.attached(); }
  [[nodiscard]] auto topic_name() const noexcept -> const std::string & { return topic_; }
  [[nodiscard]] auto signpost_name() const noexcept -> const std::string &
  {
    return sub_.signpost_name();
  }
  [[nodiscard]] auto qos() const noexcept -> const QoS & { return sub_.qos(); }
  [[nodiscard]] auto lost() const noexcept -> std::uint64_t { return sub_.lost(); }
  // Changes on every re-attach. lost() goes on counting across it.
  [[nodiscard]] auto attach_generation() const noexcept -> std::uint32_t
  {
    return sub_.attach_generation();
  }
  [[nodiscard]] auto resizes() const noexcept -> std::uint64_t { return sub_.resizes(); }
  [[nodiscard]] auto refused() const noexcept -> Refused { return sub_.refused(); }
  // The declared cudaStream_t, as each frame's; null on a host channel.
  [[nodiscard]] auto stream() const noexcept -> void * { return sub_.stream().native(); }
  // The attached publisher's slots: their size, count and aux bytes; 0 while not attached.
  [[nodiscard]] auto slot_size() const noexcept -> std::uint32_t
  {
    return sub_.channel() != nullptr ? sub_.channel()->slot_size() : 0;
  }
  [[nodiscard]] auto slot_count() const noexcept -> std::uint32_t
  {
    return sub_.channel() != nullptr ? sub_.channel()->slot_count() : 0;
  }
  [[nodiscard]] auto aux_size() const noexcept -> std::uint32_t
  {
    return sub_.channel() != nullptr ? sub_.channel()->aux_size() : 0;
  }
  // Why the publisher refused this subscription's attach, empty when it did not. Takes are empty
  // until the publisher restarts.
  [[nodiscard]] auto refusal() const noexcept -> const std::string & { return sub_.refusal(); }
  // Releases that could not wait for the stream, each holding its slot; as of the last take.
  [[nodiscard]] auto fence_failed() const noexcept -> std::uint64_t { return sub_.fence_failed(); }
  [[nodiscard]] auto fence_wait() const noexcept -> gpu::FenceWait { return sub_.fence_wait(); }
  // Bounds each release fence (zero: none); this and the release mode are kept across a re-attach.
  void set_fence_timeout(std::chrono::nanoseconds timeout) noexcept
  {
    sub_.set_fence_timeout(timeout);
  }
  void set_release_mode(gpu::ReleaseMode m) noexcept { sub_.set_release_mode(m); }
  // Refuses a publisher of fewer than n slots, as a message_filters input does. Before serving.
  void require_publisher_slots(std::uint32_t n) { sub_.require_slots(n); }

private:
  // The executor's, through detail::Source: a take of one's own would split the frames.
  auto attach() -> bool override;
  auto deliver_one(const CallbackHook & hook) -> bool override;
  [[nodiscard]] auto channel() const -> const detail::Channel * override { return sub_.channel(); }
  [[nodiscard]] auto watch() const -> const detail::Watch * override { return sub_.watch(); }
  [[nodiscard]] auto endpoint() const -> const void * override { return this; }

  template <class Adapter>
  friend class message_filters::Subscriber;
  friend class Join;

  void report_refusal();

  std::string topic_;
  std::string logger_;
  std::shared_ptr<rclcpp::Context> context_;
  detail::Subscriber sub_;
  Callback cb_;
  detail::Announcement announced_;
  // Last, so it leaves the group first.
  std::shared_ptr<detail::GroupMember> member_;
};

// As rclcpp::create_subscription, with flux's own arguments after rclcpp's.
inline auto create_subscription(
  const NodeRef & node, const std::string & topic, const QoS & qos, Subscription::Callback callback,
  const SubscriptionOptions & options = SubscriptionOptions(),
  std::uint64_t fingerprint = kNoSchema) -> std::shared_ptr<Subscription>
{
  return std::make_shared<Subscription>(
    node, topic, qos, std::move(callback), options, fingerprint);
}

}  // namespace flux

#endif  // FLUX_SUBSCRIPTION_HPP
