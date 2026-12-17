#ifndef FLUX_JOIN_HPP
#define FLUX_JOIN_HPP

#include "flux/channel.hpp"
#include "flux/detail/executor.hpp"
#include "flux/detail/join.hpp"
#include "flux/node_ref.hpp"
#include "flux/subscription.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace rclcpp
{
class CallbackGroup;
}

namespace flux
{
namespace detail
{
class GroupMember;
}

class Executor;
class PartitionedExecutor;

// One callback over several subscriptions, given one frame of each: first those of `each`, then
// those of `latest`, in their order. The frames of `each` decide when it runs, once per set: of
// every one the oldest it has not run with. Of a `latest` input it gets the newest, which may come
// in several runs and starts none; the first run waits for it. A frame moved out keeps its slot; a
// `latest` frame moved out is given up, and that input waits for its next. No stamps are compared.
// The inputs are subscriptions made without a callback, all served by one executor thread: add
// them together with Executor::add(Join &), PartitionedExecutor::add(Join &, group) or
// add_to_callback_group(), and to nothing else. Every input and the callback outlive that
// executor.
class Join
{
public:
  using Callback = std::function<void(std::vector<Frame> &)>;

  // Throws Error with Status::InvalidArgument for fewer than two inputs, an empty `each`, an input
  // given twice, or one with a callback of its own.
  Join(const std::vector<Subscription *> & each, Callback cb);
  Join(
    const std::vector<Subscription *> & each, const std::vector<Subscription *> & latest,
    Callback cb);
  Join(const Join &) = delete;
  auto operator=(const Join &) -> Join & = delete;
  Join(Join &&) = delete;
  auto operator=(Join &&) -> Join & = delete;
  ~Join();

  // Every input, as Subscription::add_to_callback_group.
  void add_to_callback_group(
    const NodeRef & node, const std::shared_ptr<rclcpp::CallbackGroup> & group = nullptr,
    std::int32_t priority = 0);

private:
  friend class Executor;
  friend class PartitionedExecutor;

  // One input's place in the executor: the wait on its channel, and a turn to complete the set.
  class Input final : public detail::Source
  {
  public:
    Input(Join & join, Subscription & sub) : join_(join), sub_(sub) {}

  private:
    auto attach() -> bool override { return join_.attach(sub_); }
    auto deliver_one() -> bool override { return join_.run(); }
    [[nodiscard]] auto channel() const -> const detail::Channel * override
    {
      return join_.channel(sub_);
    }
    [[nodiscard]] auto watch() const -> const detail::Watch * override { return join_.watch(sub_); }
    [[nodiscard]] auto endpoint() const -> const void * override { return &sub_; }

    Join & join_;
    Subscription & sub_;
  };

  static auto attach(Subscription & sub) -> bool;
  static auto channel(const Subscription & sub) -> const detail::Channel *;
  static auto watch(const Subscription & sub) -> const detail::Watch *;
  auto run() -> bool;

  std::vector<Subscription *> subs_;
  std::vector<std::unique_ptr<Input>> inputs_;
  detail::JoinFrames frames_;
  Callback cb_;
  // Last, so they leave their group first.
  std::vector<std::shared_ptr<detail::GroupMember>> members_;
};

}  // namespace flux

#endif  // FLUX_JOIN_HPP
