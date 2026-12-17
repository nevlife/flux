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

// Each: every frame once, the oldest not run with. Latest: the newest, in every run.
enum class JoinMode {
  Each,
  Latest,
};

struct JoinInput
{
  // Implicit: a list of subscriptions is a list of Each inputs.
  JoinInput(Subscription * s, JoinMode m = JoinMode::Each) : sub(s), mode(m) {}
  Subscription * sub;
  JoinMode mode;
};

// One callback over several subscriptions, given one frame of each in the order of `inputs`: of
// an Each input the oldest it has not run with, of a Latest input the newest. It runs once every
// Each input has such a frame and every Latest input has had one. A frame moved out keeps its
// slot; a Latest frame moved out is given up, and that input waits for its next. No stamps are
// compared. The inputs are subscriptions made without a callback, all served by one executor
// thread: add them together with Executor::add(Join &), PartitionedExecutor::add(Join &, group)
// or add_to_callback_group(), and to nothing else. Every input and the callback outlive that
// executor.
class Join
{
public:
  using Callback = std::function<void(std::vector<Frame> &)>;

  // Throws Error with Status::InvalidArgument for fewer than two inputs, none of them Each, one
  // given twice, or one with a callback of its own.
  Join(std::vector<JoinInput> inputs, Callback cb);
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

  static auto modes(const std::vector<JoinInput> & inputs) -> std::vector<bool>;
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
