#ifndef FLUX_JOIN_HPP
#define FLUX_JOIN_HPP

#include "flux/channel.hpp"
#include "flux/detail/executor.hpp"
#include "flux/detail/join.hpp"
#include "flux/node_ref.hpp"
#include "flux/subscription.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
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

// A `latest` input gives each run its newest frame, which may come in several runs, and starts
// none; the first run waits for it. With a `key` a Join pairs frames by number: a stamp in ns or a
// count, growing on every input; none drops the frame. A set is the frames up to `tolerance` past
// its smallest key. It runs once each input has sent its frame or a later one or has no publisher,
// at the latest `timeout` (negative: no limit) after its first publish. A missing frame is empty;
// a late one is dropped. Not both. Python's Join takes them by name, durations in seconds.
struct JoinOptions
{
  std::vector<std::reference_wrapper<Subscription>> latest{};
  std::function<std::optional<std::uint64_t>(const Frame &)> key{};
  std::chrono::nanoseconds tolerance{0};
  std::chrono::nanoseconds timeout{-1};
};

// Join::stats(), from any thread: what a Join did. Without a key only `sets` counts, its runs.
struct JoinStats
{
  std::uint64_t sets{0};
  std::uint64_t timed_out{0};
  std::uint64_t without_publisher{0};
  std::uint64_t late{0};
  std::uint64_t no_key{0};
};

// A key: the header stamp of a frame of `Adapter`, none when it does not read or is negative.
template <class Adapter>
auto stamp_of(const Frame & f) -> std::optional<std::uint64_t>
{
  const typename Adapter::View v(f);
  const std::int64_t sec = v.header__sec();
  const std::uint64_t nanosec = v.header__nanosec();
  if (!v.ok__() || sec < 0) {
    return std::nullopt;
  }
  return static_cast<std::uint64_t>(sec) * 1'000'000'000U + nanosec;
}

// One callback over several subscriptions, given one frame of each: first those of `each`, then
// those of `options.latest`, in their order. The frames of `each` decide when it runs, once per
// set: of every one the oldest it has not run with. A frame moved out keeps its slot; a
// `latest` frame moved out is given up, and that input waits for its next. Without a key, sets pair
// in the order frames came: one missed frame puts every later set off. The inputs have no callback
// and are served by one executor thread: add them together with an executor's add(Join &) or
// add_to_callback_group(), and to nothing else. They and the callback outlive that executor.
class Join
{
public:
  using Callback = std::function<void(std::vector<Frame> &)>;

  // Throws Error, Status::InvalidArgument, for under 2 or over 16 inputs, an empty `each`, one
  // given twice or with a callback of its own, a tolerance or a timeout of zero or more without a
  // key, a negative tolerance, a key with `latest`.
  Join(
    const std::vector<std::reference_wrapper<Subscription>> & each, Callback callback,
    const JoinOptions & options = JoinOptions());
  Join(const Join &) = delete;
  auto operator=(const Join &) -> Join & = delete;
  Join(Join &&) = delete;
  auto operator=(Join &&) -> Join & = delete;
  ~Join();

  [[nodiscard]] auto stats() const noexcept -> JoinStats;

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
    auto deliver_one(const CallbackHook & hook) -> bool override { return join_.run(hook); }
    [[nodiscard]] auto channel() const -> const detail::Channel * override
    {
      return join_.channel(sub_);
    }
    [[nodiscard]] auto watch() const -> const detail::Watch * override { return join_.watch(sub_); }
    [[nodiscard]] auto endpoint() const -> const void * override { return &sub_; }
    [[nodiscard]] auto timed() const -> bool override { return join_.by_key(); }
    [[nodiscard]] auto due() const -> std::int64_t override { return join_.sets_.due(); }

    Join & join_;
    Subscription & sub_;
  };

  static auto attach(Subscription & sub) -> bool;
  static auto channel(const Subscription & sub) -> const detail::Channel *;
  static auto watch(const Subscription & sub) -> const detail::Watch *;
  static auto take(Subscription & sub) -> Frame;
  [[nodiscard]] auto by_key() const noexcept -> bool { return static_cast<bool>(key_); }
  auto run(const CallbackHook & hook) -> bool;
  auto run_set(const CallbackHook & hook) -> bool;
  void call(const CallbackHook & hook, std::vector<Frame> & frames);

  std::vector<Subscription *> subs_;
  std::vector<std::unique_ptr<Input>> inputs_;
  detail::JoinFrames frames_;
  std::function<std::optional<std::uint64_t>(const Frame &)> key_;
  detail::JoinSets sets_;
  std::vector<Frame> set_;  // what a run by key is given; frames_ holds what waits
  Callback cb_;
  // Last, so they leave their group first.
  std::vector<std::shared_ptr<detail::GroupMember>> members_;
};

}  // namespace flux

#endif  // FLUX_JOIN_HPP
