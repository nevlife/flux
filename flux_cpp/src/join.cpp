#include "flux/join.hpp"

#include "flux/detail/group_member.hpp"
#include "flux/trace.h"
#include "on_exit.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace flux
{
namespace
{

void trace_inputs(const std::vector<Frame> & frames)
{
  for (const Frame & f : frames) {
    if (f) {
      flux_trace_callback_input(f.trace_channel(), f.ticket());
    }
  }
}

}  // namespace

Join::Join(const std::vector<Subscription *> & each, Callback callback, const JoinOptions & options)
: frames_(each.size(), options.latest.size()),
  key_(options.key),
  sets_(
    each.size(), options.latest.size(), by_key(), options.tolerance,
    options.timeout.value_or(std::chrono::nanoseconds(-1))),
  set_(each.size()),
  cb_(std::move(callback))
{
  const std::vector<Subscription *> & latest = options.latest;
  const std::size_t n = each.size() + latest.size();
  for (std::size_t i = 0; i < n; ++i) {
    Subscription * s = i < each.size() ? each[i] : latest[i - each.size()];
    if (s == nullptr || std::find(subs_.begin(), subs_.end(), s) != subs_.end()) {
      throw Error(Status::InvalidArgument, "flux: a join's input is null or given twice");
    }
    if (s->has_callback()) {
      throw Error(
        Status::InvalidArgument,
        "flux: a join's input is made without a callback; the join's callback runs instead");
    }
    subs_.push_back(s);
    inputs_.push_back(std::make_unique<Input>(*this, *s));
  }
}

Join::~Join() = default;

auto Join::stats() const noexcept -> JoinStats
{
  const flux_join_stats s = sets_.stats();
  return {s.sets, s.timed_out, s.without_publisher, s.late, s.no_key};
}

void Join::add_to_callback_group(
  const NodeRef & node, const std::shared_ptr<rclcpp::CallbackGroup> & group, std::int32_t priority)
{
  if (!members_.empty()) {
    throw std::logic_error("flux: the join is already in a callback group");
  }
  for (std::size_t i = 0; i < inputs_.size(); ++i) {
    members_.push_back(
      detail::join_group(node, *inputs_[i], subs_[i]->topic_name(), group, priority));
  }
}

auto Join::attach(Subscription & sub) -> bool
{
  return sub.attach();
}

auto Join::channel(const Subscription & sub) -> const detail::Channel *
{
  return sub.channel();
}

auto Join::watch(const Subscription & sub) -> const detail::Watch *
{
  return sub.watch();
}

auto Join::take(Subscription & sub) -> Frame
{
  Frame f = sub.sub_.take_for_executor();
  sub.report_refusal();
  return f;
}

auto Join::run(const CallbackHook & hook) -> bool
{
  if (by_key()) {
    return run_set(hook);
  }
  if (!frames_.fill([this](std::size_t i) { return take(*subs_[i]); })) {
    return false;
  }
  sets_.ran();
  // A callback that throws used its frames too: the next run starts from the next ones.
  try {
    trace_inputs(frames_.frames());
    call(hook, frames_.frames());
  } catch (...) {
    frames_.clear();
    throw;
  }
  frames_.clear();
  return true;
}

auto Join::run_set(const CallbackHook & hook) -> bool
{
  std::vector<Frame> & held = frames_.frames();
  sets_.fill([&](std::size_t i) {
    Frame f = take(*subs_[i]);
    if (!f) {
      return false;
    }
    const std::optional<std::uint64_t> key = key_(f);
    if (!key) {
      sets_.no_key();
    } else if (sets_.offer(i, *key, f.publish_ns())) {
      held[i] = std::move(f);
    }
    return true;
  });
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const bool ready = sets_.ready(
    static_cast<std::uint64_t>(std::chrono::nanoseconds(now).count()),
    [this](std::size_t i, bool probe) { return subs_[i]->sub_.publisher_up(probe); });
  if (!ready) {
    return false;
  }
  for (std::size_t i = 0; i < held.size(); ++i) {
    set_[i] = sets_.in_set(i) ? std::move(held[i]) : Frame();
  }
  // Before the callback: one that throws used its frames too.
  sets_.ran();
  const detail::OnExit release([this] {
    for (Frame & f : set_) {
      f = Frame();
    }
  });
  trace_inputs(set_);
  call(hook, set_);
  return true;
}

void Join::call(const CallbackHook & hook, std::vector<Frame> & frames)
{
  if (!hook) {
    cb_(frames);
    return;
  }
  auto callback = [this, &frames] { cb_(frames); };
  detail::call_hooked(hook, frames.data(), frames.size(), frames_.latest_count(), callback);
}

}  // namespace flux
