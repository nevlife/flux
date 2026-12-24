#include "flux/join.hpp"

#include "flux/detail/group_member.hpp"
#include "on_exit.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace flux
{

Join::Join(const std::vector<Subscription *> & each, Callback cb, const JoinOptions & options)
: Join(each, std::vector<Subscription *>{}, std::move(cb))
{
  const bool timed = options.timeout.count() >= 0;
  if (options.tolerance.count() < 0 || (!options.key && (timed || options.tolerance.count() > 0))) {
    throw Error(
      Status::InvalidArgument,
      "flux: a join's tolerance and timeout need a key, and the tolerance is zero or more");
  }
  if (options.key) {
    key_ = options.key;
    sets_.emplace(each.size(), options.tolerance, options.timeout);
    set_.resize(each.size());
  }
}

Join::Join(
  const std::vector<Subscription *> & each, const std::vector<Subscription *> & latest, Callback cb)
: frames_(each.size(), latest.size()), cb_(std::move(cb))
{
  if (each.empty()) {
    throw Error(
      Status::InvalidArgument,
      "flux: a join needs an input that is not latest: those start no run");
  }
  const std::size_t n = each.size() + latest.size();
  if (n < 2 || n > detail::kMaxJoinInputs) {
    throw Error(
      Status::InvalidArgument,
      ("flux: a join has 2 to " + std::to_string(detail::kMaxJoinInputs) + " inputs").c_str());
  }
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

auto Join::run() -> bool
{
  if (sets_) {
    return run_set();
  }
  if (!frames_.fill([this](std::size_t i) { return take(*subs_[i]); })) {
    return false;
  }
  // A callback that throws used its frames too: the next run starts from the next ones.
  try {
    cb_(frames_.frames());
  } catch (...) {
    frames_.clear();
    throw;
  }
  frames_.clear();
  return true;
}

auto Join::run_set() -> bool
{
  std::vector<Frame> & held = frames_.frames();
  sets_->fill([&](std::size_t i) {
    Frame f = take(*subs_[i]);
    if (!f) {
      return false;
    }
    const std::optional<std::uint64_t> key = key_(f);
    if (key && sets_->offer(i, *key, f.publish_ns())) {
      held[i] = std::move(f);
    }
    return true;
  });
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const bool ready = sets_->ready(
    static_cast<std::uint64_t>(std::chrono::nanoseconds(now).count()),
    [this](std::size_t i, bool probe) { return subs_[i]->sub_.publisher_up(probe); });
  if (!ready) {
    return false;
  }
  for (std::size_t i = 0; i < held.size(); ++i) {
    set_[i] = sets_->in_set(i) ? std::move(held[i]) : Frame();
  }
  // Before the callback: one that throws used its frames too.
  sets_->ran();
  const detail::OnExit release([this] {
    for (Frame & f : set_) {
      f = Frame();
    }
  });
  cb_(set_);
  return true;
}

}  // namespace flux
