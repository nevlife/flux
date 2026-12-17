#include "flux/join.hpp"

#include "flux/detail/group_member.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace flux
{

Join::Join(std::vector<JoinInput> inputs, Callback cb) : frames_(modes(inputs)), cb_(std::move(cb))
{
  if (inputs.size() < 2) {
    throw Error(Status::InvalidArgument, "flux: a join has at least two inputs");
  }
  if (std::none_of(inputs.begin(), inputs.end(), [](const JoinInput & in) {
        return in.mode == JoinMode::Each;
      })) {
    throw Error(
      Status::InvalidArgument, "flux: a join needs an Each input: Latest ones alone never run it");
  }
  for (const JoinInput & in : inputs) {
    Subscription * s = in.sub;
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

auto Join::modes(const std::vector<JoinInput> & inputs) -> std::vector<bool>
{
  std::vector<bool> latest;
  latest.reserve(inputs.size());
  for (const JoinInput & in : inputs) {
    latest.push_back(in.mode == JoinMode::Latest);
  }
  return latest;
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

auto Join::run() -> bool
{
  const bool all = frames_.fill([this](std::size_t i) {
    Subscription & s = *subs_[i];
    Frame f = s.sub_.take_for_executor();
    s.report_refusal();
    return f;
  });
  if (!all) {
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

}  // namespace flux
