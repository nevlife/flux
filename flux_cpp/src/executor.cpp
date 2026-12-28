#include "flux/executor.hpp"

#include "flux/detail/group_member.hpp"
#include "on_exit.hpp"

#include <rclcpp/any_executable.hpp>
#include <rclcpp/utilities.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace flux
{

namespace
{

auto since_ns(std::chrono::steady_clock::time_point t0) -> std::int64_t
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0)
    .count();
}

// Hooked again if the address now holds a different entity than the one hooked.
template <class Map, class Ptr>
auto hooked(const Map & map, const Ptr & p) -> bool
{
  const auto it = map.find(p.get());
  return it != map.end() && it->second.lock() == p;
}

template <class Map, class Clear>
void unhook_if(Map & map, const std::unordered_set<const void *> & keep, Clear clear)
{
  for (auto it = map.begin(); it != map.end();) {
    if (keep.count(it->first) != 0) {
      ++it;
      continue;
    }
    if (auto p = it->second.lock()) {
      clear(*p);
    }
    it = map.erase(it);
  }
}

// As rcl_wait does, a timer on active ROS time is left to its clock: the time it reports is ROS
// time, which can run at any rate, and the jump hook pokes once it is due.
template <class Poke>
auto on_ros_time(const rclcpp::TimerBase::SharedPtr & timer, const Poke & poke)
  -> rclcpp::JumpHandler::SharedPtr
{
  const rclcpp::Clock::SharedPtr clock = timer->get_clock();
  if (clock->get_clock_type() != RCL_ROS_TIME) {
    return nullptr;
  }
  rcl_jump_threshold_t any{};
  any.on_clock_change = true;
  any.min_forward.nanoseconds = 1;
  any.min_backward.nanoseconds = -1;
  auto hook = clock->create_jump_callback(
    nullptr,
    [weak = rclcpp::TimerBase::WeakPtr(timer), poke](const rcl_time_jump_t & jump) {
      const auto t = weak.lock();
      if (
        jump.clock_change != RCL_ROS_TIME_NO_CHANGE ||
        (t && t->time_until_trigger() <= std::chrono::nanoseconds(0))) {
        poke(1);
      }
    },
    any);
  // The hook is told only of later steps: a timer the clock made due before it runs now. A
  // canceled timer reports the longest wait.
  if (timer->time_until_trigger() <= std::chrono::nanoseconds(0)) {
    poke(1);
  }
  return hook;
}

}  // namespace

// rclcpp triggers the guard conditions of notify_waitable_ when a node or group is added to this
// executor or taken out, a group is made in an added node, or an entity in a served group: the
// rescan runs on that, not on a timer. Both distributions (rclcpp 28 and 32) trigger them alike.
Executor::Executor()
: rclcpp::Executor(rclcpp::ExecutorOptions()),
  handle_(core_.handle()),
  on_shutdown_(context_->add_on_shutdown_callback([this] { cancel(); }))
{
  notify_waitable_->set_on_ready_callback([h = handle_, r = rescan_](std::size_t, int) {
    r->store(true, std::memory_order_release);
    h.wake();
  });
}

Executor::~Executor()
{
  context_->remove_on_shutdown_callback(on_shutdown_);
  // A hook left behind would wake an executor that no longer exists.
  seen_.clear();
  forget_moved(get_all_callback_groups());
  unhook_unseen();
}

void Executor::add(Subscription & sub, std::int32_t priority)
{
  if (!sub.has_callback()) {
    throw Error(
      Status::InvalidArgument,
      "flux: a Subscription without a callback gives an executor nothing to run; read it with "
      "take() instead");
  }
  add(static_cast<detail::Source &>(sub), priority);
}

// Holds the spin flag while it adds, so a spin() starting meanwhile is refused instead of walking
// the sources being changed.
void Executor::add(detail::Source & src, std::int32_t priority)
{
  if (spinning.exchange(true)) {
    throw std::logic_error("flux: add() while spinning");
  }
  const detail::OnExit release([this] { spinning.store(false); });
  core_.add(src, priority);
}

void Executor::add(Join & join, std::int32_t priority)
{
  for (const auto & input : join.inputs_) {
    add(static_cast<detail::Source &>(*input), priority);
  }
}

void Executor::on_callback(CallbackHook hook)
{
  if (spinning.exchange(true)) {
    throw std::logic_error("flux: on_callback() while spinning");
  }
  const detail::OnExit release([this] { spinning.store(false); });
  if (!hook) {
    throw Error(Status::InvalidArgument, "flux: on_callback() needs a hook");
  }
  if (hooked_) {
    throw Error(Status::InvalidArgument, "flux: the executor already has a callback hook");
  }
  hooked_ = true;
  core_.on_callback(std::move(hook));
}

void Executor::spin()
{
  run(std::chrono::nanoseconds(-1), {});
}

auto Executor::spin_until_future_complete_impl(
  std::chrono::nanoseconds timeout,
  const std::function<std::future_status(std::chrono::nanoseconds)> & wait_for_future)
  -> rclcpp::FutureReturnCode
{
  const auto ready = [&] {
    return wait_for_future(std::chrono::nanoseconds(0)) == std::future_status::ready;
  };
  if (ready()) {
    return rclcpp::FutureReturnCode::SUCCESS;
  }
  return run(timeout, ready);
}

auto Executor::run(std::chrono::nanoseconds timeout, const std::function<bool()> & done)
  -> rclcpp::FutureReturnCode
{
  if (spinning.exchange(true)) {
    throw std::logic_error("flux: spin() while already spinning or in add()");
  }
  detail::GroupMember::in_flux_executor() = true;
  const detail::OnExit reset([this] {
    detail::GroupMember::in_flux_executor() = false;
    stop_ = false;
    core_.clear_interrupt();
    spinning.store(false);
  });

  const auto start = std::chrono::steady_clock::now();
  while (!stop_.load() && rclcpp::ok(context_)) {
    if (rescan_->exchange(false, std::memory_order_acq_rel)) {
      rebridge_ros();
    }
    // A future completed on another thread wakes no one.
    std::int64_t wait = done ? detail::kPollNs : -1;
    if (timeout.count() >= 0) {
      const std::int64_t left = std::max<std::int64_t>(0, timeout.count() - since_ns(start));
      wait = wait < 0 ? left : std::min(wait, left);
    }
    pass(wait);
    if (done && done()) {
      return rclcpp::FutureReturnCode::SUCCESS;
    }
    // After the pass, as in rclcpp: a zero timeout still runs the work that is ready.
    if (timeout.count() >= 0 && since_ns(start) >= timeout.count()) {
      return rclcpp::FutureReturnCode::TIMEOUT;
    }
  }
  return rclcpp::FutureReturnCode::INTERRUPTED;
}

void Executor::spin_once_impl(std::chrono::nanoseconds)
{
  throw Error(
    Status::Unsupported,
    "flux: spin_once() is not supported; use spin() or spin_until_future_complete()");
}

void Executor::spin_some(std::chrono::nanoseconds)
{
  throw Error(
    Status::Unsupported,
    "flux: spin_some() is not supported; use spin() or spin_until_future_complete()");
}

void Executor::spin_all(std::chrono::nanoseconds)
{
  throw Error(
    Status::Unsupported,
    "flux: spin_all() is not supported; use spin() or spin_until_future_complete()");
}

void Executor::cancel()
{
  stop_ = true;
  handle_.interrupt();
}

void Executor::pass(std::int64_t wait_ns)
{
  // The merged wait knows no deadlines, so the nearest ROS timer shortens it.
  const std::int64_t due = next_ros_timeout(wait_ns);
  const bool ready = core_.has_more() || ros_backlog_;
  const auto t0 = std::chrono::steady_clock::now();
  core_.wait_for_work(ready ? 0 : due);

  // ROS work that comes due during the flux callbacks cuts them short, so neither side waits
  // out the other's backlog.
  bool ros_due = false;
  auto yield = [&]() noexcept {
    if (!ros_due) {
      ros_due = ros_ready_->load(std::memory_order_acquire) || (due >= 0 && since_ns(t0) >= due);
    }
    // A cancel ends the pass at the next callback, as it ends the spin at the next pass.
    return ros_due || stop_;
  };
  core_.dispatch(yield);

  const bool woke = ros_ready_->exchange(false, std::memory_order_acq_rel);
  if (woke || ros_backlog_ || ros_due || (due >= 0 && since_ns(t0) >= due)) {
    // After a cancel the ROS work waits for the next spin, as the flux work does.
    ros_backlog_ = stop_ || pump_ros();
  }
}

// Once flux has work the run ends after kTurnNs, so cheap ROS callbacks still drain together but
// a slow one does not hold flux behind it. True when ROS work may be left.
auto Executor::pump_ros() -> bool
{
  int n = 0;
  const auto start = std::chrono::steady_clock::now();
  rclcpp::AnyExecutable any;
  while (n < kRosBudget && !stop_ && rclcpp::ok(context_) &&
         get_next_executable(any, std::chrono::nanoseconds(0))) {
    {
      const CallbackScope scope;
      execute_any_executable(any);
    }
    any = rclcpp::AnyExecutable();
    ++n;
    if (since_ns(start) >= kTurnNs && core_.ready()) {
      return true;
    }
  }
  // The wait that found a new entity only marked rclcpp's wait set for a rebuild: its work, already
  // announced by its hook, runs after the next one.
  return n == kRosBudget || stop_ || entities_need_rebuild_.load();
}

// Every hook replays what arrived before it was set (for a ROS-time timer, that it is already
// due), so nothing waiting is missed.
void Executor::rebridge_ros()
{
  seen_.clear();
  const auto groups = get_all_callback_groups();
  for (const auto & weak : groups) {
    if (auto group = weak.lock()) {
      bridge_group(group);
    }
  }
  forget_moved(groups);
  unhook_unseen();
}

// A group that left for another executor carries that executor's hooks now: clearing them would
// leave it deaf, so its entities are dropped from the maps untouched.
void Executor::forget_moved(const std::vector<rclcpp::CallbackGroup::WeakPtr> & now)
{
  for (const auto & weak : groups_) {
    const auto group = weak.lock();
    if (!group || !group->get_associated_with_executor_atomic().load()) {
      continue;
    }
    const bool ours =
      std::any_of(now.begin(), now.end(), [&](const auto & w) { return w.lock() == group; });
    if (ours) {
      continue;
    }
    group->collect_all_ptrs(
      [&](const rclcpp::SubscriptionBase::SharedPtr & e) { subs_.erase(e.get()); },
      [&](const rclcpp::ServiceBase::SharedPtr & e) { services_.erase(e.get()); },
      [&](const rclcpp::ClientBase::SharedPtr & e) { clients_.erase(e.get()); },
      [&](const rclcpp::TimerBase::SharedPtr & e) { timers_.erase(e.get()); },
      [&](const rclcpp::Waitable::SharedPtr & e) { waitables_.erase(e.get()); });
  }
  groups_ = now;
}

void Executor::bridge_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  const auto poke = [h = handle_, r = ros_ready_](std::size_t) {
    r->store(true, std::memory_order_release);
    h.wake();
  };
  group->collect_all_ptrs(
    [&](const rclcpp::SubscriptionBase::SharedPtr & sub) {
      seen_.insert(sub.get());
      if (hooked(subs_, sub)) {
        return;
      }
      sub->set_on_new_message_callback(poke);
      // Intra-process messages arrive through their own waitable, not the rmw queue.
      if (sub->get_intra_process_waitable() != nullptr) {
        sub->set_on_new_intra_process_message_callback(poke);
      }
      subs_[sub.get()] = sub;
    },
    [&](const rclcpp::ServiceBase::SharedPtr & srv) {
      seen_.insert(srv.get());
      if (hooked(services_, srv)) {
        return;
      }
      srv->set_on_new_request_callback(poke);
      services_[srv.get()] = srv;
    },
    [&](const rclcpp::ClientBase::SharedPtr & cli) {
      seen_.insert(cli.get());
      if (hooked(clients_, cli)) {
        return;
      }
      cli->set_on_new_response_callback(poke);
      clients_[cli.get()] = cli;
    },
    // A timer has no readiness event: next_ros_timeout() serves it, told of a reset.
    [&](const rclcpp::TimerBase::SharedPtr & timer) {
      seen_.insert(timer.get());
      if (hooked(timers_, timer)) {
        return;
      }
      timer->set_on_reset_callback(poke);
      const bool wall = timer->get_clock()->get_clock_type() == RCL_SYSTEM_TIME;
      timers_[timer.get()] = {timer, on_ros_time(timer, poke), wall};
    },
    // Action servers and clients are waitables, and so are flux sources put in the group.
    [&](const rclcpp::Waitable::SharedPtr & wt) {
      if (const auto member = std::dynamic_pointer_cast<detail::GroupMember>(wt)) {
        if (hooked(members_, member)) {
          return;
        }
        core_.add(member->source(), member->priority());
        member->served();
        members_[member.get()] = member;
        return;
      }
      seen_.insert(wt.get());
      if (hooked(waitables_, wt)) {
        return;
      }
      wt->set_on_ready_callback([poke](std::size_t n, int) { poke(n); });
      waitables_[wt.get()] = wt;
    });
}

// Entities whose node or group left this executor: their hooks would wake it for nothing.
void Executor::unhook_unseen()
{
  unhook_if(subs_, seen_, [](rclcpp::SubscriptionBase & s) {
    s.clear_on_new_message_callback();
    if (s.get_intra_process_waitable() != nullptr) {
      s.clear_on_new_intra_process_message_callback();
    }
  });
  unhook_if(services_, seen_, [](rclcpp::ServiceBase & s) { s.clear_on_new_request_callback(); });
  unhook_if(clients_, seen_, [](rclcpp::ClientBase & c) { c.clear_on_new_response_callback(); });
  unhook_if(waitables_, seen_, [](rclcpp::Waitable & w) { w.clear_on_ready_callback(); });
  unhook_if(timers_, seen_, [](rclcpp::TimerBase & t) { t.clear_on_reset_callback(); });
}

// Nothing tells of a jump of the system clock, which rcl_wait misses too: a timer on it, or on ROS
// time while that follows the system clock, is looked at every kPollNs.
auto Executor::next_ros_timeout(std::int64_t limit_ns) -> std::int64_t
{
  std::int64_t best = limit_ns;
  for (const auto & entry : timers_) {
    const auto timer = entry.second.lock();
    if (
      !timer || timer->is_canceled() ||
      (entry.second.jump && timer->get_clock()->ros_time_is_active())) {
      continue;
    }
    const std::int64_t due = timer->time_until_trigger().count();
    std::int64_t wait = due > 0 ? due : 0;
    if (entry.second.wall || entry.second.jump) {
      wait = std::min(wait, detail::kPollNs);
    }
    if (best < 0 || wait < best) {
      best = wait;
    }
  }
  return best;
}

}  // namespace flux
