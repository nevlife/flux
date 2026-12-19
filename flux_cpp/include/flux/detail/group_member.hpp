#ifndef FLUX_DETAIL_GROUP_MEMBER_HPP
#define FLUX_DETAIL_GROUP_MEMBER_HPP

#include "flux/detail/executor.hpp"
#include "flux/node_ref.hpp"

#include <rclcpp/callback_group.hpp>
#include <rclcpp/waitable.hpp>

#include <rclcpp/version.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace flux::detail
{

// A flux source as a member of a callback group, so that the flux executor serving the group
// finds it (flux::Executor::bridge_group). To rclcpp it is a waitable that is never ready: an
// rclcpp executor serving the group logs once that nothing delivers the source.
class GroupMember final : public rclcpp::Waitable
{
public:
  GroupMember(Source & src, std::int32_t priority, std::string topic)
  : src_(src), priority_(priority), topic_(std::move(topic))
  {
  }

  [[nodiscard]] auto source() const noexcept -> Source & { return src_; }
  [[nodiscard]] auto priority() const noexcept -> std::int32_t { return priority_; }
  void served() noexcept { served_ = true; }

  void add_to_wait_set(rcl_wait_set_t &) override { refuse_outside_flux(); }
  auto is_ready(const rcl_wait_set_t &) -> bool override { return false; }
  void execute(const std::shared_ptr<void> &) override {}
  auto take_data() -> std::shared_ptr<void> override { return nullptr; }
  auto take_data_by_entity_id(std::size_t) -> std::shared_ptr<void> override { return nullptr; }
#if RCLCPP_VERSION_MAJOR >= 29
  [[nodiscard]] auto get_timers() const -> std::vector<std::shared_ptr<rclcpp::TimerBase>> override
  {
    return {};
  }
#endif
  void set_on_ready_callback(std::function<void(std::size_t, int)>) override
  {
    refuse_outside_flux();
  }
  void clear_on_ready_callback() override {}

  // Set on a thread while a flux executor runs on it. Each copy of flux_cpp has its own, as a
  // component library links one, so served() is what settles it once the member is bridged.
  static auto in_flux_executor() noexcept -> bool &;

private:
  void refuse_outside_flux();

  Source & src_;
  std::int32_t priority_;
  std::string topic_;
  std::atomic<bool> served_{false};
  std::atomic<bool> warned_{false};
};

// Adds `src` to `group`, or to the node's default group when it is null.
auto join_group(
  const NodeRef & node, Source & src, const std::string & topic,
  const rclcpp::CallbackGroup::SharedPtr & group,
  std::int32_t priority) -> std::shared_ptr<GroupMember>;

}  // namespace flux::detail

#endif  // FLUX_DETAIL_GROUP_MEMBER_HPP
