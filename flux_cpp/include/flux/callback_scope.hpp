#ifndef FLUX_CALLBACK_SCOPE_HPP
#define FLUX_CALLBACK_SCOPE_HPP

#include "flux.h"

#include <exception>

namespace flux
{

// A callback flux does not run itself, such as a callback of an rclcpp executor or a loop of a
// thread of one's own: the frames publishers with commit_after_callback make on this thread while
// it lives are published when it ends, in the order made, and dropped when it ends by an
// exception. flux's executors open one around every callback they run. One inside another adds
// to the outer one, which decides.
class CallbackScope
{
public:
  CallbackScope() noexcept : open_(flux_callback_begin()) {}
  ~CallbackScope()
  {
    if (open_) {
      flux_callback_end(std::uncaught_exceptions() == uncaught_);
    }
  }
  CallbackScope(const CallbackScope &) = delete;
  auto operator=(const CallbackScope &) -> CallbackScope & = delete;
  CallbackScope(CallbackScope &&) = delete;
  auto operator=(CallbackScope &&) -> CallbackScope & = delete;

private:
  bool open_;
  int uncaught_ = std::uncaught_exceptions();
};

}  // namespace flux

#endif  // FLUX_CALLBACK_SCOPE_HPP
