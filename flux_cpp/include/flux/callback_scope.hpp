#ifndef FLUX_CALLBACK_SCOPE_HPP
#define FLUX_CALLBACK_SCOPE_HPP

#include "flux.h"

#include <cstddef>
#include <exception>
#include <functional>

namespace flux
{

class Frame;

// What an executor's on_callback() calls instead of each flux callback it runs: the frames the
// callback is given, the last `latest` of them a Join's latest inputs (frames a later run is given
// again), and run(), which runs the callback. It must call run() once, on its thread, while it
// runs; a second call, a call from another thread and a call after it returned throw
// std::logic_error. Without a call the callback does not run, and the frames are released as after
// it. Read the frames before run(): the callback may move them out.
using CallbackHook = std::function<void(
  const Frame * frames, std::size_t count, std::size_t latest, const std::function<void()> & run)>;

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
