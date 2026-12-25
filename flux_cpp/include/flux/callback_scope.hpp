#ifndef FLUX_CALLBACK_SCOPE_HPP
#define FLUX_CALLBACK_SCOPE_HPP

#include "flux.h"

#include <cstddef>
#include <exception>
#include <functional>

namespace flux
{

class Frame;

// Called by an executor instead of each flux callback (on_callback): the callback's frames, the
// last `latest` a Join's latest inputs. Call run() once, on this thread, before returning; other
// calls throw std::logic_error, and no call skips the callback. run() may move the frames out.
using CallbackHook = std::function<void(
  const Frame * frames, std::size_t count, std::size_t latest, const std::function<void()> & run)>;

// For a callback flux does not run: frames that commit_after_callback publishers make on this
// thread meanwhile are published in order when it ends, dropped if by an exception. Nested: the
// outermost decides.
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
