#ifndef FLUX_DETAIL_EXECUTOR_HPP
#define FLUX_DETAIL_EXECUTOR_HPP

#include "flux.h"
#include "flux/callback_scope.hpp"
#include "flux/channel.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace flux::detail
{

// How often what tells no executor of itself is looked at: a future completed on another thread, a
// timer on a clock that can jump, a group its owners dropped (PartitionedExecutor).
inline constexpr std::int64_t kPollNs = 100'000'000;

// Registered by address, so neither copied nor moved.
class Source
{
public:
  Source() = default;
  virtual ~Source() = default;
  Source(const Source &) = delete;
  auto operator=(const Source &) -> Source & = delete;
  Source(Source &&) = delete;
  auto operator=(Source &&) -> Source & = delete;
  // False while there is nothing to attach to yet.
  virtual auto attach() -> bool = 0;
  // False when no frame was there. `hook` is the executor's on_callback(), empty for none; a
  // source of flux_cpp runs its callback through it (call_hooked).
  virtual auto deliver_one(const CallbackHook & hook) -> bool = 0;
  // Null until attached.
  [[nodiscard]] virtual auto channel() const -> const Channel * = 0;
  // While channel() is null: the watch whose publisher ends the wait, armed by the last attach.
  // Without one, an unattached source is retried every 100 ms.
  [[nodiscard]] virtual auto watch() const -> const Watch * { return nullptr; }
  // The endpoint flux_trace_endpoint_init named, for trace events.
  [[nodiscard]] virtual auto endpoint() const -> const void * { return nullptr; }
  // True when due() is to be asked; fixed before the source is added.
  [[nodiscard]] virtual auto timed() const -> bool { return false; }
  // CLOCK_MONOTONIC ns at which deliver_one is called even with no frame ready; negative: none.
  [[nodiscard]] virtual auto due() const -> std::int64_t { return -1; }
};

// A call_hooked() of this thread that has not returned. run() looks for its own among them, so a
// copy kept past the call, or called on another thread, finds none and reads nothing of the call.
struct HookCall
{
  std::uint64_t id;
  HookCall * outer;
  void * callback;
  void (*invoke)(void *);
  bool ran;
};
struct HookCalls
{
  HookCall * open = nullptr;
  std::uint64_t made = 0;
};
inline auto hook_calls() noexcept -> HookCalls &
{
  thread_local HookCalls calls;
  return calls;
}

inline void run_hooked(const HookCall * call, std::uint64_t id)
{
  HookCall * open = hook_calls().open;
  while (open != nullptr && (open != call || open->id != id)) {
    open = open->outer;
  }
  if (open == nullptr) {
    throw std::logic_error("flux: run() is called on the hook's thread while its hook runs");
  }
  if (open->ran) {
    throw std::logic_error("flux: a callback hook called run() twice");
  }
  open->ran = true;
  open->invoke(open->callback);
}

// Runs `callback` through `hook`, as CallbackHook says. `run` captures 16 bytes, which
// std::function keeps without allocating.
template <class F>
void call_hooked(
  const CallbackHook & hook, const Frame * frames, std::size_t count, std::size_t latest,
  F & callback)
{
  HookCalls & calls = hook_calls();
  HookCall call{
    ++calls.made, calls.open, &callback, [](void * f) { (*static_cast<F *>(f))(); }, false};
  calls.open = &call;
  const std::function<void()> run = [c = &call, id = call.id] { run_hooked(c, id); };
  try {
    hook(frames, count, latest, run);
  } catch (...) {
    calls.open = call.outer;
    throw;
  }
  calls.open = call.outer;
}

// Stop, interrupt and wake from any thread.
class ExecutorHandle
{
public:
  void stop() const noexcept { flux_handle_stop(h_.get()); }
  // Ends the current wait, not the loop.
  void interrupt() const noexcept { flux_handle_interrupt(h_.get()); }
  // Breaks the wait so a pass runs.
  void wake() const noexcept { flux_handle_wake(h_.get()); }
  [[nodiscard]] auto is_spinning() const noexcept -> bool
  {
    return flux_handle_is_spinning(h_.get());
  }

private:
  friend class Executor;
  struct Free
  {
    void operator()(flux_handle * h) const noexcept { flux_handle_free(h); }
  };
  explicit ExecutorHandle(flux_handle * h) : h_(h, Free{}) {}
  std::shared_ptr<flux_handle> h_;
};

// An exception from a source or on_pass is rethrown from the call that ran it.
class Executor
{
public:
  Executor() : st_(std::make_unique<State>())
  {
    require_abi();
    check(flux_executor_new(&ex_));
  }
  ~Executor() { flux_executor_free(ex_); }
  Executor(Executor &&) = delete;
  auto operator=(Executor &&) -> Executor & = delete;
  Executor(const Executor &) = delete;
  auto operator=(const Executor &) -> Executor & = delete;

  // Not owned: called by add(), spin(), dispatch(), wait_for_work() and ready(), which `src`
  // outlives; never by the destructor. Equal priorities take turns. Not while spinning.
  void add(Source & src, std::int32_t priority = 0)
  {
    st_->entries.push_back(std::make_unique<Entry>(Entry{&src, st_.get()}));
    const flux_source s{
      sizeof(flux_source),
      st_->entries.back().get(),
      &call<&Source::attach>,
      &deliver_cb,
      &channel_cb,
      nullptr,
      &watch_cb,
      src.endpoint(),
      src.timed() ? &due_cb : nullptr};
    check(flux_executor_add(ex_, &s, priority));
  }
  [[nodiscard]] auto size() const noexcept -> std::size_t { return flux_executor_size(ex_); }

  void set_pass_budget(std::uint32_t n) { check(flux_executor_set_pass_budget(ex_, n)); }
  [[nodiscard]] auto pass_budget() const noexcept -> std::uint32_t
  {
    return flux_executor_pass_budget(ex_);
  }
  // The last pass may have left frames: its budget, a yield or a failed callback ended it.
  [[nodiscard]] auto has_more() const noexcept -> bool { return flux_executor_has_more(ex_); }
  // Work the next pass would find, read without a syscall.
  [[nodiscard]] auto ready() const noexcept -> bool { return flux_executor_ready(ex_); }

  // Given to every source's deliver_one(); empty: none. Not while spinning.
  void on_callback(CallbackHook hook) { st_->hook = std::move(hook); }

  // Runs after every pass of spin.
  void on_pass(std::function<void()> f)
  {
    st_->on_pass = std::move(f);
    check(flux_executor_on_pass(ex_, &on_pass_cb, st_.get()));
  }

  auto dispatch() -> std::size_t
  {
    std::size_t n = 0;
    run(flux_executor_dispatch(ex_, &n));
    return n;
  }
  // `yield_now() -> bool` is asked between callbacks, never before the first. It must not throw.
  template <class F>
  auto dispatch(F & yield_now) -> std::size_t
  {
    std::size_t n = 0;
    const auto ask = [](void * ctx) noexcept -> bool { return (*static_cast<F *>(ctx))(); };
    run(flux_executor_dispatch_yielding(ex_, ask, &yield_now, &n));
    return n;
  }
  // Readable while dispatch() has something to do: an event loop polls it and calls dispatch(),
  // and wait_for_work() and spin() are then not needed. Closed with the executor. Its first call
  // starts a thread.
  [[nodiscard]] auto fd() -> int
  {
    std::int32_t fd = -1;
    check(flux_executor_fd(ex_, &fd));
    return fd;
  }

  // Never overlapping a dispatch. A negative timeout waits forever.
  void wait_for_work(std::int64_t timeout_ns) { run(flux_executor_wait_for_work(ex_, timeout_ns)); }
  void spin(std::int64_t tick_ns = FLUX_DEFAULT_TICK_NS) { run(flux_executor_spin(ex_, tick_ns)); }
  // Also ends when `run_flag` turns false.
  void spin(std::atomic<bool> & run_flag, std::int64_t tick_ns = FLUX_DEFAULT_TICK_NS)
  {
    static_assert(
      sizeof(std::atomic<bool>) == sizeof(bool) && std::atomic<bool>::is_always_lock_free);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the C side reads it atomically.
    run(flux_executor_spin_while(ex_, reinterpret_cast<bool *>(&run_flag), tick_ns));
  }
  void clear_interrupt() noexcept { flux_executor_clear_interrupt(ex_); }

  [[nodiscard]] auto handle() const -> ExecutorHandle
  {
    return ExecutorHandle(flux_executor_handle(ex_));
  }

private:
  struct State;
  struct Entry
  {
    Source * src;
    State * st;
  };
  struct State
  {
    std::exception_ptr error;
    std::function<void()> on_pass;
    CallbackHook hook;
    std::vector<std::unique_ptr<Entry>> entries;
  };

  // channel() cannot fail the C call, so its exception surfaces once that call returns.
  void run(flux_status s)
  {
    if (st_->error) {
      std::rethrow_exception(std::exchange(st_->error, {}));
    }
    check(s);
  }

  template <bool (Source::*F)()>
  static auto call(void * ctx) noexcept -> std::int32_t
  {
    auto * e = static_cast<Entry *>(ctx);
    try {
      return (e->src->*F)() ? 1 : 0;
    } catch (...) {
      e->st->error = std::current_exception();
      return -1;
    }
  }
  static auto deliver_cb(void * ctx) noexcept -> std::int32_t
  {
    auto * e = static_cast<Entry *>(ctx);
    try {
      return e->src->deliver_one(e->st->hook) ? 1 : 0;
    } catch (...) {
      e->st->error = std::current_exception();
      return -1;
    }
  }
  static auto channel_cb(void * ctx) noexcept -> const flux_channel *
  {
    auto * e = static_cast<Entry *>(ctx);
    try {
      const Channel * ch = e->src->channel();
      return ch ? ch->raw() : nullptr;
    } catch (...) {
      e->st->error = std::current_exception();
      return nullptr;
    }
  }
  static auto watch_cb(void * ctx) noexcept -> const flux_watch *
  {
    auto * e = static_cast<Entry *>(ctx);
    try {
      const Watch * w = e->src->watch();
      return w ? w->raw() : nullptr;
    } catch (...) {
      e->st->error = std::current_exception();
      return nullptr;
    }
  }
  static auto due_cb(void * ctx) noexcept -> std::int64_t
  {
    return static_cast<Entry *>(ctx)->src->due();
  }
  static auto on_pass_cb(void * ctx) noexcept -> std::int32_t
  {
    auto * st = static_cast<State *>(ctx);
    try {
      st->on_pass();
      return 0;
    } catch (...) {
      st->error = std::current_exception();
      return -1;
    }
  }

  flux_executor * ex_ = nullptr;
  std::unique_ptr<State> st_;
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_EXECUTOR_HPP
