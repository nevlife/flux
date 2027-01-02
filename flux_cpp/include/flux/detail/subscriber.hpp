#ifndef FLUX_DETAIL_SUBSCRIBER_HPP
#define FLUX_DETAIL_SUBSCRIBER_HPP

#include "flux/channel.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

namespace flux::detail
{

// The node-free half of a subscription, shared by the C++ Subscription and the Python binding:
// flux_core's Subscriber. It attaches once a publisher is up, and again after it restarts.
// Misuse throws std::logic_error: a second thread inside it at the same time, a take beside an
// executor's, and one in a forked child.
class Subscriber
{
public:
  // Throws on a QoS or a stream the channel would refuse.
  Subscriber(
    std::string signpost, std::uint64_t fingerprint, const QoS & qos, MemoryPolicy mem,
    gpu::Stream stream = {})
  : signpost_(std::move(signpost)), qos_(qos), stream_(std::move(stream))
  {
    require_abi();
    check(flux_subscriber_create(
      signpost_.c_str(), fingerprint, qos_.q_, static_cast<std::int32_t>(mem), stream_.raw(),
      [](void * self, const char * why) noexcept {
        auto & s = *static_cast<Subscriber *>(self);
        s.refusal_new_ = why != nullptr;
        s.refusal_ = why != nullptr ? why : "";
      },
      this, &s_));
  }
  ~Subscriber() { flux_subscriber_free(s_); }
  Subscriber(const Subscriber &) = delete;
  auto operator=(const Subscriber &) -> Subscriber & = delete;
  Subscriber(Subscriber &&) = delete;
  auto operator=(Subscriber &&) -> Subscriber & = delete;

  // False while no publisher is up. Throws the publisher's refusal.
  auto attach() -> bool
  {
    const flux_status st = flux_subscriber_attach(s_);
    if (st == FLUX_NOT_READY) {
      return false;
    }
    check_use(st);
    return true;
  }

  // Refused once an executor serves this subscription: the two would split its frames. An attach
  // the publisher refuses is empty, with refusal() set, until the publisher restarts.
  auto take() -> Frame { return take(false); }

  // What an executor's sources call. From then on take() and take_blocking() are refused. A
  // refusal leaves this subscription out, so the executor's other sources keep running, until its
  // publisher restarts.
  auto attach_for_executor() -> bool
  {
    bool attached = false;
    check_use(flux_subscriber_attach_served(s_, &attached));
    return attached;
  }
  auto take_for_executor() -> Frame { return take(true); }

  [[nodiscard]] auto refusal() const noexcept -> const std::string & { return refusal_; }
  // Each refusal once, to be logged; null when there is none new.
  auto new_refusal() noexcept -> const std::string *
  {
    return std::exchange(refusal_new_, false) ? &refusal_ : nullptr;
  }

  // With no publisher yet it also waits for one. A negative timeout waits forever. Empty at once
  // while max_borrow views are held. `stop` is asked every 100 ms, and true ends it empty: a futex
  // wait does not see a ROS shutdown or a signal.
  template <class Stop>
  auto take_blocking(std::int64_t timeout_ns, Stop stop) -> Frame
  {
    struct Asked
    {
      Stop * stop;
      std::exception_ptr error;
    } asked{&stop, nullptr};
    Frame v;
    const flux_status st = flux_subscriber_take_blocking(
      s_, timeout_ns,
      [](void * ctx) {
        auto & a = *static_cast<Asked *>(ctx);
        try {
          return static_cast<bool>((*a.stop)());
        } catch (...) {
          a.error = std::current_exception();
          return true;
        }
      },
      &asked, &v.v_);
    if (asked.error) {
      std::rethrow_exception(asked.error);
    }
    check_taken(st);
    return v;
  }
  auto take_blocking(std::int64_t timeout_ns) -> Frame
  {
    return take_blocking(timeout_ns, [] { return false; });
  }

  [[nodiscard]] auto signpost_name() const noexcept -> const std::string & { return signpost_; }
  [[nodiscard]] auto stream() const noexcept -> const gpu::Stream & { return stream_; }
  [[nodiscard]] auto qos() const noexcept -> const QoS & { return qos_; }

  // Any thread may call these, down to release_mode(). The counts are over the subscription's
  // life, but refused(), which is the attached channel's.
  [[nodiscard]] auto attached() const noexcept -> bool { return stats().attached; }
  [[nodiscard]] auto lost() const noexcept -> std::uint64_t { return stats().lost; }
  // Changes on every re-attach.
  [[nodiscard]] auto attach_generation() const noexcept -> std::uint32_t
  {
    return stats().attach_generation;
  }
  // Re-attaches that followed the publisher to larger slots.
  [[nodiscard]] auto resizes() const noexcept -> std::uint64_t { return stats().resizes; }
  // The attached publisher's slots; 0 while not attached.
  [[nodiscard]] auto slot_size() const noexcept -> std::uint32_t { return stats().slot_size; }
  [[nodiscard]] auto slot_count() const noexcept -> std::uint32_t { return stats().slot_count; }
  [[nodiscard]] auto aux_size() const noexcept -> std::uint32_t { return stats().aux_size; }
  [[nodiscard]] auto refused() const noexcept -> Refused { return stats().refused; }
  // As of the last take: releases happen outside any call into the subscription.
  [[nodiscard]] auto fence_failed() const noexcept -> std::uint64_t { return stats().fence_failed; }
  [[nodiscard]] auto fence_wait() const noexcept -> gpu::FenceWait { return stats().fence_wait; }
  // The thread that takes applies it, to this channel and every one after.
  void set_fence_timeout(std::chrono::nanoseconds t) noexcept
  {
    flux_subscriber_set_fence_timeout(
      s_, t.count() > 0 ? static_cast<std::uint64_t>(t.count()) : 0);
  }
  void set_release_mode(gpu::ReleaseMode m) noexcept
  {
    (void)flux_subscriber_set_release_mode(s_, static_cast<std::int32_t>(m));
  }
  [[nodiscard]] auto release_mode() const noexcept -> gpu::ReleaseMode
  {
    return static_cast<gpu::ReleaseMode>(flux_subscriber_release_mode(s_));
  }

  // Only from the thread that takes, as all below: a re-attach replaces the channel. Null while
  // not attached.
  [[nodiscard]] auto channel() const noexcept -> const flux_channel *
  {
    return flux_subscriber_channel(s_);
  }
  // While no channel is attached, what an executor sleeps on until a publisher comes up.
  [[nodiscard]] auto watch() const noexcept -> const flux_watch *
  {
    return flux_subscriber_watch(s_);
  }
  // `probe` also asks whether the attached publisher still runs, which costs syscalls: a dead one
  // stays attached until a take notices.
  [[nodiscard]] auto publisher_up(bool probe) const -> bool
  {
    return flux_subscriber_publisher_up(s_, probe);
  }
  // A publisher's ring of fewer slots is refused, now and at every attach: frames queued in a
  // message_filters input would hold every slot and stall it for good.
  void require_slots(std::uint32_t n) { check_use(flux_subscriber_require_slots(s_, n)); }

private:
  static void check_use(flux_status st)
  {
    if (st == FLUX_IN_USE) {
      throw std::logic_error(flux_last_error());
    }
    check(st);
  }
  static void check_taken(flux_status st)
  {
    if (st != FLUX_NO_FRAME) {
      check_use(st);
    }
  }

  auto take(bool served) -> Frame
  {
    Frame v;
    check_taken(flux_subscriber_take(s_, served, &v.v_));
    return v;
  }

  [[nodiscard]] auto stats() const noexcept -> flux_subscriber_stats
  {
    flux_subscriber_stats c{};
    flux_subscriber_read_stats(s_, &c);
    return c;
  }

  std::string signpost_;
  QoS qos_;
  gpu::Stream stream_;
  // Written only within a call the guard let in (flux_subscriber_create).
  std::string refusal_;
  bool refusal_new_ = false;
  flux_subscriber * s_ = nullptr;
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_SUBSCRIBER_HPP
