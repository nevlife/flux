#ifndef FLUX_DETAIL_SUBSCRIBER_HPP
#define FLUX_DETAIL_SUBSCRIBER_HPP

#include "flux/channel.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace flux::detail
{

// The node-free half of a subscription, shared by the C++ Subscription and the Python binding.
// Attaches once a publisher is up, and again after it restarts. A second thread inside it at the
// same time is refused with std::logic_error: a re-attach would free the mapping under it.
class Subscriber
{
public:
  // Throws on a QoS or a stream the channel would refuse.
  Subscriber(
    std::string signpost, std::uint64_t fingerprint, const QoS & qos, MemoryPolicy mem,
    gpu::Stream stream = {})
  : signpost_(std::move(signpost)),
    fingerprint_(fingerprint),
    qos_(qos),
    mem_(mem),
    stream_(std::move(stream))
  {
    // The channel is what judges a QoS, and with no publisher yet there is none to ask.
    Channel(1, 2).qos(qos_);
    Channel::check_stream(stream_);
  }

  auto attach() -> bool
  {
    const InUse held(busy_);
    return attach_held();
  }

  // Refused once an executor serves this subscription: the two would split its frames. An attach
  // the publisher refuses is empty, with refusal() set, until the publisher restarts, as under an
  // executor; only misuse throws (std::logic_error).
  auto take() -> Frame
  {
    refuse_if_served();
    const InUse held(busy_);
    if (left_out()) {
      return {};
    }
    try {
      return take_held();
    } catch (const Error & e) {
      refuse(e);
      return {};
    }
  }

  // What an executor's sources call. From then on take() and take_blocking() are refused. A
  // refusal other than NOT_READY leaves this subscription out, so the executor's other sources
  // keep running, until its publisher restarts: then it is tried again.
  auto attach_for_executor() -> bool
  {
    const InUse held(busy_);
    if (left_out()) {
      return false;
    }
    try {
      return attach_held();
    } catch (const Error & e) {
      refuse(e);
      return false;
    }
  }
  auto take_for_executor() -> Frame
  {
    served_.store(true, std::memory_order_relaxed);
    const InUse held(busy_);
    if (left_out()) {
      return {};
    }
    try {
      return take_held();
    } catch (const Error & e) {
      refuse(e);
      return {};
    }
  }
  [[nodiscard]] auto refusal() const noexcept -> const std::string & { return refusal_; }
  // Each refusal once, to be logged; null when there is none new.
  auto new_refusal() noexcept -> const std::string *
  {
    if (refusal_.empty() || refusal_reported_) {
      return nullptr;
    }
    refusal_reported_ = true;
    return &refusal_;
  }

  // With no publisher yet it also waits for one. A negative timeout waits forever. Empty at once
  // while max_borrow views are held. `stop` is asked after each wait of at most kSlice, and true
  // ends it empty: a futex wait does not see a ROS shutdown or a signal.
  template <class Stop>
  auto take_blocking(std::int64_t timeout_ns, Stop stop) -> Frame
  {
    refuse_if_served();
    const InUse held(busy_);
    // Also the attach poll, where a watch is not open yet.
    constexpr auto kSlice = std::chrono::milliseconds(100);
    using Clock = std::chrono::steady_clock;
    const bool unbounded = timeout_ns < 0;
    const auto now = Clock::now();
    const auto deadline = std::chrono::nanoseconds(timeout_ns) < Clock::time_point::max() - now
                            ? now + std::chrono::nanoseconds(timeout_ns)
                            : Clock::time_point::max();
    for (;;) {
      Clock::duration slice = kSlice;
      bool last = false;
      if (!unbounded) {
        const auto left = std::max(deadline - Clock::now(), Clock::duration::zero());
        last = left <= slice;
        slice = std::min(slice, left);
      }
      const auto slice_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(slice).count();
      bool attached = false;
      try {
        attached = !left_out() && attach_held();
        if (attached) {
          refuse_if_inherited();
          Frame v = ch_->take_blocking(slice_ns);
          note();
          if (v) {
            return v;
          }
          drop_if_gone();
          if (ch_ && !ch_->can_borrow()) {
            return {};
          }
        }
      } catch (const Error & e) {
        refuse(e);
        attached = false;
      }
      if (attached) {
        // The slice ran out with no frame; take again.
      } else if (watch_) {
        // The publisher that comes up wakes the watch, which the failed attach armed.
        (void)watch_->wait(slice_ns);
      } else {
        std::this_thread::sleep_for(slice);
      }
      if (last || stop()) {
        return {};
      }
    }
  }
  auto take_blocking(std::int64_t timeout_ns) -> Frame
  {
    return take_blocking(timeout_ns, [] { return false; });
  }

  // These four read copies the taking thread keeps, so any thread may call them.
  [[nodiscard]] auto attached() const noexcept -> bool
  {
    return attached_.load(std::memory_order_relaxed);
  }
  [[nodiscard]] auto signpost_name() const noexcept -> const std::string & { return signpost_; }
  [[nodiscard]] auto stream() const noexcept -> const gpu::Stream & { return stream_; }
  [[nodiscard]] auto qos() const noexcept -> const QoS & { return qos_; }
  // Over the subscription's life: kept across a re-attach and once the publisher is gone.
  [[nodiscard]] auto lost() const noexcept -> std::uint64_t
  {
    return lost_.load(std::memory_order_relaxed);
  }
  // Changes on every re-attach.
  [[nodiscard]] auto attach_generation() const noexcept -> std::uint32_t
  {
    return generation_.load(std::memory_order_relaxed);
  }
  // Re-attaches that followed the publisher to larger slots, over the subscription's life.
  [[nodiscard]] auto resizes() const noexcept -> std::uint64_t
  {
    return resizes_.load(std::memory_order_relaxed);
  }
  [[nodiscard]] auto refused() const noexcept -> Refused
  {
    return {
      refused_[0].load(std::memory_order_relaxed), refused_[1].load(std::memory_order_relaxed),
      refused_[2].load(std::memory_order_relaxed), refused_[3].load(std::memory_order_relaxed),
      refused_[4].load(std::memory_order_relaxed)};
  }
  // Over the subscription's life, as lost(), and as of the last take: releases happen outside
  // any call into the subscription.
  [[nodiscard]] auto fence_failed() const noexcept -> std::uint64_t
  {
    return fence_failed_.load(std::memory_order_relaxed);
  }
  [[nodiscard]] auto fence_wait() const noexcept -> gpu::FenceWait
  {
    gpu::FenceWait w{};
    const std::array<std::uint64_t *, 6> out = {&w.commit_ns,  &w.commit_waits,  &w.commit_max_ns,
                                                &w.release_ns, &w.release_waits, &w.release_max_ns};
    for (std::size_t i = 0; i < waits_.size(); ++i) {
      *out[i] = waits_[i].load(std::memory_order_relaxed);
    }
    return w;
  }
  // From any thread; the thread that takes applies it, to this channel and every one after.
  void set_fence_timeout(std::chrono::nanoseconds t) noexcept
  {
    fence_timeout_ns_.store(
      t.count() > 0 ? static_cast<std::uint64_t>(t.count()) : 0, std::memory_order_relaxed);
  }
  void set_release_mode(gpu::ReleaseMode m) noexcept
  {
    release_mode_.store(m, std::memory_order_relaxed);
  }
  [[nodiscard]] auto release_mode() const noexcept -> gpu::ReleaseMode
  {
    return release_mode_.load(std::memory_order_relaxed);
  }
  // Only from the thread that takes: a re-attach replaces the channel.
  [[nodiscard]] auto channel() const noexcept -> const Channel * { return ch_ ? &*ch_ : nullptr; }
  // While no channel is attached, what an executor sleeps on until a publisher comes up.
  [[nodiscard]] auto watch() const noexcept -> const Watch *
  {
    return ch_ || !watch_ ? nullptr : &*watch_;
  }
  // Only from the thread that takes. `probe` also asks whether the attached publisher still runs,
  // which costs syscalls: a dead one stays attached until a take notices.
  [[nodiscard]] auto publisher_up(bool probe) const -> bool
  {
    return ch_ && (!probe || publisher_epoch() != 0);
  }
  // A publisher's ring of fewer slots is refused, now and at every attach: frames queued in a
  // message_filters input would hold every slot and stall it for good.
  void require_slots(std::uint32_t n)
  {
    min_slots_ = n;
    if (ch_) {
      check_slots();
    }
  }

private:
  class InUse
  {
  public:
    explicit InUse(std::atomic<bool> & busy) : busy_(busy)
    {
      if (busy_.exchange(true, std::memory_order_acquire)) {
        throw std::logic_error(
          "flux: two threads used one subscription at once; give each thread its own");
      }
    }
    ~InUse() { busy_.store(false, std::memory_order_release); }
    InUse(const InUse &) = delete;
    auto operator=(const InUse &) -> InUse & = delete;
    InUse(InUse &&) = delete;
    auto operator=(InUse &&) -> InUse & = delete;

  private:
    std::atomic<bool> & busy_;
  };

  void refuse_if_served() const
  {
    if (served_.load(std::memory_order_relaxed)) {
      throw std::logic_error(
        "flux: an executor serves this subscription; take its frames in the callback");
    }
  }

  // Its frames are the parent's to borrow: a child would wait on them unbounded.
  void refuse_if_inherited() const
  {
    if (ch_->inherited()) {
      throw std::logic_error(
        "flux: this subscription came across fork(); open a new one in the child");
    }
  }

  // The refused epoch is the one read before the refused attempt, the open's or the take's
  // re-attach's: a publisher that restarts after the attempt is tried, not taken for the refused
  // one. Without a watch, opening the signpost itself failed, which no restart changes.
  void refuse(const Error & e)
  {
    refusal_ = e.what();
    refusal_reported_ = false;
    if (!watch_) {
      refused_epoch_ = publisher_epoch();
    } else if (const auto by_take = std::exchange(take_refused_epoch_, std::nullopt)) {
      refused_epoch_ = *by_take;
      (void)watch_->arm();
    } else {
      refused_epoch_ = watch_->armed();
    }
    checked_ = std::chrono::steady_clock::now();
  }

  // Left out until the publisher restarts, which the watch shows in one load. Without a watch (it
  // could not be opened), the signpost is opened at most once per kRecheck to look.
  auto left_out() -> bool
  {
    constexpr auto kRecheck = std::chrono::milliseconds(100);
    if (refusal_.empty()) {
      return false;
    }
    if (watch_) {
      if (watch_->epoch() == refused_epoch_) {
        return true;
      }
    } else {
      const auto now = std::chrono::steady_clock::now();
      if (now - checked_ < kRecheck) {
        return true;
      }
      checked_ = now;
      if (publisher_epoch() == refused_epoch_) {
        return true;
      }
    }
    refusal_.clear();
    return false;
  }

  // 0 while no publisher is up.
  [[nodiscard]] auto publisher_epoch() const -> std::uint32_t
  {
    flux_channel_stats s{};
    return flux_read_channel_stats(signpost_.c_str(), &s) == FLUX_OK && s.live ? s.epoch : 0;
  }

  auto attach_held() -> bool
  {
    if (!ch_) {
      try {
        if (!watch_) {
          watch_.emplace(signpost_);
        }
        std::optional<Channel> ch =
          Channel::open_if_ready(*watch_, fingerprint_, qos_, mem_, stream_);
        if (!ch) {
          return false;
        }
        ch_.emplace(std::move(*ch));
      } catch (const Error & e) {
        if (e.status() == Status::NotReady) {
          return false;
        }
        throw;
      }
      fence_timeout_applied_ = 0;
      release_mode_applied_ = gpu::ReleaseMode::Wait;
      check_slots();
      note();
    }
    const std::uint64_t t = fence_timeout_ns_.load(std::memory_order_relaxed);
    if (t != fence_timeout_applied_) {
      ch_->set_fence_timeout(std::chrono::nanoseconds(t));
      fence_timeout_applied_ = t;
    }
    const gpu::ReleaseMode m = release_mode_.load(std::memory_order_relaxed);
    if (m != release_mode_applied_) {
      ch_->set_release_mode(m);
      release_mode_applied_ = m;
    }
    return true;
  }

  void drop_channel()
  {
    lost_before_ += ch_->lost();
    resizes_before_ += ch_->resizes();
    fence_failed_before_ += ch_->fence_failed();
    const gpu::FenceWait w = ch_->fence_wait();
    wait_before_.commit_ns += w.commit_ns;
    wait_before_.commit_waits += w.commit_waits;
    wait_before_.commit_max_ns = std::max(wait_before_.commit_max_ns, w.commit_max_ns);
    wait_before_.release_ns += w.release_ns;
    wait_before_.release_waits += w.release_waits;
    wait_before_.release_max_ns = std::max(wait_before_.release_max_ns, w.release_max_ns);
    ch_.reset();
    note();
  }

  void note() noexcept
  {
    const Refused r = ch_ ? ch_->refused() : Refused{};
    attached_.store(ch_.has_value(), std::memory_order_relaxed);
    lost_.store(lost_before_ + (ch_ ? ch_->lost() : 0), std::memory_order_relaxed);
    resizes_.store(resizes_before_ + (ch_ ? ch_->resizes() : 0), std::memory_order_relaxed);
    generation_.store(ch_ ? ch_->attach_generation() : 0, std::memory_order_relaxed);
    refused_[0].store(r.max_borrow, std::memory_order_relaxed);
    refused_[1].store(r.no_reader, std::memory_order_relaxed);
    refused_[2].store(r.contended, std::memory_order_relaxed);
    refused_[3].store(r.bad_frame, std::memory_order_relaxed);
    refused_[4].store(r.fence, std::memory_order_relaxed);
    fence_failed_.store(
      fence_failed_before_ + (ch_ ? ch_->fence_failed() : 0), std::memory_order_relaxed);
    const gpu::FenceWait now = ch_ ? ch_->fence_wait() : gpu::FenceWait{};
    const gpu::FenceWait & b = wait_before_;
    const std::array<std::uint64_t, 6> sums = {
      b.commit_ns + now.commit_ns,
      b.commit_waits + now.commit_waits,
      std::max(b.commit_max_ns, now.commit_max_ns),
      b.release_ns + now.release_ns,
      b.release_waits + now.release_waits,
      std::max(b.release_max_ns, now.release_max_ns)};
    for (std::size_t i = 0; i < waits_.size(); ++i) {
      waits_[i].store(sums[i], std::memory_order_relaxed);
    }
  }

  void check_slots()
  {
    const std::uint32_t have = ch_->slot_count();
    if (have >= min_slots_) {
      return;
    }
    drop_channel();
    throw Error(
      Status::InvalidArgument,
      ("flux: " + signpost_ + " has " + std::to_string(have) +
       " slots, and this subscription needs " + std::to_string(min_slots_) +
       ": the frames it may hold and one to write into")
        .c_str());
  }

  auto take_held() -> Frame
  {
    if (!attach_held()) {
      return {};
    }
    refuse_if_inherited();
    Frame v = ch_->take();
    note();
    if (!v) {
      drop_if_gone();
    }
    return v;
  }

  // A publisher that died leaves this mapping behind, and a restarted one that refused this
  // subscriber, or a slot that would not lock, leaves nothing to take. Either way the mapping
  // goes; a refusal is thrown.
  void drop_if_gone()
  {
    if (ch_->orphaned()) {
      drop_channel();
      return;
    }
    try {
      ch_->check_attach();
    } catch (const Error &) {
      take_refused_epoch_ = ch_->refused_epoch();
      drop_channel();
      throw;
    }
  }

  std::string signpost_;
  std::uint64_t fingerprint_;
  QoS qos_;
  MemoryPolicy mem_;
  gpu::Stream stream_;
  std::optional<Watch> watch_;
  std::optional<std::uint32_t> take_refused_epoch_;
  std::optional<Channel> ch_;
  std::uint32_t min_slots_ = 0;
  std::uint64_t lost_before_ = 0;
  std::uint64_t resizes_before_ = 0;
  std::string refusal_;
  bool refusal_reported_ = false;
  std::uint32_t refused_epoch_ = 0;
  std::chrono::steady_clock::time_point checked_{};
  std::atomic<bool> busy_{false};
  std::atomic<bool> served_{false};
  std::atomic<bool> attached_{false};
  std::atomic<std::uint64_t> lost_{0};
  std::atomic<std::uint64_t> resizes_{0};
  std::atomic<std::uint32_t> generation_{0};
  std::array<std::atomic<std::uint64_t>, 5> refused_{};
  std::uint64_t fence_failed_before_ = 0;
  gpu::FenceWait wait_before_{};
  std::atomic<std::uint64_t> fence_failed_{0};
  std::array<std::atomic<std::uint64_t>, 6> waits_{};
  std::atomic<std::uint64_t> fence_timeout_ns_{0};
  std::uint64_t fence_timeout_applied_ = 0;
  std::atomic<gpu::ReleaseMode> release_mode_{gpu::ReleaseMode::Wait};
  gpu::ReleaseMode release_mode_applied_ = gpu::ReleaseMode::Wait;
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_SUBSCRIBER_HPP
