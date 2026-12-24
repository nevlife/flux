#ifndef FLUX_DETAIL_JOIN_HPP
#define FLUX_DETAIL_JOIN_HPP

#include "flux.h"
#include "flux/channel.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace flux::detail
{

// shortcut: a provisional cap, raise it once a join needs more; one executor waits on up to 127.
inline constexpr std::size_t kMaxJoinInputs = 16;

// The frames of a join, shared by the C++ Join and the Python binding, one per input, all served
// by one executor thread: the consumed inputs, then the latest ones. An input that is consumed
// keeps the first frame it takes until a run uses it; a latest input keeps the newest frame it has
// taken, through the runs.
class JoinFrames
{
public:
  JoinFrames(std::size_t consumed, std::size_t latest)
  : frames_(consumed + latest), consumed_(consumed), kept_(frames_.size(), false)
  {
  }

  // Takes frames, `take(i)`, for every input; true once every input has one. Every input is
  // asked, so each take also notices a publisher that restarted.
  template <class Take>
  auto fill(const Take & take) -> bool
  {
    bool all = true;
    for (std::size_t i = 0; i < frames_.size(); ++i) {
      if (latest(i)) {
        // Bounded: a publisher faster than the takes would otherwise keep this going.
        for (int n = 0; n < FLUX_MAX_DRAIN; ++n) {
          Frame f = take(i);
          if (!f) {
            break;
          }
          frames_[i] = std::move(f);
          kept_[i] = false;
        }
        all = all && (frames_[i] || kept_[i]);
      } else {
        if (!frames_[i]) {
          frames_[i] = take(i);
        }
        all = all && static_cast<bool>(frames_[i]);
      }
    }
    return all;
  }

  auto frames() noexcept -> std::vector<Frame> & { return frames_; }
  [[nodiscard]] auto latest(std::size_t i) const noexcept -> bool { return i >= consumed_; }

  // The binding moved latest input i's frame out and keeps it until a newer one comes.
  void kept(std::size_t i) noexcept { kept_[i] = true; }

  // After a run: the consumed inputs' frames it did not move out give their slots back.
  void clear() noexcept
  {
    for (std::size_t i = 0; i < consumed_; ++i) {
      frames_[i] = Frame();
    }
  }

private:
  std::vector<Frame> frames_;
  std::size_t consumed_;
  std::vector<bool> kept_;
};

// Which frames of a by-key join go together, shared as JoinFrames is. The binding holds the
// frames, at most one per input; here is the key and publish time of each. Keys grow on every
// input, so an input holding a larger key has no frame of a smaller one to come.
class JoinSets
{
public:
  // A negative timeout waits without one.
  JoinSets(std::size_t inputs, std::chrono::nanoseconds tolerance, std::chrono::nanoseconds timeout)
  : inputs_(inputs),
    tolerance_(static_cast<std::uint64_t>(tolerance.count())),
    timeout_ns_(timeout.count())
  {
  }

  // `take(i)` takes a frame of input i and offers it; false when there was none. Bounded, as a
  // late publisher faster than the takes would keep it going.
  template <class Take>
  void fill(const Take & take)
  {
    for (std::size_t i = 0; i < inputs_.size(); ++i) {
      for (int n = 0; n < FLUX_MAX_DRAIN && !inputs_[i].held && take(i); ++n) {
      }
    }
  }

  // False for a late frame, to be dropped: its set, or a later one, has run.
  auto offer(std::size_t i, std::uint64_t key, std::uint64_t publish_ns) -> bool
  {
    inputs_[i].newest = key;
    // Every input is behind the last set: the numbers started over, as a replayed bag's do.
    ran_ = ran_ && std::any_of(inputs_.begin(), inputs_.end(), [this](const Input & in) {
             return in.newest >= key_;
           });
    if (ran_ && within(key, key_)) {
      return false;
    }
    inputs_[i].held = true;
    inputs_[i].publish_ns = publish_ns;
    return true;
  }

  // True when the set is to run that starts at the smallest key held and reaches the tolerance
  // past it: each input has a frame in it, has passed it or has no publisher, or the timeout since
  // the set's first publish is over.
  // `up(i, probe)` says whether input i has a publisher; `probe` once per set, as asking costs
  // syscalls.
  template <class Up>
  auto ready(std::uint64_t now_ns, const Up & up) -> bool
  {
    due_ = kNever;
    bool any = false;
    for (const Input & in : inputs_) {
      if (in.held && (!any || in.newest < next_)) {
        next_ = in.newest;
        any = true;
      }
    }
    if (!any) {
      return false;
    }
    bool waiting = false;
    std::uint64_t first_ns = std::numeric_limits<std::uint64_t>::max();
    for (std::size_t i = 0; i < inputs_.size(); ++i) {
      Input & in = inputs_[i];
      if (in_set(i)) {
        first_ns = std::min(first_ns, in.publish_ns);
      }
      if (in.held || in.gone) {
        continue;
      }
      in.gone = !up(i, !in.asked);
      in.asked = true;
      if (in.gone) {
        in.newest = 0;
      }
      waiting = waiting || !in.gone;
    }
    if (!waiting) {
      return true;
    }
    if (timeout_ns_ < 0) {
      return false;
    }
    const std::uint64_t end_ns = first_ns + static_cast<std::uint64_t>(timeout_ns_);
    due_ = static_cast<std::int64_t>(end_ns);
    return now_ns >= end_ns;
  }

  // Input i's frame is in the set ready() found.
  [[nodiscard]] auto in_set(std::size_t i) const noexcept -> bool
  {
    return inputs_[i].held && within(inputs_[i].newest, next_);
  }

  // The set's frames were moved out. The next set may be complete with no frame to wake for.
  void ran() noexcept
  {
    for (Input & in : inputs_) {
      in.held = in.held && !within(in.newest, next_);
      in.asked = false;
      in.gone = false;
    }
    key_ = next_;
    ran_ = true;
    due_ = 0;
  }

  // As Source::due().
  [[nodiscard]] auto due() const noexcept -> std::int64_t { return due_; }

private:
  static constexpr std::int64_t kNever = -1;

  // Key is in the set that starts at `first`, or before it.
  [[nodiscard]] auto within(std::uint64_t key, std::uint64_t first) const noexcept -> bool
  {
    return key <= first || key - first <= tolerance_;
  }

  struct Input
  {
    // The key of the last frame taken, held or not.
    std::uint64_t newest = 0;
    std::uint64_t publish_ns = 0;
    bool held = false;
    bool asked = false;
    bool gone = false;
  };

  std::vector<Input> inputs_;
  std::uint64_t tolerance_;
  std::int64_t timeout_ns_;
  // The first key of the set ready() found, and of the last one run.
  std::uint64_t next_ = 0;
  std::uint64_t key_ = 0;
  bool ran_ = false;
  std::int64_t due_ = kNever;
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_JOIN_HPP
