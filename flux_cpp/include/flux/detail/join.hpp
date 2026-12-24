#ifndef FLUX_DETAIL_JOIN_HPP
#define FLUX_DETAIL_JOIN_HPP

#include "flux.h"
#include "flux/channel.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

namespace flux::detail
{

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
  // How many of frames() are latest inputs: the last ones.
  [[nodiscard]] auto latest_count() const noexcept -> std::size_t
  {
    return frames_.size() - consumed_;
  }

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

// flux_join (flux_core join.rs): it checks a join's arguments, and by key says which frames go
// together. The binding holds the frames, at most one per input. Throws Error as Join says.
class JoinSets
{
public:
  JoinSets(
    std::size_t each, std::size_t latest, bool by_key, std::chrono::nanoseconds tolerance,
    std::chrono::nanoseconds timeout)
  : inputs_(each)
  {
    flux_join * j = nullptr;
    check(flux_join_create(each, latest, by_key, tolerance.count(), timeout.count(), &j));
    join_.reset(j, flux_join_free);
  }

  // `take(i)` takes a frame of input i and offers it; false when there was none. Bounded, as a
  // late publisher faster than the takes would keep it going.
  template <class Take>
  void fill(const Take & take)
  {
    for (std::size_t i = 0; i < inputs_; ++i) {
      for (int n = 0; n < FLUX_MAX_DRAIN && flux_join_wants(join_.get(), i) && take(i); ++n) {
      }
    }
  }

  // False for a late frame, to be dropped.
  auto offer(std::size_t i, std::uint64_t key, std::uint64_t publish_ns) noexcept -> bool
  {
    return flux_join_offer(join_.get(), i, key, publish_ns);
  }

  // True when a set is to run now. `up(i, probe)`, which does not throw, says whether input i has a
  // publisher, `probe` asking anew.
  template <class Up>
  auto ready(std::uint64_t now_ns, const Up & up) -> bool
  {
    const auto ask = [](void * ctx, std::size_t i, bool probe) -> bool {
      return (*static_cast<const Up *>(ctx))(i, probe);
    };
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast): `ask` gives the const back.
    return flux_join_ready(join_.get(), now_ns, ask, const_cast<Up *>(&up));
  }

  // Input i's frame is in the set ready() found.
  [[nodiscard]] auto in_set(std::size_t i) const noexcept -> bool
  {
    return flux_join_in_set(join_.get(), i);
  }

  // The set's frames were moved out, or a join without a key ran.
  void ran() noexcept { flux_join_ran(join_.get()); }

  // The key gave none for a frame, which was dropped.
  void no_key() noexcept { flux_join_no_key(join_.get()); }

  // From any thread, also while another runs the join.
  [[nodiscard]] auto stats() const noexcept -> flux_join_stats { return stats_of(join_.get()); }
  static auto stats_of(const flux_join * j) noexcept -> flux_join_stats
  {
    flux_join_stats s{};
    flux_join_read_stats(j, &s);
    return s;
  }
  // Keeps the counts readable past this object.
  [[nodiscard]] auto handle() const noexcept -> std::shared_ptr<const flux_join> { return join_; }

  // As Source::due().
  [[nodiscard]] auto due() const noexcept -> std::int64_t { return flux_join_due(join_.get()); }

private:
  std::size_t inputs_;
  std::shared_ptr<flux_join> join_;
};

}  // namespace flux::detail

#endif  // FLUX_DETAIL_JOIN_HPP
