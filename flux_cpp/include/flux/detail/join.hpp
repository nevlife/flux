#ifndef FLUX_DETAIL_JOIN_HPP
#define FLUX_DETAIL_JOIN_HPP

#include "flux.h"
#include "flux/channel.hpp"

#include <cstddef>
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

}  // namespace flux::detail

#endif  // FLUX_DETAIL_JOIN_HPP
