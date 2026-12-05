#include "flux_wrapper/detail/cloud.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace flux_wrapper::detail
{
namespace
{

auto read_xyz(const std::uint8_t * p, const CloudRef & c, float & x, float & y, float & z) -> bool
{
  std::memcpy(&x, p + c.x, sizeof x);
  std::memcpy(&y, p + c.y, sizeof y);
  std::memcpy(&z, p + c.z, sizeof z);
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

// Calls keep(point) for every point with a finite x, y and z, in order; stops at the first false.
template <class F>
void each_point(const CloudRef & c, F && keep)
{
  for (std::uint32_t r = 0; r < c.height; ++r) {
    const std::uint8_t * row = c.data + static_cast<std::size_t>(r) * c.row_step;
    for (std::uint32_t i = 0; i < c.width; ++i) {
      const std::uint8_t * p = row + static_cast<std::size_t>(i) * c.point_step;
      float x = 0;
      float y = 0;
      float z = 0;
      if (read_xyz(p, c, x, y, z)) {
        keep(p, x, y, z);
      }
    }
  }
}

auto cell(float v, float inv) -> std::uint64_t
{
  // Floor, then 21 bits; the wrap is the documented limit.
  return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v * inv))) & 0x1FFFFF;
}

}  // namespace

auto PointSampler::voxel(const CloudRef & in, float size, std::vector<std::uint8_t> & out)
  -> std::uint32_t
{
  const std::size_t n = static_cast<std::size_t>(in.width) * in.height;
  std::size_t cap = 16;
  while (cap < n * 2) {
    cap <<= 1;
  }
  if (keys_.size() < cap) {
    keys_.assign(cap, 0);
    gens_.assign(cap, 0);
    gen_ = 0;
  }
  if (++gen_ == 0) {
    std::fill(gens_.begin(), gens_.end(), 0);
    gen_ = 1;
  }
  const std::size_t mask = keys_.size() - 1;
  const float inv = 1.0F / size;
  out.resize(n * in.point_step);
  std::uint32_t kept = 0;
  each_point(in, [&](const std::uint8_t * p, float x, float y, float z) {
    const std::uint64_t key = cell(x, inv) | (cell(y, inv) << 21) | (cell(z, inv) << 42);
    // splitmix64's finalizer spreads neighbouring cells over the table.
    std::uint64_t h = key + 0x9E3779B97F4A7C15ULL;
    h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ULL;
    h = (h ^ (h >> 27)) * 0x94D049BB133111EBULL;
    for (std::size_t i = (h ^ (h >> 31)) & mask;; i = (i + 1) & mask) {
      if (gens_[i] != gen_) {
        gens_[i] = gen_;
        keys_[i] = key;
        std::memcpy(
          out.data() + static_cast<std::size_t>(kept++) * in.point_step, p, in.point_step);
        return;
      }
      if (keys_[i] == key) {
        return;
      }
    }
  });
  out.resize(static_cast<std::size_t>(kept) * in.point_step);
  return kept;
}

auto PointSampler::stride(const CloudRef & in, std::uint32_t n, std::vector<std::uint8_t> & out)
  -> std::uint32_t
{
  out.resize(static_cast<std::size_t>(in.width) * in.height / n * in.point_step + in.point_step);
  std::uint32_t kept = 0;
  std::uint32_t seen = 0;
  each_point(in, [&](const std::uint8_t * p, float, float, float) {
    if (seen++ % n == 0) {
      std::memcpy(out.data() + static_cast<std::size_t>(kept++) * in.point_step, p, in.point_step);
    }
  });
  out.resize(static_cast<std::size_t>(kept) * in.point_step);
  return kept;
}

}  // namespace flux_wrapper::detail

// For the Python module's ctypes, as jpeg.cpp's; not a public API. method 0 is Voxel (param the
// voxel size), 1 Stride (param the stride). Returns the points kept; *out stays valid until the
// next call on the sampler.
extern "C" {

struct FluxWrapperSampler
{
  flux_wrapper::detail::PointSampler sampler;
  std::vector<std::uint8_t> out;
};

auto flux_wrapper_sampler_new() -> FluxWrapperSampler *
{
  return new FluxWrapperSampler();
}

void flux_wrapper_sampler_free(FluxWrapperSampler * s)
{
  delete s;
}

auto flux_wrapper_sample(
  FluxWrapperSampler * s, int method, double param, const std::uint8_t * data, std::uint32_t width,
  std::uint32_t height, std::uint32_t point_step, std::uint32_t row_step, const std::uint32_t * xyz,
  const std::uint8_t ** out, std::size_t * out_len) -> std::uint32_t
{
  const flux_wrapper::detail::CloudRef c{data,     width,  height, point_step,
                                         row_step, xyz[0], xyz[1], xyz[2]};
  const std::uint32_t kept = method == 0
                               ? s->sampler.voxel(c, static_cast<float>(param), s->out)
                               : s->sampler.stride(c, static_cast<std::uint32_t>(param), s->out);
  *out = s->out.data();
  *out_len = s->out.size();
  return kept;
}

}  // extern "C"
