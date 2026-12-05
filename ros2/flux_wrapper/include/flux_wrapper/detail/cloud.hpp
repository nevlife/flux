#ifndef FLUX_WRAPPER_DETAIL_CLOUD_HPP
#define FLUX_WRAPPER_DETAIL_CLOUD_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

namespace flux_wrapper
{

// PublisherOptions::decimated: OnDemand decimates while <topic>/decimated has a subscriber.
enum class Decimated { Off, OnDemand, Always };

// Voxel keeps the first point of each voxel_size cube, Stride every decimation_stride-th point.
enum class Decimation { Voxel, Stride };

namespace detail
{

// The points of a PointCloud2 whose x, y and z are FLOAT32 at these offsets.
struct CloudRef
{
  const std::uint8_t * data = nullptr;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t point_step = 0;
  std::uint32_t row_step = 0;
  std::uint32_t x = 0;
  std::uint32_t y = 0;
  std::uint32_t z = 0;
};

// Copies the kept points' bytes back to back into `out`, which keeps its capacity, and returns
// how many. A point whose x, y or z is not finite is not kept. Voxels are counted in 21 bits a
// side, so cells more than 2^20 voxels apart can share one.
class PointSampler
{
public:
  auto voxel(const CloudRef & in, float size, std::vector<std::uint8_t> & out) -> std::uint32_t;
  auto stride(const CloudRef & in, std::uint32_t n, std::vector<std::uint8_t> & out)
    -> std::uint32_t;

private:
  // Open addressing over voxel keys; a slot is used when its generation is this cloud's.
  std::vector<std::uint64_t> keys_;
  std::vector<std::uint32_t> gens_;
  std::uint32_t gen_ = 0;
};

}  // namespace detail
}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_CLOUD_HPP
