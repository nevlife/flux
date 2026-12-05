#ifndef FLUX_WRAPPER_DETAIL_JPEG_HPP
#define FLUX_WRAPPER_DETAIL_JPEG_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace flux_wrapper
{

// PublisherOptions::compressed: OnDemand encodes while <topic>/compressed has a subscriber.
enum class Compressed { Off, OnDemand, Always };

// Auto: nvJPEG for a frame in device memory when it can be had, the CPU otherwise.
enum class JpegBackend { Auto, Cpu, Gpu };

namespace detail
{

// With on_device, the pixels are device memory ordered after `stream`.
struct ImageRef
{
  const std::uint8_t * data = nullptr;
  bool on_device = false;
  void * stream = nullptr;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t step = 0;
  std::string_view encoding;
};

// image_transport's compressed format of `encoding`; empty when no encoder takes it.
auto jpeg_format(std::string_view encoding) -> std::string;

class JpegEncoder
{
public:
  // Null, with why in `error`, when the backend cannot be had (nvJPEG for Gpu).
  static auto create(JpegBackend backend, std::string & error) -> std::unique_ptr<JpegEncoder>;

  virtual ~JpegEncoder() = default;
  // False with why in error(); `out` keeps its capacity across calls.
  virtual auto encode(const ImageRef & in, int quality, std::vector<std::uint8_t> & out)
    -> bool = 0;
  [[nodiscard]] virtual auto error() const -> const std::string & = 0;
};

}  // namespace detail
}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_JPEG_HPP
