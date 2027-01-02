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

// SubscriptionOptions::transport: Compressed decodes <topic>/compressed into the Image.
enum class Transport { Raw, Compressed };

namespace detail
{

// With on_device, the pixels are device memory ordered after `stream`.
struct ImageRef
{
  const std::uint8_t * data = nullptr;
  std::size_t size = 0;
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
  // False with why in error(), as for an image of fewer bytes than its rows take; `out` keeps its
  // capacity across calls.
  virtual auto encode(const ImageRef & in, int quality, std::vector<std::uint8_t> & out)
    -> bool = 0;
  [[nodiscard]] virtual auto error() const -> const std::string & = 0;
};

struct DecodedImage
{
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t step = 0;
  std::string encoding;
};

// libjpeg-turbo. The output is the encoding before ';' in an image_transport format (rgb8, bgr8,
// rgba8, bgra8, mono8), else bgr8 or mono8 by the JPEG's components.
class JpegDecoder
{
public:
  JpegDecoder();
  ~JpegDecoder();
  JpegDecoder(const JpegDecoder &) = delete;
  auto operator=(const JpegDecoder &) -> JpegDecoder & = delete;
  JpegDecoder(JpegDecoder &&) = delete;
  auto operator=(JpegDecoder &&) -> JpegDecoder & = delete;

  // False with why in error(); `out` keeps its capacity across calls.
  auto decode(
    const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image,
    std::vector<std::uint8_t> & out) -> bool;
  // As decode() in two steps, for a caller that owns the output: start() reads the header into
  // `image` (step * height bytes), finish() writes the pixels. False with why in error().
  auto start(const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image)
    -> bool;
  auto finish(std::uint8_t * out) -> bool;
  [[nodiscard]] auto error() const -> const std::string &;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// nvJPEG, for the encodings it writes (rgb8, bgr8, mono8); the same output rule as JpegDecoder.
class GpuJpegDecoder
{
public:
  // Null, with why in `error`, where nvJPEG cannot be had.
  static auto create(std::string & error) -> std::unique_ptr<GpuJpegDecoder>;
  ~GpuJpegDecoder();
  GpuJpegDecoder(const GpuJpegDecoder &) = delete;
  auto operator=(const GpuJpegDecoder &) -> GpuJpegDecoder & = delete;
  GpuJpegDecoder(GpuJpegDecoder &&) = delete;
  auto operator=(GpuJpegDecoder &&) -> GpuJpegDecoder & = delete;

  [[nodiscard]] static auto takes(std::string_view format) -> bool;
  // As JpegDecoder's; `in` stays valid until finish(), which decodes into `device` (on `stream`)
  // or its own buffer, then copies to `host` and sleeps until done.
  auto start(const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image)
    -> bool;
  auto finish(std::uint8_t * host, void * device = nullptr, void * stream = nullptr) -> bool;
  [[nodiscard]] auto error() const -> const std::string &;

private:
  GpuJpegDecoder();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_JPEG_HPP
