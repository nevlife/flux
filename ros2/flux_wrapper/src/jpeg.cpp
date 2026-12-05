#include "flux_wrapper/detail/jpeg.hpp"

#include <csetjmp>
#include <cstdio>
#include <cstring>

// jpeglib.h needs FILE and size_t declared first.
#include <jpeglib.h>

#ifdef FLUX_WRAPPER_CUDA
#include <cuda_runtime_api.h>
#endif
#ifdef FLUX_WRAPPER_NVJPEG
#include <nvjpeg.h>
#endif

namespace flux_wrapper::detail
{
namespace
{

struct Layout
{
  J_COLOR_SPACE space;
  int components;
  bool color;
};

auto layout(std::string_view encoding, Layout & l) -> bool
{
  static const std::pair<std::string_view, Layout> kLayouts[] = {
    {"rgb8", {JCS_EXT_RGB, 3, true}},
    {"bgr8", {JCS_EXT_BGR, 3, true}},
    {"rgba8", {JCS_EXT_RGBX, 4, true}},
    {"bgra8", {JCS_EXT_BGRX, 4, true}},
    {"mono8", {JCS_GRAYSCALE, 1, false}}};
  for (const auto & [name, value] : kLayouts) {
    if (encoding == name) {
      l = value;
      return true;
    }
  }
  return false;
}

auto unsupported(std::string_view encoding) -> std::string
{
  return "no JPEG encoding of '" + std::string(encoding) +
         "'; it takes rgb8, bgr8, rgba8, bgra8 and mono8";
}

// libjpeg calls error_exit and expects it not to return; the default one calls exit().
struct ErrorManager
{
  jpeg_error_mgr pub;
  std::jmp_buf jump;
  char message[JMSG_LENGTH_MAX];
};

void error_exit(j_common_ptr c)
{
  auto * e = reinterpret_cast<ErrorManager *>(c->err);
  (*c->err->format_message)(c, e->message);
  std::longjmp(e->jump, 1);
}

// Writes into a vector that keeps its capacity, so a frame no larger than the last allocates
// nothing.
struct Destination
{
  jpeg_destination_mgr pub;
  std::vector<std::uint8_t> * out;
};

void init_destination(j_compress_ptr c)
{
  auto * d = reinterpret_cast<Destination *>(c->dest);
  d->out->resize(std::max<std::size_t>(d->out->capacity(), 64 * 1024));
  d->pub.next_output_byte = d->out->data();
  d->pub.free_in_buffer = d->out->size();
}

auto empty_output_buffer(j_compress_ptr c) -> boolean
{
  auto * d = reinterpret_cast<Destination *>(c->dest);
  const std::size_t used = d->out->size();
  d->out->resize(used * 2);
  d->pub.next_output_byte = d->out->data() + used;
  d->pub.free_in_buffer = d->out->size() - used;
  return TRUE;
}

void term_destination(j_compress_ptr c)
{
  auto * d = reinterpret_cast<Destination *>(c->dest);
  d->out->resize(d->out->size() - d->pub.free_in_buffer);
}

class CpuEncoder final : public JpegEncoder
{
public:
  CpuEncoder()
  {
    c_.err = jpeg_std_error(&err_.pub);
    err_.pub.error_exit = error_exit;
    jpeg_create_compress(&c_);
    dest_.pub.init_destination = init_destination;
    dest_.pub.empty_output_buffer = empty_output_buffer;
    dest_.pub.term_destination = term_destination;
    c_.dest = &dest_.pub;
  }
  ~CpuEncoder() override { jpeg_destroy_compress(&c_); }
  CpuEncoder(const CpuEncoder &) = delete;
  auto operator=(const CpuEncoder &) -> CpuEncoder & = delete;
  CpuEncoder(CpuEncoder &&) = delete;
  auto operator=(CpuEncoder &&) -> CpuEncoder & = delete;

  auto encode(const ImageRef & in, int quality, std::vector<std::uint8_t> & out) -> bool override
  {
    Layout l{};
    if (!layout(in.encoding, l)) {
      error_ = unsupported(in.encoding);
      return false;
    }
    const std::uint8_t * pixels = in.data;
    if (in.on_device && !to_host(in, pixels)) {
      return false;
    }
    rows_.resize(in.height);
    for (std::uint32_t y = 0; y < in.height; ++y) {
      rows_[y] = const_cast<JSAMPROW>(pixels + static_cast<std::size_t>(y) * in.step);
    }
    dest_.out = &out;
    if (setjmp(err_.jump) != 0) {
      jpeg_abort_compress(&c_);
      error_ = err_.message;
      return false;
    }
    c_.image_width = in.width;
    c_.image_height = in.height;
    c_.input_components = l.components;
    c_.in_color_space = l.space;
    jpeg_set_defaults(&c_);
    jpeg_set_quality(&c_, quality, TRUE);
    jpeg_start_compress(&c_, TRUE);
    while (c_.next_scanline < c_.image_height) {
      jpeg_write_scanlines(
        &c_, rows_.data() + c_.next_scanline, c_.image_height - c_.next_scanline);
    }
    jpeg_finish_compress(&c_);
    return true;
  }

  [[nodiscard]] auto error() const -> const std::string & override { return error_; }

private:
  // A device frame is copied to host memory once, for an Auto encoder without nvJPEG.
  auto to_host(const ImageRef & in, const std::uint8_t *& pixels) -> bool
  {
#ifdef FLUX_WRAPPER_CUDA
    host_.resize(static_cast<std::size_t>(in.step) * in.height);
    auto * s = static_cast<cudaStream_t>(in.stream);
    if (
      cudaMemcpyAsync(host_.data(), in.data, host_.size(), cudaMemcpyDeviceToHost, s) !=
        cudaSuccess ||
      cudaStreamSynchronize(s) != cudaSuccess) {
      error_ = "the device to host copy of the image failed";
      return false;
    }
    pixels = host_.data();
    return true;
#else
    (void)in;
    (void)pixels;
    error_ = "a device image, but flux_wrapper was built without CUDA";
    return false;
#endif
  }

  jpeg_compress_struct c_{};
  ErrorManager err_{};
  Destination dest_{};
  std::vector<JSAMPROW> rows_;
  std::vector<std::uint8_t> host_;
  std::string error_;
};

#ifdef FLUX_WRAPPER_NVJPEG
class GpuEncoder final : public JpegEncoder
{
public:
  static auto create(std::string & error) -> std::unique_ptr<GpuEncoder>
  {
    std::unique_ptr<GpuEncoder> e(new GpuEncoder());
    if (
      cudaStreamCreateWithFlags(&e->stream_, cudaStreamNonBlocking) != cudaSuccess ||
      nvjpegCreateSimple(&e->handle_) != NVJPEG_STATUS_SUCCESS ||
      nvjpegEncoderStateCreate(e->handle_, &e->state_, e->stream_) != NVJPEG_STATUS_SUCCESS ||
      nvjpegEncoderParamsCreate(e->handle_, &e->params_, e->stream_) != NVJPEG_STATUS_SUCCESS) {
      error = "nvJPEG could not be initialized";
      return nullptr;
    }
    return e;
  }
  ~GpuEncoder() override
  {
    if (params_ != nullptr) {
      nvjpegEncoderParamsDestroy(params_);
    }
    if (state_ != nullptr) {
      nvjpegEncoderStateDestroy(state_);
    }
    if (handle_ != nullptr) {
      nvjpegDestroy(handle_);
    }
    if (device_ != nullptr) {
      cudaFree(device_);
    }
    if (stream_ != nullptr) {
      cudaStreamDestroy(stream_);
    }
  }
  GpuEncoder(const GpuEncoder &) = delete;
  auto operator=(const GpuEncoder &) -> GpuEncoder & = delete;
  GpuEncoder(GpuEncoder &&) = delete;
  auto operator=(GpuEncoder &&) -> GpuEncoder & = delete;

  // shortcut: rgba8 and bgra8 are not taken (nvJPEG reads 3-channel interleaved pixels); an Auto
  // encoder sends them to the CPU. Convert on the device if a 4-channel camera needs the GPU.
  static auto takes(std::string_view encoding) -> bool
  {
    return encoding == "rgb8" || encoding == "bgr8" || encoding == "mono8";
  }

  auto encode(const ImageRef & in, int quality, std::vector<std::uint8_t> & out) -> bool override
  {
    if (!takes(in.encoding)) {
      error_ =
        "no nvJPEG encoding of '" + std::string(in.encoding) + "'; it takes rgb8, bgr8 and mono8";
      return false;
    }
    // A device frame is read on its own stream, after the work that wrote it.
    cudaStream_t s =
      in.on_device && in.stream != nullptr ? static_cast<cudaStream_t>(in.stream) : stream_;
    const std::uint8_t * pixels = in.data;
    if (!in.on_device && !upload(in, pixels)) {
      return false;
    }
    const bool mono = in.encoding == "mono8";
    nvjpegImage_t img{};
    img.channel[0] = const_cast<std::uint8_t *>(pixels);
    img.pitch[0] = in.step;
    const auto w = static_cast<int>(in.width);
    const auto h = static_cast<int>(in.height);
    nvjpegStatus_t st = nvjpegEncoderParamsSetQuality(params_, quality, s);
    if (st == NVJPEG_STATUS_SUCCESS) {
      st =
        nvjpegEncoderParamsSetSamplingFactors(params_, mono ? NVJPEG_CSS_GRAY : NVJPEG_CSS_420, s);
    }
    if (st == NVJPEG_STATUS_SUCCESS) {
      st = mono ? nvjpegEncodeYUV(handle_, state_, params_, &img, NVJPEG_CSS_GRAY, w, h, s)
                : nvjpegEncodeImage(
                    handle_, state_, params_, &img,
                    in.encoding == "rgb8" ? NVJPEG_INPUT_RGBI : NVJPEG_INPUT_BGRI, w, h, s);
    }
    std::size_t n = 0;
    if (st == NVJPEG_STATUS_SUCCESS) {
      st = nvjpegEncodeRetrieveBitstream(handle_, state_, nullptr, &n, s);
    }
    if (st == NVJPEG_STATUS_SUCCESS) {
      out.resize(n);
      st = nvjpegEncodeRetrieveBitstream(handle_, state_, out.data(), &n, s);
    }
    if (st != NVJPEG_STATUS_SUCCESS || cudaStreamSynchronize(s) != cudaSuccess) {
      error_ = "nvJPEG encoding failed with status " + std::to_string(static_cast<int>(st));
      return false;
    }
    out.resize(n);
    return true;
  }

  [[nodiscard]] auto error() const -> const std::string & override { return error_; }

private:
  GpuEncoder() = default;

  auto upload(const ImageRef & in, const std::uint8_t *& pixels) -> bool
  {
    const std::size_t n = static_cast<std::size_t>(in.step) * in.height;
    if (n > device_size_) {
      if (device_ != nullptr) {
        cudaFree(device_);
        device_ = nullptr;
        device_size_ = 0;
      }
      if (cudaMalloc(&device_, n) != cudaSuccess) {
        error_ = "the device buffer for a host image could not be allocated";
        return false;
      }
      device_size_ = n;
    }
    if (cudaMemcpyAsync(device_, in.data, n, cudaMemcpyHostToDevice, stream_) != cudaSuccess) {
      error_ = "the host to device copy of the image failed";
      return false;
    }
    pixels = static_cast<const std::uint8_t *>(device_);
    return true;
  }

  cudaStream_t stream_ = nullptr;
  nvjpegHandle_t handle_ = nullptr;
  nvjpegEncoderState_t state_ = nullptr;
  nvjpegEncoderParams_t params_ = nullptr;
  void * device_ = nullptr;
  std::size_t device_size_ = 0;
  std::string error_;
};
#endif

// Auto: device frames to nvJPEG when it can be had and takes the encoding, the rest to the CPU.
class AutoEncoder final : public JpegEncoder
{
public:
  auto encode(const ImageRef & in, int quality, std::vector<std::uint8_t> & out) -> bool override
  {
#ifdef FLUX_WRAPPER_NVJPEG
    if (in.on_device && GpuEncoder::takes(in.encoding)) {
      if (!gpu_tried_) {
        gpu_tried_ = true;
        std::string unused;
        gpu_ = GpuEncoder::create(unused);
      }
      if (gpu_) {
        last_ = gpu_.get();
        return gpu_->encode(in, quality, out);
      }
    }
#endif
    last_ = &cpu_;
    return cpu_.encode(in, quality, out);
  }

  [[nodiscard]] auto error() const -> const std::string & override { return last_->error(); }

private:
  CpuEncoder cpu_;
#ifdef FLUX_WRAPPER_NVJPEG
  std::unique_ptr<GpuEncoder> gpu_;
  bool gpu_tried_ = false;
#endif
  const JpegEncoder * last_ = &cpu_;
};

}  // namespace

auto jpeg_format(std::string_view encoding) -> std::string
{
  Layout l{};
  if (!layout(encoding, l)) {
    return {};
  }
  return std::string(encoding) + "; jpeg compressed " + (l.color ? "bgr8" : "mono8");
}

auto JpegEncoder::create(JpegBackend backend, std::string & error) -> std::unique_ptr<JpegEncoder>
{
  switch (backend) {
    case JpegBackend::Cpu:
      return std::make_unique<CpuEncoder>();
    case JpegBackend::Gpu:
#ifdef FLUX_WRAPPER_NVJPEG
      return GpuEncoder::create(error);
#else
      error = "JpegBackend::Gpu, but flux_wrapper was built without nvJPEG";
      return nullptr;
#endif
    case JpegBackend::Auto:
      break;
  }
  return std::make_unique<AutoEncoder>();
}

}  // namespace flux_wrapper::detail
