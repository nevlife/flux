#include "flux_wrapper/detail/jpeg.hpp"

#include <algorithm>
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

// Whether `in` holds every byte an encoder reads: its dimensions come from the message as they are.
auto holds_its_rows(const ImageRef & in, std::string & error) -> bool
{
  Layout l{};
  if (
    layout(in.encoding, l) &&
    in.step >= static_cast<std::uint64_t>(in.width) * static_cast<std::uint64_t>(l.components) &&
    in.size >= static_cast<std::uint64_t>(in.step) * in.height) {
    return true;
  }
  error = "its " + std::to_string(in.size) + " bytes do not hold " + std::to_string(in.width) +
          "x" + std::to_string(in.height) + " " + std::string(in.encoding) + " in rows of " +
          std::to_string(in.step);
  return false;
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
    if (!holds_its_rows(in, error_)) {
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
      nvjpegEncoderParamsCreate(e->handle_, &e->params_, e->stream_) != NVJPEG_STATUS_SUCCESS ||
      // The state and params are made on stream_, and a device frame is encoded on its own
      // stream: without this wait the first encode could read params not yet written.
      cudaStreamSynchronize(e->stream_) != cudaSuccess) {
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
    if (!holds_its_rows(in, error_)) {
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

// A header that claims more than this is taken for a damaged one, not allocated.
constexpr std::uint64_t kMaxDecodedBytes = std::uint64_t{1} << 30;

// Corrupt-data warnings: the decoder goes on, and a viewer would print one per frame.
void quiet(j_common_ptr /*c*/)
{
}

// The encoding to decode into: the one before ';' in `format`, as image_transport names it.
auto decoded_layout(std::string_view format, int components, std::string & encoding, Layout & l)
  -> bool
{
  std::string_view named = format.substr(0, format.find(';'));
  while (!named.empty() && named.front() == ' ') {
    named.remove_prefix(1);
  }
  while (!named.empty() && named.back() == ' ') {
    named.remove_suffix(1);
  }
  if (!layout(named, l)) {
    named = components == 1 ? "mono8" : "bgr8";
    layout(named, l);
  }
  encoding = named;
  // libjpeg sets alpha to 0xFF only for the RGBA spaces; RGBX leaves it undefined.
  if (l.space == JCS_EXT_RGBX) {
    l.space = JCS_EXT_RGBA;
  } else if (l.space == JCS_EXT_BGRX) {
    l.space = JCS_EXT_BGRA;
  }
  return true;
}

}  // namespace

struct JpegDecoder::Impl
{
  jpeg_decompress_struct c{};
  ErrorManager err{};
  std::vector<JSAMPROW> rows;
  std::string error;
  std::uint32_t step = 0;
  bool started = false;
};

JpegDecoder::JpegDecoder() : impl_(std::make_unique<Impl>())
{
  impl_->c.err = jpeg_std_error(&impl_->err.pub);
  impl_->err.pub.error_exit = error_exit;
  impl_->err.pub.output_message = quiet;
  jpeg_create_decompress(&impl_->c);
}

JpegDecoder::~JpegDecoder()
{
  jpeg_destroy_decompress(&impl_->c);
}

auto JpegDecoder::start(
  const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image) -> bool
{
  Impl & d = *impl_;
  if (d.started) {
    jpeg_abort_decompress(&d.c);
    d.started = false;
  }
  if (format.find("png") != std::string_view::npos) {
    d.error = "format '" + std::string(format) + "' is not JPEG";
    return false;
  }
  if (setjmp(d.err.jump) != 0) {
    jpeg_abort_decompress(&d.c);
    d.error = d.err.message;
    return false;
  }
  jpeg_mem_src(&d.c, in, static_cast<unsigned long>(n));
  jpeg_read_header(&d.c, TRUE);
  Layout l{};
  decoded_layout(format, d.c.num_components, image.encoding, l);
  d.c.out_color_space = l.space;
  jpeg_calc_output_dimensions(&d.c);
  const std::uint64_t step = std::uint64_t{d.c.output_width} * l.components;
  if (step * d.c.output_height > kMaxDecodedBytes) {
    jpeg_abort_decompress(&d.c);
    d.error = "the JPEG header claims " + std::to_string(d.c.output_width) + "x" +
              std::to_string(d.c.output_height) + " pixels";
    return false;
  }
  image.width = d.c.output_width;
  image.height = d.c.output_height;
  image.step = static_cast<std::uint32_t>(step);
  d.step = image.step;
  d.started = true;
  return true;
}

auto JpegDecoder::finish(std::uint8_t * out) -> bool
{
  Impl & d = *impl_;
  if (!d.started) {
    d.error = "finish() without a start()";
    return false;
  }
  d.started = false;
  if (setjmp(d.err.jump) != 0) {
    jpeg_abort_decompress(&d.c);
    d.error = d.err.message;
    return false;
  }
  jpeg_start_decompress(&d.c);
  d.rows.resize(d.c.output_height);
  for (std::uint32_t y = 0; y < d.c.output_height; ++y) {
    d.rows[y] = out + static_cast<std::size_t>(y) * d.step;
  }
  while (d.c.output_scanline < d.c.output_height) {
    jpeg_read_scanlines(
      &d.c, d.rows.data() + d.c.output_scanline, d.c.output_height - d.c.output_scanline);
  }
  jpeg_finish_decompress(&d.c);
  return true;
}

auto JpegDecoder::decode(
  const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image,
  std::vector<std::uint8_t> & out) -> bool
{
  if (!start(in, n, format, image)) {
    return false;
  }
  out.resize(static_cast<std::size_t>(image.step) * image.height);
  return finish(out.data());
}

auto JpegDecoder::error() const -> const std::string &
{
  return impl_->error;
}

#ifdef FLUX_WRAPPER_NVJPEG
// The decoupled API with NVJPEG_BACKEND_GPU_HYBRID: the Huffman decode runs on the GPU too. The
// simple nvjpegDecode() does it on the CPU and took as long as libjpeg-turbo here (6.0 against
// 6.9 ms for 1920x1200, data/jpeg_decode_2026-12-06).
struct GpuJpegDecoder::Impl
{
  cudaStream_t stream = nullptr;
  cudaEvent_t done = nullptr;
  nvjpegHandle_t handle = nullptr;
  nvjpegJpegDecoder_t decoder = nullptr;
  nvjpegJpegState_t state = nullptr;
  nvjpegBufferPinned_t pinned = nullptr;
  nvjpegBufferDevice_t buffer = nullptr;
  nvjpegJpegStream_t jpeg = nullptr;
  nvjpegDecodeParams_t params = nullptr;
  void * device = nullptr;
  std::size_t device_size = 0;
  std::uint32_t step = 0;
  std::uint32_t height = 0;
  nvjpegOutputFormat_t format = NVJPEG_OUTPUT_BGRI;
  bool started = false;
  std::string error;

  Impl() = default;
  Impl(const Impl &) = delete;
  auto operator=(const Impl &) -> Impl & = delete;
  Impl(Impl &&) = delete;
  auto operator=(Impl &&) -> Impl & = delete;
  ~Impl()
  {
    if (params != nullptr) {
      nvjpegDecodeParamsDestroy(params);
    }
    if (jpeg != nullptr) {
      nvjpegJpegStreamDestroy(jpeg);
    }
    if (state != nullptr) {
      nvjpegJpegStateDestroy(state);
    }
    if (buffer != nullptr) {
      nvjpegBufferDeviceDestroy(buffer);
    }
    if (pinned != nullptr) {
      nvjpegBufferPinnedDestroy(pinned);
    }
    if (decoder != nullptr) {
      nvjpegDecoderDestroy(decoder);
    }
    if (handle != nullptr) {
      nvjpegDestroy(handle);
    }
    if (device != nullptr) {
      cudaFree(device);
    }
    if (done != nullptr) {
      cudaEventDestroy(done);
    }
    if (stream != nullptr) {
      cudaStreamDestroy(stream);
    }
  }
};

GpuJpegDecoder::GpuJpegDecoder() : impl_(std::make_unique<Impl>())
{
}
GpuJpegDecoder::~GpuJpegDecoder() = default;

auto GpuJpegDecoder::create(std::string & error) -> std::unique_ptr<GpuJpegDecoder>
{
  std::unique_ptr<GpuJpegDecoder> d(new GpuJpegDecoder());
  Impl & i = *d->impl_;
  const nvjpegBackend_t b = NVJPEG_BACKEND_GPU_HYBRID;
  if (
    cudaStreamCreateWithFlags(&i.stream, cudaStreamNonBlocking) != cudaSuccess ||
    // The caller sleeps until the decode is done rather than spinning on the stream.
    cudaEventCreateWithFlags(&i.done, cudaEventBlockingSync | cudaEventDisableTiming) !=
      cudaSuccess ||
    nvjpegCreateEx(b, nullptr, nullptr, 0, &i.handle) != NVJPEG_STATUS_SUCCESS ||
    nvjpegDecoderCreate(i.handle, b, &i.decoder) != NVJPEG_STATUS_SUCCESS ||
    nvjpegDecoderStateCreate(i.handle, i.decoder, &i.state) != NVJPEG_STATUS_SUCCESS ||
    nvjpegBufferPinnedCreate(i.handle, nullptr, &i.pinned) != NVJPEG_STATUS_SUCCESS ||
    nvjpegBufferDeviceCreate(i.handle, nullptr, &i.buffer) != NVJPEG_STATUS_SUCCESS ||
    nvjpegStateAttachPinnedBuffer(i.state, i.pinned) != NVJPEG_STATUS_SUCCESS ||
    nvjpegStateAttachDeviceBuffer(i.state, i.buffer) != NVJPEG_STATUS_SUCCESS ||
    nvjpegJpegStreamCreate(i.handle, &i.jpeg) != NVJPEG_STATUS_SUCCESS ||
    nvjpegDecodeParamsCreate(i.handle, &i.params) != NVJPEG_STATUS_SUCCESS) {
    error = "nvJPEG could not be initialized";
    return nullptr;
  }
  return d;
}

auto GpuJpegDecoder::takes(std::string_view format) -> bool
{
  std::string encoding;
  Layout l{};
  decoded_layout(format, 3, encoding, l);
  return l.components != 4;
}

auto GpuJpegDecoder::start(
  const std::uint8_t * in, std::size_t n, std::string_view format, DecodedImage & image) -> bool
{
  Impl & i = *impl_;
  i.started = false;
  unsigned int width = 0;
  unsigned int height = 0;
  unsigned int components = 0;
  if (
    nvjpegJpegStreamParse(i.handle, in, n, 0, 0, i.jpeg) != NVJPEG_STATUS_SUCCESS ||
    nvjpegJpegStreamGetFrameDimensions(i.jpeg, &width, &height) != NVJPEG_STATUS_SUCCESS ||
    nvjpegJpegStreamGetComponentsNum(i.jpeg, &components) != NVJPEG_STATUS_SUCCESS) {
    i.error = "nvJPEG could not read the JPEG header";
    return false;
  }
  Layout l{};
  decoded_layout(format, static_cast<int>(components), image.encoding, l);
  if (l.components == 4) {
    i.error = "nvJPEG does not write " + image.encoding;
    return false;
  }
  const std::uint64_t step = std::uint64_t{width} * static_cast<std::uint64_t>(l.components);
  if (width == 0 || height == 0 || step * height > kMaxDecodedBytes) {
    i.error =
      "the JPEG header claims " + std::to_string(width) + "x" + std::to_string(height) + " pixels";
    return false;
  }
  image.width = width;
  image.height = height;
  image.step = static_cast<std::uint32_t>(step);
  i.step = image.step;
  i.height = height;
  i.format = l.components == 1        ? NVJPEG_OUTPUT_Y
             : l.space == JCS_EXT_RGB ? NVJPEG_OUTPUT_RGBI
                                      : NVJPEG_OUTPUT_BGRI;
  i.started = true;
  return true;
}

auto GpuJpegDecoder::finish(std::uint8_t * host, void * device, void * stream) -> bool
{
  Impl & i = *impl_;
  if (!i.started) {
    i.error = "finish() without a start()";
    return false;
  }
  i.started = false;
  const std::size_t bytes = static_cast<std::size_t>(i.step) * i.height;
  auto * s = stream != nullptr ? static_cast<cudaStream_t>(stream) : i.stream;
  if (device == nullptr) {
    if (bytes > i.device_size) {
      if (i.device != nullptr) {
        cudaFree(i.device);
        i.device = nullptr;
        i.device_size = 0;
      }
      if (cudaMalloc(&i.device, bytes) != cudaSuccess) {
        i.error = "the device buffer for a decoded image could not be allocated";
        return false;
      }
      i.device_size = bytes;
    }
    device = i.device;
  }
  nvjpegImage_t out{};
  out.channel[0] = static_cast<unsigned char *>(device);
  out.pitch[0] = i.step;
  if (
    nvjpegDecodeParamsSetOutputFormat(i.params, i.format) != NVJPEG_STATUS_SUCCESS ||
    nvjpegDecodeJpegHost(i.handle, i.decoder, i.state, i.params, i.jpeg) != NVJPEG_STATUS_SUCCESS ||
    nvjpegDecodeJpegTransferToDevice(i.handle, i.decoder, i.state, i.jpeg, s) !=
      NVJPEG_STATUS_SUCCESS ||
    nvjpegDecodeJpegDevice(i.handle, i.decoder, i.state, &out, s) != NVJPEG_STATUS_SUCCESS ||
    cudaMemcpyAsync(host, device, bytes, cudaMemcpyDeviceToHost, s) != cudaSuccess ||
    cudaEventRecord(i.done, s) != cudaSuccess || cudaEventSynchronize(i.done) != cudaSuccess) {
    i.error = "nvJPEG decoding failed";
    return false;
  }
  return true;
}

auto GpuJpegDecoder::error() const -> const std::string &
{
  return impl_->error;
}
#else
struct GpuJpegDecoder::Impl
{
};
GpuJpegDecoder::GpuJpegDecoder() = default;
GpuJpegDecoder::~GpuJpegDecoder() = default;
auto GpuJpegDecoder::create(std::string & error) -> std::unique_ptr<GpuJpegDecoder>
{
  error = "flux_wrapper was built without nvJPEG";
  return nullptr;
}
auto GpuJpegDecoder::takes(std::string_view /*format*/) -> bool
{
  return false;
}
auto GpuJpegDecoder::start(
  const std::uint8_t * /*in*/, std::size_t /*n*/, std::string_view /*format*/,
  DecodedImage & /*image*/) -> bool
{
  return false;
}
auto GpuJpegDecoder::finish(std::uint8_t * /*host*/, void * /*device*/, void * /*stream*/) -> bool
{
  return false;
}
auto GpuJpegDecoder::error() const -> const std::string &
{
  static const std::string none = "flux_wrapper was built without nvJPEG";
  return none;
}
#endif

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

// For the Python module's ctypes, which reaches the same encoder and decoder through these; not a
// public API. Status: 1 done, 0 failed with why in the *_error() string.
extern "C" {

struct FluxWrapperJpegEncoder
{
  std::unique_ptr<flux_wrapper::detail::JpegEncoder> encoder;
  std::vector<std::uint8_t> out;
  std::string error;
};

auto flux_wrapper_jpeg_encoder_new(int backend) -> FluxWrapperJpegEncoder *
{
  auto * e = new FluxWrapperJpegEncoder();
  e->encoder = flux_wrapper::detail::JpegEncoder::create(
    static_cast<flux_wrapper::JpegBackend>(backend), e->error);
  return e;
}

void flux_wrapper_jpeg_encoder_free(FluxWrapperJpegEncoder * e)
{
  delete e;
}

auto flux_wrapper_jpeg_encoder_error(const FluxWrapperJpegEncoder * e) -> const char *
{
  return e->encoder ? e->encoder->error().c_str() : e->error.c_str();
}

auto flux_wrapper_jpeg_encode(
  FluxWrapperJpegEncoder * e, const std::uint8_t * data, std::size_t size, int on_device,
  void * stream, std::uint32_t width, std::uint32_t height, std::uint32_t step,
  const char * encoding, int quality, const std::uint8_t ** out, std::size_t * out_len) -> int
{
  if (!e->encoder) {
    return 0;
  }
  flux_wrapper::detail::ImageRef ref;
  ref.data = data;
  ref.size = size;
  ref.on_device = on_device != 0;
  ref.stream = stream;
  ref.width = width;
  ref.height = height;
  ref.step = step;
  ref.encoding = encoding;
  if (!e->encoder->encode(ref, quality, e->out)) {
    return 0;
  }
  *out = e->out.data();
  *out_len = e->out.size();
  return 1;
}

// The format's length, 0 when no encoder takes `encoding`; written up to len bytes with a NUL.
auto flux_wrapper_jpeg_format(const char * encoding, char * out, std::size_t len) -> std::size_t
{
  const std::string f = flux_wrapper::detail::jpeg_format(encoding);
  if (len != 0) {
    const std::size_t n = std::min(f.size(), len - 1);
    std::memcpy(out, f.data(), n);
    out[n] = '\0';
  }
  return f.size();
}

auto flux_wrapper_jpeg_decoder_new() -> flux_wrapper::detail::JpegDecoder *
{
  return new flux_wrapper::detail::JpegDecoder();
}

void flux_wrapper_jpeg_decoder_free(flux_wrapper::detail::JpegDecoder * d)
{
  delete d;
}

auto flux_wrapper_jpeg_decoder_error(const flux_wrapper::detail::JpegDecoder * d) -> const char *
{
  return d->error().c_str();
}

// The header: width, height, step and the encoding (NUL-terminated in 32 bytes) of the pixels
// that decode_finish() writes, step * height bytes.
auto flux_wrapper_jpeg_decode_start(
  flux_wrapper::detail::JpegDecoder * d, const std::uint8_t * in, std::size_t n,
  const char * format, std::uint32_t * dims, char * encoding) -> int
{
  flux_wrapper::detail::DecodedImage image;
  if (!d->start(in, n, format, image)) {
    return 0;
  }
  dims[0] = image.width;
  dims[1] = image.height;
  dims[2] = image.step;
  const std::size_t k = std::min<std::size_t>(image.encoding.size(), 31);
  std::memcpy(encoding, image.encoding.data(), k);
  encoding[k] = '\0';
  return 1;
}

auto flux_wrapper_jpeg_decode_finish(flux_wrapper::detail::JpegDecoder * d, std::uint8_t * out)
  -> int
{
  return d->finish(out) ? 1 : 0;
}

// nvJPEG's decoder as the libjpeg one above; null from _new when it cannot be had.
auto flux_wrapper_jpeg_gpu_decoder_new() -> flux_wrapper::detail::GpuJpegDecoder *
{
  std::string unused;
  return flux_wrapper::detail::GpuJpegDecoder::create(unused).release();
}

void flux_wrapper_jpeg_gpu_decoder_free(flux_wrapper::detail::GpuJpegDecoder * d)
{
  delete d;
}

auto flux_wrapper_jpeg_gpu_decoder_error(const flux_wrapper::detail::GpuJpegDecoder * d) -> const
  char *
{
  return d->error().c_str();
}

auto flux_wrapper_jpeg_gpu_decoder_takes(const char * format) -> int
{
  return flux_wrapper::detail::GpuJpegDecoder::takes(format) ? 1 : 0;
}

auto flux_wrapper_jpeg_gpu_decode_start(
  flux_wrapper::detail::GpuJpegDecoder * d, const std::uint8_t * in, std::size_t n,
  const char * format, std::uint32_t * dims, char * encoding) -> int
{
  flux_wrapper::detail::DecodedImage image;
  if (!d->start(in, n, format, image)) {
    return 0;
  }
  dims[0] = image.width;
  dims[1] = image.height;
  dims[2] = image.step;
  const std::size_t k = std::min<std::size_t>(image.encoding.size(), 31);
  std::memcpy(encoding, image.encoding.data(), k);
  encoding[k] = '\0';
  return 1;
}

auto flux_wrapper_jpeg_gpu_decode_finish(
  flux_wrapper::detail::GpuJpegDecoder * d, std::uint8_t * out) -> int
{
  return d->finish(out) ? 1 : 0;
}

}  // extern "C"
