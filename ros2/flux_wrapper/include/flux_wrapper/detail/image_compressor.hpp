#ifndef FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP
#define FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP

// Included by publisher.hpp after Publisher, which this uses and which keeps one of these.
#include "flux_wrapper/detail/derived_topic.hpp"
#include "flux_wrapper/detail/jpeg.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace flux_wrapper
{

// Encodes the images of a topic as JPEG into <topic>/compressed, a sensor_msgs/CompressedImage in
// image_transport's compressed format, on a thread of its own (detail::DerivedTopic): when encoding
// falls behind only the latest image is encoded, and each image is encoded once however many
// subscribe. Both paths as Publisher and Subscription; on the flux path the compressed topic is a
// flux channel, mirrored to ROS when asked. It takes rgb8, bgr8, rgba8, bgra8 and mono8; another
// encoding, or an image without all its rows, is logged once and not encoded.
class ImageCompressor
: public detail::DerivedTopic<sensor_msgs::msg::Image, sensor_msgs::msg::CompressedImage>
{
public:
  struct Options
  {
    // OnDemand encodes only while <topic>/compressed has a subscriber; Off is not taken.
    Compressed mode = Compressed::Always;
    int jpeg_quality = 95;  // 1 to 100; image_transport's default
    JpegBackend jpeg_backend = JpegBackend::Auto;
    // The images' memory as their publisher's device: Cuda takes device frames as they are.
    Device input = Device::Cpu;
    // flux only: also publish the compressed images to ROS while a ROS subscriber wants them.
    bool mirror_to_ros = false;
    // Of <topic>/compressed. Reliable reaches both reliable and best effort subscribers.
    rclcpp::QoS qos = rclcpp::QoS(1);
  };

  // Throws std::invalid_argument for Off, a quality out of range, or a backend that cannot be
  // had (Gpu without nvJPEG).
  template <class NodeT>
  ImageCompressor(NodeT & node, const std::string & topic, const Options & options)
  : DerivedTopic(
      node, topic + "/compressed", options.qos, options.mirror_to_ros,
      check_mode(options.mode) == Compressed::OnDemand),
    quality_(check_quality(options.jpeg_quality))
  {
    std::string error;
    encoder_ = detail::JpegEncoder::create(options.jpeg_backend, error);
    if (!encoder_) {
      throw std::invalid_argument("flux_wrapper: " + error);
    }
    start(
      node, topic,
      options.input == Device::Cuda && options.jpeg_backend != JpegBackend::Cpu ? Device::Cuda
                                                                                : Device::Cpu);
  }

  ~ImageCompressor() { stop(); }
  ImageCompressor(const ImageCompressor &) = delete;
  auto operator=(const ImageCompressor &) -> ImageCompressor & = delete;
  ImageCompressor(ImageCompressor &&) = delete;
  auto operator=(ImageCompressor &&) -> ImageCompressor & = delete;

  // Any thread. Off is not taken: destroy the compressor instead.
  void set_mode(Compressed mode)
  {
    if (mode == Compressed::Off) {
      throw std::invalid_argument("flux_wrapper: set_mode(Off): destroy the ImageCompressor");
    }
    set_on_demand(mode == Compressed::OnDemand);
  }
  // Any thread; from the next image on.
  void set_jpeg_quality(int quality) { quality_.store(check_quality(quality)); }

  [[nodiscard]] auto mode() const noexcept -> Compressed
  {
    return on_demand() ? Compressed::OnDemand : Compressed::Always;
  }
  // Whether images are being encoded: Always, or OnDemand while the compressed topic has a
  // subscriber.
  [[nodiscard]] auto encoding() const -> bool { return running(); }
  [[nodiscard]] auto encoded() const noexcept -> std::uint64_t { return produced(); }

private:
  static auto check_mode(Compressed m) -> Compressed
  {
    if (m == Compressed::Off) {
      throw std::invalid_argument("flux_wrapper: an ImageCompressor needs a mode other than Off");
    }
    return m;
  }
  static auto check_quality(int q) -> int
  {
    if (q < 1 || q > 100) {
      throw std::invalid_argument("flux_wrapper: jpeg_quality must be 1 to 100");
    }
    return q;
  }

  void use(const View<sensor_msgs::msg::Image> & v) override
  {
    detail::ImageRef ref;
    const auto host = v.data();
    if (v.on_device() && (host.empty() || subscription().uses_device())) {
      ref.data = static_cast<const std::uint8_t *>(v.device_ptr());
      ref.on_device = true;
      ref.stream = v.stream();
    } else {
      ref.data = host.data();
    }
    ref.size = v.size();
    ref.width = v.width();
    ref.height = v.height();
    ref.step = v.step();
    ref.encoding = v.encoding();
    if (ref.encoding != encoding_) {
      encoding_ = ref.encoding;
      meta_.format = detail::jpeg_format(encoding_);
    }
    if (meta_.format.empty() || !encoder_->encode(ref, quality_.load(), jpeg_)) {
      if (!failed_logged_) {
        failed_logged_ = true;
        RCLCPP_ERROR(
          logger(), "%s: an image was not compressed: %s; later ones are not logged",
          topic().c_str(),
          meta_.format.empty() ? ("encoding '" + encoding_ + "' is not taken").c_str()
                               : encoder_->error().c_str());
      }
      return;
    }
    meta_.header.stamp = v.stamp();
    meta_.header.frame_id = v.frame_id();
    Loan<sensor_msgs::msg::CompressedImage> l = loan();
    if (!l) {
      return;
    }
    l.set_from(meta_);
    const auto d = l.alloc_data(jpeg_.size());
    if (d.size() == jpeg_.size()) {
      std::memcpy(d.data(), jpeg_.data(), jpeg_.size());
    }
    publish(std::move(l));
  }

  std::atomic<int> quality_;
  std::unique_ptr<detail::JpegEncoder> encoder_;
  // The thread's own: kept across images so that one no larger than the last allocates nothing.
  sensor_msgs::msg::CompressedImage meta_;
  std::string encoding_;
  std::vector<std::uint8_t> jpeg_;
  bool failed_logged_ = false;
};

}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP
