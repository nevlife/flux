#ifndef FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP
#define FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP

// Included by publisher.hpp after Publisher, which this uses and which keeps one of these.
#include "flux_wrapper/detail/jpeg.hpp"
#include "flux_wrapper/executor.hpp"
#include "flux_wrapper/subscription.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace flux_wrapper
{

// Encodes the images of a topic as JPEG into <topic>/compressed, a sensor_msgs/CompressedImage in
// image_transport's compressed format, on a thread of its own that subscribes to the topic with
// depth 1: when encoding falls behind, only the latest image is encoded. Each image is encoded
// once, however many subscribe. Both paths as Publisher and Subscription; on the flux path the
// compressed topic is a flux channel, mirrored to ROS when asked. It takes rgb8, bgr8, rgba8, bgra8
// and mono8; another encoding is logged once and not encoded.
class ImageCompressor
{
public:
  struct Options
  {
    // OnDemand encodes only while <topic>/compressed has a subscriber; Off is not taken.
    Compressed mode = Compressed::Always;
    int jpeg_quality = 95;  // 1 to 100; image_transport's default
    JpegBackend backend = JpegBackend::Auto;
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
  ImageCompressor(NodeT & node, const std::string & image_topic, const Options & options)
  : mode_(options.mode),
    quality_(options.jpeg_quality),
    topic_(image_topic + "/compressed"),
    logger_(node.get_logger())
  {
    if (options.mode == Compressed::Off) {
      throw std::invalid_argument("flux_wrapper: an ImageCompressor needs a mode other than Off");
    }
    check_quality(options.jpeg_quality);
    std::string error;
    encoder_ = detail::JpegEncoder::create(options.backend, error);
    if (!encoder_) {
      throw std::invalid_argument("flux_wrapper: " + error);
    }
    PublisherOptions po;
    po.mirror_to_ros = options.mirror_to_ros;
    out_ =
      std::make_unique<Publisher<sensor_msgs::msg::CompressedImage>>(node, topic_, options.qos, po);
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    SubscriptionOptions so;
    so.callback_group = group_;
    so.max_borrow = 1;
    so.device = options.input == Device::Cuda && options.backend != JpegBackend::Cpu ? Device::Cuda
                                                                                     : Device::Cpu;
    in_ = std::make_unique<Subscription<sensor_msgs::msg::Image>>(
      node, image_topic, rclcpp::QoS(1).best_effort(),
      [this](const View<sensor_msgs::msg::Image> & v) { on_image(v); }, so);
    executor_ = std::make_unique<Executor>();
    executor_->add_callback_group(group_, node.get_node_base_interface());
    thread_ = std::thread([this] { executor_->spin(); });
  }

  ~ImageCompressor()
  {
    executor_->cancel();
    thread_.join();
  }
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
    mode_.store(mode, std::memory_order_relaxed);
  }
  // Any thread; from the next image on.
  void set_jpeg_quality(int quality)
  {
    check_quality(quality);
    quality_.store(quality, std::memory_order_relaxed);
  }

  [[nodiscard]] auto mode() const noexcept -> Compressed
  {
    return mode_.load(std::memory_order_relaxed);
  }
  // Whether images are being encoded: Always, or OnDemand while the compressed topic has a
  // subscriber.
  [[nodiscard]] auto encoding() const -> bool
  {
    return mode() == Compressed::Always || out_->get_subscription_count() != 0;
  }
  [[nodiscard]] auto encoded() const noexcept -> std::uint64_t
  {
    return encoded_.load(std::memory_order_relaxed);
  }

private:
  static void check_quality(int q)
  {
    if (q < 1 || q > 100) {
      throw std::invalid_argument("flux_wrapper: jpeg_quality must be 1 to 100");
    }
  }

  void on_image(const View<sensor_msgs::msg::Image> & v)
  {
    if (!encoding()) {
      return;
    }
    detail::ImageRef ref;
    const auto host = v.data();
    if (v.on_device() && (host.empty() || in_->uses_device())) {
      ref.data = static_cast<const std::uint8_t *>(v.device_ptr());
      ref.on_device = true;
      ref.stream = v.stream();
    } else {
      ref.data = host.data();
    }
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
          logger_, "%s: an image was not compressed: %s; later ones are not logged", topic_.c_str(),
          meta_.format.empty() ? ("encoding '" + encoding_ + "' is not taken").c_str()
                               : encoder_->error().c_str());
      }
      return;
    }
    meta_.header.stamp = v.stamp();
    meta_.header.frame_id = v.frame_id();
    Loan<sensor_msgs::msg::CompressedImage> l = out_->loan();
    if (!l) {
      return;
    }
    l.set_from(meta_);
    const auto d = l.alloc_data(jpeg_.size());
    if (d.size() == jpeg_.size()) {
      std::memcpy(d.data(), jpeg_.data(), jpeg_.size());
    }
    if (out_->publish(std::move(l))) {
      encoded_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  std::atomic<Compressed> mode_;
  std::atomic<int> quality_;
  std::string topic_;
  rclcpp::Logger logger_;
  std::unique_ptr<detail::JpegEncoder> encoder_;
  std::unique_ptr<Publisher<sensor_msgs::msg::CompressedImage>> out_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::unique_ptr<Subscription<sensor_msgs::msg::Image>> in_;
  std::unique_ptr<Executor> executor_;
  std::thread thread_;
  // The executor thread's own: kept across images so that one no larger than the last allocates
  // nothing.
  sensor_msgs::msg::CompressedImage meta_;
  std::string encoding_;
  std::vector<std::uint8_t> jpeg_;
  bool failed_logged_ = false;
  std::atomic<std::uint64_t> encoded_{0};
};

}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_IMAGE_COMPRESSOR_HPP
