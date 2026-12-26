#ifndef FLUX_WRAPPER_SUBSCRIPTION_HPP
#define FLUX_WRAPPER_SUBSCRIPTION_HPP

#include "flux_wrapper/detail/jpeg.hpp"
#include "flux_wrapper/messages.hpp"
#include "flux_wrapper/runtime.hpp"

#include <rclcpp/rclcpp.hpp>

#ifdef USE_FLUX_ENABLED
#include <flux/subscription.hpp>
#endif

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace flux_wrapper
{
namespace detail
{
// flux's QoS max_borrow default; the number only in a build without flux.
inline auto default_max_borrow() noexcept -> std::uint32_t
{
#ifdef USE_FLUX_ENABLED
  return flux::QoS().max_borrow();
#else
  return 4;
#endif
}
}  // namespace detail

struct SubscriptionOptions
{
  // Null: the node's default group. On the flux path the subscription is served by the flux
  // executor that runs this group (flux_wrapper::Executor, a flux component container).
  rclcpp::CallbackGroup::SharedPtr callback_group;
  // Cuda: every frame's data field is in device memory (View::on_device()), whatever the
  // publisher's device. Where the GPU cannot read a host publisher's frame in place, flux copies it
  // to the device at take; on the ROS path each message is copied to one of max_borrow device
  // buffers of the subscription's. With Cpu, frames of a Device::Cuda publisher on a discrete GPU
  // are copied to host memory at take. A type without a root data is Cpu, with a warning.
  Device device = Device::Cpu;
  // Views alive at once: the one in a callback and those a HeldCallback keeps. Over flux a frame
  // past it waits in the publisher's ring, and a publisher of max_borrow slots or fewer is refused,
  // with flux::Error at construction or, under an executor, logged once and left out until it
  // restarts. Over ROS it bounds only the device buffers of Device::Cuda: a message that finds
  // none free is skipped. flux's QoS default.
  std::uint32_t max_borrow = detail::default_max_borrow();
  // Image only. Compressed subscribes to <topic>/compressed, image_transport's JPEG topic or a
  // PublisherOptions::compressed channel, and gives each image decoded, in the encoding its format
  // names (rgb8, bgr8, rgba8, bgra8, mono8). An image that does not decode is skipped and counted
  // in rejected().
  Transport transport = Transport::Raw;
  // Transport::Compressed's decoder: Cpu (libjpeg-turbo), Gpu (nvJPEG, for rgb8, bgr8 and mono8;
  // the CPU decodes the others), or Auto: nvJPEG with Device::Cuda, the CPU otherwise. Gpu throws
  // std::invalid_argument at construction where nvJPEG cannot be had.
  JpegBackend jpeg_backend = JpegBackend::Auto;
};

namespace detail
{

// Calls a Callback with a View that lives for the call, or a HeldCallback with one that keeps
// alive the frame or message it reads.
template <class MsgT>
class Sink
{
public:
  using Callback = std::function<void(const View<MsgT> &)>;
  using HeldCallback = std::function<void(std::shared_ptr<const View<MsgT>>)>;

  explicit Sink(Callback cb) : cb_(std::move(cb)) {}
  explicit Sink(HeldCallback cb) : held_(std::move(cb)) {}

  // make(owner) is the View of what owner keeps alive.
  template <class Owner, class Make>
  void operator()(Owner && owner, const Make & make) const
  {
    if (!held_) {
      cb_(make(owner));
      return;
    }
    // One allocation a frame, not proportional to the message, as message_filters' StampedFrame.
    auto kept = std::make_shared<Kept<std::decay_t<Owner>>>(std::forward<Owner>(owner));
    kept->view.emplace(make(kept->owner));
    held_(std::shared_ptr<const View<MsgT>>(kept, &*kept->view));
  }

private:
  template <class Owner>
  struct Kept
  {
    template <class O>
    explicit Kept(O && o) : owner(std::forward<O>(o))
    {
    }

    Owner owner;
    std::optional<View<MsgT>> view;
  };

  Callback cb_;
  HeldCallback held_;
};

#ifdef FLUX_WRAPPER_CUDA
// The device buffers of a ROS-path subscription with Device::Cuda, one a View alive at once, each
// on its own stream. A buffer is written again only once the View that read it is gone, and then
// after the work queued on its stream.
class StagingPool : public std::enable_shared_from_this<StagingPool>
{
public:
  class Lease
  {
  public:
    Lease() = default;
    Lease(std::shared_ptr<StagingPool> pool, std::size_t i, const void * device) noexcept
    : pool_(std::move(pool)), i_(i), device_(device)
    {
    }
    ~Lease()
    {
      if (pool_) {
        pool_->busy_[i_].store(false, std::memory_order_release);
      }
    }
    Lease(const Lease &) = delete;
    auto operator=(const Lease &) -> Lease & = delete;
    Lease(Lease && o) noexcept : pool_(std::move(o.pool_)), i_(o.i_), device_(o.device_) {}
    auto operator=(Lease &&) -> Lease & = delete;

    explicit operator bool() const noexcept { return pool_ != nullptr; }
    [[nodiscard]] auto device() const noexcept -> const void * { return device_; }
    [[nodiscard]] auto stream() const noexcept -> cudaStream_t
    {
      return pool_->bufs_[i_]->stream();
    }

  private:
    std::shared_ptr<StagingPool> pool_;
    std::size_t i_ = 0;
    const void * device_ = nullptr;
  };

  // Null when a stream could not be created.
  static auto create(std::uint32_t n) -> std::shared_ptr<StagingPool>
  {
    std::shared_ptr<StagingPool> pool(new StagingPool(n));
    for (auto & b : pool->bufs_) {
      b = DeviceStaging::create();
      if (!b) {
        return nullptr;
      }
    }
    return pool;
  }

  // A free buffer of n bytes to write on its stream. Empty when every buffer is held or the
  // buffer could not grow.
  auto lease(std::size_t n) -> Lease
  {
    for (std::size_t i = 0; i < bufs_.size(); ++i) {
      if (busy_[i].exchange(true, std::memory_order_acquire)) {
        continue;
      }
      const void * d = bufs_[i]->reserve(n != 0 ? n : 1);
      if (d == nullptr) {
        busy_[i].store(false, std::memory_order_release);
        return {};
      }
      return {shared_from_this(), i, d};
    }
    return {};
  }
  // Copies n bytes to a free buffer. Empty when every buffer is held or the copy failed.
  auto upload(const std::uint8_t * src, std::size_t n) -> Lease
  {
    for (std::size_t i = 0; i < bufs_.size(); ++i) {
      if (busy_[i].exchange(true, std::memory_order_acquire)) {
        continue;
      }
      const void * d = bufs_[i]->upload(src, n);
      if (d == nullptr) {
        busy_[i].store(false, std::memory_order_release);
        return {};
      }
      return {shared_from_this(), i, d};
    }
    return {};
  }

private:
  explicit StagingPool(std::uint32_t n) : bufs_(n), busy_(new std::atomic<bool>[n] {}) {}

  std::vector<std::unique_ptr<DeviceStaging>> bufs_;
  std::unique_ptr<std::atomic<bool>[]> busy_;
};

// A ROS message and the device buffer it was copied to.
template <class MsgT>
struct StagedMessage
{
  typename MsgT::ConstSharedPtr msg;
  StagingPool::Lease lease;
};
#endif

// Transport::Compressed: each JPEG decoded on the taking thread into an Image that is used again
// while no View holds it, so that one no larger than the last allocates nothing.
class Decoding
{
public:
  Decoding(rclcpp::Logger logger, std::string topic, JpegBackend backend, bool cuda)
  : logger_(std::move(logger)), topic_(std::move(topic))
  {
    if (backend == JpegBackend::Gpu || (backend == JpegBackend::Auto && cuda)) {
      std::string why;
      gpu_ = GpuJpegDecoder::create(why);
      if (!gpu_ && backend == JpegBackend::Gpu) {
        throw std::invalid_argument("flux_wrapper: " + why);
      }
    }
  }

  // nvJPEG decodes this subscription's images.
  [[nodiscard]] auto gpu() const noexcept -> bool { return gpu_ != nullptr; }

  template <class SinkT>
  void operator()(const View<sensor_msgs::msg::CompressedImage> & v, const SinkT & sink)
  {
    if (!image_ || image_.use_count() > 1) {
      image_ = std::make_shared<sensor_msgs::msg::Image>();
    }
    const auto in = v.data();
    const std::string_view format = v.format();
    if (gpu_ && GpuJpegDecoder::takes(format)) {
      if (!gpu_->start(in.data(), in.size(), format, meta_)) {
        reject(gpu_->error());
        return;
      }
      const std::size_t bytes = static_cast<std::size_t>(meta_.step) * meta_.height;
      image_->data.resize(bytes);
#ifdef FLUX_WRAPPER_CUDA
      if (pool) {
        StagingPool::Lease lease = pool->lease(bytes);
        // The lease's buffer is this decode's until the View that reads it goes.
        if (
          !lease ||
          !gpu_->finish(image_->data.data(), const_cast<void *>(lease.device()), lease.stream())) {
          reject(lease ? gpu_->error() : "its max_borrow device buffers are held");
          return;
        }
        fill(v);
        sink(
          StagedMessage<sensor_msgs::msg::Image>{image_, std::move(lease)},
          [](const StagedMessage<sensor_msgs::msg::Image> & s) {
            return View<sensor_msgs::msg::Image>(*s.msg, s.lease.device(), s.lease.stream());
          });
        return;
      }
#endif
      if (!gpu_->finish(image_->data.data())) {
        reject(gpu_->error());
        return;
      }
    } else if (!decoder_.decode(in.data(), in.size(), format, meta_, image_->data)) {
      reject(decoder_.error());
      return;
    }
    fill(v);
#ifdef FLUX_WRAPPER_CUDA
    if (pool) {
      StagingPool::Lease lease = pool->upload(image_->data.data(), image_->data.size());
      if (!lease) {
        reject("its max_borrow device buffers held or the copy to the device failed");
        return;
      }
      sink(
        StagedMessage<sensor_msgs::msg::Image>{image_, std::move(lease)},
        [](const StagedMessage<sensor_msgs::msg::Image> & s) {
          return View<sensor_msgs::msg::Image>(*s.msg, s.lease.device(), s.lease.stream());
        });
      return;
    }
#endif
    sink(
      std::shared_ptr<const sensor_msgs::msg::Image>(image_),
      [](const std::shared_ptr<const sensor_msgs::msg::Image> & p) {
        return View<sensor_msgs::msg::Image>(*p);
      });
  }

  [[nodiscard]] auto rejected() const noexcept -> std::uint64_t
  {
    return rejected_.load(std::memory_order_relaxed);
  }

#ifdef FLUX_WRAPPER_CUDA
  std::shared_ptr<StagingPool> pool;
#endif

private:
  void fill(const View<sensor_msgs::msg::CompressedImage> & v)
  {
    image_->header.stamp = v.stamp();
    image_->header.frame_id = v.frame_id();
    image_->height = meta_.height;
    image_->width = meta_.width;
    image_->step = meta_.step;
    image_->encoding = meta_.encoding;
    image_->is_bigendian = 0;
  }

  void reject(const std::string & why)
  {
    if (rejected_.fetch_add(1, std::memory_order_relaxed) == 0) {
      RCLCPP_ERROR(
        logger_,
        "%s: skipped an image that did not decode: %s; later ones are counted in "
        "rejected(), not logged",
        topic_.c_str(), why.c_str());
    }
  }

  rclcpp::Logger logger_;
  std::string topic_;
  JpegDecoder decoder_;
  std::unique_ptr<GpuJpegDecoder> gpu_;
  DecodedImage meta_;
  std::shared_ptr<sensor_msgs::msg::Image> image_;
  std::atomic<std::uint64_t> rejected_{0};
};

}  // namespace detail

template <class MsgT>
class Subscription;

// One topic over flux or over ROS, chosen once per process by use_flux(). The callback gets a
// View with the message's fields on both paths. On the flux path a Callback's View aliases the
// slot and is valid only during the call; a HeldCallback's View keeps its frame or message, and on
// the flux path its slot, as long as a copy of the pointer lives (SubscriptionOptions::max_borrow).
// Keep the Subscription alive as long as the executor that serves it, as a member of the node. On
// the flux path it also takes the frames of a publisher with Device::Cuda, for a type with a root
// data. A build with flux needs the adapter of MsgT (detail::Adapter).
template <class MsgT>
class Subscription
{
public:
  using Callback = typename detail::Sink<MsgT>::Callback;
  using HeldCallback = typename detail::Sink<MsgT>::HeldCallback;

  template <class NodeT>
  Subscription(
    NodeT & node, const std::string & topic, const rclcpp::QoS & qos, Callback callback,
    const SubscriptionOptions & options = {})
  {
    open(
      node, topic, qos, std::make_shared<const detail::Sink<MsgT>>(std::move(callback)), options);
  }
  template <class NodeT>
  Subscription(
    NodeT & node, const std::string & topic, const rclcpp::QoS & qos, HeldCallback callback,
    const SubscriptionOptions & options = {})
  {
    open(
      node, topic, qos, std::make_shared<const detail::Sink<MsgT>>(std::move(callback)), options);
  }

  [[nodiscard]] auto uses_flux() const noexcept -> bool
  {
#ifdef USE_FLUX_ENABLED
    return flux_ != nullptr || compressed_flux_;
#else
    return false;
#endif
  }

  // Device::Cuda was asked for and is used.
  [[nodiscard]] auto uses_device() const noexcept -> bool { return device_; }
  // Transport::Compressed decodes with nvJPEG (SubscriptionOptions::jpeg_backend).
  [[nodiscard]] auto decodes_on_gpu() const noexcept -> bool
  {
    return decoding_ && decoding_->gpu();
  }

  // Frames of a Device::Cuda publisher skipped for a bad aux header, and with
  // Transport::Compressed images that did not decode; the first is logged.
  [[nodiscard]] auto rejected() const noexcept -> std::uint64_t
  {
    if (decoding_) {
      return decoding_->rejected();
    }
#ifdef USE_FLUX_ENABLED
    if (rejects_) {
      return rejects_->count.load(std::memory_order_relaxed);
    }
#endif
    return 0;
  }

private:
  using SinkPtr = std::shared_ptr<const detail::Sink<MsgT>>;

  template <class NodeT>
  void open(
    NodeT & node, const std::string & topic, const rclcpp::QoS & qos, SinkPtr sink,
    const SubscriptionOptions & options)
  {
    if (options.max_borrow == 0) {
      throw std::invalid_argument("flux_wrapper: max_borrow must be >= 1");
    }
    [[maybe_unused]] const bool cuda =
      detail::cuda_usable<MsgT>(node.get_logger(), topic, options.device);
    if (options.transport == Transport::Compressed) {
      if constexpr (std::is_same_v<MsgT, sensor_msgs::msg::Image>) {
        open_compressed(node, topic, qos, std::move(sink), options, cuda);
        return;
      } else {
        throw std::invalid_argument("flux_wrapper: Transport::Compressed takes an Image topic");
      }
    }
#ifdef USE_FLUX_ENABLED
    if (use_flux()) {
      flux::QoS q(static_cast<std::uint32_t>(qos.depth()));
      if (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
        q.transient_local(static_cast<std::uint32_t>(qos.depth()));
      }
      q.max_borrow(options.max_borrow);
      using Adapter = detail::AdapterT<MsgT>;
      const flux::Device device = cuda ? flux::Device::Cuda : flux::Device::Cpu;
      if constexpr (detail::kRootData<MsgT>) {
        if (cuda) {
          flux::SubscriptionOptions o;
          o.device = device;
          flux_ = std::make_unique<flux::Subscription>(
            node, topic, q,
            [sink](flux::Frame && f) {
              (*sink)(std::move(f), [](const flux::Frame & g) {
                const typename Adapter::View v(g);
                return View<MsgT>(v, v.data__device().data(), g.stream());
              });
            },
            o, Adapter::kFingerprint);
          device_ = true;
        }
      }
      if (!flux_) {
        flux_ = std::make_unique<flux::Subscription>(
          node, topic, q,
          [sink](flux::Frame && f) {
            (*sink)(std::move(f), [](const flux::Frame & g) {
              return View<MsgT>(typename Adapter::View(g));
            });
          },
          flux::SubscriptionOptions(), Adapter::kFingerprint);
      }
      // Views kept past the callback hold slots, and the publisher needs one to write into.
      flux_->require_publisher_slots(options.max_borrow + 1);
      flux_->add_to_callback_group(node, options.callback_group);
      // Only a type with a root data has frames of a Device::Cuda publisher.
      if constexpr (detail::kRootData<MsgT>) {
        open_gpu(node, topic, q, std::move(sink), options, device);
      }
      return;
    }
#else
    if (detail::flux_requested()) {
      RCLCPP_WARN_ONCE(
        node.get_logger(), "ENABLE_FLUX=1, but flux_wrapper was built without flux: ROS path");
    }
#endif
    rclcpp::SubscriptionOptions ros_options;
    ros_options.callback_group = options.callback_group;
#ifdef FLUX_WRAPPER_CUDA
    if constexpr (detail::kRootData<MsgT>) {
      if (cuda) {
        std::shared_ptr<detail::StagingPool> pool = detail::StagingPool::create(options.max_borrow);
        if (pool) {
          ros_ = rclcpp::create_subscription<MsgT>(
            node, topic, qos,
            [sink, pool, logger = node.get_logger(), topic,
             logged = std::make_shared<std::atomic<bool>>(false)](
              const typename MsgT::ConstSharedPtr & m) {
              detail::StagingPool::Lease lease = pool->upload(m->data.data(), m->data.size());
              if (!lease) {
                if (!logged->exchange(true, std::memory_order_relaxed)) {
                  RCLCPP_ERROR(
                    logger,
                    "%s: Device::Cuda: a message could not be copied to the device, its max_borrow "
                    "buffers held or the copy failed, and was skipped; later ones are not logged",
                    topic.c_str());
                }
                return;
              }
              (*sink)(
                detail::StagedMessage<MsgT>{m, std::move(lease)},
                [](const detail::StagedMessage<MsgT> & s) {
                  return View<MsgT>(*s.msg, s.lease.device(), s.lease.stream());
                });
            },
            ros_options);
          device_ = true;
          return;
        }
        RCLCPP_WARN(
          node.get_logger(), "%s: Device::Cuda: no CUDA stream could be created; using Cpu",
          topic.c_str());
      }
    }
#endif
    ros_ = rclcpp::create_subscription<MsgT>(
      node, topic, qos,
      [sink](const typename MsgT::ConstSharedPtr & m) {
        (*sink)(m, [](const typename MsgT::ConstSharedPtr & p) { return View<MsgT>(*p); });
      },
      ros_options);
  }

  template <class NodeT>
  void open_compressed(
    NodeT & node, const std::string & topic, const rclcpp::QoS & qos, SinkPtr sink,
    const SubscriptionOptions & options, [[maybe_unused]] bool cuda)
  {
    const std::string name = topic + "/compressed";
    decoding_ =
      std::make_shared<detail::Decoding>(node.get_logger(), name, options.jpeg_backend, cuda);
#ifdef FLUX_WRAPPER_CUDA
    if (cuda) {
      decoding_->pool = detail::StagingPool::create(options.max_borrow);
      if (!decoding_->pool) {
        RCLCPP_WARN(
          node.get_logger(), "%s: Device::Cuda: no CUDA stream could be created; using Cpu",
          topic.c_str());
      }
    }
    device_ = decoding_->pool != nullptr;
#endif
    // Views of the JPEG end with the decode, so one is enough; a held View holds the Image.
    SubscriptionOptions o;
    o.callback_group = options.callback_group;
    o.max_borrow = 1;
    auto in = std::make_shared<Subscription<sensor_msgs::msg::CompressedImage>>(
      node, name, qos,
      [sink = std::move(sink), d = decoding_](const View<sensor_msgs::msg::CompressedImage> & v) {
        (*d)(v, *sink);
      },
      o);
#ifdef USE_FLUX_ENABLED
    compressed_flux_ = in->uses_flux();
#endif
    compressed_ = std::move(in);
  }

#ifdef USE_FLUX_ENABLED
  struct Rejects
  {
    Rejects(rclcpp::Logger l, std::string t) : logger(std::move(l)), topic(std::move(t)) {}

    rclcpp::Logger logger;
    std::string topic;
    std::atomic<std::uint64_t> count{0};
  };

  template <class NodeT>
  void open_gpu(
    NodeT & node, const std::string & topic, const flux::QoS & q, SinkPtr sink,
    const SubscriptionOptions & options, flux::Device device)
  {
    rejects_ = std::make_shared<Rejects>(node.get_logger(), topic);
    auto on_frame = [sink = std::move(sink), r = rejects_](flux::Frame && f) {
      const auto fields = detail::gpu_fields<MsgT>(f);
      if (!fields) {
        if (r->count.fetch_add(1, std::memory_order_relaxed) == 0) {
          RCLCPP_ERROR(
            r->logger,
            "%s: skipped a GPU frame with a bad aux header (%zu bytes); later ones are counted "
            "in rejected(), not logged",
            r->topic.c_str(), f.aux().size());
        }
        return;
      }
      (*sink)(std::move(f), [&fields](const flux::Frame & g) { return View<MsgT>(g, *fields); });
    };
    flux::SubscriptionOptions o;
    o.device = device;
    gpu_ = std::make_unique<flux::Subscription>(
      node, topic, q, std::move(on_frame), o, detail::Gpu<MsgT>::kFingerprint);
    gpu_->require_publisher_slots(options.max_borrow + 1);
    gpu_->add_to_callback_group(node, options.callback_group);
  }

  std::unique_ptr<flux::Subscription> flux_;
  std::shared_ptr<Rejects> rejects_;
  std::unique_ptr<flux::Subscription> gpu_;
  bool compressed_flux_ = false;
#endif
  typename rclcpp::Subscription<MsgT>::SharedPtr ros_;
  std::shared_ptr<detail::Decoding> decoding_;
  // Transport::Compressed: the Subscription<CompressedImage> that feeds decoding_.
  std::shared_ptr<void> compressed_;
  bool device_ = false;
};

// As rclcpp::create_subscription. The callback takes a View or a shared_ptr to one to hold.
template <class MsgT, class NodeT, class CallbackT>
auto create_subscription(
  NodeT & node, const std::string & topic, const rclcpp::QoS & qos, CallbackT && callback,
  const SubscriptionOptions & options = {}) -> std::shared_ptr<Subscription<MsgT>>
{
  return std::make_shared<Subscription<MsgT>>(
    node, topic, qos, std::forward<CallbackT>(callback), options);
}

}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_SUBSCRIPTION_HPP
