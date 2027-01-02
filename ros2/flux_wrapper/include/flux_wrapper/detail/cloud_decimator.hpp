#ifndef FLUX_WRAPPER_DETAIL_CLOUD_DECIMATOR_HPP
#define FLUX_WRAPPER_DETAIL_CLOUD_DECIMATOR_HPP

// Included by publisher.hpp after Publisher, which this uses and which keeps one of these.
#include "flux_wrapper/detail/cloud.hpp"
#include "flux_wrapper/detail/derived_topic.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace flux_wrapper
{

// Publishes a lighter copy of a PointCloud2 topic to <topic>/decimated for a viewer, on a thread
// of its own (detail::DerivedTopic): each cloud is decimated once however many subscribe, and only
// the latest when it falls behind. The output keeps every field of the kept points, as one row
// (height 1), dense: points whose x, y or z is not finite are dropped. x, y and z must be FLOAT32;
// another cloud is logged once and not decimated.
class CloudDecimator
: public detail::DerivedTopic<sensor_msgs::msg::PointCloud2, sensor_msgs::msg::PointCloud2>
{
public:
  struct Options
  {
    // OnDemand decimates only while <topic>/decimated has a subscriber; Off is not taken.
    Decimated mode = Decimated::Always;
    Decimation method = Decimation::Voxel;
    float voxel_size = 0.1F;    // metres, > 0
    std::uint32_t stride = 10;  // >= 1
    // flux only: also publish the decimated clouds to ROS while a ROS subscriber wants them.
    bool mirror_to_ros = false;
    rclcpp::QoS qos = rclcpp::QoS(1);
  };

  // Throws std::invalid_argument for Off, a voxel size that is not positive or a stride of 0.
  template <class NodeT>
  CloudDecimator(NodeT & node, const std::string & topic, const Options & options)
  : DerivedTopic(
      node, topic + "/decimated", options.qos, options.mirror_to_ros,
      check_mode(options.mode) == Decimated::OnDemand),
    method_(options.method),
    voxel_size_(check_voxel(options.voxel_size)),
    stride_(check_stride(options.stride))
  {
    start(node, topic, Device::Cpu);
  }

  ~CloudDecimator() { stop(); }
  CloudDecimator(const CloudDecimator &) = delete;
  auto operator=(const CloudDecimator &) -> CloudDecimator & = delete;
  CloudDecimator(CloudDecimator &&) = delete;
  auto operator=(CloudDecimator &&) -> CloudDecimator & = delete;

  // Any thread. Off is not taken: destroy the decimator instead.
  void set_mode(Decimated mode)
  {
    if (mode == Decimated::Off) {
      throw std::invalid_argument("flux_wrapper: set_mode(Off): destroy the CloudDecimator");
    }
    set_on_demand(mode == Decimated::OnDemand);
  }
  // Any thread; from the next cloud on.
  void set_voxel_size(float size) { voxel_size_.store(check_voxel(size)); }
  void set_stride(std::uint32_t n) { stride_.store(check_stride(n)); }
  void set_method(Decimation method) { method_.store(method); }

  [[nodiscard]] auto mode() const noexcept -> Decimated
  {
    return on_demand() ? Decimated::OnDemand : Decimated::Always;
  }
  [[nodiscard]] auto decimating() const -> bool { return running(); }
  [[nodiscard]] auto decimated() const noexcept -> std::uint64_t { return produced(); }

private:
  static auto check_mode(Decimated m) -> Decimated
  {
    if (m == Decimated::Off) {
      throw std::invalid_argument("flux_wrapper: a CloudDecimator needs a mode other than Off");
    }
    return m;
  }
  static auto check_voxel(float v) -> float
  {
    if (!(v > 0.0F) || !std::isfinite(v)) {
      throw std::invalid_argument("flux_wrapper: voxel_size must be > 0");
    }
    return v;
  }
  static auto check_stride(std::uint32_t n) -> std::uint32_t
  {
    if (n == 0) {
      throw std::invalid_argument("flux_wrapper: the decimation stride must be >= 1");
    }
    return n;
  }

  // x, y and z of `v` as FLOAT32 offsets inside a point; why not in `why` otherwise.
  auto xyz(const View<sensor_msgs::msg::PointCloud2> & v, detail::CloudRef & c, std::string & why)
    -> bool
  {
    int found = 0;
    for (std::size_t i = 0; i < v.fields_size(); ++i) {
      const auto f = v.field(i);
      std::uint32_t * at = f.name == "x"   ? &c.x
                           : f.name == "y" ? &c.y
                           : f.name == "z" ? &c.z
                                           : nullptr;
      if (at == nullptr) {
        continue;
      }
      if (
        f.datatype != sensor_msgs::msg::PointField::FLOAT32 || c.point_step < 4 ||
        f.offset > c.point_step - 4) {
        why = "field " + std::string(f.name) + " is not a FLOAT32 inside the point";
        return false;
      }
      *at = f.offset;
      ++found;
    }
    if (found != 3) {
      why = "it has no x, y and z";
      return false;
    }
    return true;
  }

  void use(const View<sensor_msgs::msg::PointCloud2> & v) override
  {
    detail::CloudRef c;
    const auto data = v.data();
    c.data = data.data();
    c.width = v.width();
    c.height = v.height();
    c.point_step = v.point_step();
    c.row_step = v.row_step();
    std::string why;
    const bool fits = c.height == 0 || c.width == 0 ||
                      (c.point_step != 0 && c.width <= c.row_step / c.point_step &&
                       c.height <= data.size() / c.row_step);
    if (!fits) {
      why = "its data is shorter than height x row_step, or a row than width x point_step";
    }
    if (!why.empty() || !xyz(v, c, why)) {
      if (!failed_logged_) {
        failed_logged_ = true;
        RCLCPP_ERROR(
          logger(), "%s: a cloud was not decimated: %s; later ones are not logged", topic().c_str(),
          why.c_str());
      }
      return;
    }
    const std::uint32_t kept = method_.load() == Decimation::Voxel
                                 ? sampler_.voxel(c, voxel_size_.load(), points_)
                                 : sampler_.stride(c, stride_.load(), points_);
    meta_.header.stamp = v.stamp();
    meta_.header.frame_id = v.frame_id();
    meta_.fields.resize(v.fields_size());
    for (std::size_t i = 0; i < meta_.fields.size(); ++i) {
      const auto f = v.field(i);
      meta_.fields[i].name = f.name;
      meta_.fields[i].offset = f.offset;
      meta_.fields[i].datatype = f.datatype;
      meta_.fields[i].count = f.count;
    }
    meta_.height = 1;
    meta_.width = kept;
    meta_.is_bigendian = v.is_bigendian();
    meta_.point_step = c.point_step;
    meta_.row_step = kept * c.point_step;
    meta_.is_dense = true;
    Loan<sensor_msgs::msg::PointCloud2> l = loan();
    if (!l) {
      return;
    }
    l.set_from(meta_);
    const auto d = l.alloc_data(points_.size());
    if (d.size() == points_.size()) {
      std::memcpy(d.data(), points_.data(), points_.size());
    }
    publish(std::move(l));
  }

  std::atomic<Decimation> method_;
  std::atomic<float> voxel_size_;
  std::atomic<std::uint32_t> stride_;
  // The thread's own: kept across clouds so that one no larger than the last allocates nothing.
  detail::PointSampler sampler_;
  std::vector<std::uint8_t> points_;
  sensor_msgs::msg::PointCloud2 meta_;
  bool failed_logged_ = false;
};

}  // namespace flux_wrapper

#endif  // FLUX_WRAPPER_DETAIL_CLOUD_DECIMATOR_HPP
