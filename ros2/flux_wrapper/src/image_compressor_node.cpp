// A node that compresses another process's images: an ImageCompressor on parameters, for a
// publisher that cannot be changed. With cuda_input, a Device::Cuda publisher's frames are read in
// device memory.

#include "flux_wrapper/flux_wrapper.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace flux_wrapper
{
namespace
{

auto parse_mode(const std::string & s) -> Compressed
{
  if (s == "always") {
    return Compressed::Always;
  }
  if (s == "on_demand") {
    return Compressed::OnDemand;
  }
  throw std::invalid_argument("mode must be always or on_demand, not '" + s + "'");
}

auto parse_backend(const std::string & s) -> JpegBackend
{
  if (s == "auto") {
    return JpegBackend::Auto;
  }
  if (s == "cpu") {
    return JpegBackend::Cpu;
  }
  if (s == "gpu") {
    return JpegBackend::Gpu;
  }
  throw std::invalid_argument("backend must be auto, cpu or gpu, not '" + s + "'");
}

}  // namespace

class ImageCompressorNode : public rclcpp::Node
{
public:
  explicit ImageCompressorNode(const rclcpp::NodeOptions & options)
  : Node("image_compressor", options)
  {
    ImageCompressor::Options o;
    const std::string topic = declare_parameter("topic", "image");
    o.mode = parse_mode(declare_parameter("mode", "always"));
    o.jpeg_quality = static_cast<int>(declare_parameter("jpeg_quality", 95));
    o.jpeg_backend = parse_backend(declare_parameter("backend", "auto"));
    o.input = declare_parameter("cuda_input", false) ? Device::Cuda : Device::Cpu;
    o.mirror_to_ros = declare_parameter("mirror_to_ros", false);
    compressor_ = std::make_unique<ImageCompressor>(*this, topic, o);
    on_set_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto & p : ps) {
        try {
          if (p.get_name() == "mode") {
            compressor_->set_mode(parse_mode(p.as_string()));
          } else if (p.get_name() == "jpeg_quality") {
            compressor_->set_jpeg_quality(static_cast<int>(p.as_int()));
          } else if (
            p.get_name() == "topic" || p.get_name() == "backend" || p.get_name() == "cuda_input" ||
            p.get_name() == "mirror_to_ros") {
            throw std::invalid_argument(p.get_name() + " is read at start only");
          }
        } catch (const std::exception & e) {
          r.successful = false;
          r.reason = e.what();
        }
      }
      return r;
    });
  }

private:
  std::unique_ptr<ImageCompressor> compressor_;
  OnSetParametersCallbackHandle::SharedPtr on_set_;
};

}  // namespace flux_wrapper

RCLCPP_COMPONENTS_REGISTER_NODE(flux_wrapper::ImageCompressorNode)
