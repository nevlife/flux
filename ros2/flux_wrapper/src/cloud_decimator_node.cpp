// A node that decimates another process's point clouds for a viewer: a CloudDecimator on
// parameters, for a publisher that cannot be changed.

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

auto parse_mode(const std::string & s) -> Decimated
{
  if (s == "always") {
    return Decimated::Always;
  }
  if (s == "on_demand") {
    return Decimated::OnDemand;
  }
  throw std::invalid_argument("mode must be always or on_demand, not '" + s + "'");
}

auto parse_method(const std::string & s) -> Decimation
{
  if (s == "voxel") {
    return Decimation::Voxel;
  }
  if (s == "stride") {
    return Decimation::Stride;
  }
  throw std::invalid_argument("method must be voxel or stride, not '" + s + "'");
}

auto as_stride(std::int64_t n) -> std::uint32_t
{
  if (n < 1 || n > UINT32_MAX) {
    throw std::invalid_argument("stride must be 1 to 2^32 - 1");
  }
  return static_cast<std::uint32_t>(n);
}

}  // namespace

class CloudDecimatorNode : public rclcpp::Node
{
public:
  explicit CloudDecimatorNode(const rclcpp::NodeOptions & options)
  : Node("cloud_decimator", options)
  {
    CloudDecimator::Options o;
    const std::string topic = declare_parameter("topic", "points");
    o.mode = parse_mode(declare_parameter("mode", "always"));
    o.method = parse_method(declare_parameter("method", "voxel"));
    o.voxel_size = static_cast<float>(declare_parameter("voxel_size", 0.1));
    o.stride = as_stride(declare_parameter("stride", 10));
    o.mirror_to_ros = declare_parameter("mirror_to_ros", false);
    decimator_ = std::make_unique<CloudDecimator>(*this, topic, o);
    on_set_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto & p : ps) {
        try {
          if (p.get_name() == "mode") {
            decimator_->set_mode(parse_mode(p.as_string()));
          } else if (p.get_name() == "method") {
            decimator_->set_method(parse_method(p.as_string()));
          } else if (p.get_name() == "voxel_size") {
            decimator_->set_voxel_size(static_cast<float>(p.as_double()));
          } else if (p.get_name() == "stride") {
            decimator_->set_stride(as_stride(p.as_int()));
          } else if (p.get_name() == "topic" || p.get_name() == "mirror_to_ros") {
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
  std::unique_ptr<CloudDecimator> decimator_;
  OnSetParametersCallbackHandle::SharedPtr on_set_;
};

}  // namespace flux_wrapper

RCLCPP_COMPONENTS_REGISTER_NODE(flux_wrapper::CloudDecimatorNode)
