#ifndef FLUX_BAG_ROSBAG2_COMPAT_HPP
#define FLUX_BAG_ROSBAG2_COMPAT_HPP

#include <rosbag2_cpp/cache/message_cache_interface.hpp>
#include <rosbag2_transport/play_options.hpp>
#include <rosbag2_transport/record_options.hpp>

#include <yaml-cpp/yaml.h>

#include <string>
#include <type_traits>
#include <utility>
#include <vector>

// What rosbag2 0.33 (Lyrical) changed from 0.26 (Jazzy) that record and play use, told apart by
// the members that exist, so that record.cpp and play.cpp have one form for both.
namespace flux_bag::rosbag2
{

// void up to 0.26, whether the message went in from 0.33.
using PushResult =
  decltype(std::declval<rosbag2_cpp::cache::MessageCacheInterface &>().push(nullptr));

template <class T, class = void>
inline constexpr bool kHasActions = false;
template <class T>
inline constexpr bool kHasActions<T, std::void_t<decltype(T::actions_to_filter)>> = true;

template <class T, class = void>
inline constexpr bool kHasOutputFormat = false;
template <class T>
inline constexpr bool kHasOutputFormat<T, std::void_t<decltype(T::output_serialization_format)>> =
  true;

// The format the recorder writes: 0.33 deprecates rmw_serialization_format for this one.
template <class Record = rosbag2_transport::RecordOptions>
auto output_format(Record & r) -> std::string &
{
  if constexpr (kHasOutputFormat<Record>) {
    return r.output_serialization_format;
  } else {
    return r.rmw_serialization_format;
  }
}

// The play options that the rosbag2 decoder of this version leaves out of the YAML.
template <class Play = rosbag2_transport::PlayOptions>
void decode_rest(const YAML::Node & p, Play & o)
{
  o.loop = p["loop"].as<bool>();
  o.topic_remapping_options = p["topic_remapping_options"].as<std::vector<std::string>>();
  o.publish_service_requests = p["publish_service_requests"].as<bool>();
  o.service_requests_source =
    static_cast<decltype(o.service_requests_source)>(p["service_requests_source"].as<int>());
  if constexpr (kHasActions<Play>) {
    o.actions_to_filter = p["actions_to_filter"].as<std::vector<std::string>>();
    o.exclude_actions_to_filter = p["exclude_actions_to_filter"].as<std::vector<std::string>>();
    o.send_actions_as_client = p["send_actions_as_client"].as<bool>();
    // shortcut: message_order orders the ROS topics only, the flux frames play by their receive
    // time; fix when a bag needs flux frames played by send time.
    o.message_order = static_cast<decltype(o.message_order)>(p["message_order"].as<int>());
  }
}

}  // namespace flux_bag::rosbag2

#endif  // FLUX_BAG_ROSBAG2_COMPAT_HPP
