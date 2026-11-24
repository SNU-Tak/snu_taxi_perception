#pragma once

#include <carla_msgs/msg/carla_actor_list.hpp>
#include <carla_msgs/msg/carla_ego_vehicle_info.hpp>
#include <derived_object_msgs/msg/object_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <snu_taxi_interfaces/msg/object_state_array.hpp>

#include "perception/detection/carla_object/carla_object_detector.hpp"

#include <cstdint>
#include <string>
#include <unordered_map>

namespace snu_taxi::perception {

  // CARLA ground truth -> ObjectStateArray for the planners. No tracker and no
  // range limit: every non-ego object in the world, object_id = CARLA actor id,
  // GT velocity and yaw rate, map frame, the bridge stamp. Each planner picks
  // its own input region.
  class CarlaObjectSource {
  public:
    struct Config {
      std::string ego_role_name = "ego_vehicle";
      std::string objects_topic = "/perception/objects";
      snu_taxi::carla_object_detector::CarlaObjectDetector::Config detector;
    };

    CarlaObjectSource(rclcpp::Node& node, Config config);

  private:
    void setup_subscriptions();
    void objects_callback(
      const derived_object_msgs::msg::ObjectArray& objects, bool is_ego_topic);

    rclcpp::Node& node_;
    Config config_;
    bool has_ego_object_topic_ = false;
    bool has_ego_actor_id_ = false;
    std::uint32_t ego_actor_id_ = 0;
    // CARLA actor id -> type_id from /carla/actor_list, for the class ids.
    std::unordered_map<std::uint32_t, std::string> actor_types_;
    snu_taxi::carla_object_detector::CarlaObjectDetector detector_;

    rclcpp::Subscription<carla_msgs::msg::CarlaEgoVehicleInfo>::SharedPtr
      vehicle_info_sub_;
    rclcpp::Subscription<carla_msgs::msg::CarlaActorList>::SharedPtr
      actor_list_sub_;
    rclcpp::Subscription<derived_object_msgs::msg::ObjectArray>::SharedPtr
      global_objects_sub_;
    rclcpp::Subscription<derived_object_msgs::msg::ObjectArray>::SharedPtr
      ego_objects_sub_;
    rclcpp::Publisher<snu_taxi_interfaces::msg::ObjectStateArray>::SharedPtr
      objects_pub_;
  };

}  // namespace snu_taxi::perception
