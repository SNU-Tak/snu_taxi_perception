#include "perception/detection/object_detection_node.hpp"

#include "perception/detection/carla_object/carla_object_source.hpp"

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

// CARLA ground-truth object relay: the only object source of the stack.
class ObjectDetectionNode: public rclcpp::Node {
private:
  std::unique_ptr<snu_taxi::perception::CarlaObjectSource> source_;

public:
  ObjectDetectionNode(): Node("object_detection_node") {
    snu_taxi::perception::CarlaObjectSource::Config config;
    config.ego_role_name =
      this->declare_parameter("ego_role_name", std::string("ego_vehicle"));
    config.objects_topic = this->declare_parameter(
      "objects_topic", std::string("/perception/objects"));
    auto& carla = config.detector.interface;
    carla.carla_to_map_x =
      static_cast<float>(this->declare_parameter("carla_to_map_x", 0.0));
    carla.carla_to_map_y =
      static_cast<float>(this->declare_parameter("carla_to_map_y", 0.0));
    carla.carla_to_map_yaw =
      static_cast<float>(this->declare_parameter("carla_to_map_yaw", 0.0));
    source_ = std::make_unique<snu_taxi::perception::CarlaObjectSource>(
      *this, std::move(config));
  }
};

namespace snu_taxi {

  std::shared_ptr<rclcpp::Node> make_object_detection_node() {
    return std::make_shared<ObjectDetectionNode>();
  }

}  // namespace snu_taxi
