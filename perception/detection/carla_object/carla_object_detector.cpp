#include "perception/detection/carla_object/carla_object_detector.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <string_view>

namespace {

  bool is_supported_object_class(
    const derived_object_msgs::msg::Object& object) {
    if (!object.object_classified) {
      return true;
    }

    using Object = derived_object_msgs::msg::Object;
    const auto class_id = object.classification;
    switch (class_id) {
    case Object::CLASSIFICATION_PEDESTRIAN:
    case Object::CLASSIFICATION_BIKE:
    case Object::CLASSIFICATION_CAR:
    case Object::CLASSIFICATION_TRUCK:
    case Object::CLASSIFICATION_MOTORCYCLE:
    case Object::CLASSIFICATION_OTHER_VEHICLE:
      return true;
    default:
      return false;
    }
  }

  // Class ids in the nuScenes detection-class order (0 car, 1 truck, 3 bus,
  // 8 pedestrian); the RL planner maps them to PlanT classes. Two-wheelers are
  // published unclassified (object_classified = false).
  constexpr std::uint8_t kCar = 0;
  constexpr std::uint8_t kTruck = 1;
  constexpr std::uint8_t kBus = 3;
  constexpr std::uint8_t kPedestrian = 8;

  struct ClassLabel {
    bool classified;
    std::uint8_t class_id;
  };
  constexpr ClassLabel kUnclassified {false, 0};

  // Vehicles whose class is not car. The bridge classifies most vehicles as
  // CAR (their object_type is empty or unknown to it), so the class comes from
  // the CARLA type_id. Any vehicle not listed here (cars, vans, ambulance,
  // midsize SUV, cybertruck, the ego zoox) is car.
  std::optional<ClassLabel> class_label_from_type_id(std::string_view type_id) {
    struct Entry {
      std::string_view type_id;
      ClassLabel label;
    };
    static constexpr Entry kTable[] = {
      {"vehicle.carlamotors.european_hgv", {true, kTruck}},
      {"vehicle.carlamotors.firetruck", {true, kTruck}},
      {"vehicle.carlamotors.carlacola", {true, kTruck}},
      {"vehicle.mitsubishi.fusorosa", {true, kBus}},
      {"vehicle.snu.bus_5511", {true, kBus}},
      {"vehicle.snu.bus_5513", {true, kBus}},
      {"vehicle.snu.bus_5516", {true, kBus}},
      {"vehicle.snu.bus_gwanak02", {true, kBus}},
      {"vehicle.snu.shuttle", {true, kBus}},
      {"vehicle.harley-davidson.low_rider", kUnclassified},
      {"vehicle.kawasaki.ninja", kUnclassified},
      {"vehicle.yamaha.yzf", kUnclassified},
      {"vehicle.vespa.zx125", kUnclassified},
      {"vehicle.bh.crossbike", kUnclassified},
      {"vehicle.diamondback.century", kUnclassified},
      {"vehicle.gazelle.omafiets", kUnclassified},
    };
    for (const auto& entry : kTable) {
      if (entry.type_id == type_id) {
        return entry.label;
      }
    }
    return std::nullopt;
  }

  // Fallback while the actor list has not reported the actor yet.
  ClassLabel class_label_from_classification(std::uint8_t classification) {
    using Object = derived_object_msgs::msg::Object;
    switch (classification) {
    case Object::CLASSIFICATION_PEDESTRIAN:
      return {true, kPedestrian};
    case Object::CLASSIFICATION_BIKE:
    case Object::CLASSIFICATION_MOTORCYCLE:
      return kUnclassified;
    case Object::CLASSIFICATION_TRUCK:
      return {true, kTruck};
    default:  // CAR, OTHER_VEHICLE
      return {true, kCar};
    }
  }

  ClassLabel class_label(
    const derived_object_msgs::msg::Object& object,
    const std::unordered_map<std::uint32_t, std::string>* actor_types) {
    if (!object.object_classified) {
      return kUnclassified;
    }
    if (actor_types != nullptr) {
      const auto it = actor_types->find(object.id);
      if (it != actor_types->end()) {
        if (it->second.rfind("walker.", 0) == 0) {
          return {true, kPedestrian};
        }
        if (const auto mapped = class_label_from_type_id(it->second)) {
          return *mapped;
        }
        return {true, kCar};
      }
    }
    return class_label_from_classification(object.classification);
  }

  bool is_ego_object(
    const derived_object_msgs::msg::Object& object,
    std::optional<std::uint32_t> ego_actor_id) {
    return ego_actor_id.has_value() && object.id == *ego_actor_id;
  }

  float extract_object_yaw(
    const derived_object_msgs::msg::Object& object, float yaw_offset) {
    tf2::Quaternion quaternion(
      object.pose.orientation.x, object.pose.orientation.y,
      object.pose.orientation.z, object.pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
    (void)roll;
    (void)pitch;
    return static_cast<float>(yaw) - yaw_offset;
  }

  snu_taxi::object_detector::DetectedObject build_detected_object(
    const derived_object_msgs::msg::Object& object,
    const snu_taxi::carla_object_detector::CarlaObjectDetector::Config&
      config,
    const std::unordered_map<std::uint32_t, std::string>* actor_types) {
    const float co = std::cos(-config.interface.carla_to_map_yaw);
    const float so = std::sin(-config.interface.carla_to_map_yaw);
    const float ox = static_cast<float>(object.pose.position.x) -
      config.interface.carla_to_map_x;
    const float oy = static_cast<float>(object.pose.position.y) -
      config.interface.carla_to_map_y;
    const float rx = co * ox - so * oy;
    const float ry = so * ox + co * oy;

    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    if (object.shape.type == 1 && !object.shape.dimensions.empty()) {
      dx = std::max(0.0f, static_cast<float>(object.shape.dimensions[0]));
      if (object.shape.dimensions.size() >= 2) {
        dy = std::max(0.0f, static_cast<float>(object.shape.dimensions[1]));
      }
      if (object.shape.dimensions.size() >= 3) {
        dz = std::max(0.0f, static_cast<float>(object.shape.dimensions[2]));
      }
    }
    const auto label = class_label(object, actor_types);

    snu_taxi::object_detector::DetectedObject detected;
    detected.x = rx;
    detected.y = ry;
    detected.z = static_cast<float>(object.pose.position.z);
    detected.yaw = extract_object_yaw(object, config.interface.carla_to_map_yaw);
    detected.dx = dx;
    detected.dy = dy;
    detected.dz = dz;
    detected.confidence = 1.0f;
    detected.object_classified = label.classified;
    detected.class_id = label.class_id;
    // Simulator twist (the bridge already publishes it in the ROS map frame):
    // a vector only needs the calibration ROTATION, not the translation.
    const float tvx = static_cast<float>(object.twist.linear.x);
    const float tvy = static_cast<float>(object.twist.linear.y);
    detected.vx = co * tvx - so * tvy;
    detected.vy = so * tvx + co * tvy;
    // A rotation about z leaves the z angular rate unchanged.
    detected.yaw_rate = static_cast<float>(object.twist.angular.z);
    detected.source_id = object.id;
    return detected;
  }

}  // namespace

namespace snu_taxi::carla_object_detector {

  CarlaObjectDetector::CarlaObjectDetector(const Config& config)
      : config_(&config) {
  }

  std::vector<object_detector::DetectedObject>
  CarlaObjectDetector::detect(
    const derived_object_msgs::msg::ObjectArray& objects,
    std::optional<std::uint32_t> ego_actor_id,
    const std::unordered_map<std::uint32_t, std::string>* actor_types) const {
    std::vector<object_detector::DetectedObject> detected_objects;
    detected_objects.reserve(objects.objects.size());

    for (const auto& object : objects.objects) {
      if (is_ego_object(object, ego_actor_id)) {
        continue;
      }
      if (!is_supported_object_class(object)) {
        continue;
      }
      detected_objects.push_back(
        build_detected_object(object, *config_, actor_types));
    }

    return detected_objects;
  }

}  // namespace snu_taxi::carla_object_detector
