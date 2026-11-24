#include "perception/detection/carla_object/carla_object_source.hpp"

#include <optional>
#include <utility>

namespace snu_taxi::perception {

  CarlaObjectSource::CarlaObjectSource(rclcpp::Node& node, Config config)
      : node_(node),
        config_(std::move(config)),
        detector_(config_.detector) {
    objects_pub_ =
      node_.create_publisher<snu_taxi_interfaces::msg::ObjectStateArray>(
        config_.objects_topic, 10);
    setup_subscriptions();
    RCLCPP_INFO(
      node_.get_logger(),
      "CARLA GT objects -> %s (no tracker, no range limit, id = actor id)",
      config_.objects_topic.c_str());
  }

  void CarlaObjectSource::setup_subscriptions() {
    const std::string carla_ns = "/carla/" + config_.ego_role_name + "/";
    const auto latched_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    vehicle_info_sub_ =
      node_.create_subscription<carla_msgs::msg::CarlaEgoVehicleInfo>(
        carla_ns + "vehicle_info", latched_qos,
        [this](carla_msgs::msg::CarlaEgoVehicleInfo::SharedPtr msg) {
          ego_actor_id_ = msg->id;
          has_ego_actor_id_ = true;
        });
    // Bridge pseudo sensor sensor.pseudo.actor_list (the bringup spawns it).
    // Without it the class falls back to the bridge classification.
    actor_list_sub_ = node_.create_subscription<carla_msgs::msg::CarlaActorList>(
      "/carla/actor_list", 10,
      [this](carla_msgs::msg::CarlaActorList::SharedPtr msg) {
        actor_types_.clear();
        for (const auto& actor : msg->actors) {
          actor_types_.emplace(actor.id, actor.type);
        }
      });
    // /carla/<ego>/objects already excludes the ego; /carla/objects is the
    // fallback until the ego topic shows up.
    global_objects_sub_ =
      node_.create_subscription<derived_object_msgs::msg::ObjectArray>(
        "/carla/objects", 10,
        [this](derived_object_msgs::msg::ObjectArray::SharedPtr msg) {
          objects_callback(*msg, false);
        });
    ego_objects_sub_ =
      node_.create_subscription<derived_object_msgs::msg::ObjectArray>(
        carla_ns + "objects", 10,
        [this](derived_object_msgs::msg::ObjectArray::SharedPtr msg) {
          objects_callback(*msg, true);
        });
  }

  void CarlaObjectSource::objects_callback(
    const derived_object_msgs::msg::ObjectArray& objects, bool is_ego_topic) {
    if (objects.objects.empty()) {
      return;
    }
    if (!is_ego_topic && has_ego_object_topic_) {
      return;
    }
    if (is_ego_topic) {
      has_ego_object_topic_ = true;
    }

    const auto detections = detector_.detect(
      objects,
      has_ego_actor_id_ ? std::optional<std::uint32_t>(ego_actor_id_)
                        : std::nullopt,
      &actor_types_);

    snu_taxi_interfaces::msg::ObjectStateArray out;
    out.header = objects.header;
    out.header.frame_id = "map";
    out.objects.reserve(detections.size());
    for (const auto& d : detections) {
      snu_taxi_interfaces::msg::ObjectState o;
      o.object_id = d.source_id;
      o.x = d.x;
      o.y = d.y;
      o.z = d.z;
      o.yaw = d.yaw;
      o.vx = d.vx;
      o.vy = d.vy;
      o.vz = 0.0f;
      o.yaw_rate = d.yaw_rate;
      o.dx = d.dx;
      o.dy = d.dy;
      o.dz = d.dz;
      o.confidence = d.confidence;
      o.object_classified = d.object_classified;
      o.class_id = d.class_id;
      o.predicted_only = false;
      o.is_landmark = false;
      out.objects.push_back(o);
    }
    objects_pub_->publish(out);
  }

}  // namespace snu_taxi::perception
