#include "perception/localization/localization_node.hpp"

#include "perception/localization/config.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <utility>

// Ground-truth localization: republishes CARLA's ego odometry on the
// localization boundary topic every consumer reads (planners, route_planner). Swapping in a real estimator later only means publishing the
// same topic from another node.

namespace {

  using snu_taxi::perception::LocalizationConfig;

  class LocalizationNode: public rclcpp::Node {
  public:
    LocalizationNode()
        : Node("localization"), config_(load_config(*this)) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        config_.output_odometry_topic, rclcpp::SensorDataQoS());
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        config_.input_odometry_topic, rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr msg) {
          odom_pub_->publish(*msg);
        });
      RCLCPP_INFO(
        get_logger(), "localization (GT) %s -> %s",
        config_.input_odometry_topic.c_str(),
        config_.output_odometry_topic.c_str());
    }

  private:
    static LocalizationConfig load_config(rclcpp::Node& node) {
      LocalizationConfig config;
      config.ego_role_name =
        node.declare_parameter<std::string>("ego_role_name", "ego_vehicle");
      config.input_odometry_topic =
        node.declare_parameter<std::string>("input_odometry_topic", "");
      config.output_odometry_topic =
        node.declare_parameter<std::string>("output_odometry_topic", "");
      if (config.input_odometry_topic.empty()) {
        config.input_odometry_topic =
          "/carla/" + config.ego_role_name + "/odometry";
      }
      if (config.output_odometry_topic.empty()) {
        config.output_odometry_topic =
          "/localization/" + config.ego_role_name + "/odometry";
      }
      return config;
    }

    LocalizationConfig config_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  };

}  // namespace

namespace snu_taxi {

  std::shared_ptr<rclcpp::Node> make_localization_node() {
    return std::make_shared<LocalizationNode>();
  }

}  // namespace snu_taxi
