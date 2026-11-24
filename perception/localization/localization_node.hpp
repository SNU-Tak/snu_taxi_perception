#pragma once

#include <memory>

namespace rclcpp {
  class Node;
}  // namespace rclcpp

namespace snu_taxi {

  std::shared_ptr<rclcpp::Node> make_localization_node();

}  // namespace snu_taxi
