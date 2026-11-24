#pragma once

#include <string>

namespace snu_taxi::perception {

  struct LocalizationConfig {
    std::string ego_role_name = "ego_vehicle";
    std::string input_odometry_topic;   // empty -> /carla/<ego>/odometry
    std::string output_odometry_topic;  // empty -> /localization/<ego>/odometry
  };

}  // namespace snu_taxi::perception
