#pragma once

namespace snu_taxi::perception {

  // CARLA world -> ROS map frame offset, shared with the controller side.
  struct CarlaInterfaceConfig {
    float carla_to_map_x = 0.0f;
    float carla_to_map_y = 0.0f;
    float carla_to_map_yaw = 0.0f;
  };

}  // namespace snu_taxi::perception
