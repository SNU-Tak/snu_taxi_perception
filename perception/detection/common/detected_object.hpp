#pragma once

#include <cstdint>

namespace snu_taxi::object_detector {

  // One CARLA ground-truth object in the ROS map frame.
  struct DetectedObject {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float yaw = 0.0f;
    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    float confidence = 0.0f;
    bool object_classified = false;
    std::uint8_t class_id = 0;
    // Map-frame velocity [m/s] and yaw rate [rad/s] from the simulator twist.
    float vx = 0.0f;
    float vy = 0.0f;
    float yaw_rate = 0.0f;
    // CARLA actor id, published as the object id.
    std::uint32_t source_id = 0;
  };

}  // namespace snu_taxi::object_detector
