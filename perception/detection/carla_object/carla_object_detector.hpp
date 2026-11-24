#pragma once

#include "perception/config.hpp"
#include "perception/detection/common/detected_object.hpp"

#include <derived_object_msgs/msg/object_array.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace snu_taxi::carla_object_detector {

  class CarlaObjectDetector {
  public:
    struct Config {
      perception::CarlaInterfaceConfig interface;
    };

  private:
    const Config* config_;

  public:
    explicit CarlaObjectDetector(const Config& config);

    // class_id (nuScenes class order): looked up by the actor's CARLA type_id
    // when actor_types has it, else derived from the bridge classification.
    std::vector<object_detector::DetectedObject> detect(
      const derived_object_msgs::msg::ObjectArray& objects,
      std::optional<std::uint32_t> ego_actor_id = std::nullopt,
      const std::unordered_map<std::uint32_t, std::string>* actor_types =
        nullptr) const;
  };

}  // namespace snu_taxi::carla_object_detector
