#include "perception/detection/carla_object/carla_object_detector.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

  using derived_object_msgs::msg::Object;
  using snu_taxi::carla_object_detector::CarlaObjectDetector;

  Object carla_object(std::uint32_t id, std::uint8_t classification) {
    Object object;
    object.id = id;
    object.object_classified = true;
    object.classification = classification;
    object.pose.orientation.w = 1.0;
    return object;
  }

  // One detection per object, in input order (no ego id, all classes supported).
  std::vector<snu_taxi::object_detector::DetectedObject> detect(
    const std::vector<Object>& objects,
    const std::unordered_map<std::uint32_t, std::string>* actor_types) {
    static const CarlaObjectDetector::Config config {};
    const CarlaObjectDetector detector {config};
    derived_object_msgs::msg::ObjectArray array;
    array.objects = objects;
    return detector.detect(array, std::nullopt, actor_types);
  }

  TEST(CarlaObjectDetector, MapsTypeIdsToClassIds) {
    // The bridge classifies most vehicles as CAR; the type_id decides.
    const std::unordered_map<std::uint32_t, std::string> types {
      {1, "vehicle.carlamotors.european_hgv"},
      {2, "vehicle.mitsubishi.fusorosa"},
      {3, "vehicle.snu.bus_5511"},
      {4, "vehicle.snu.shuttle"},
      {5, "vehicle.snu.zoox"},
      {6, "vehicle.tesla.model3"},
      {7, "vehicle.ford.ambulance"},
      {8, "vehicle.tesla.cybertruck"},
      {9, "walker.pedestrian.0042"},
    };
    std::vector<Object> objects;
    for (std::uint32_t id = 1; id <= 8; ++id) {
      objects.push_back(carla_object(id, Object::CLASSIFICATION_CAR));
    }
    objects.push_back(carla_object(9, Object::CLASSIFICATION_PEDESTRIAN));
    const auto detected = detect(objects, &types);
    ASSERT_EQ(detected.size(), 9u);
    const std::uint8_t expected[] = {1, 3, 3, 3, 0, 0, 0, 0, 8};
    for (std::size_t i = 0; i < detected.size(); ++i) {
      EXPECT_TRUE(detected[i].object_classified) << i;
      EXPECT_EQ(detected[i].class_id, expected[i]) << i;
    }
  }

  TEST(CarlaObjectDetector, PublishesTwoWheelersUnclassified) {
    // Two-wheelers carry no class id.
    const std::unordered_map<std::uint32_t, std::string> types {
      {1, "vehicle.yamaha.yzf"}, {2, "vehicle.gazelle.omafiets"}};
    const auto detected = detect(
      {carla_object(1, Object::CLASSIFICATION_CAR),
       carla_object(2, Object::CLASSIFICATION_CAR),
       carla_object(3, Object::CLASSIFICATION_BIKE)},  // not in the actor list yet
      &types);
    ASSERT_EQ(detected.size(), 3u);
    for (const auto& object : detected) {
      EXPECT_FALSE(object.object_classified);
    }
  }

  TEST(CarlaObjectDetector, FallsBackToBridgeClassificationWithoutActorList) {
    const auto detected = detect(
      {carla_object(1, Object::CLASSIFICATION_CAR),
       carla_object(2, Object::CLASSIFICATION_TRUCK),
       carla_object(3, Object::CLASSIFICATION_PEDESTRIAN)},
      nullptr);
    ASSERT_EQ(detected.size(), 3u);
    EXPECT_EQ(detected[0].class_id, 0);
    EXPECT_EQ(detected[1].class_id, 1);
    EXPECT_EQ(detected[2].class_id, 8);
  }

}  // namespace
