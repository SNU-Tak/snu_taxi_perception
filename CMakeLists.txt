cmake_minimum_required(VERSION 3.18)
project(snu_taxi_perception LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(snu_taxi_interfaces REQUIRED)
find_package(carla_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(derived_object_msgs REQUIRED)
find_package(tf2 REQUIRED)

# CARLA ground truth -> map-frame objects (pure conversion, unit tested).
add_library(
  perception_lib SHARED
  perception/detection/carla_object/carla_object_detector.cpp)

target_include_directories(
  perception_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(
  perception_lib
  derived_object_msgs
  tf2)

add_executable(
  object_detection_node
  perception/detection/object_detection_node.cpp
  perception/detection/object_detection_main.cpp
  perception/detection/carla_object/carla_object_source.cpp)

target_include_directories(
  object_detection_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR})

ament_target_dependencies(
  object_detection_node
  snu_taxi_interfaces
  carla_msgs
  rclcpp
  derived_object_msgs)

target_link_libraries(object_detection_node perception_lib)

add_executable(
  localization_node
  perception/localization/localization_node.cpp
  perception/localization/localization_main.cpp)

target_include_directories(
  localization_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR})

ament_target_dependencies(
  localization_node
  nav_msgs
  rclcpp)

install(
  TARGETS perception_lib
  EXPORT export_perception
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

install(
  TARGETS
    object_detection_node
    localization_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY perception/
  DESTINATION include/perception
  FILES_MATCHING
  PATTERN "*.hpp")

ament_export_targets(export_perception HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(perception_lib)
ament_export_dependencies(derived_object_msgs tf2)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_carla_object_detector test/test_carla_object_detector.cpp)
  target_link_libraries(test_carla_object_detector perception_lib)
endif()

ament_package()
