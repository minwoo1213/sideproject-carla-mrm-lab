cmake_minimum_required(VERSION 3.8)
project(mrm_behavior)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_library(behavior_policy src/behavior_policy.cpp)
target_include_directories(behavior_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(behavior_policy PUBLIC cxx_std_17)

add_executable(behavior_selector_node src/behavior_selector_node.cpp)
target_link_libraries(behavior_selector_node behavior_policy)
ament_target_dependencies(behavior_selector_node rclcpp std_msgs mrm_msgs)

install(TARGETS behavior_selector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../../../config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_behavior_policy test/test_behavior_policy.cpp)
  target_link_libraries(test_behavior_policy behavior_policy)
endif()
ament_package()
