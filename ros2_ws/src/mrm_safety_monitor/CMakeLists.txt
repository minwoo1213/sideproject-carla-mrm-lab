cmake_minimum_required(VERSION 3.8)
project(mrm_safety_monitor)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_library(health_evaluator src/health_evaluator.cpp)
target_include_directories(health_evaluator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(health_evaluator PUBLIC cxx_std_17)

add_executable(safety_monitor_node src/safety_monitor_node.cpp)
target_link_libraries(safety_monitor_node health_evaluator)
ament_target_dependencies(safety_monitor_node rclcpp sensor_msgs mrm_msgs)

install(TARGETS safety_monitor_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../../../config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_health_evaluator test/test_health_evaluator.cpp)
  target_link_libraries(test_health_evaluator health_evaluator)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_monitor_yaml_params.py)
endif()
ament_package()
