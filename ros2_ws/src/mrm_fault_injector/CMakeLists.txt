cmake_minimum_required(VERSION 3.8)
project(mrm_fault_injector)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_executable(fault_injector_node src/fault_injector_node.cpp)
ament_target_dependencies(fault_injector_node rclcpp sensor_msgs mrm_msgs)

install(TARGETS fault_injector_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_fault_injector.py)
endif()
ament_package()
