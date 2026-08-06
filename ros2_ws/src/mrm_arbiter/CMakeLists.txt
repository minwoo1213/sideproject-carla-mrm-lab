cmake_minimum_required(VERSION 3.8)
project(mrm_arbiter)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_library(arbiter src/arbiter.cpp)
target_include_directories(arbiter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(arbiter PUBLIC cxx_std_17)

add_executable(arbiter_node src/arbiter_node.cpp)
target_link_libraries(arbiter_node arbiter)
ament_target_dependencies(arbiter_node rclcpp geometry_msgs std_msgs mrm_msgs)

install(TARGETS arbiter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../../../config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arbiter test/test_arbiter.cpp)
  target_link_libraries(test_arbiter arbiter)
endif()
ament_package()
