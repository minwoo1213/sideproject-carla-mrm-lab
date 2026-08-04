cmake_minimum_required(VERSION 3.8)
project(mrm_aeb)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_library(aeb_reflex src/aeb_reflex.cpp)
target_include_directories(aeb_reflex PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(aeb_reflex PUBLIC cxx_std_17)

add_executable(aeb_guard_node src/aeb_guard_node.cpp)
target_link_libraries(aeb_guard_node aeb_reflex)
ament_target_dependencies(aeb_guard_node rclcpp geometry_msgs mrm_msgs)

install(TARGETS aeb_guard_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../../../config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_aeb_reflex test/test_aeb_reflex.cpp)
  target_link_libraries(test_aeb_reflex aeb_reflex)
endif()
ament_package()
