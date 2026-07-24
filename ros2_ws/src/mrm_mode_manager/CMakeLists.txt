cmake_minimum_required(VERSION 3.8)
project(mrm_mode_manager)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mrm_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(mode_manager_fsm src/mode_manager_fsm.cpp)
target_include_directories(mode_manager_fsm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(mode_manager_fsm PUBLIC cxx_std_17)

add_executable(mode_manager_node src/mode_manager_node.cpp)
target_link_libraries(mode_manager_node mode_manager_fsm)
ament_target_dependencies(mode_manager_node rclcpp mrm_msgs geometry_msgs std_msgs)

install(TARGETS mode_manager_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mode_manager_fsm test/test_mode_manager_fsm.cpp)
  target_link_libraries(test_mode_manager_fsm mode_manager_fsm)
endif()
ament_package()
