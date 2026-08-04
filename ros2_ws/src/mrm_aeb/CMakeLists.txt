cmake_minimum_required(VERSION 3.8)
project(mrm_aeb)
find_package(ament_cmake REQUIRED)

add_library(aeb_reflex src/aeb_reflex.cpp)
target_include_directories(aeb_reflex PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(aeb_reflex PUBLIC cxx_std_17)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_aeb_reflex test/test_aeb_reflex.cpp)
  target_link_libraries(test_aeb_reflex aeb_reflex)
endif()
ament_package()
