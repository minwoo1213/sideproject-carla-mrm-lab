cmake_minimum_required(VERSION 3.8)
project(mrm_msgs)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Health.msg"
  "msg/AdsMode.msg"
  "msg/InjectCmd.msg"
  "msg/Heartbeat.msg"
  "msg/OddContext.msg"
  "msg/MrmManeuver.msg"
  "msg/CollisionRisk.msg"
  DEPENDENCIES std_msgs
)
ament_package()
