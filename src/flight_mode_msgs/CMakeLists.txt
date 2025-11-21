cmake_minimum_required(VERSION 3.8)
project(flight_mode_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlightModeRequest.msg"
)

ament_package()
