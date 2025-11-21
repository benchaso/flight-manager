cmake_minimum_required(VERSION 3.8)
project(flight-manager)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(flight_mode_msgs REQUIRED)

# Add local include directory
include_directories(
  include
)

# Define the executable
file(GLOB SOURCES "src/*.cpp")
add_executable(flight-manager
  src/flight-manager.cpp
  src/flight-manager-executor.cpp
  src/mode_idle.cpp
  src/automatic_takeoff.cpp
)

ament_target_dependencies(flight-manager rclcpp px4_ros2_cpp flight_mode_msgs)

# Install our headers
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS flight-manager DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
