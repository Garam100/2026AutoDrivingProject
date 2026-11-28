cmake_minimum_required(VERSION 3.8)
project(el_controller)

# Copy of controller_cpp without the state_machine dependency.
# The original controller_cpp is kept unchanged as the baseline.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(f110_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(
  include
)

add_executable(el_controller_manager
  src/el_controller_manager.cpp
  src/pp.cpp
  src/map.cpp
  src/lookup_steer_angle.cpp
  src/ftg.cpp
)

target_include_directories(el_controller_manager PRIVATE include)

ament_target_dependencies(el_controller_manager
  rclcpp rcl_interfaces ament_index_cpp yaml-cpp
  ackermann_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs std_msgs
  f110_msgs tf2 tf2_geometry_msgs
)

target_link_libraries(el_controller_manager yaml-cpp)

install(TARGETS el_controller_manager
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
