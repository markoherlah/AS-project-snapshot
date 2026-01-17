cmake_minimum_required(VERSION 3.10)
project(mapping_pkg)

# --- C++ standard (ROS 2 typically uses C++17) -------------------------------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Dependencies -------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(mav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Eigen
find_package(eigen3_cmake_module QUIET)
find_package(Eigen3 REQUIRED)

# --- Includes ----------------------------------------------------------------
include_directories()

install(DIRECTORY launch
  DESTINATION share/
)

# --- Export ------------------------------------------------------------------

ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  Eigen3
)

ament_package()

