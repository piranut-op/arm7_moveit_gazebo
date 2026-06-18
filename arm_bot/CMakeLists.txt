cmake_minimum_required(VERSION 3.8)
project(arm_bot)

find_package(ament_cmake REQUIRED)

# Robot description + Gazebo/ros2_control bringup are share files only
# (no nodes here — the demos live in their own repos).
install(
  DIRECTORY
    urdf
    launch
    config
    rviz
    meshes
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
