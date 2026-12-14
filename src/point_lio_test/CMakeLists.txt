cmake_minimum_required(VERSION 3.8)
project(point_lio_test)

find_package(ament_cmake REQUIRED)

# Data-only package: launch files, configs and an RViz layout.  The nodes it
# starts (unitree_lidar_ros2, point_lio, rviz2) live in their own packages, so
# this one has nothing to compile.
install(DIRECTORY launch config rviz scripts udev
        DESTINATION share/${PROJECT_NAME})

ament_package()
