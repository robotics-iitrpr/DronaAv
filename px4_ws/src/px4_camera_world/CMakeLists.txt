cmake_minimum_required(VERSION 3.8)
project(px4_camera_world)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/aruco_localizer.py
    scripts/camera_monitor.py
    scripts/pose_error_plot.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
