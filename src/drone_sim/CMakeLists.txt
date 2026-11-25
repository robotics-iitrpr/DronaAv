cmake_minimum_required(VERSION 3.8)
project(drone_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch worlds models config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
  circular_motion/circular_structure_generator.py
  circular_motion/aruco_odometry_bridge.py
  circular_motion/preflight_circular_wave_validator.py
  scripts/x3_swarm_gazebo_controller.py
  scripts/swarm_world_generator.py
  scripts/start_gazebo.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS circular_motion/circular_structure_generator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME circular_wave_generator
)

install(
  PROGRAMS circular_motion/aruco_odometry_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME aruco_odometry_bridge
)

install(
  PROGRAMS circular_motion/preflight_circular_wave_validator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME preflight_circular_wave_validator
)

ament_package()
