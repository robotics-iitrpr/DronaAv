cmake_minimum_required(VERSION 3.8)
project(circular_wave_sim)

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
  circular_motion/ring_geometry.py
  circular_motion/fault_monitor.py
  circular_motion/unified_healing_swarm.py
  circular_motion/circular_structure_generator.py
  circular_motion/line_wave_generator.py
  circular_motion/circular_structure_generator_baseline.py
  circular_motion/circular_self_healing_baseline.py
  circular_motion/line_wave_generator_baseline.py
  circular_motion/virtual_structure_generator_baseline.py
  circular_motion/aruco_odometry_bridge.py
  circular_motion/preflight_circular_wave_validator.py
  circular_motion/pluto_cascaded_rc_controller.py
  circular_motion/px4_rpyt_bridge.py
  scripts/x3_swarm_gazebo_controller.py
  scripts/x3_unified_swarm_controller.py
  scripts/swarm_world_generator.py
  scripts/start_gazebo.sh
  scripts/aruco_vision_localizer.py
  scripts/generate_swarm_world.py
  scripts/pluto_hardware_bridge.py
  scripts/evaluate_rubric_metrics.py
  scripts/aruco_localizer.py
  scripts/formation_generator.py
  scripts/generate_aruco_markers.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS circular_motion/unified_healing_swarm.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME unified_healing_swarm
)

install(
  PROGRAMS circular_motion/circular_structure_generator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME circular_wave_generator
)

install(
  PROGRAMS circular_motion/line_wave_generator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME line_wave_generator
)

install(
  PROGRAMS circular_motion/circular_structure_generator_baseline.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME circular_wave_generator_baseline
)

install(
  PROGRAMS circular_motion/circular_self_healing_baseline.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME circular_self_healing_baseline
)

install(
  PROGRAMS circular_motion/line_wave_generator_baseline.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME line_wave_generator_baseline
)

install(
  PROGRAMS circular_motion/virtual_structure_generator_baseline.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME virtual_structure_generator_baseline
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

install(
  PROGRAMS circular_motion/preflight_circular_wave_validator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME preflight_validator
)

install(
  PROGRAMS circular_motion/pluto_cascaded_rc_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pluto_cascaded_rc_controller
)

install(
  PROGRAMS circular_motion/px4_rpyt_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME px4_rpyt_bridge
)

install(
  PROGRAMS scripts/x3_swarm_gazebo_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME x3_swarm_gazebo_controller
)

install(
  PROGRAMS scripts/x3_unified_swarm_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME x3_unified_swarm_controller
)

ament_package()
