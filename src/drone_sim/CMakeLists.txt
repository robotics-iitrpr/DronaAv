cmake_minimum_required(VERSION 3.8)
project(drone_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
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

# Install Python & shell scripts as executable nodes
install(
  PROGRAMS
  scripts/start_gazebo.sh
  scripts/kill_sim.sh
  scripts/virtual_structure_generator.py
  scripts/pluto_drift_controller.py
  scripts/pluto_to_gazebo_adapter.py
  scripts/aruco_vision_localizer.py
  scripts/web_camera_hud_server.py
  scripts/pluto_hardware_bridge.py
  scripts/evaluate_rubric_metrics.py
  scripts/generate_aruco_pdf.py
  scripts/generate_swarm_world.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install resource directories
install(
  DIRECTORY launch worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
