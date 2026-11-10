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

install(
  DIRECTORY launch worlds models config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/aruco_localizer.py
          ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/generate_aruco_markers.py
          ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/swarm_world_generator.py
          ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/swarm_camera_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
