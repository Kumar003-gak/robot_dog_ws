cmake_minimum_required(VERSION 3.8)
project(robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)

# Install directories so ROS 2 and Gazebo can find your meshes, models, URDF, and config files
install(DIRECTORY
  meshes
  urdf
  config
  rviz
  worlds
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/cpg_walk.py
  scripts/esp32_bridge.py
  scripts/joint_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
