cmake_minimum_required(VERSION 3.10)
project(quadruped_sim_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf worlds launch
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/patrol_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
