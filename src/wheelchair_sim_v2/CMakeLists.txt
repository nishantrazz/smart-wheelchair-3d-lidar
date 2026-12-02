cmake_minimum_required(VERSION 3.8)
project(wheelchair_sim_v2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  wheelchair_sim_v2/obstacle_detection.py
  wheelchair_sim_v2/safety_controller.py
  scripts/waypoint_patrol.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
