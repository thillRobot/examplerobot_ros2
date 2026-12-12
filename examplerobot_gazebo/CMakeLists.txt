cmake_minimum_required(VERSION 3.8)
project(examplerobot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds config models
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/spawn_modelnet.py scripts/spawn_weld_parts.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
