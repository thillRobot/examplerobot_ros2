cmake_minimum_required(VERSION 3.8)
project(examplerobot_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant
  DESTINATION share/${PROJECT_NAME})

ament_package()
