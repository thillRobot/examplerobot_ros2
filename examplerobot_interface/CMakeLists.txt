cmake_minimum_required(VERSION 3.8)
project(examplerobot_interface)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(examplerobot_interface_ompl src/examplerobot_interface_ompl.cpp)
target_link_libraries(examplerobot_interface_ompl
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_move_group_interface
  tf2_geometry_msgs::tf2_geometry_msgs)

add_executable(examplerobot_interface_servo src/examplerobot_interface_servo.cpp)
target_link_libraries(examplerobot_interface_servo
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_move_group_interface
  ${geometry_msgs_TARGETS}
  ${control_msgs_TARGETS}
  ${moveit_msgs_TARGETS})

# The visual servoing demo in C++ (the same node as scripts/visual_servo.py); kinematics.hpp is beside it
add_executable(visual_servo src/visual_servo.cpp)
target_link_libraries(visual_servo
  rclcpp::rclcpp
  urdf::urdf
  Eigen3::Eigen
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

install(TARGETS examplerobot_interface_ompl examplerobot_interface_servo visual_servo
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

# Python: the visual servoing demo and its kinematics module (imported from the same folder)
install(PROGRAMS scripts/visual_servo.py scripts/part_scanner.py scripts/few_shot_eval.py scripts/few_shot_demo.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/kinematics.py scripts/few_shot.py scripts/self_collision.py DESTINATION lib/${PROJECT_NAME})

ament_package()
