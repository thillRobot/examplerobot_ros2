// Servo demo (MoveIt 2): stream velocity commands to moveit_servo's servo_node.
//   1. move to the SRDF pose "pose_00" with MoveGroupInterface
//      (at all-zero joints the arm is stretched out, a singularity where servo stops)
//   2. Cartesian twist: move the end effector down at 1 cm/s for 2 s
//   3. joint jog: turn one joint (parameter jog_joint, e.g. link_01__link_02) at 0.2 rad/s for 2 s
// The launch file sets the parameters arm_group and jog_joint for robot:=<name>.
//
// Start the simulation and MoveIt first:
//   ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
//   ros2 launch examplerobot_interface examplerobot_interface_servo.launch.py

#include <chrono>
#include <thread>

#include <control_msgs/msg/joint_jog.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using moveit_msgs::srv::ServoCommandType;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "examplerobot_interface_servo", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto logger = node->get_logger();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  const std::string arm_group = node->get_parameter_or<std::string>("arm_group", "examplerobot_arm");
  const std::string jog_joint = node->get_parameter_or<std::string>("jog_joint", "link_01__link_02");

  // 1. Named start pose
  moveit::planning_interface::MoveGroupInterface arm(node, arm_group);
  arm.setNamedTarget("pose_00");
  if (arm.move() != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Could not move to pose_00");
    rclcpp::shutdown();
    spinner.join();
    return 1;
  }

  // servo_node takes commands on these topics, and switches between them through a service
  auto twist_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
  auto joint_pub = node->create_publisher<control_msgs::msg::JointJog>("/servo_node/delta_joint_cmds", 10);
  auto switch_command_type = node->create_client<ServoCommandType>("/servo_node/switch_command_type");
  switch_command_type->wait_for_service();

  auto set_command_type = [&](int8_t type) {
    auto request = std::make_shared<ServoCommandType::Request>();
    request->command_type = type;
    return switch_command_type->async_send_request(request).get()->success;
  };

  rclcpp::WallRate rate(100);  // Hz

  // 2. Cartesian twist
  RCLCPP_INFO(logger, "Twist: end effector down at 1 cm/s");
  set_command_type(ServoCommandType::Request::TWIST);
  for (int i = 0; i < 200 && rclcpp::ok(); ++i)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.z = -0.01;  // m/s
    twist_pub->publish(msg);
    rate.sleep();
  }

  std::this_thread::sleep_for(2s);

  // 3. Joint jog
  RCLCPP_INFO(logger, "Joint jog: %s at 0.2 rad/s", jog_joint.c_str());
  set_command_type(ServoCommandType::Request::JOINT_JOG);
  for (int i = 0; i < 200 && rclcpp::ok(); ++i)
  {
    control_msgs::msg::JointJog msg;
    msg.header.stamp = node->now();
    msg.joint_names.push_back(jog_joint);
    msg.velocities.push_back(0.2);  // rad/s
    joint_pub->publish(msg);
    rate.sleep();
  }

  RCLCPP_INFO(logger, "Done");
  rclcpp::shutdown();
  spinner.join();
  return 0;
}
