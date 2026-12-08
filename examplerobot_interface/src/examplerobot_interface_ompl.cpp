/********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2013, SRI International
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of SRI International nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 ********************************************************************/

// Based on the MoveIt MoveGroupInterface tutorial (Sachin Chitta, Dave Coleman, Mike Lautman).
//
// MoveGroupInterface demo for examplerobot:
//   1. open the gripper, and move the end effector to a pose goal
//   2. move it 0.25 m straight down while keeping its orientation (a path constraint),
//      and close the gripper
//
// Start the simulation and MoveIt first:
//   ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
//   ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py

#include <cmath>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using moveit::planning_interface::MoveGroupInterface;

// Plan to the current target and, if that works, execute the plan
bool planAndExecute(MoveGroupInterface& arm, const rclcpp::Logger& logger, const std::string& name)
{
  MoveGroupInterface::Plan plan;
  const bool planned = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(logger, "%s: planning %s", name.c_str(), planned ? "succeeded" : "FAILED");
  if (!planned)
    return false;

  const bool executed = (arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(logger, "%s: execution %s", name.c_str(), executed ? "succeeded" : "FAILED");
  return executed;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "examplerobot_interface_ompl", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto logger = node->get_logger();

  // MoveGroupInterface needs the node to be spinning in the background
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  // The arm's planning group: set by the launch file for robot:=<name>
  const std::string arm_group = node->get_parameter_or<std::string>("arm_group", "examplerobot_arm");
  MoveGroupInterface arm(node, arm_group);
  MoveGroupInterface gripper(node, "gripper");
  RCLCPP_INFO(logger, "Planning frame: %s, end effector link: %s", arm.getPlanningFrame().c_str(),
              arm.getEndEffectorLink().c_str());

  // 1. Open the gripper (a named state in the SRDF), then a pose goal
  gripper.setNamedTarget("open");
  planAndExecute(gripper, logger, "Open gripper");

  // Orientation (roll, pitch, yaw) in the base frame: parameter 'target_rpy'
  const auto rpy = node->get_parameter_or<std::vector<double>>("target_rpy", {M_PI, -M_PI / 2, M_PI / 4});
  tf2::Quaternion orientation;
  orientation.setRPY(rpy.at(0), rpy.at(1), rpy.at(2));
  geometry_msgs::msg::Pose target1;
  target1.orientation = tf2::toMsg(orientation);
  // Position in the base frame: parameter 'target' (set by the launch file for robot:=<name>)
  const auto target = node->get_parameter_or<std::vector<double>>("target", {0.2, 0.2, 0.85});
  target1.position.x = target.at(0);
  target1.position.y = target.at(1);
  target1.position.z = target.at(2);
  arm.setPoseTarget(target1);
  planAndExecute(arm, logger, "Plan 1 (pose goal)");

  // 2. Straight down 0.25 m, keeping the end effector orientation along the whole path
  const geometry_msgs::msg::Pose start2 = arm.getCurrentPose().pose;

  moveit_msgs::msg::OrientationConstraint keep_orientation;
  keep_orientation.link_name = "end_effector";
  keep_orientation.header.frame_id = "base_link";
  keep_orientation.orientation = start2.orientation;
  keep_orientation.absolute_x_axis_tolerance = 0.1;
  keep_orientation.absolute_y_axis_tolerance = 3.0;  // leave this axis free
  keep_orientation.absolute_z_axis_tolerance = 0.1;
  keep_orientation.weight = 0.9;

  moveit_msgs::msg::Constraints path_constraints;
  path_constraints.orientation_constraints.push_back(keep_orientation);
  arm.setPathConstraints(path_constraints);

  geometry_msgs::msg::Pose target2 = start2;
  target2.position.z -= 0.25;
  arm.setStartStateToCurrentState();
  arm.setPoseTarget(target2);
  arm.setPlanningTime(60.0);  // constrained planning can take a while
  planAndExecute(arm, logger, "Plan 2 (constrained)");
  arm.clearPathConstraints();

  gripper.setNamedTarget("closed");
  planAndExecute(gripper, logger, "Close gripper");

  rclcpp::shutdown();
  spinner.join();
  return 0;
}
