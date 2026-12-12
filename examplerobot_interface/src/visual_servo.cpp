// Visual servoing: keep the gripper above a red bowl, using only two cameras, their calibration (camera_info),
// the joint angles and the robot's kinematics (its URDF). The C++ twin of scripts/visual_servo.py: the same
// method, the same topics, parameters and log messages.
//
//   ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
//   ros2 run examplerobot_gazebo spawn_modelnet.py bowl --color 0.8 0.05 0.05 --x 0.85 --y 0.15
//   ros2 launch examplerobot_interface visual_servo.launch.py robot:=aubo_i10 language:=cpp
//
// The arm first moves to a pose where the wrist camera looks down at the table. Then, for every frame of
// a camera:
//   1. find the bowl:    the centre (u, v) of the red pixels
//   2. locate the bowl:  the camera's pose (forward kinematics of the joint angles) and the pixel's ray
//                        (camera_info) give a line; it meets the table top at the bowl
// and for every wrist camera frame:
//   3. move:             a velocity toward a goal, turned into joint velocities with the Jacobian, sent to
//                        the arm's trajectory controller. The goal depends on which camera sees the bowl:
//        the wrist camera (on the gripper) sees it:  the point above the bowl (eye-in-hand servoing)
//        it does not, but a camera saw it before:    the wrist camera high above where it was last seen, by
//                                                    either camera (the base camera is on the first link)
//        no camera has seen it:                      turn the first joint back and forth to look around
// It never knows where the bowl is except through the cameras, so it follows the bowl when the bowl moves.
// How it works, step by step: README.md, 'Visual servoing demo'.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "kinematics.hpp"

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using sensor_msgs::msg::Image;

const Vector3d DOWN(0.0, 0.0, -1.0);


// ------------------------------------------------------------------ 1. find the bowl in the image

// An rgb8 image: 3 bytes (red, green, blue) per pixel, row after row
struct RgbImage
{
  int width = 0, height = 0;
  std::vector<uint8_t> data;
  const uint8_t * at(int u, int v) const {return &data[3 * (v * width + u)];}
  uint8_t * at(int u, int v) {return &data[3 * (v * width + u)];}
};

// One true/false per pixel, row after row
struct Mask
{
  int width = 0, height = 0;
  std::vector<bool> on;
  bool at(int u, int v) const {return on[v * width + u];}
};

// Mask of the red pixels: red clearly above black, green and blue at most half of red, and about equal to
// each other:  r > 60,  max(g, b) < 0.5 r,  |g - b| < 0.15 r.  Ratios, not fixed values, so it works in light
// and shade (the brightly lit parts of the bowl have green and blue at 0.3-0.4 of red). Orange has green well
// above blue, and purple has blue above red, so neither counts.
Mask find_red_pixels(const RgbImage & image)
{
  Mask mask{image.width, image.height, std::vector<bool>(image.width * image.height)};
  for (int v = 0; v < image.height; ++v) {
    for (int u = 0; u < image.width; ++u) {
      const double r = image.at(u, v)[0], g = image.at(u, v)[1], b = image.at(u, v)[2];
      mask.on[v * image.width + u] = r > 60 && std::max(g, b) < 0.5 * r && std::abs(g - b) < 0.15 * r;
    }
  }
  return mask;
}

// (u, v): the mean column and row of the mask's pixels,  u = (1/N) sum u_i,  v = (1/N) sum v_i,
// or nothing if there are too few (N < min_pixels) to trust
std::optional<Vector2d> centre_of(const Mask & mask, int min_pixels = 100)
{
  double sum_u = 0, sum_v = 0;
  int n = 0;
  for (int v = 0; v < mask.height; ++v) {
    for (int u = 0; u < mask.width; ++u) {
      if (mask.at(u, v)) {sum_u += u; sum_v += v; ++n;}
    }
  }
  if (n < min_pixels) {return std::nullopt;}
  return Vector2d(sum_u / n, sum_v / n);
}


// ------------------------------------------------------------------ 2. where is it on the table

// Direction (in the camera's optical frame: z forward, x right, y down) of the ray through pixel (u, v).
// The pinhole model maps a point (x, y, z) to  u = fx x/z + cx,  v = fy y/z + cy;  at z = 1 that gives
// x = (u - cx) / fx,  y = (v - cy) / fy.  K = [fx 0 cx; 0 fy cy; 0 0 1] comes from camera_info.
Vector3d pixel_ray(const Vector2d & pixel, const Matrix3d & K)
{
  const double fx = K(0, 0), fy = K(1, 1), cx = K(0, 2), cy = K(1, 2);
  return Vector3d((pixel.x() - cx) / fx, (pixel.y() - cy) / fy, 1.0);
}

// The point where the ray  origin + s direction  (s > 0) meets the plane z = height:
// origin_z + s direction_z = height  gives  s = (height - origin_z) / direction_z.  Nothing if they never meet.
std::optional<Vector3d> meet_plane(const Vector3d & origin, const Vector3d & direction, double height)
{
  if (direction.z() >= -1e-6) {return std::nullopt;}  // level with the plane or pointing up: they never meet
  const double s = (height - origin.z()) / direction.z();
  if (s <= 0) {return std::nullopt;}
  return origin + s * direction;
}


// ------------------------------------------------------------------ 3. move toward the goal

struct ToolVelocity
{
  Vector3d v;      // linear velocity [m/s], base frame
  Vector3d w;      // angular velocity [rad/s], base frame
  Vector3d error;  // goal - tool position [m]
};

// The tool's desired velocity: linear, toward the goal (proportional, at most max_speed):
//   v = gain (goal - p),  scaled down to |v| = max_speed if faster;
// angular, turning its z axis toward straight down:
//   w = turn_gain (z_tool x down),
// as the cross product of the two axes is the axis to turn about, and its length the sine of the angle between them.
ToolVelocity tool_velocity(
  const Eigen::Isometry3d & T_tool, const Vector3d & goal, double gain, double max_speed, double turn_gain)
{
  ToolVelocity t;
  t.error = goal - T_tool.translation();
  t.v = gain * t.error;
  if (t.v.norm() > max_speed) {t.v *= max_speed / t.v.norm();}
  const Vector3d z_tool = T_tool.linear().col(2);
  t.w = turn_gain * z_tool.cross(DOWN);
  return t;
}

// Joint velocities q_dot that give the tool velocity (v, w), solved by damped least squares.
//
// Only 5 of the 6 tool velocities are asked for: the turn about the tool's own axis is left free (a gripper
// pointing down works at any angle about the vertical). So the angular part is written in the tool frame
// (R^T w, R^T J_w) and its z row is dropped:
//   A = [ J_v ; first two rows of R^T J_w ]   (5 x n),    b = [ v ; first two rows of R^T w ]   (5)
// Then  A q_dot = b  is solved as  q_dot = A^T (A A^T + lambda^2 I)^-1 b,  which is the least squares
// solution when A is well conditioned, and stays small near singular poses, where A A^T alone has no inverse.
VectorXd joint_velocities(
  const MatrixXd & J, const Eigen::Isometry3d & T_tool, const Vector3d & v, const Vector3d & w, double damping)
{
  const Matrix3d R = T_tool.linear();
  const MatrixXd J_v = J.topRows(3), J_w = J.bottomRows(3);
  MatrixXd A(5, J.cols());
  A << J_v, (R.transpose() * J_w).topRows(2);
  VectorXd b(5);
  b << v, (R.transpose() * w).head(2);
  const MatrixXd AAt = A * A.transpose() + damping * damping * MatrixXd::Identity(5, 5);
  return A.transpose() * AAt.ldlt().solve(b);
}


// ------------------------------------------------------------------ images

// The image as width x height x 3 bytes (rows of a message may be padded to msg.step bytes).
// The Gazebo cameras send rgb8.
RgbImage rgb_of(const Image & msg)
{
  RgbImage image{static_cast<int>(msg.width), static_cast<int>(msg.height), {}};
  image.data.resize(3 * msg.width * msg.height);
  for (uint32_t v = 0; v < msg.height; ++v) {
    std::copy_n(&msg.data[v * msg.step], 3 * msg.width, &image.data[3 * v * msg.width]);
  }
  return image;
}

// What the camera sees, with the detection on top (view it with rqt_image_view): the red pixels tinted green,
// a white cross on their centre
Image debug_image(RgbImage image, const Mask & mask, const std::optional<Vector2d> & pixel)
{
  for (int v = 0; v < image.height; ++v) {
    for (int u = 0; u < image.width; ++u) {
      if (!mask.at(u, v)) {continue;}
      uint8_t * rgb = image.at(u, v);
      rgb[0] = rgb[0] / 2;
      rgb[1] = rgb[1] / 2 + 127;
      rgb[2] = rgb[2] / 2;
    }
  }
  if (pixel) {
    const int cu = static_cast<int>(pixel->x()), cv = static_cast<int>(pixel->y());
    auto white = [&image](int u, int v) {
        if (u >= 0 && u < image.width && v >= 0 && v < image.height) {std::fill_n(image.at(u, v), 3, 255);}
      };
    for (int d = -15; d <= 15; ++d) {
      for (int t = -1; t <= 1; ++t) {
        white(cu + d, cv + t);  // the horizontal bar
        white(cu + t, cv + d);  // the vertical bar
      }
    }
  }
  Image msg;
  msg.height = image.height;
  msg.width = image.width;
  msg.encoding = "rgb8";
  msg.step = 3 * image.width;
  msg.data = std::move(image.data);
  return msg;
}

// "[0.457 -0.541]": the x and y of a point, for the log
std::string xy(const Vector3d & p, int digits = 3)
{
  char text[64];
  std::snprintf(text, sizeof(text), "[%.*f %.*f]", digits, p.x(), digits, p.y());
  return text;
}


// ------------------------------------------------------------------ the node

class VisualServo : public rclcpp::Node
{
public:
  VisualServo()
  : Node("visual_servo")
  {
    base_link_ = declare_parameter<std::string>("base_link", "base_link");
    tool_link_ = declare_parameter<std::string>("tool_link", "end_effector");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_optical_frame");
    base_camera_frame_ = declare_parameter<std::string>("base_camera_frame", "base_camera_optical_frame");
    look_distance_ = declare_parameter("look_distance", 0.55);      // start pose: tool this far in front of the base [m] ...
    look_height_ = declare_parameter("look_height", 0.45);          // ... and this high above the table, pointing down [m]
    hover_height_ = declare_parameter("hover_height", 0.20);        // goal: the tool this high above the table, over the bowl [m]
    bowl_height_ = declare_parameter("bowl_height", 0.03);          // the height of the bowl's visible centre above the table [m]
    gain_ = declare_parameter("gain", 1.5);                         // [1/s]: speed toward the goal per metre of error
    max_speed_ = declare_parameter("max_speed", 0.15);              // [m/s]
    turn_gain_ = declare_parameter("turn_gain", 2.0);               // [1/s]
    max_joint_speed_ = declare_parameter("max_joint_speed", 0.6);   // [rad/s]
    damping_ = declare_parameter("damping", 0.05);
    lookahead_ = declare_parameter("lookahead", 0.15);              // each command is where the joints should be this much later [s]
    max_lead_ = declare_parameter("max_lead", 0.3);                 // the command may run at most this far ahead of the joint angles [rad]
    search_range_ = declare_parameter("search_range", 1.4);         // looking around: the first joint turns this far either way of 0 [rad] ...
    search_speed_ = declare_parameter("search_speed", 0.3);         // ... at this speed [rad/s]

    using std::placeholders::_1;
    description_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local(), std::bind(&VisualServo::on_description, this, _1));
    joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, std::bind(&VisualServo::on_joints, this, _1));
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/camera_info", 1, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {K_ = matrix_of(*msg);});
    base_camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/base_camera/camera_info", 1, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {base_K_ = matrix_of(*msg);});
    image_sub_ = create_subscription<Image>("/camera/image", 1, std::bind(&VisualServo::on_image, this, _1));
    base_image_sub_ = create_subscription<Image>("/base_camera/image", 1, std::bind(&VisualServo::on_base_image, this, _1));
    command_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 1);
    debug_ = create_publisher<Image>("~/debug_image", 1);
    base_debug_ = create_publisher<Image>("~/base_debug_image", 1);
    RCLCPP_INFO(get_logger(), "waiting for the robot description, joint states and cameras");
  }

private:
  // ---- inputs

  void on_description(std_msgs::msg::String::ConstSharedPtr msg)
  {
    tool_ = std::make_unique<kinematics::Chain>(msg->data, base_link_, tool_link_);
    camera_ = std::make_unique<kinematics::Chain>(msg->data, base_link_, camera_frame_);
    base_camera_ = std::make_unique<kinematics::Chain>(msg->data, base_link_, base_camera_frame_);  // turns with the first joint
    joints_.clear();
    lower_ = upper_ = VectorXd(tool_->moving_joints().size());
    for (const kinematics::Joint & joint : tool_->moving_joints()) {  // the arm's joints, base to tool
      lower_[joints_.size()] = joint.lower;
      upper_[joints_.size()] = joint.upper;
      joints_.push_back(joint.name);
    }
  }

  void on_joints(sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {q_[msg->name[i]] = msg->position[i];}
  }

  static Matrix3d matrix_of(const sensor_msgs::msg::CameraInfo & msg)
  {
    return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(msg.k.data());
  }

  bool ready() const
  {
    if (!tool_ || !K_ || !base_K_) {return false;}
    return std::all_of(joints_.begin(), joints_.end(), [this](const std::string & j) {return q_.count(j) > 0;});
  }

  // Wrist camera frames drive the loop: the start pose first, then a servo step per frame
  void on_image(Image::ConstSharedPtr msg)
  {
    if (!ready()) {return;}
    const double now = get_clock()->now().seconds();
    if (now == 0.0) {return;}  // the simulation clock has not arrived yet
    if (phase_ == Phase::WAITING) {
      go_to_start_pose(now);
    } else if (phase_ == Phase::MOVING_TO_START && now > phase_end_) {
      phase_ = Phase::SERVOING;
      command_q_ = joint_angles();
      last_send_ = now;
      RCLCPP_INFO(get_logger(), "servoing: looking for the red bowl");
    } else if (phase_ == Phase::SERVOING) {
      servo_step(rgb_of(*msg), msg->header);
    }
  }

  // Base camera frames only update where the bowl was last seen, for servo_step to use
  void on_base_image(Image::ConstSharedPtr msg)
  {
    if (!ready() || phase_ != Phase::SERVOING) {return;}
    const RgbImage rgb = rgb_of(*msg);
    const Mask mask = find_red_pixels(rgb);
    const std::optional<Vector2d> pixel = centre_of(mask);
    publish_debug(*base_debug_, rgb, mask, pixel, msg->header);
    if (pixel) {
      if (auto bowl = locate(*base_camera_, *base_K_, *pixel, joint_angles())) {last_seen_ = bowl;}
    }
  }

  // ---- the visual servo loop, once per wrist camera frame

  VectorXd joint_angles() const
  {
    VectorXd q(joints_.size());
    for (size_t i = 0; i < joints_.size(); ++i) {q[i] = q_.at(joints_[i]);}
    return q;
  }

  kinematics::JointPositions by_name(const VectorXd & q) const
  {
    kinematics::JointPositions named;
    for (size_t i = 0; i < joints_.size(); ++i) {named[joints_[i]] = q[i];}
    return named;
  }

  // 2. Where the bowl is: the ray through the pixel, from the camera's pose (forward kinematics of the joint
  // angles q), meets the plane of the bowl. In the base frame:  point = p_camera + s R_camera ray.
  std::optional<Vector3d> locate(
    const kinematics::Chain & camera, const Matrix3d & K, const Vector2d & pixel, const VectorXd & q) const
  {
    const Eigen::Isometry3d T_camera = camera.forward(by_name(q));
    const Vector3d ray = T_camera.linear() * pixel_ray(pixel, K);  // in the base frame
    return meet_plane(T_camera.translation(), ray, bowl_height_);
  }

  void servo_step(const RgbImage & rgb, const std_msgs::msg::Header & header)
  {
    const VectorXd q = joint_angles();

    // 1. and 2.: find the bowl in the wrist camera's image, and locate it on the table
    const Mask mask = find_red_pixels(rgb);
    const std::optional<Vector2d> pixel = centre_of(mask);
    publish_debug(*debug_, rgb, mask, pixel, header);
    const std::optional<Vector3d> bowl = pixel ? locate(*camera_, *K_, *pixel, q) : std::nullopt;

    // 3. choose the goal by which camera sees the bowl
    Vector3d goal;
    if (bowl) {                       // the wrist camera sees it: hover above the bowl
      last_seen_ = bowl;
      set_stage(Stage::WRIST_CAMERA, "the wrist camera sees the bowl: moving above it");
      goal << bowl->x(), bowl->y(), hover_height_;
    } else if (last_seen_) {          // it does not: look from high above where it was last seen
      set_stage(Stage::LAST_SEEN, "the wrist camera does not see the bowl: moving it above where the bowl "
                                  "was last seen, near " + xy(*last_seen_, 2));
      goal << last_seen_->x(), last_seen_->y(), look_height_;
    } else {                          // no camera has seen it: turn the first joint to look around
      set_stage(Stage::SEARCH, "neither camera sees the bowl: turning the first joint to look for it");
      send(q, search_velocity(q));
      return;
    }

    // ... and move the tool toward it
    const kinematics::JointPositions named = by_name(q);
    const Eigen::Isometry3d T_tool = tool_->forward(named);
    const ToolVelocity t = tool_velocity(T_tool, goal, gain_, max_speed_, turn_gain_);
    VectorXd q_dot = joint_velocities(tool_->jacobian(named), T_tool, t.v, t.w, damping_);
    const double fastest = q_dot.cwiseAbs().maxCoeff();
    if (fastest > max_joint_speed_) {
      q_dot *= max_joint_speed_ / fastest;  // slow all joints alike, so the direction stays the same
    }
    send(q, q_dot);

    const double distance = t.error.norm();
    if (stage_ == Stage::LAST_SEEN && distance < 0.02) {
      last_seen_.reset();  // got there, and the wrist camera still sees nothing: it is not there
    }
    if (stage_ == Stage::WRIST_CAMERA) {report(*bowl, distance);}
  }

  enum class Stage { NONE, WRIST_CAMERA, LAST_SEEN, SEARCH };  // which camera the arm is following

  // Log when the arm starts following a different camera
  void set_stage(Stage stage, const std::string & message)
  {
    if (stage == stage_) {return;}
    stage_ = stage;
    arrived_ = false;
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
  }

  void report(const Vector3d & bowl, double distance)
  {
    if (distance < 0.01 && !arrived_) {
      arrived_ = true;
      RCLCPP_INFO(get_logger(), "above the bowl, at %s in the base frame", xy(bowl).c_str());
    } else if (distance > 0.03 && arrived_) {
      arrived_ = false;
      RCLCPP_INFO(get_logger(), "the bowl moved: following");
    }
    if (!arrived_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "bowl at %s, tool %.1f cm from its goal",
                           xy(bowl).c_str(), 100 * distance);
    }
  }

  // Turn only the first joint, back and forth from -search_range to +search_range. At 0 the arm and the base
  // camera face straight down the table (the base frame's x axis); the base camera turns with the joint, so it
  // looks over the whole table.
  VectorXd search_velocity(const VectorXd & q)
  {
    if (q[0] > search_range_) {
      search_direction_ = -1.0;
    } else if (q[0] < -search_range_) {
      search_direction_ = 1.0;
    }
    VectorXd q_dot = VectorXd::Zero(q.size());
    q_dot[0] = search_direction_ * search_speed_;
    return q_dot;
  }

  // Turn joint velocities into a position command for the arm's trajectory controller, which takes positions:
  // integrate them,
  //   command = command + q_dot dt,   kept within  q - max_lead <= command <= q + max_lead  and the joint limits.
  // Each frame the command moves from the last command, not from the measured joint angles q, which lag behind
  // it (starting from them, the arm would move at a quarter of q_dot). The lead limit keeps it from running away
  // if the arm is held back. The controller is to get there in lookahead seconds; the next frame's command
  // arrives before that and replaces it. (Positions only: the controller rejects a trajectory that ends with a
  // velocity.)
  void send(const VectorXd & q, const VectorXd & q_dot)
  {
    const double now = get_clock()->now().seconds();
    const double dt = std::min(now - last_send_, 0.2);  // after a long gap (the simulation paused), do not jump
    last_send_ = now;
    const VectorXd lead = VectorXd::Constant(q.size(), max_lead_);
    command_q_ = (command_q_ + q_dot * dt).cwiseMax(q - lead).cwiseMin(q + lead);
    command_q_ = command_q_.cwiseMax(lower_).cwiseMin(upper_);
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(command_q_.data(), command_q_.data() + command_q_.size());
    point.time_from_start = rclcpp::Duration::from_seconds(lookahead_);
    publish_trajectory(point);
  }

  void publish_trajectory(const trajectory_msgs::msg::JointTrajectoryPoint & point)
  {
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = joints_;
    trajectory.points.push_back(point);
    command_->publish(trajectory);
  }

  void publish_debug(
    rclcpp::Publisher<Image> & publisher, const RgbImage & rgb, const Mask & mask,
    const std::optional<Vector2d> & pixel, const std_msgs::msg::Header & header)
  {
    Image msg = debug_image(rgb, mask, pixel);
    msg.header = header;
    publisher.publish(msg);
  }

  // ---- the start pose

  // Find joint angles that put the tool at the look point, pointing down, by running the same controller on the
  // kinematic model (no robot motion) until it gets there; then go there.
  void go_to_start_pose(double now)
  {
    const Vector3d look(look_distance_, 0.0, look_height_);
    VectorXd q = joint_angles();
    const double dt = 0.05;
    bool found = false;
    for (int i = 0; i < 2000 && !found; ++i) {
      const kinematics::JointPositions named = by_name(q);
      const Eigen::Isometry3d T_tool = tool_->forward(named);
      const ToolVelocity t = tool_velocity(T_tool, look, 2.0, 0.5, 2.0);
      found = t.error.norm() < 1e-3 && T_tool.linear().col(2).cross(DOWN).norm() < 1e-3;
      if (!found) {
        const VectorXd q_dot = joint_velocities(tool_->jacobian(named), T_tool, t.v, t.w, damping_);
        q = (q + q_dot * dt).cwiseMax(lower_).cwiseMin(upper_);
      }
    }
    if (!found) {
      RCLCPP_ERROR(get_logger(), "no joint angles found for the start pose [%.2f %.2f %.2f]: change "
                   "look_distance/look_height", look.x(), look.y(), look.z());
      phase_ = Phase::FAILED;
      return;
    }

    const double duration = std::max(3.0, (q - joint_angles()).cwiseAbs().maxCoeff() / 0.4);  // at most 0.4 rad/s
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(q.data(), q.data() + q.size());
    point.velocities.assign(q.size(), 0.0);
    point.time_from_start = rclcpp::Duration::from_seconds(duration);
    publish_trajectory(point);
    phase_ = Phase::MOVING_TO_START;
    phase_end_ = now + duration + 0.5;
    RCLCPP_INFO(get_logger(), "moving to the start pose (%.1f s): tool [%.2f %.2f %.2f] in the base frame, "
                "pointing down", duration, look.x(), look.y(), look.z());
  }

  // parameters (see the constructor)
  std::string base_link_, tool_link_, camera_frame_, base_camera_frame_;
  double look_distance_, look_height_, hover_height_, bowl_height_, gain_, max_speed_, turn_gain_;
  double max_joint_speed_, damping_, lookahead_, max_lead_, search_range_, search_speed_;

  // the robot and cameras
  std::unique_ptr<kinematics::Chain> tool_, camera_, base_camera_;  // kinematic chains, from the robot description
  std::vector<std::string> joints_;                                 // the arm's joints, base to tool
  VectorXd lower_, upper_;                                          // their limits
  kinematics::JointPositions q_;                                    // joint name -> latest position
  std::optional<Matrix3d> K_, base_K_;                              // camera matrices

  // state
  enum class Phase { WAITING, MOVING_TO_START, SERVOING, FAILED } phase_ = Phase::WAITING;
  double phase_end_ = 0.0;
  Stage stage_ = Stage::NONE;
  bool arrived_ = false;
  std::optional<Vector3d> last_seen_;   // where a camera last saw the bowl, in the base frame
  double search_direction_ = 1.0;
  VectorXd command_q_;                  // the position command, integrated from joint velocities
  double last_send_ = 0.0;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_, base_camera_info_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_, base_image_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr command_;
  rclcpp::Publisher<Image>::SharedPtr debug_, base_debug_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisualServo>());
  rclcpp::shutdown();
  return 0;
}
