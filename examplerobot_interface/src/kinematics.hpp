// Forward kinematics and the Jacobian of a serial chain read from a URDF: the C++ twin of kinematics.py.
//
//   kinematics::Chain chain(urdf_xml, "base_link", "end_effector");
//   Eigen::Isometry3d T = chain.forward(q);   // pose of "end_effector" in "base_link" for joint positions q
//   Eigen::MatrixXd J = chain.jacobian(q);    // 6 x n: [linear; angular] velocity of the tip per joint velocity
//
// q maps joint name -> position; chain.moving_joints() lists the chain's moving joints, base to tip.
// The URDF is parsed by the urdf package; everything after that (rotations, transforms, the Jacobian)
// is written out here, so the math can be read.
#pragma once

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <urdf/model.h>

namespace kinematics
{

using JointPositions = std::map<std::string, double>;

// URDF rpy: fixed-axis rotations about x (roll), then y (pitch), then z (yaw):  R = Rz(yaw) Ry(pitch) Rx(roll)
inline Eigen::Matrix3d rotation_rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  Eigen::Matrix3d Rx, Ry, Rz;
  Rx << 1, 0, 0,
        0, cr, -sr,
        0, sr, cr;
  Ry << cp, 0, sp,
        0, 1, 0,
        -sp, 0, cp;
  Rz << cy, -sy, 0,
        sy, cy, 0,
        0, 0, 1;
  return Rz * Ry * Rx;
}

// Rodrigues' formula: rotation by angle about the unit vector k,  R = I + sin(angle) [k]x + (1 - cos(angle)) [k]x^2,
// where [k]x is the matrix of the cross product: [k]x a = k x a
inline Eigen::Matrix3d rotation_axis_angle(const Eigen::Vector3d & k, double angle)
{
  Eigen::Matrix3d K;
  K << 0, -k.z(), k.y(),
       k.z(), 0, -k.x(),
       -k.y(), k.x(), 0;
  return Eigen::Matrix3d::Identity() + std::sin(angle) * K + (1 - std::cos(angle)) * K * K;
}

// A 4x4 rigid transform [R p; 0 1]
inline Eigen::Isometry3d transform(
  const Eigen::Matrix3d & rotation = Eigen::Matrix3d::Identity(),
  const Eigen::Vector3d & translation = Eigen::Vector3d::Zero())
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = rotation;
  T.translation() = translation;
  return T;
}

// One URDF joint: a fixed transform from the parent link (its origin), then a motion about or along its axis
struct Joint
{
  std::string name;
  enum Type { FIXED, REVOLUTE, PRISMATIC } type;
  Eigen::Isometry3d origin;   // the joint's frame in its parent link's frame
  Eigen::Vector3d axis;       // unit vector, in the joint's frame
  double lower, upper;        // position limits [rad or m]

  explicit Joint(const urdf::Joint & joint)
  : name(joint.name)
  {
    switch (joint.type) {
      case urdf::Joint::REVOLUTE: case urdf::Joint::CONTINUOUS: type = REVOLUTE; break;
      case urdf::Joint::PRISMATIC: type = PRISMATIC; break;
      default: type = FIXED;
    }
    const urdf::Pose & o = joint.parent_to_joint_origin_transform;
    double roll, pitch, yaw;
    o.rotation.getRPY(roll, pitch, yaw);
    origin = transform(rotation_rpy(roll, pitch, yaw), {o.position.x, o.position.y, o.position.z});
    axis = Eigen::Vector3d(joint.axis.x, joint.axis.y, joint.axis.z);
    axis = axis.norm() > 0 ? axis.normalized() : Eigen::Vector3d::UnitX();
    const bool limited = joint.limits && joint.type != urdf::Joint::CONTINUOUS;
    lower = limited ? joint.limits->lower : -M_PI;
    upper = limited ? joint.limits->upper : M_PI;
  }

  bool moves() const {return type != FIXED;}

  // The transform the joint adds at this position, after its origin
  Eigen::Isometry3d motion(double position) const
  {
    if (type == REVOLUTE) {return transform(rotation_axis_angle(axis, position));}
    if (type == PRISMATIC) {return transform(Eigen::Matrix3d::Identity(), axis * position);}
    return transform();
  }
};

// The joints from base_link to tip_link, in order
class Chain
{
public:
  Chain(const std::string & urdf_xml, const std::string & base_link, const std::string & tip_link)
  {
    urdf::Model model;
    if (!model.initString(urdf_xml)) {throw std::runtime_error("cannot parse the robot description");}
    // Walk up from the tip, joint by joint, to the base; then reverse
    for (std::string link = tip_link; link != base_link; ) {
      urdf::LinkConstSharedPtr l = model.getLink(link);
      if (!l || !l->parent_joint) {throw std::runtime_error(tip_link + " is not below " + base_link);}
      chain_.insert(chain_.begin(), Joint(*l->parent_joint));
      link = l->parent_joint->parent_link_name;
    }
    for (const Joint & joint : chain_) {
      if (joint.moves()) {moving_.push_back(joint);}
    }
  }

  const std::vector<Joint> & moving_joints() const {return moving_;}

  // The tip's pose in the base: the product of each joint's origin and motion,
  //   T = O1 M1(q1) O2 M2(q2) ... On Mn(qn)
  Eigen::Isometry3d forward(const JointPositions & q) const
  {
    return frames(q).tip;
  }

  // Geometric Jacobian in the base frame. Column i is the tip's velocity [v; w] when joint i moves at
  // unit speed:  a revolute joint about axis z through point p gives  v = z x (tip - p),  w = z;
  //              a prismatic joint along z gives                       v = z,              w = 0.
  Eigen::MatrixXd jacobian(const JointPositions & q) const
  {
    const Frames f = frames(q);
    const Eigen::Vector3d tip = f.tip.translation();
    Eigen::MatrixXd J(6, moving_.size());
    int i = 0;
    for (size_t k = 0; k < chain_.size(); ++k) {
      const Joint & joint = chain_[k];
      if (!joint.moves()) {continue;}
      const Eigen::Vector3d z = f.joint[k].linear() * joint.axis;   // the axis, in the base frame
      const Eigen::Vector3d p = f.joint[k].translation();          // a point on it
      if (joint.type == Joint::PRISMATIC) {
        J.col(i++) << z, Eigen::Vector3d::Zero();
      } else {
        J.col(i++) << z.cross(tip - p), z;
      }
    }
    return J;
  }

private:
  struct Frames
  {
    std::vector<Eigen::Isometry3d> joint;  // each joint's frame in the base (after its origin, before its motion)
    Eigen::Isometry3d tip;
  };

  Frames frames(const JointPositions & q) const
  {
    Frames f;
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    for (const Joint & joint : chain_) {
      T = T * joint.origin;
      f.joint.push_back(T);
      const auto found = q.find(joint.name);
      T = T * joint.motion(found != q.end() ? found->second : 0.0);
    }
    f.tip = T;
    return f;
  }

  std::vector<Joint> chain_;    // every joint, fixed ones included
  std::vector<Joint> moving_;   // the joints that move, in order
};

}  // namespace kinematics
