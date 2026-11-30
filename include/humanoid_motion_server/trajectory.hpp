#pragma once

#include "humanoid_motion_server/pinocchio_ik_core.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace hc::motion {

struct JointStepResult {
  Eigen::VectorXd positions;
  double progress = 0.0;
  bool done = false;
};

class JointTrajectory {
 public:
  JointTrajectory(const Eigen::VectorXd& start,
                  const Eigen::VectorXd& goal,
                  double max_velocity_rad_s,
                  double max_acceleration_rad_s2 = 2.4,
                  double scale = 1.0);

  double duration() const { return duration_; }
  JointStepResult step(double dt);

 private:
  Eigen::VectorXd start_;
  Eigen::VectorXd goal_;
  double duration_ = 0.0;
  double elapsed_ = 0.0;
};

struct CartesianStepResult {
  hc::v23::TargetTransform pose;
  double progress = 0.0;
  bool done = false;
};

class CartesianTrajectory {
 public:
  CartesianTrajectory(const pinocchio::SE3& start,
                      const pinocchio::SE3& goal,
                      double max_linear_vel_m_s,
                      double max_angular_vel_rad_s,
                      double scale = 1.0);

  double duration() const { return duration_; }
  CartesianStepResult step(double dt);

 private:
  Eigen::Vector3d p0_;
  Eigen::Vector3d p1_;
  Eigen::Quaterniond q0_;
  Eigen::Quaterniond q1_;
  double duration_ = 0.0;
  double elapsed_ = 0.0;
};

}  // namespace hc::motion

