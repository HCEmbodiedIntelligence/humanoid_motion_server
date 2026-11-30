#include "humanoid_motion_server/trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace hc::motion {

namespace {

inline double quintic_s(double u) {
  const double c = std::clamp(u, 0.0, 1.0);
  return c * c * c * (10.0 + c * (-15.0 + 6.0 * c));
}

}  // namespace

JointTrajectory::JointTrajectory(const Eigen::VectorXd& start,
                                 const Eigen::VectorXd& goal,
                                 double max_velocity_rad_s,
                                 double max_acceleration_rad_s2,
                                 double scale)
    : start_(start), goal_(goal) {
  const double eff_scale = std::clamp(scale > 0.0 ? scale : 1.0, 0.05, 1.0);
  const double max_v = std::max(1e-3, max_velocity_rad_s * eff_scale);
  const double max_a = std::max(1e-3, max_acceleration_rad_s2 * eff_scale);
  const double max_disp =
      (start_.size() > 0) ? (goal_ - start_).cwiseAbs().maxCoeff() : 0.0;
  if (max_disp < 1e-6) {
    duration_ = 0.0;
    return;
  }
  // Peak velocity of quintic profile is 1.875 * disp / T; peak accel is 5.7735 * disp / T^2.
  const double t_vel = 1.875 * max_disp / max_v;
  const double t_acc = std::sqrt(5.7735 * max_disp / max_a);
  duration_ = std::max({0.05, t_vel, t_acc});
}

JointStepResult JointTrajectory::step(double dt) {
  if (duration_ <= 1e-9) {
    return {goal_, 1.0, true};
  }
  elapsed_ = std::min(duration_, elapsed_ + std::max(0.0, dt));
  const double u = elapsed_ / duration_;
  const double s = quintic_s(u);
  JointStepResult res;
  res.positions = start_ + s * (goal_ - start_);
  res.progress = u;
  res.done = (elapsed_ >= duration_ - 1e-9);
  return res;
}

CartesianTrajectory::CartesianTrajectory(const pinocchio::SE3& start,
                                         const pinocchio::SE3& goal,
                                         double max_linear_vel_m_s,
                                         double max_angular_vel_rad_s,
                                         double scale)
    : p0_(start.translation()),
      p1_(goal.translation()),
      q0_(start.rotation()),
      q1_(goal.rotation()) {
  q0_.normalize();
  q1_.normalize();
  if (q0_.dot(q1_) < 0.0) {
    q1_.coeffs() *= -1.0;
  }
  const double eff_scale = std::clamp(scale > 0.0 ? scale : 1.0, 0.05, 1.0);
  const double lin_v = std::max(1e-3, max_linear_vel_m_s * eff_scale);
  const double ang_v = std::max(1e-3, max_angular_vel_rad_s * eff_scale);

  const double lin_dist = (p1_ - p0_).norm();
  const double dot = std::clamp(std::abs(q0_.dot(q1_)), 0.0, 1.0);
  const double ang_dist = 2.0 * std::acos(dot);

  if (lin_dist < 1e-6 && ang_dist < 1e-6) {
    duration_ = 0.0;
    return;
  }
  const double t_lin = 1.875 * lin_dist / lin_v;
  const double t_ang = 1.875 * ang_dist / ang_v;
  duration_ = std::max({0.05, t_lin, t_ang});
}

CartesianStepResult CartesianTrajectory::step(double dt) {
  CartesianStepResult res;
  if (duration_ <= 1e-9) {
    res.pose.translation = p1_;
    res.pose.rotation = q1_.toRotationMatrix();
    res.progress = 1.0;
    res.done = true;
    return res;
  }
  elapsed_ = std::min(duration_, elapsed_ + std::max(0.0, dt));
  const double u = elapsed_ / duration_;
  const double s = quintic_s(u);
  res.pose.translation = p0_ + s * (p1_ - p0_);
  const Eigen::Quaterniond qs = q0_.slerp(s, q1_).normalized();
  res.pose.rotation = qs.toRotationMatrix();
  res.progress = u;
  res.done = (elapsed_ >= duration_ - 1e-9);
  return res;
}

}  // namespace hc::motion

