#pragma once

#include <Eigen/Dense>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hc::v23 {

struct DfsJointMetadata {
  int index = 0;
  std::string joint_name;
  std::string child_link_name;
  int parent_link_index = -1;
  int joint_type = 4;  // PyBullet convention: 0=REVOLUTE/CONTINUOUS, 1=PRISMATIC, 4=FIXED
  double lower = 0.0;
  double upper = -1.0;
  double max_force = 0.0;
  double max_velocity = 0.0;
  bool is_fixed = true;
  bool is_continuous = false;
  int dof_index = -1;
  pinocchio::JointIndex pin_joint_id = 0;
  int idx_q = -1;
  int nq = 0;
  int idx_v = -1;
  pinocchio::FrameIndex link_frame_id = 0;
};

struct WaistSolveResult {
  Eigen::VectorXd q;
  double forward_error = 0.0;
  double lift_error = 0.0;
  double pitch_error = 0.0;
};

Eigen::Vector4d rotation_to_quaternion_xyzw(const Eigen::Matrix3d& r);
Eigen::Vector3d quat_orientation_error_xyzw(const Eigen::Vector4d& target_xyzw,
                                            const Eigen::Vector4d& current_xyzw);

class PinocchioKinematicsModel {
 public:
  PinocchioKinematicsModel(
      const std::filesystem::path& urdf_path,
      const Eigen::Vector3d& base_position = Eigen::Vector3d::Zero(),
      const Eigen::Vector4d& base_orientation_xyzw = Eigen::Vector4d(0.0, 0.0, 0.0, 1.0));

  const std::string& base_link_name() const { return base_link_name_; }
  int num_joints() const { return static_cast<int>(joints_.size()); }
  int num_dofs() const { return static_cast<int>(dof_joint_indices_.size()); }

  const std::vector<DfsJointMetadata>& joints() const { return joints_; }
  const std::vector<int>& dof_joint_indices() const { return dof_joint_indices_; }
  const std::vector<int>& collision_link_indices() const { return collision_link_indices_; }
  const std::unordered_map<int, int>& urdf_order_to_dfs_index() const {
    return urdf_order_to_dfs_;
  }

  int joint_index(const std::string& name) const;
  int link_index(const std::string& name) const;

  void set_base_control_pose(const Eigen::Vector3d& position,
                             const Eigen::Vector4d& orientation_xyzw);
  void set_root_com_pose(const Eigen::Vector3d& position,
                         const Eigen::Vector4d& orientation_xyzw);

  std::pair<Eigen::Vector3d, Eigen::Vector4d> base_control_pose() const;
  std::pair<Eigen::Vector3d, Eigen::Vector4d> root_com_pose() const;
  std::pair<Eigen::Vector3d, Eigen::Vector4d> root_inertial_offset() const;

  void set_joint_by_index(int joint_idx, double position);
  void set_joint_by_name(const std::string& name, double position);
  void set_joints_by_indices(const std::vector<int>& indices,
                             const std::vector<double>& positions);
  double get_joint_by_index(int joint_idx) const;
  std::vector<double> get_joints_by_indices(const std::vector<int>& indices) const;
  const std::vector<double>& all_dof_positions() const { return dof_positions_; }

  std::pair<Eigen::Vector3d, Eigen::Vector4d> link_pose(int link_index);
  std::pair<Eigen::Vector3d, Eigen::Vector4d> link_pose_by_name(const std::string& link_name);

  std::pair<Eigen::MatrixXd, Eigen::MatrixXd> jacobian(
      int link_index,
      const std::optional<std::vector<double>>& dof_positions = std::nullopt);

  WaistSolveResult solve_waist(
      const std::vector<int>& waist_joint_indices,
      std::optional<int> yaw_offset,
      const Eigen::VectorXd& lower_all,
      const Eigen::VectorXd& upper_all,
      const Eigen::VectorXd& q_home_pitch,
      const Eigen::Vector3d& pitch_axis_world,
      double damping,
      double posture_gain,
      const std::string& ik_mode,
      double fwd_weight,
      int max_iterations,
      double max_update,
      int target_link_index,
      const Eigen::Vector3d& target_position,
      const Eigen::Vector4d& target_orientation_xyzw,
      const Eigen::VectorXd& seed);

 private:
  void ensure_fk();
  void ensure_jacobians();
  void apply_dof_to_q(const DfsJointMetadata& meta, double value, Eigen::VectorXd& q_vec) const;

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::Data scratch_data_;
  Eigen::VectorXd q_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jac_buf_;

  std::string base_link_name_;
  pinocchio::SE3 world_urdf_root_ = pinocchio::SE3::Identity();
  pinocchio::SE3 root_inertial_ = pinocchio::SE3::Identity();

  std::vector<DfsJointMetadata> joints_;
  std::unordered_map<std::string, int> joint_by_name_;
  std::unordered_map<std::string, int> link_by_name_;
  std::unordered_map<int, int> urdf_order_to_dfs_;
  std::vector<int> dof_joint_indices_;
  std::vector<double> dof_positions_;
  std::vector<int> collision_link_indices_;

  bool fk_dirty_ = true;
  bool jac_dirty_ = true;
};

struct ArmChainJointSlice {
  std::string name;
  int idx_q = 0;
  int nq = 1;
  int idx_v = 0;
};

struct ArmChainSpec {
  std::string side;
  std::string ee_link;
  pinocchio::FrameIndex ee_frame_id = 0;
  std::vector<ArmChainJointSlice> active_joints;
};

struct ArmFkTwistResult {
  std::array<double, 3> position{};
  std::array<double, 4> orientation_xyzw{};
  std::array<double, 3> linear_velocity{};
  std::array<double, 3> angular_velocity{};
};

class PinocchioArmKinematics {
 public:
  PinocchioArmKinematics(
      const std::filesystem::path& urdf_path,
      const std::string& base_link,
      const std::vector<std::pair<std::string, std::string>>& arm_ee_links);

  const std::string& base_link() const { return base_link_; }
  const std::unordered_map<std::string, ArmChainSpec>& chains() const { return chains_; }
  const ArmChainSpec* find_chain(const std::string& side) const;

  ArmFkTwistResult compute_fk_from_chain_q(const ArmChainSpec& chain,
                                           const double* chain_q);
  ArmFkTwistResult compute_fk_and_twist_from_chain_qv(const ArmChainSpec& chain,
                                                      const double* chain_q,
                                                      const double* chain_v);

  std::optional<ArmFkTwistResult> fk(
      const std::string& side,
      const std::unordered_map<std::string, double>& positions);

  std::optional<ArmFkTwistResult> fk_and_twist(
      const std::string& side,
      const std::unordered_map<std::string, double>& positions,
      const std::unordered_map<std::string, double>& velocities);

 private:
  pinocchio::Model model_;
  pinocchio::Data data_;
  Eigen::VectorXd q_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jac_buf_;
  std::string base_link_;
  pinocchio::FrameIndex base_frame_id_ = 0;
  std::unordered_map<std::string, ArmChainSpec> chains_;
};

}  // namespace hc::v23
