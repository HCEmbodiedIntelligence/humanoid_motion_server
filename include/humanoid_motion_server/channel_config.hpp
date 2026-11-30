#pragma once

#include "humanoid_motion_server/pinocchio_ik_core.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace hc::motion {

struct ChannelConfig {
  std::string name;
  std::string kind;  // servo_p, servo_j, move_j, move_p, move_l
  std::string endpoint;
  int priority = 0;
  std::string group;
  std::string base_frame;
  std::string tip_frame;
  std::string fk_pose_topic;
  std::string source;  // "motion" or "vr" (inferred if empty)

  bool is_vr_channel() const;
};

struct JointMapping {
  std::string model_name;
  std::string public_name;
  double scale = 1.0;
  double offset = 0.0;
  std::optional<double> model_lower;
  std::optional<double> model_upper;
};

struct RobotApiConfig {
  bool loaded = false;
  std::string profile_id;
  std::unordered_map<std::string, JointMapping> by_model;
  std::unordered_map<std::string, JointMapping> by_public;
  std::unordered_map<std::string, std::vector<std::string>> groups;

  // Convert an incoming joint (public or model name) to (model_name, model_position).
  // Returns false if joint is unknown.
  bool to_model(const std::string& name, double value,
                std::string& out_model_name, double& out_model_value) const;
  bool to_public(const std::string& model_name, double model_value,
                 std::string& out_public_name, double& out_public_value) const;
};

struct SolverTuningConfig {
  double frame_position_cost = 10.0;
  double frame_orientation_cost = 1.0;
  double frame_gain = 10.0;
  double damping = 5.0e-3;
  bool enable_joint_posture_task = true;
  double joint_posture_cost = 0.25;
  double joint_posture_gain = 2.0;

  std::unordered_map<std::string, double> initial_joints;
  std::unordered_map<std::string, double> joint_max_velocity_rad_s;
  std::unordered_map<std::string, double> joint_max_acceleration_rad_s2;

  std::vector<hc::v23::AxisTaskSpec> extra_axis_tasks;
  std::vector<hc::v23::JointTaskSpec> extra_joint_tasks;
};

struct ToolFrameConfig {
  std::string name;
  std::string parent_frame;
  std::string child_frame;
  pinocchio::SE3 placement = pinocchio::SE3::Identity();
};

std::vector<ChannelConfig> load_channels(const std::filesystem::path& config_path);
std::vector<ToolFrameConfig> load_tools(const std::filesystem::path& config_path);
RobotApiConfig load_robot_api(const std::filesystem::path& config_path);
SolverTuningConfig load_solver_tuning(
    const std::filesystem::path& sdk_config_path,
    const std::filesystem::path& controller_v23_path = {});

}  // namespace hc::motion

