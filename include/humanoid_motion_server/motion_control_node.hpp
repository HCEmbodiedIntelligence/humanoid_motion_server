#pragma once

#include "humanoid_motion_server/channel_config.hpp"
#include "humanoid_motion_server/collision_guard_core.hpp"
#include "humanoid_motion_server/ownership_wire.hpp"
#include "humanoid_motion_server/pending_move_goals.hpp"
#include "humanoid_motion_server/pinocchio_ik_core.hpp"
#include "humanoid_motion_server/trajectory.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <humanoid_motion_interfaces/action/move_j.hpp>
#include <humanoid_motion_interfaces/action/move_l.hpp>
#include <humanoid_motion_interfaces/action/move_p.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace hc::motion {

class HumanoidMotionControlNode : public rclcpp::Node {
 public:
  using MoveJ = humanoid_motion_interfaces::action::MoveJ;
  using MoveP = humanoid_motion_interfaces::action::MoveP;
  using MoveL = humanoid_motion_interfaces::action::MoveL;

  explicit HumanoidMotionControlNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  struct ServoPTarget {
    std::string base_frame;
    std::string tip_frame;
    pinocchio::FrameIndex base_id = 0;
    pinocchio::FrameIndex tip_id = 0;
    hc::v23::TargetTransform target;
    geometry_msgs::msg::PoseStamped::ConstSharedPtr pending_record;
    double received_mono_s = -1e9;
    int priority = 0;
    bool is_vr = false;
  };

  struct ServoJTarget {
    std::unordered_map<std::string, double> positions_model;
    sensor_msgs::msg::JointState::ConstSharedPtr pending_record;
    double received_mono_s = -1e9;
    int priority = 0;
    bool is_vr = false;
  };

  struct ActiveMoveTask {
    rclcpp_action::GoalUUID id{};
    std::string group;
    std::string kind;  // move_j, move_p, move_l
    int priority = 0;
    bool is_vr = false;
    std::string base_frame;
    std::string tip_frame;
    pinocchio::FrameIndex base_id = 0;
    pinocchio::FrameIndex tip_id = 0;
    std::vector<int> group_free_indices;
    std::optional<JointTrajectory> joint_traj;
    std::optional<CartesianTrajectory> cart_traj;
    double deadline_mono_s = 0.0;
    double progress = 0.0;
    bool finished = false;
    uint16_t status_code = 0;
    std::string status_message;
    std::atomic<bool> cancel_requested{false};
  };

  struct FkPublisherEntry {
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub;
    std::string base_frame;
    std::string tip_frame;
    pinocchio::FrameIndex base_id = 0;
    pinocchio::FrameIndex tip_id = 0;
  };

  void setup_channel(const ChannelConfig& ch);
  template <typename ActionT>
  void setup_move_action(const ChannelConfig& ch);
  bool channel_ready_locked(const ChannelConfig& ch, double now) const;
  template <typename ActionT>
  bool claim_move_locked(std::unique_lock<std::mutex>& lock, const ChannelConfig& ch,
                         const std::string& group, rclcpp_action::ServerGoalHandle<ActionT>& goal);
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_permit(const std_msgs::msg::Header::SharedPtr msg);
  void on_servo_p(const geometry_msgs::msg::PoseStamped::SharedPtr msg,
                  const ChannelConfig& ch, bool recordable);
  void on_servo_j(const sensor_msgs::msg::JointState::SharedPtr msg,
                  const ChannelConfig& ch);
  void on_heartbeat();
  void on_tick();

  void publish_fk_locked(const builtin_interfaces::msg::Time& stamp);
  void publish_command_locked(const builtin_interfaces::msg::Time& stamp,
                              bool emit_motion,
                              bool emit_vr,
                              const std::vector<bool>& commanded_cols);
  void reset_integrator_locked(const std::string& reason);
  bool stamp_acceptable_locked(const builtin_interfaces::msg::Time& stamp);
  sensor_msgs::msg::JointState build_joint_state_msg(
      const Eigen::VectorXd& q,
      const std::vector<int>& free_indices,
      const builtin_interfaces::msg::Time& stamp,
      bool use_public_names) const;
  geometry_msgs::msg::PoseStamped build_pose_msg(
      const pinocchio::SE3& pose,
      const std::string& frame_id,
      const builtin_interfaces::msg::Time& stamp) const;

  void execute_move_j(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveJ>> goal_handle,
      ChannelConfig ch);
  template <typename ActionT>
  void execute_cartesian_move(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle,
      ChannelConfig ch);

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::mutex state_mu_;
  std::condition_variable move_cv_;

  // Parameters
  std::string joint_state_endpoint_;
  std::string joint_command_endpoint_;
  std::string vr_joint_command_endpoint_;
  std::string output_permit_topic_;
  std::string channel_config_file_;
  std::string urdf_file_;
  std::string sdk_config_file_;
  std::string tool_config_file_;
  std::string robot_api_file_;
  std::string controller_config_file_;
  double control_frequency_hz_ = 100.0;
  double dt_ = 0.01;
  double servo_lease_s_ = 0.1;
  double feedback_max_age_s_ = 0.2;
  double input_stamp_max_age_s_ = 0.5;
  double input_stamp_future_tol_s_ = 0.1;
  double default_move_timeout_s_ = 60.0;
  double default_max_vel_rad_s_ = 0.6;
  double default_max_acc_rad_s2_ = 2.4;
  double cart_max_lin_vel_ = 0.2;
  double cart_max_ang_vel_ = 0.8;
  double move_j_tol_rad_ = 0.01;
  double pos_tol_m_ = 0.005;
  double rot_tol_rad_ = 0.02;
  bool collision_check_enabled_ = true;
  double collision_min_distance_m_ = 0.02;
  double collision_home_tolerance_m_ = 0.008;
  int collision_ignore_graph_distance_ = 2;

  // Model & solver
  std::vector<ChannelConfig> channels_;
  RobotApiConfig robot_api_;
  SolverTuningConfig tuning_;
  std::unordered_map<std::string, std::vector<std::string>> groups_;
  std::unordered_map<std::string, std::vector<int>> group_indices_;
  std::vector<std::string> free_joint_names_;
  std::unordered_map<std::string, int> free_name_to_col_;

  std::unique_ptr<hc::v23::PinocchioInterfaceV3> kinematics_;
  std::unique_ptr<hc::collision::CollisionGuardCore> collision_guard_;
  std::vector<hc::v23::AxisTaskSpec> axis_tasks_;
  std::vector<hc::v23::JointTaskSpec> joint_tasks_;
  Eigen::VectorXd velocity_limits_;
  Eigen::VectorXd acceleration_limits_;
  Eigen::VectorXd current_q_;
  Eigen::VectorXd command_q_;
  Eigen::VectorXd previous_velocity_;
  bool have_feedback_ = false;
  double last_feedback_mono_s_ = -1e9;
  double last_collision_log_s_ = -1e9;

  // Active channels / moves / ownership
  OwnershipWire ownership_;
  std::unordered_map<std::string, ServoPTarget> servo_p_targets_;
  std::unordered_map<std::string, ServoJTarget> servo_j_targets_;
  std::unordered_map<std::string, std::shared_ptr<ActiveMoveTask>> active_moves_;
  PendingMoveGoals<rclcpp_action::GoalUUID> pending_moves_;

  // ROS pubs / subs / actions / timers
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr vr_command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr owned_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ack_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr permit_sub_;
  std::unordered_map<std::string, FkPublisherEntry> fk_pubs_;
  std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> servo_p_record_pubs_;
  std::unordered_map<std::string, rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr> servo_j_record_pubs_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> servo_subs_;
  std::vector<rclcpp_action::ServerBase::SharedPtr> action_servers_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

}  // namespace hc::motion

