#include "humanoid_motion_server/motion_control_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <set>
#include <thread>
#include <type_traits>

namespace hc::motion {

namespace {

double monotonic_seconds() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

int64_t stamp_to_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}

}  // namespace

HumanoidMotionControlNode::HumanoidMotionControlNode(
    const rclcpp::NodeOptions& options)
    : rclcpp::Node("humanoid_motion_control",
                   rclcpp::NodeOptions(options)
                       .automatically_declare_parameters_from_overrides(true)),
      ownership_("motion", 1.0) {
  cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  auto declare_default = [this](const std::string& name, auto default_val) {
    if (!this->has_parameter(name)) {
      this->declare_parameter(name, default_val);
    }
  };

  declare_default("joint_state_endpoint", std::string("/observation/joint_states"));
  declare_default("joint_command_endpoint", std::string("/control/motion/joint_targets"));
  declare_default("vr_joint_command_endpoint", std::string("/internal/motion/vr_joint_targets"));
  declare_default("output_permit_topic", std::string("/control/motion/permit"));
  declare_default("channel_config_file", std::string(""));
  declare_default("urdf_file", std::string(""));
  declare_default("sdk_config_file", std::string(""));
  declare_default("tool_config_file", std::string(""));
  declare_default("robot_api_file", std::string(""));
  declare_default("controller_config_file", std::string(""));
  declare_default("control_frequency_hz", 100.0);
  declare_default("servo_lease_ms", 100.0);
  declare_default("feedback_max_age_ms", 200.0);
  declare_default("input_stamp_max_age_s", 0.5);
  declare_default("input_stamp_future_tolerance_s", 0.1);
  declare_default("default_move_timeout_s", 60.0);
  declare_default("joint_max_velocity_rad_s", 0.6);
  declare_default("joint_max_acceleration_rad_s2", 2.4);
  declare_default("cartesian_max_linear_velocity_m_s", 0.2);
  declare_default("cartesian_max_angular_velocity_rad_s", 0.8);
  declare_default("move_j_position_tolerance_rad", 0.01);
  declare_default("cartesian_position_tolerance_m", 0.005);
  declare_default("cartesian_orientation_tolerance_rad", 0.02);
  declare_default("joint_group_names",
                  std::vector<std::string>{"left_arm", "right_arm", "whole_body"});
  declare_default("collision_check_enabled", true);
  declare_default("collision_min_distance_m", 0.02);
  declare_default("collision_home_tolerance_m", 0.008);
  declare_default("collision_ignore_graph_distance", 2);
  declare_default("peer_heartbeat_timeout_sec", 1.0);

  auto get_double_param = [this](const std::string& name, double fallback) {
    if (!this->has_parameter(name)) return fallback;
    const auto p = this->get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      return p.as_double();
    }
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(p.as_int());
    }
    return fallback;
  };

  joint_state_endpoint_ = this->get_parameter("joint_state_endpoint").as_string();
  joint_command_endpoint_ = this->get_parameter("joint_command_endpoint").as_string();
  vr_joint_command_endpoint_ = this->get_parameter("vr_joint_command_endpoint").as_string();
  output_permit_topic_ = this->get_parameter("output_permit_topic").as_string();
  channel_config_file_ = this->get_parameter("channel_config_file").as_string();
  urdf_file_ = this->get_parameter("urdf_file").as_string();
  sdk_config_file_ = this->get_parameter("sdk_config_file").as_string();
  tool_config_file_ = this->get_parameter("tool_config_file").as_string();
  robot_api_file_ = this->get_parameter("robot_api_file").as_string();
  controller_config_file_ = this->get_parameter("controller_config_file").as_string();
  control_frequency_hz_ = std::max(1.0, get_double_param("control_frequency_hz", 100.0));
  dt_ = 1.0 / control_frequency_hz_;
  servo_lease_s_ = std::max(0.01, get_double_param("servo_lease_ms", 100.0) / 1000.0);
  feedback_max_age_s_ = std::max(0.02, get_double_param("feedback_max_age_ms", 200.0) / 1000.0);
  input_stamp_max_age_s_ = std::max(0.05, get_double_param("input_stamp_max_age_s", 0.5));
  input_stamp_future_tol_s_ = std::max(0.02, get_double_param("input_stamp_future_tolerance_s", 0.1));
  default_move_timeout_s_ = std::max(1.0, get_double_param("default_move_timeout_s", 60.0));
  default_max_vel_rad_s_ = std::max(0.05, get_double_param("joint_max_velocity_rad_s", 0.6));
  default_max_acc_rad_s2_ = std::max(0.1, get_double_param("joint_max_acceleration_rad_s2", 2.4));
  cart_max_lin_vel_ = std::max(0.01, get_double_param("cartesian_max_linear_velocity_m_s", 0.2));
  cart_max_ang_vel_ = std::max(0.05, get_double_param("cartesian_max_angular_velocity_rad_s", 0.8));
  move_j_tol_rad_ = std::max(1e-4, get_double_param("move_j_position_tolerance_rad", 0.01));
  pos_tol_m_ = std::max(1e-4, get_double_param("cartesian_position_tolerance_m", 0.005));
  rot_tol_rad_ = std::max(1e-4, get_double_param("cartesian_orientation_tolerance_rad", 0.02));
  collision_check_enabled_ = this->get_parameter("collision_check_enabled").as_bool();
  collision_min_distance_m_ = std::max(0.0, get_double_param("collision_min_distance_m", 0.02));
  collision_home_tolerance_m_ = std::max(0.0, get_double_param("collision_home_tolerance_m", 0.008));
  collision_ignore_graph_distance_ = static_cast<int>(
      get_double_param("collision_ignore_graph_distance", 2.0));
  const double hb_timeout =
      std::clamp(get_double_param("peer_heartbeat_timeout_sec", 1.0), 0.3, 5.0);
  ownership_ = OwnershipWire("motion", hb_timeout, robot_api_file_.empty());

  // Load robot API mapping if present
  if (!robot_api_file_.empty() && std::filesystem::is_regular_file(robot_api_file_)) {
    robot_api_ = load_robot_api(robot_api_file_);
  }

  // Parse joint groups from ROS parameters (fallback to robot_api_file)
  const auto gnames = this->get_parameter("joint_group_names").as_string_array();
  for (const auto& gname : gnames) {
    const std::string pkey = "groups." + gname;
    if (this->has_parameter(pkey)) {
      groups_[gname] = this->get_parameter(pkey).as_string_array();
    } else if (robot_api_.loaded && robot_api_.groups.count(gname) > 0) {
      groups_[gname] = robot_api_.groups.at(gname);
    }
  }

  // Load channels
  if (!channel_config_file_.empty() &&
      std::filesystem::is_regular_file(channel_config_file_)) {
    channels_ = load_channels(channel_config_file_);
  }

  // Auto-discover controller_v23.yml alongside URDF parent if not explicitly passed
  if (controller_config_file_.empty() && !urdf_file_.empty()) {
    const std::filesystem::path urdf_p(urdf_file_);
    if (urdf_p.has_parent_path() && urdf_p.parent_path().has_parent_path()) {
      const auto cand = urdf_p.parent_path().parent_path() / "controller_v23.yml";
      if (std::filesystem::is_regular_file(cand)) {
        controller_config_file_ = cand.string();
      }
    }
  }
  tuning_ = load_solver_tuning(sdk_config_file_, controller_config_file_);

  // Collect ordered unique free joints from configured groups
  std::vector<std::string> ordered_free;
  std::set<std::string> seen_free;
  for (const auto& gname : gnames) {
    auto it = groups_.find(gname);
    if (it == groups_.end()) continue;
    for (const auto& jn : it->second) {
      if (seen_free.insert(jn).second) {
        ordered_free.push_back(jn);
      }
    }
  }
  if (ordered_free.empty()) {
    throw std::runtime_error(
        "No free joints configured in joint_group_names / groups.*");
  }
  free_joint_names_ = ordered_free;
  for (std::size_t i = 0; i < free_joint_names_.size(); ++i) {
    free_name_to_col_[free_joint_names_[i]] = static_cast<int>(i);
  }
  for (const auto& [gname, jnames] : groups_) {
    std::vector<int> indices;
    for (const auto& jn : jnames) {
      auto it = free_name_to_col_.find(jn);
      if (it != free_name_to_col_.end()) {
        indices.push_back(it->second);
      }
    }
    group_indices_[gname] = std::move(indices);
  }

  // Initialize C++17 Pinocchio kinematics core
  if (urdf_file_.empty() || !std::filesystem::is_regular_file(urdf_file_)) {
    throw std::runtime_error("URDF file not found: " + urdf_file_);
  }
  kinematics_ = std::make_unique<hc::v23::PinocchioInterfaceV3>(
      urdf_file_, free_joint_names_);

  // Attach any virtual TCP frames declared in tools.yaml
  if (!tool_config_file_.empty() && std::filesystem::is_regular_file(tool_config_file_)) {
    for (const auto& tool : load_tools(tool_config_file_)) {
      try {
        kinematics_->add_tool_frame(tool.child_frame, tool.parent_frame, tool.placement);
      } catch (const std::exception& exc) {
        RCLCPP_WARN(this->get_logger(), "Failed to add tool frame %s: %s",
                    tool.child_frame.c_str(), exc.what());
      }
    }
  }

  // Apply group_lower_limits.* and group_upper_limits.* tightened with URDF bounds
  for (const auto& [gname, jnames] : groups_) {
    const std::string lo_key = "group_lower_limits." + gname;
    const std::string hi_key = "group_upper_limits." + gname;
    if (this->has_parameter(lo_key) && this->has_parameter(hi_key)) {
      const auto lo_vals = this->get_parameter(lo_key).as_double_array();
      const auto hi_vals = this->get_parameter(hi_key).as_double_array();
      for (std::size_t i = 0;
           i < jnames.size() && i < lo_vals.size() && i < hi_vals.size(); ++i) {
        kinematics_->set_joint_bound(jnames[i], lo_vals[i], hi_vals[i]);
      }
    }
  }
  if (robot_api_.loaded) {
    for (const auto& [mname, jm] : robot_api_.by_model) {
      if (jm.model_lower.has_value() || jm.model_upper.has_value()) {
        kinematics_->set_joint_bound(
            mname,
            jm.model_lower.value_or(-std::numeric_limits<double>::infinity()),
            jm.model_upper.value_or(std::numeric_limits<double>::infinity()));
      }
    }
  }

  // Configure per-joint velocity and acceleration limits
  const int nv_free = kinematics_->nv_free();
  velocity_limits_ = Eigen::VectorXd::Constant(nv_free, default_max_vel_rad_s_);
  acceleration_limits_ = Eigen::VectorXd::Constant(nv_free, default_max_acc_rad_s2_);
  for (int i = 0; i < nv_free; ++i) {
    const auto& jn = free_joint_names_[static_cast<std::size_t>(i)];
    auto vit = tuning_.joint_max_velocity_rad_s.find(jn);
    if (vit != tuning_.joint_max_velocity_rad_s.end()) {
      velocity_limits_[i] = std::min(velocity_limits_[i], vit->second);
    }
    auto ait = tuning_.joint_max_acceleration_rad_s2.find(jn);
    if (ait != tuning_.joint_max_acceleration_rad_s2.end()) {
      acceleration_limits_[i] = std::min(acceleration_limits_[i], ait->second);
    }
  }

  // Configure AxisTasks and JointTask posture regularization
  for (auto ax : tuning_.extra_axis_tasks) {
    try {
      ax.root_id = kinematics_->frame_id(ax.root);
      ax.frame_id = kinematics_->frame_id(ax.frame);
      axis_tasks_.push_back(std::move(ax));
    } catch (const std::exception&) {
      // Ignore axis tasks for frames absent in current URDF.
    }
  }

  if (!tuning_.extra_joint_tasks.empty()) {
    for (auto jt : tuning_.extra_joint_tasks) {
      jt.free_columns.clear();
      for (const auto& jn : jt.joint_names) {
        auto it = free_name_to_col_.find(jn);
        jt.free_columns.push_back(it != free_name_to_col_.end() ? it->second : -1);
      }
      joint_tasks_.push_back(std::move(jt));
    }
  } else if (tuning_.enable_joint_posture_task && !tuning_.initial_joints.empty()) {
    hc::v23::JointTaskSpec posture;
    posture.cost = tuning_.joint_posture_cost;
    posture.gain = tuning_.joint_posture_gain;
    for (int i = 0; i < nv_free; ++i) {
      const auto& jn = free_joint_names_[static_cast<std::size_t>(i)];
      auto it = tuning_.initial_joints.find(jn);
      if (it != tuning_.initial_joints.end()) {
        posture.joint_names.push_back(jn);
        posture.free_columns.push_back(i);
        posture.target.push_back(it->second);
      }
    }
    if (!posture.joint_names.empty()) {
      posture.has_target = true;
      joint_tasks_.push_back(std::move(posture));
    }
  }

  current_q_ = kinematics_->copy_q();
  command_q_ = kinematics_->copy_q();
  previous_velocity_ = Eigen::VectorXd::Zero(nv_free);

  // Initialize C++17 Pinocchio + Bullet3 self-collision guard
  if (collision_check_enabled_) {
    try {
      std::vector<std::vector<std::string>> arm_groups;
      for (const auto& [gname, jnames] : groups_) {
        if (gname == "whole_body" || gname == "upper_body" || jnames.empty()) {
          continue;
        }
        arm_groups.push_back(jnames);
      }
      if (arm_groups.empty()) {
        arm_groups.push_back(free_joint_names_);
      }
      hc::collision::ProtectedPairOptions opts;
      opts.ignore_graph_distance = collision_ignore_graph_distance_;
      const auto pairs = hc::collision::build_protected_pairs_from_urdf(
          urdf_file_, arm_groups, opts);
      if (!pairs.empty()) {
        collision_guard_ = std::make_unique<hc::collision::CollisionGuardCore>(
            urdf_file_, tuning_.initial_joints, pairs,
            collision_min_distance_m_, collision_home_tolerance_m_, 1e-5);
        RCLCPP_INFO(this->get_logger(),
                    "C++17 Bullet3 self-collision guard ready: %zu protected pairs (min=%.3fm)",
                    collision_guard_->num_pairs(), collision_min_distance_m_);
      } else {
        RCLCPP_INFO(this->get_logger(),
                    "No protected self-collision pairs found in URDF; collision guard skipped");
      }
    } catch (const std::exception& exc) {
      RCLCPP_WARN(this->get_logger(),
                  "Self-collision guard initialization skipped: %s", exc.what());
    }
  }

  // ROS publishers & subscribers
  const auto reliable_latest =
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  const auto sensor_qos = rclcpp::SensorDataQoS();

  command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      joint_command_endpoint_, reliable_latest);
  vr_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      vr_joint_command_endpoint_, reliable_latest);
  owned_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "/internal/control/joint_targets", rclcpp::QoS(rclcpp::KeepLast(10)));
  ack_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/status/control/ack", rclcpp::QoS(rclcpp::KeepLast(10)));

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_state_endpoint_, sensor_qos,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        on_joint_state(msg);
      },
      sub_opts);

  permit_sub_ = this->create_subscription<std_msgs::msg::Header>(
      output_permit_topic_, reliable_latest,
      [this](const std_msgs::msg::Header::SharedPtr msg) {
        on_permit(msg);
      },
      sub_opts);

  for (const auto& ch : channels_) {
    setup_channel(ch);
  }

  // 20 Hz (50 ms) DAgger peer heartbeat timer (matching e07f982 hardening)
  heartbeat_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { on_heartbeat(); },
      cb_group_);

  // High-frequency C++17 control tick timer
  const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(dt_));
  tick_timer_ = this->create_wall_timer(
      period_ns,
      [this]() { on_tick(); },
      cb_group_);

  RCLCPP_INFO(this->get_logger(),
              "C++17 HumanoidMotionControlNode started: %zu free joints, "
              "%zu channels, rate=%.1f Hz, posture_tasks=%zu, collision_pairs=%zu",
              free_joint_names_.size(), channels_.size(), control_frequency_hz_,
              joint_tasks_.size(),
              collision_guard_ ? collision_guard_->num_pairs() : 0U);
}

void HumanoidMotionControlNode::setup_channel(const ChannelConfig& ch) {
  if (!ch.fk_pose_topic.empty() && fk_pubs_.count(ch.fk_pose_topic) == 0) {
    try {
      FkPublisherEntry entry;
      entry.pub = this->create_publisher<geometry_msgs::msg::PoseStamped>(
          ch.fk_pose_topic, rclcpp::QoS(rclcpp::KeepLast(1)));
      entry.base_frame = ch.base_frame;
      entry.tip_frame = ch.tip_frame;
      entry.base_id = kinematics_->frame_id(ch.base_frame);
      entry.tip_id = kinematics_->frame_id(ch.tip_frame);
      fk_pubs_[ch.fk_pose_topic] = std::move(entry);
    } catch (const std::exception& exc) {
      RCLCPP_WARN(this->get_logger(),
                  "Cannot create FK publisher for %s (%s->%s): %s",
                  ch.fk_pose_topic.c_str(), ch.base_frame.c_str(),
                  ch.tip_frame.c_str(), exc.what());
    }
  }

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  const auto sensor_qos = rclcpp::SensorDataQoS();

  // The public endpoint defines the recording contract for this group. VR inputs
  // share its base/tip and axis mapping; they do not get a second ROS channel.
  const std::string public_endpoint = "/control/motion/" + ch.group + "/" + ch.kind;
  const bool public_channel = ch.endpoint == public_endpoint;
  if (ch.kind == "servo_p") {
    if (public_channel) {
      servo_p_record_pubs_[ch.group] = create_publisher<geometry_msgs::msg::PoseStamped>(
          "/internal/recording" + ch.endpoint, 10);
    }
    const bool recordable = public_channel || (ch.is_vr_channel() &&
        std::any_of(channels_.begin(), channels_.end(), [&](const auto& other) {
          return other.endpoint == public_endpoint && other.kind == ch.kind &&
                 other.group == ch.group && other.base_frame == ch.base_frame && other.tip_frame == ch.tip_frame;
        }));
    ChannelConfig copy = ch;
    servo_subs_.push_back(
        this->create_subscription<geometry_msgs::msg::PoseStamped>(
            ch.endpoint, sensor_qos,
            [this, copy, recordable](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
              on_servo_p(msg, copy, recordable);
            },
            sub_opts));
  } else if (ch.kind == "servo_j") {
    if (public_channel) {
      servo_j_record_pubs_[ch.group] = create_publisher<sensor_msgs::msg::JointState>(
          "/internal/recording" + ch.endpoint, 10);
    }
    ChannelConfig copy = ch;
    servo_subs_.push_back(
        this->create_subscription<sensor_msgs::msg::JointState>(
            ch.endpoint, sensor_qos,
            [this, copy](const sensor_msgs::msg::JointState::SharedPtr msg) {
              on_servo_j(msg, copy);
            },
            sub_opts));
  } else if (ch.kind == "move_j") {
    setup_move_action<MoveJ>(ch);
  } else if (ch.kind == "move_p") {
    setup_move_action<MoveP>(ch);
  } else if (ch.kind == "move_l") {
    setup_move_action<MoveL>(ch);
  }
}

bool HumanoidMotionControlNode::channel_ready_locked(
    const ChannelConfig& ch, double now) const {
  return have_feedback_ && now - last_feedback_mono_s_ <= feedback_max_age_s_ &&
         ownership_.channel_permitted(ch.is_vr_channel(), now);
}

template <typename ActionT>
bool HumanoidMotionControlNode::claim_move_locked(
    std::unique_lock<std::mutex>& lock, const ChannelConfig& ch,
    const std::string& group, rclcpp_action::ServerGoalHandle<ActionT>& goal) {
  const bool canceled = goal.is_canceling();
  if (pending_moves_.take(group, goal.get_goal_id()) && !canceled &&
      channel_ready_locked(ch, monotonic_seconds())) {
    return true;  // Keep the lock through installation in active_moves_.
  }
  lock.unlock();
  auto result = std::make_shared<typename ActionT::Result>();
  result->status.code = canceled ? humanoid_motion_interfaces::msg::Status::CANCELED
                                 : humanoid_motion_interfaces::msg::Status::PREEMPTED;
  result->status.message = "Move superseded or authorization expired before execution";
  if (canceled) {
    goal.canceled(result);
  } else {
    goal.abort(result);
  }
  return false;
}

template <typename ActionT>
void HumanoidMotionControlNode::setup_move_action(const ChannelConfig& ch) {
  using Handle = rclcpp_action::ServerGoalHandle<ActionT>;
  auto server = rclcpp_action::create_server<ActionT>(
      this, ch.endpoint,
      [this, ch](const rclcpp_action::GoalUUID& id,
                 std::shared_ptr<const typename ActionT::Goal> goal) {
        std::lock_guard<std::mutex> lk(state_mu_);
        const auto& group = ch.group.empty() ? goal->group_name : ch.group;
        if (!group_indices_.count(group) || !channel_ready_locked(ch, monotonic_seconds())) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        pending_moves_.remember(group, id);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this, ch](const std::shared_ptr<Handle> gh) {
        std::lock_guard<std::mutex> lk(state_mu_);
        const auto& group = ch.group.empty() ? gh->get_goal()->group_name : ch.group;
        const auto& id = gh->get_goal_id();
        pending_moves_.take(group, id);
        auto it = active_moves_.find(group);
        if (it != active_moves_.end() && it->second && it->second->id == id) {
          it->second->cancel_requested.store(true);
        }
        move_cv_.notify_all();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, ch](const std::shared_ptr<Handle> gh) {
        std::thread([this, gh, ch]() {
          if constexpr (std::is_same_v<ActionT, MoveJ>) {
            execute_move_j(gh, ch);
          } else {
            execute_cartesian_move<ActionT>(gh, ch);
          }
        }).detach();
      },
      rcl_action_server_get_default_options(), cb_group_);
  action_servers_.push_back(server);
}

bool HumanoidMotionControlNode::stamp_acceptable_locked(
    const builtin_interfaces::msg::Time& stamp) {
  const int64_t stamp_ns = stamp_to_ns(stamp);
  if (stamp_ns <= 0) {
    return !ownership_.dagger_active();  // Owned inputs must follow the handover cutoff.
  }
  const int64_t now_ns = this->get_clock()->now().nanoseconds();
  const double age_s = static_cast<double>(now_ns - stamp_ns) * 1e-9;
  if (age_s > input_stamp_max_age_s_ || age_s < -input_stamp_future_tol_s_) {
    return false;
  }
  if (ownership_.cutoff_ns() > 0 && stamp_ns <= ownership_.cutoff_ns()) {
    return false;
  }
  return true;
}

void HumanoidMotionControlNode::reset_integrator_locked(const std::string& reason) {
  pending_moves_.clear();
  servo_p_targets_.clear();
  servo_j_targets_.clear();
  for (auto& [grp, task] : active_moves_) {
    if (task && !task->finished) {
      task->finished = true;
      task->status_code = humanoid_motion_interfaces::msg::Status::PREEMPTED;
      task->status_message = reason;
    }
  }
  active_moves_.clear();
  if (have_feedback_) {
    command_q_ = current_q_;
  }
  previous_velocity_.setZero();
  move_cv_.notify_all();
}

void HumanoidMotionControlNode::on_joint_state(
    const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (msg->name.size() != msg->position.size()) {
    return;
  }
  std::vector<std::string> model_names;
  std::vector<double> model_positions;
  model_names.reserve(msg->name.size());
  model_positions.reserve(msg->position.size());

  std::lock_guard<std::mutex> lk(state_mu_);
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    if (!std::isfinite(msg->position[i])) continue;
    std::string mname;
    double mval = 0.0;
    if (robot_api_.to_model(msg->name[i], msg->position[i], mname, mval)) {
      model_names.push_back(std::move(mname));
      model_positions.push_back(mval);
    } else {
      model_names.push_back(msg->name[i]);
      model_positions.push_back(msg->position[i]);
    }
  }
  if (model_names.empty()) return;

  try {
    kinematics_->update_named_joints(model_names, model_positions);
    current_q_ = kinematics_->copy_q();
    const double now = monotonic_seconds();
    if (have_feedback_ && now - last_feedback_mono_s_ > feedback_max_age_s_) {
      // The first feedback after a stall may run before the timeout tick.
      reset_integrator_locked("joint feedback interrupted");
    }
    if (!have_feedback_) {
      command_q_ = current_q_;
      previous_velocity_.setZero();
      have_feedback_ = true;
    }
    last_feedback_mono_s_ = now;
  } catch (const std::exception& exc) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Ignoring joint feedback update: %s", exc.what());
  }
}

void HumanoidMotionControlNode::on_permit(
    const std_msgs::msg::Header::SharedPtr msg) {
  std::string ack_payload;
  {
    std::lock_guard<std::mutex> lk(state_mu_);
    const double now_mono = monotonic_seconds();
    const int64_t now_ros = this->get_clock()->now().nanoseconds();
    const bool fb_fresh =
        have_feedback_ && (now_mono - last_feedback_mono_s_) <= feedback_max_age_s_;
    const auto res = ownership_.on_permit(
        msg->frame_id, stamp_to_ns(msg->stamp), now_ros, now_mono, fb_fresh);
    if (!res.accepted) {
      return;
    }
    if (res.should_reset) {
      reset_integrator_locked("ownership or permit changed");
    }
    if (res.should_send_ack) {
      ack_payload = ownership_.format_ack_json(
          now_ros, res.ack_success, res.ack_reason, true);
    }
  }
  if (!ack_payload.empty()) {
    std_msgs::msg::String ack;
    ack.data = std::move(ack_payload);
    ack_pub_->publish(ack);
  }
}

void HumanoidMotionControlNode::on_heartbeat() {
  std::string payload;
  {
    std::lock_guard<std::mutex> lk(state_mu_);
    const double now_mono = monotonic_seconds();
    const int64_t now_ros = this->get_clock()->now().nanoseconds();
    const bool fb_fresh =
        have_feedback_ && (now_mono - last_feedback_mono_s_) <= feedback_max_age_s_;
    payload = ownership_.heartbeat_ack(now_ros, now_mono, fb_fresh);
  }
  std_msgs::msg::String msg;
  msg.data = std::move(payload);
  ack_pub_->publish(msg);
}

void HumanoidMotionControlNode::on_servo_p(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg,
    const ChannelConfig& ch, bool recordable) {
  const auto& p = msg->pose.position;
  const auto& o = msg->pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) ||
      !std::isfinite(o.w)) {
    return;
  }

  std::lock_guard<std::mutex> lk(state_mu_);
  const double now_mono = monotonic_seconds();
  if (!channel_ready_locked(ch, now_mono) ||
      !stamp_acceptable_locked(msg->header.stamp)) {
    return;
  }
  if (ownership_.dagger_active() && ch.is_vr_channel() &&
      msg->header.frame_id != ownership_.wrap_owned_frame_id(ch.base_frame)) {
    return;
  }
  // Ignore lower-priority ServoP while a Move action owns this group.
  auto mit = active_moves_.find(ch.group);
  if (mit != active_moves_.end() && mit->second && !mit->second->finished &&
      mit->second->priority >= ch.priority) {
    return;
  }

  try {
    ServoPTarget tgt;
    tgt.base_frame = ch.base_frame;
    tgt.tip_frame = ch.tip_frame;
    tgt.base_id = kinematics_->frame_id(ch.base_frame);
    tgt.tip_id = kinematics_->frame_id(ch.tip_frame);
    if (recordable) tgt.pending_record = msg;
    tgt.target.translation = Eigen::Vector3d(p.x, p.y, p.z);
    tgt.target.rotation = hc::v23::quaternion_to_rotation(o.x, o.y, o.z, o.w);
    tgt.received_mono_s = now_mono;
    tgt.priority = ch.priority;
    tgt.is_vr = ch.is_vr_channel();
    servo_p_targets_[ch.group] = std::move(tgt);
  } catch (const std::exception& exc) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Rejected ServoP target on %s: %s",
                         ch.endpoint.c_str(), exc.what());
  }
}

void HumanoidMotionControlNode::on_servo_j(
    const sensor_msgs::msg::JointState::SharedPtr msg,
    const ChannelConfig& ch) {
  if (msg->name.empty() || msg->name.size() != msg->position.size()) {
    return;
  }
  std::lock_guard<std::mutex> lk(state_mu_);
  const double now_mono = monotonic_seconds();
  if (!channel_ready_locked(ch, now_mono) ||
      !stamp_acceptable_locked(msg->header.stamp)) {
    return;
  }
  auto mit = active_moves_.find(ch.group);
  if (mit != active_moves_.end() && mit->second && !mit->second->finished &&
      mit->second->priority >= ch.priority) {
    return;
  }

  ServoJTarget tgt;
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    if (!std::isfinite(msg->position[i])) return;
    std::string mname;
    double mval = 0.0;
    if (!robot_api_.to_model(msg->name[i], msg->position[i], mname, mval)) {
      return;
    }
    tgt.positions_model[mname] = mval;
  }
  tgt.received_mono_s = now_mono;
  tgt.priority = ch.priority;
  tgt.is_vr = ch.is_vr_channel();
  if (servo_j_record_pubs_.count(ch.group) &&
      (ch.is_vr_channel() || ch.endpoint == "/control/motion/" + ch.group + "/servo_j")) {
    const auto valid_optional = [&](const auto& values) {
      return values.empty() || (values.size() == msg->name.size() &&
          std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }));
    };
    if (valid_optional(msg->velocity) && valid_optional(msg->effort)) tgt.pending_record = msg;
  }
  servo_j_targets_[ch.group] = std::move(tgt);
}

void HumanoidMotionControlNode::on_tick() {
  std::lock_guard<std::mutex> lk(state_mu_);
  if (!have_feedback_) {
    return;
  }

  const auto stamp = this->get_clock()->now();
  const double now_mono = monotonic_seconds();

  // 1. Always publish FK poses for all configured channels from measured state.
  publish_fk_locked(stamp);

  // 2. Check feedback freshness.
  if (now_mono - last_feedback_mono_s_ > feedback_max_age_s_) {
    reset_integrator_locked("joint feedback expired");
    have_feedback_ = false;
    return;
  }

  const int nv_free = kinematics_->nv_free();
  Eigen::VectorXd proposed_q = command_q_;
  Eigen::VectorXd proposed_vel = Eigen::VectorXd::Zero(nv_free);
  std::vector<bool> commanded_cols(static_cast<std::size_t>(nv_free), false);
  bool any_motion_output = false;
  bool any_vr_output = false;

  // Simultaneous multi-arm CLIK task accumulator (MoveP/MoveL + ServoP).
  std::vector<hc::v23::FrameTaskSpec> frame_tasks;
  hc::v23::TargetStore target_store;
  std::vector<bool> ik_active_cols(static_cast<std::size_t>(nv_free), false);
  bool any_ik_task = false;
  std::set<std::string> groups_owned_by_move;

  // 3. Step active MoveJ / MoveP / MoveL action tasks cleanly on the control tick.
  for (auto it = active_moves_.begin(); it != active_moves_.end(); ) {
    auto task = it->second;
    if (!task || task->finished) {
      it = active_moves_.erase(it);
      continue;
    }
    if (task->cancel_requested.load()) {
      task->finished = true;
      task->status_code = humanoid_motion_interfaces::msg::Status::CANCELED;
      task->status_message = "Goal canceled";
      it = active_moves_.erase(it);
      move_cv_.notify_all();
      continue;
    }
    if (!ownership_.output_authorized(task->is_vr, now_mono)) {
      task->finished = true;
      task->status_code = humanoid_motion_interfaces::msg::Status::PREEMPTED;
      task->status_message = "Channel no longer authorized by permit";
      it = active_moves_.erase(it);
      move_cv_.notify_all();
      continue;
    }
    if (now_mono > task->deadline_mono_s) {
      task->finished = true;
      task->status_code = humanoid_motion_interfaces::msg::Status::TIMEOUT;
      task->status_message = "Move action timeout exceeded";
      it = active_moves_.erase(it);
      move_cv_.notify_all();
      continue;
    }

    groups_owned_by_move.insert(task->group);
    if (task->is_vr) {
      any_vr_output = true;
    } else {
      any_motion_output = true;
    }

    if (task->kind == "move_j" && task->joint_traj.has_value()) {
      const auto step_res = task->joint_traj->step(dt_);
      for (std::size_t k = 0; k < task->group_free_indices.size(); ++k) {
        const int col = task->group_free_indices[k];
        commanded_cols[col] = true;
        const int q_idx = kinematics_->joints()[static_cast<std::size_t>(col)].q_index;
        const double prev_val = command_q_[q_idx];
        proposed_q[q_idx] = step_res.positions[static_cast<Eigen::Index>(k)];
        proposed_vel[col] = (proposed_q[q_idx] - prev_val) / dt_;
      }
      task->progress = step_res.progress;
      if (step_res.done) {
        task->finished = true;
        task->status_code = humanoid_motion_interfaces::msg::Status::OK;
        task->status_message = "MoveJ succeeded";
        it = active_moves_.erase(it);
        move_cv_.notify_all();
        continue;
      }
    } else if ((task->kind == "move_p" || task->kind == "move_l") &&
               task->cart_traj.has_value()) {
      const auto step_res = task->cart_traj->step(dt_);
      target_store.set({task->base_frame, task->tip_frame}, step_res.pose);
      hc::v23::FrameTaskSpec fspec;
      fspec.root = task->base_frame;
      fspec.frame = task->tip_frame;
      fspec.root_id = task->base_id;
      fspec.frame_id = task->tip_id;
      fspec.position_cost = tuning_.frame_position_cost;
      fspec.orientation_cost = tuning_.frame_orientation_cost;
      fspec.gain = tuning_.frame_gain;
      frame_tasks.push_back(std::move(fspec));
      for (int col : task->group_free_indices) {
        ik_active_cols[static_cast<std::size_t>(col)] = true;
      }
      any_ik_task = true;
      task->progress = step_res.progress;
      if (step_res.done) {
        task->finished = true;
        task->status_code = humanoid_motion_interfaces::msg::Status::OK;
        task->status_message = "Cartesian move succeeded";
        it = active_moves_.erase(it);
        move_cv_.notify_all();
        continue;
      }
    }
    ++it;
  }

  // 4. Accumulate active ServoP targets across ALL free groups for simultaneous dual-arm CLIK.
  std::set<std::string> groups_with_servo_p;
  for (const auto& [gname, indices] : group_indices_) {
    if (groups_owned_by_move.count(gname) > 0 || indices.empty()) continue;
    auto spit = servo_p_targets_.find(gname);
    if (spit == servo_p_targets_.end()) continue;
    const auto& sp = spit->second;
    if ((now_mono - sp.received_mono_s) > servo_lease_s_) continue;
    if (!ownership_.output_authorized(sp.is_vr, now_mono)) continue;

    target_store.set({sp.base_frame, sp.tip_frame}, sp.target);
    hc::v23::FrameTaskSpec fspec;
    fspec.root = sp.base_frame;
    fspec.frame = sp.tip_frame;
    fspec.root_id = sp.base_id;
    fspec.frame_id = sp.tip_id;
    fspec.position_cost = tuning_.frame_position_cost;
    fspec.orientation_cost = tuning_.frame_orientation_cost;
    fspec.gain = tuning_.frame_gain;
    frame_tasks.push_back(std::move(fspec));
    for (int col : indices) {
      ik_active_cols[static_cast<std::size_t>(col)] = true;
    }
    any_ik_task = true;
    groups_with_servo_p.insert(gname);
    if (sp.is_vr) {
      any_vr_output = true;
    } else {
      any_motion_output = true;
    }
  }

  // 5. Solve ALL active Cartesian tasks simultaneously with posture regularization & accel bounds!
  if (any_ik_task) {
    try {
      const auto ik_res = hc::v23::solve_multi_task_ik(
          *kinematics_, command_q_, frame_tasks, axis_tasks_, joint_tasks_,
          target_store, dt_, tuning_.damping, velocity_limits_,
          acceleration_limits_, &previous_velocity_, &ik_active_cols);
      const Eigen::VectorXd integrated =
          kinematics_->clip_configuration(
              kinematics_->integrate_free(command_q_, ik_res.velocity, dt_));
      for (int col = 0; col < nv_free; ++col) {
        if (ik_active_cols[static_cast<std::size_t>(col)]) {
          const int q_idx = kinematics_->joints()[static_cast<std::size_t>(col)].q_index;
          commanded_cols[col] = true;
          proposed_q[q_idx] = integrated[q_idx];
          proposed_vel[col] = ik_res.velocity[col];
        }
      }
    } catch (const std::exception& exc) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Simultaneous CLIK solve failed: %s", exc.what());
      return;
    }
  }

  std::vector<const ServoJTarget*> joint_owners(static_cast<std::size_t>(nv_free), nullptr);
  std::vector<std::string> selected_servo_j_records;
  // 6. Process active ServoJ channels for groups not owned by Move or ServoP.
  for (const auto& [gname, indices] : group_indices_) {
    if (groups_owned_by_move.count(gname) > 0 ||
        groups_with_servo_p.count(gname) > 0 || indices.empty()) {
      continue;
    }
    auto sjit = servo_j_targets_.find(gname);
    if (sjit == servo_j_targets_.end()) continue;
    const auto& sj = sjit->second;
    if ((now_mono - sj.received_mono_s) > servo_lease_s_) continue;
    if (!ownership_.output_authorized(sj.is_vr, now_mono)) continue;

    bool applied_joint = false;
    for (int col : indices) {
      const auto& jname = free_joint_names_[static_cast<std::size_t>(col)];
      auto vit = sj.positions_model.find(jname);
      if (vit == sj.positions_model.end()) continue;
      applied_joint = true;
      joint_owners[col] = &sj;
      commanded_cols[col] = true;
      const int q_idx = kinematics_->joints()[static_cast<std::size_t>(col)].q_index;
      const double cur = command_q_[q_idx];
      const double max_v = velocity_limits_[col];
      const double max_a = acceleration_limits_[col];
      const double desired_v = std::clamp((vit->second - cur) / dt_, -max_v, max_v);
      const double bounded_v = std::clamp(
          desired_v, previous_velocity_[col] - max_a * dt_,
          previous_velocity_[col] + max_a * dt_);
      proposed_q[q_idx] = cur + bounded_v * dt_;
      proposed_vel[col] = bounded_v;
    }
    if (applied_joint && sj.pending_record) selected_servo_j_records.push_back(gname);
    if (sj.is_vr) {
      any_vr_output = true;
    } else {
      any_motion_output = true;
    }
  }

  if (!any_motion_output && !any_vr_output) {
    // Idle: sync integrator smoothly to measured state and do not spam actuators.
    command_q_ = current_q_;
    previous_velocity_.setZero();
    return;
  }

  proposed_q = kinematics_->clip_configuration(proposed_q);

  // 7. C++17 Bullet3 self-collision safety gate.
  if (collision_guard_) {
    std::vector<double> meas_pos(static_cast<std::size_t>(nv_free));
    std::vector<double> cand_pos(static_cast<std::size_t>(nv_free));
    for (int i = 0; i < nv_free; ++i) {
      const int q_idx = kinematics_->joints()[static_cast<std::size_t>(i)].q_index;
      meas_pos[static_cast<std::size_t>(i)] = current_q_[q_idx];
      cand_pos[static_cast<std::size_t>(i)] = proposed_q[q_idx];
    }
    const auto chk = collision_guard_->check_named(
        free_joint_names_, meas_pos, free_joint_names_, cand_pos);
    if (!chk.allowed) {
      if (now_mono - last_collision_log_s_ >= 1.0 && chk.candidate.has_value()) {
        last_collision_log_s_ = now_mono;
        RCLCPP_WARN(this->get_logger(),
                    "Self-collision guard blocked step: %s <-> %s dist=%.4fm < clearance=%.4fm",
                    chk.candidate->link_a.c_str(), chk.candidate->link_b.c_str(),
                    chk.candidate->distance, chk.candidate->clearance);
      }
      previous_velocity_.setZero();
      return;
    }
  }

  // IK and collision checks can straddle lease expiry while the callback lock
  // blocks renewals. Discard the computed tick instead of replaying it later.
  const double publish_mono = monotonic_seconds();
  if (publish_mono - last_feedback_mono_s_ > feedback_max_age_s_ ||
      (any_motion_output && !ownership_.output_authorized(false, publish_mono)) ||
      (any_vr_output && !ownership_.output_authorized(true, publish_mono))) {
    reset_integrator_locked("feedback or permit expired during control tick");
    return;
  }
  command_q_ = proposed_q;
  previous_velocity_ = proposed_vel;
  publish_command_locked(stamp, any_motion_output, any_vr_output, commanded_cols);

  // A leased request can drive many ticks. Report it once, after a successful
  // output, even if two successive requests contain identical positions.
  for (const auto& group : groups_with_servo_p) {
    auto& sp = servo_p_targets_.at(group);
    if (!sp.pending_record) continue;
    const auto& cols = group_indices_.at(group);
    if (std::any_of(cols.begin(), cols.end(), [&](int col) { return joint_owners[col] != nullptr; })) continue;
    auto record = *sp.pending_record;
    sp.pending_record.reset();
    record.header.frame_id = sp.base_frame;
    try {
      servo_p_record_pubs_.at(group)->publish(record);
    } catch (const rclcpp::exceptions::RCLError& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "ServoP recording: %s", e.what());
    }
  }
  for (const auto& group : selected_servo_j_records) {
    auto& sj = servo_j_targets_.at(group);
    const auto& input = *sj.pending_record;
    sensor_msgs::msg::JointState record;
    record.header = input.header;
    if (sj.is_vr && record.header.frame_id.rfind("hc1:", 0) == 0) {
      const auto separator = record.header.frame_id.find('#');
      record.header.frame_id = separator == std::string::npos ? "" : record.header.frame_id.substr(separator + 1);
    }
    std::set<std::string> recorded_names;
    for (std::size_t i = 0; i < input.name.size(); ++i) {
      std::string model;
      double model_position;
      if (!robot_api_.to_model(input.name[i], input.position[i], model, model_position)) continue;
      const auto col = free_name_to_col_.find(model);
      if (col == free_name_to_col_.end() || joint_owners[col->second] != &sj) continue;
      if (!recorded_names.insert(model).second) {
        record.name.clear();  // Ambiguous axis aliases are not replayable.
        break;
      }
      const bool model_input = robot_api_.loaded && !robot_api_.by_public.count(input.name[i]);
      const auto* mapping = model_input ? &robot_api_.by_model.at(model) : nullptr;
      record.name.push_back(mapping ? mapping->public_name : input.name[i]);
      record.position.push_back(mapping ? (model_position - mapping->offset) / mapping->scale : input.position[i]);
      if (input.velocity.size() == input.name.size()) {
        record.velocity.push_back(mapping ? input.velocity[i] / mapping->scale : input.velocity[i]);
      }
      if (input.effort.size() == input.name.size()) {
        record.effort.push_back(mapping ? input.effort[i] * mapping->scale : input.effort[i]);
      }
    }
    if (record.name.empty()) continue;
    sj.pending_record.reset();
    try {
      servo_j_record_pubs_.at(group)->publish(record);
    } catch (const rclcpp::exceptions::RCLError& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "ServoJ recording: %s", e.what());
    }
  }
}

void HumanoidMotionControlNode::publish_fk_locked(
    const builtin_interfaces::msg::Time& stamp) {
  if (fk_pubs_.empty()) return;
  kinematics_->forward(current_q_);
  for (const auto& [topic, entry] : fk_pubs_) {
    (void)topic;
    try {
      const auto pose = kinematics_->relative_pose_cached(entry.base_id, entry.tip_id);
      entry.pub->publish(build_pose_msg(pose, entry.base_frame, stamp));
    } catch (const std::exception&) {
      // Skip malformed FK pair.
    }
  }
}

void HumanoidMotionControlNode::publish_command_locked(
    const builtin_interfaces::msg::Time& stamp,
    bool emit_motion,
    bool emit_vr,
    const std::vector<bool>& commanded_cols) {
  if (ownership_.dagger_active()) {
    // The final HC gate accepts only the active owner's commands. Uncommanded
    // joints (including passive axes and independently driven hands) stay out.
    std::vector<int> cols;
    for (std::size_t i = 0; i < commanded_cols.size(); ++i) {
      if (commanded_cols[i]) cols.push_back(static_cast<int>(i));
    }
    if (!cols.empty()) {
      auto owned = build_joint_state_msg(command_q_, cols, stamp, robot_api_.loaded);
      owned.header.frame_id = ownership_.wrap_owned_frame_id("");
      owned_command_pub_->publish(owned);
    }
    return;
  }

  std::vector<int> all_cols(free_joint_names_.size());
  for (std::size_t i = 0; i < free_joint_names_.size(); ++i) {
    all_cols[i] = static_cast<int>(i);
  }

  if (emit_vr) {
    // UnifiedMotionTeleopBridge consumes model-domain targets on /internal/motion/vr_joint_targets.
    auto vr_msg = build_joint_state_msg(command_q_, all_cols, stamp, false);
    vr_command_pub_->publish(vr_msg);
  }

  if (emit_motion) {
    // Public robot_api mode publishes public names on /control/motion/joint_targets;
    // standalone mode publishes model names.
    auto msg = build_joint_state_msg(command_q_, all_cols, stamp, robot_api_.loaded);
    command_pub_->publish(msg);
  }
}

sensor_msgs::msg::JointState HumanoidMotionControlNode::build_joint_state_msg(
    const Eigen::VectorXd& q,
    const std::vector<int>& free_indices,
    const builtin_interfaces::msg::Time& stamp,
    bool use_public_names) const {
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = stamp;
  msg.name.reserve(free_indices.size());
  msg.position.reserve(free_indices.size());
  for (int col : free_indices) {
    const auto& j = kinematics_->joints()[static_cast<std::size_t>(col)];
    const double model_val = q[j.q_index];
    if (use_public_names && robot_api_.loaded) {
      std::string pname;
      double pval = 0.0;
      if (robot_api_.to_public(j.name, model_val, pname, pval)) {
        msg.name.push_back(std::move(pname));
        msg.position.push_back(pval);
        continue;
      }
    }
    msg.name.push_back(j.name);
    msg.position.push_back(model_val);
  }
  return msg;
}

geometry_msgs::msg::PoseStamped HumanoidMotionControlNode::build_pose_msg(
    const pinocchio::SE3& pose,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp) const {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.pose.position.x = pose.translation()[0];
  msg.pose.position.y = pose.translation()[1];
  msg.pose.position.z = pose.translation()[2];
  const Eigen::Quaterniond q(pose.rotation());
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
  return msg;
}

void HumanoidMotionControlNode::execute_move_j(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveJ>> goal_handle,
    ChannelConfig ch) {
  auto result = std::make_shared<MoveJ::Result>();
  const auto goal = goal_handle->get_goal();
  const std::string group = !ch.group.empty() ? ch.group : goal->group_name;

  std::shared_ptr<ActiveMoveTask> task;
  {
    std::unique_lock<std::mutex> lk(state_mu_);
    if (!claim_move_locked(lk, ch, group, *goal_handle)) return;
    auto git = group_indices_.find(group);
    if (git == group_indices_.end() || git->second.empty()) {
      result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
      result->status.message = "Unknown group: " + group;
      goal_handle->abort(result);
      return;
    }
    if (goal->target.name.size() != goal->target.position.size()) {
      result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
      result->status.message = "Target name/position length mismatch";
      goal_handle->abort(result);
      return;
    }

    std::unordered_map<std::string, double> target_model;
    for (std::size_t i = 0; i < goal->target.name.size(); ++i) {
      if (!std::isfinite(goal->target.position[i])) {
        result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
        result->status.message = "Non-finite joint target";
        goal_handle->abort(result);
        return;
      }
      std::string mname;
      double mval = 0.0;
      if (!robot_api_.to_model(goal->target.name[i], goal->target.position[i], mname, mval)) {
        result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
        result->status.message = "Unknown joint: " + goal->target.name[i];
        goal_handle->abort(result);
        return;
      }
      target_model[mname] = mval;
    }

    const auto& indices = git->second;
    const auto [q_lo, q_hi] = kinematics_->configuration_bounds_free();
    Eigen::VectorXd start_pos(static_cast<Eigen::Index>(indices.size()));
    Eigen::VectorXd goal_pos(static_cast<Eigen::Index>(indices.size()));
    double min_vel = default_max_vel_rad_s_;
    double min_acc = default_max_acc_rad_s2_;

    for (std::size_t k = 0; k < indices.size(); ++k) {
      const int col = indices[k];
      const auto& j = kinematics_->joints()[static_cast<std::size_t>(col)];
      const double cur = command_q_[j.q_index];
      start_pos[static_cast<Eigen::Index>(k)] = cur;
      auto tit = target_model.find(j.name);
      const double tgt = (tit != target_model.end()) ? tit->second : cur;
      if ((std::isfinite(q_lo[col]) && tgt < q_lo[col] - 1e-4) ||
          (std::isfinite(q_hi[col]) && tgt > q_hi[col] + 1e-4)) {
        result->status.code = humanoid_motion_interfaces::msg::Status::LIMIT_VIOLATION;
        result->status.message = "Target exceeds joint limit for " + j.name;
        goal_handle->abort(result);
        return;
      }
      goal_pos[static_cast<Eigen::Index>(k)] = std::clamp(tgt, q_lo[col], q_hi[col]);
      min_vel = std::min(min_vel, velocity_limits_[col]);
      min_acc = std::min(min_acc, acceleration_limits_[col]);
    }

    const double v_scale = goal->options.velocity_scale > 0.0 ? goal->options.velocity_scale : 1.0;
    const double timeout_s =
        goal->options.timeout_sec > 0.0 ? goal->options.timeout_sec : default_move_timeout_s_;

    task = std::make_shared<ActiveMoveTask>();
    task->id = goal_handle->get_goal_id();
    task->group = group;
    task->kind = "move_j";
    task->priority = ch.priority;
    task->is_vr = ch.is_vr_channel();
    task->group_free_indices = indices;
    task->joint_traj.emplace(start_pos, goal_pos, min_vel, min_acc, v_scale);
    task->deadline_mono_s = monotonic_seconds() + timeout_s;

    auto prev = active_moves_.find(group);
    if (prev != active_moves_.end() && prev->second && !prev->second->finished) {
      prev->second->finished = true;
      prev->second->status_code = humanoid_motion_interfaces::msg::Status::PREEMPTED;
      prev->second->status_message = "Preempted by new MoveJ goal";
    }
    active_moves_[group] = task;
    servo_p_targets_.erase(group);
    servo_j_targets_.erase(group);
    move_cv_.notify_all();
  }

  auto feedback = std::make_shared<MoveJ::Feedback>();
  while (rclcpp::ok()) {
    bool done = false;
    {
      std::unique_lock<std::mutex> lk(state_mu_);
      move_cv_.wait_for(lk, std::chrono::milliseconds(50), [&]() {
        return task->finished || goal_handle->is_canceling() || !rclcpp::ok();
      });
      if (goal_handle->is_canceling()) {
        task->cancel_requested.store(true);
      }
      done = task->finished;
      feedback->progress = static_cast<float>(task->progress);
      feedback->actual_joint_state = build_joint_state_msg(
          current_q_, task->group_free_indices, this->get_clock()->now(),
          robot_api_.loaded);
    }
    if (done) break;
    goal_handle->publish_feedback(feedback);
  }

  {
    std::lock_guard<std::mutex> lk(state_mu_);
    result->status.code = task->status_code;
    result->status.message = task->status_message;
    result->final_joint_state = build_joint_state_msg(
        command_q_, task->group_free_indices, this->get_clock()->now(),
        robot_api_.loaded);
  }

  if (result->status.code == humanoid_motion_interfaces::msg::Status::OK) {
    goal_handle->succeed(result);
  } else if (result->status.code == humanoid_motion_interfaces::msg::Status::CANCELED) {
    goal_handle->canceled(result);
  } else {
    goal_handle->abort(result);
  }
}

template <typename ActionT>
void HumanoidMotionControlNode::execute_cartesian_move(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle,
    ChannelConfig ch) {
  auto result = std::make_shared<typename ActionT::Result>();
  const auto goal = goal_handle->get_goal();
  const std::string group = !ch.group.empty() ? ch.group : goal->group_name;
  const std::string base_frame =
      !goal->target_pose.header.frame_id.empty()
          ? goal->target_pose.header.frame_id
          : ch.base_frame;
  const std::string tip_frame =
      !goal->tip_frame.empty() ? goal->tip_frame : ch.tip_frame;

  std::shared_ptr<ActiveMoveTask> task;
  {
    std::unique_lock<std::mutex> lk(state_mu_);
    if (!claim_move_locked(lk, ch, group, *goal_handle)) return;
    auto git = group_indices_.find(group);
    if (git == group_indices_.end() || git->second.empty()) {
      result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
      result->status.message = "Unknown group: " + group;
      goal_handle->abort(result);
      return;
    }
    try {
      const auto base_id = kinematics_->frame_id(base_frame);
      const auto tip_id = kinematics_->frame_id(tip_frame);
      const auto start_pose = kinematics_->relative_pose(base_frame, tip_frame, command_q_);
      const auto& p = goal->target_pose.pose.position;
      const auto& o = goal->target_pose.pose.orientation;
      const pinocchio::SE3 goal_pose(
          hc::v23::quaternion_to_rotation(o.x, o.y, o.z, o.w),
          Eigen::Vector3d(p.x, p.y, p.z));

      const double v_scale =
          goal->options.velocity_scale > 0.0 ? goal->options.velocity_scale : 1.0;
      const double timeout_s =
          goal->options.timeout_sec > 0.0 ? goal->options.timeout_sec : default_move_timeout_s_;

      task = std::make_shared<ActiveMoveTask>();
      task->id = goal_handle->get_goal_id();
      task->group = group;
      task->kind = ch.kind;
      task->priority = ch.priority;
      task->is_vr = ch.is_vr_channel();
      task->base_frame = base_frame;
      task->tip_frame = tip_frame;
      task->base_id = base_id;
      task->tip_id = tip_id;
      task->group_free_indices = git->second;
      task->cart_traj.emplace(
          start_pose, goal_pose, cart_max_lin_vel_, cart_max_ang_vel_, v_scale);
      task->deadline_mono_s = monotonic_seconds() + timeout_s;

      auto prev = active_moves_.find(group);
      if (prev != active_moves_.end() && prev->second && !prev->second->finished) {
        prev->second->finished = true;
        prev->second->status_code = humanoid_motion_interfaces::msg::Status::PREEMPTED;
        prev->second->status_message = "Preempted by new cartesian move goal";
      }
      active_moves_[group] = task;
      servo_p_targets_.erase(group);
      servo_j_targets_.erase(group);
      move_cv_.notify_all();
    } catch (const std::exception& exc) {
      result->status.code = humanoid_motion_interfaces::msg::Status::INVALID_REQUEST;
      result->status.message = exc.what();
      goal_handle->abort(result);
      return;
    }
  }

  auto feedback = std::make_shared<typename ActionT::Feedback>();
  while (rclcpp::ok()) {
    bool done = false;
    {
      std::unique_lock<std::mutex> lk(state_mu_);
      move_cv_.wait_for(lk, std::chrono::milliseconds(50), [&]() {
        return task->finished || goal_handle->is_canceling() || !rclcpp::ok();
      });
      if (goal_handle->is_canceling()) {
        task->cancel_requested.store(true);
      }
      done = task->finished;
      const auto stamp = this->get_clock()->now();
      feedback->progress = static_cast<float>(task->progress);
      feedback->actual_joint_state = build_joint_state_msg(
          current_q_, task->group_free_indices, stamp, robot_api_.loaded);
      feedback->actual_pose = build_pose_msg(
          kinematics_->relative_pose(task->base_frame, task->tip_frame, current_q_),
          task->base_frame, stamp);
    }
    if (done) break;
    goal_handle->publish_feedback(feedback);
  }

  {
    std::lock_guard<std::mutex> lk(state_mu_);
    const auto stamp = this->get_clock()->now();
    result->status.code = task->status_code;
    result->status.message = task->status_message;
    result->final_joint_state = build_joint_state_msg(
        command_q_, task->group_free_indices, stamp, robot_api_.loaded);
    result->final_pose = build_pose_msg(
        kinematics_->relative_pose(task->base_frame, task->tip_frame, command_q_),
        task->base_frame, stamp);
  }

  if (result->status.code == humanoid_motion_interfaces::msg::Status::OK) {
    goal_handle->succeed(result);
  } else if (result->status.code == humanoid_motion_interfaces::msg::Status::CANCELED) {
    goal_handle->canceled(result);
  } else {
    goal_handle->abort(result);
  }
}

template void HumanoidMotionControlNode::execute_cartesian_move<HumanoidMotionControlNode::MoveP>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveP>>, ChannelConfig);
template void HumanoidMotionControlNode::execute_cartesian_move<HumanoidMotionControlNode::MoveL>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveL>>, ChannelConfig);

}  // namespace hc::motion

