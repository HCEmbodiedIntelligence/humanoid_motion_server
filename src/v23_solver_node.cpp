#include "humanoid_motion_server/v23_solver_node.hpp"
#include "humanoid_motion_server/v23_feedback.hpp"
#include "humanoid_motion_server/permit_lease.hpp"
#include "humanoid_motion_server/pinocchio_ik_core.hpp"
#include "humanoid_motion_server/rt_thread_utils.hpp"

#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

using hc::v23::ControllerV23;
using hc::v23::TargetStore;
using hc::v23::TargetTransform;
using hc::v23::quaternion_to_rotation;

double monotonic_seconds() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

int64_t stamp_to_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}

std::string strip_leading_slashes(const std::string& value) {
  std::size_t pos = 0;
  while (pos < value.size() && value[pos] == '/') {
    ++pos;
  }
  return value.substr(pos);
}

std::string trim_lower(const std::string& input) {
  std::size_t start = 0;
  while (start < input.size() &&
         std::isspace(static_cast<unsigned char>(input[start]))) {
    ++start;
  }
  std::size_t end = input.size();
  while (end > start &&
         std::isspace(static_cast<unsigned char>(input[end - 1]))) {
    --end;
  }
  std::string out = input.substr(start, end - start);
  for (char& ch : out) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return out;
}

std::string generate_uuid_hex() {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  std::ostringstream oss;
  oss << std::hex << std::setfill('0') << std::setw(16) << dist(gen)
      << std::setw(16) << dist(gen);
  return oss.str();
}

std::string json_escape(const std::string& value) {
  std::string out;
  out.reserve(value.size() + 8);
  for (char c : value) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          std::ostringstream oss;
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(static_cast<unsigned char>(c));
          out += oss.str();
        } else {
          out += c;
        }
    }
  }
  return out;
}

struct ControlToken {
  std::string controller_instance_id;
  std::string session_id;
  int64_t epoch = 0;
  std::string source;
  std::string intervention_id;

  std::string key() const {
    return "hc1:" + controller_instance_id + ":" + session_id + ":" +
           std::to_string(epoch) + ":" + source + ":" + intervention_id;
  }

  bool operator==(const ControlToken& other) const {
    return controller_instance_id == other.controller_instance_id &&
           session_id == other.session_id && epoch == other.epoch &&
           source == other.source && intervention_id == other.intervention_id;
  }
  bool operator!=(const ControlToken& other) const { return !(*this == other); }

  static std::optional<ControlToken> from_key(const std::string& value) {
    std::vector<std::string> fields;
    std::size_t start = 0;
    while (true) {
      const std::size_t pos = value.find(':', start);
      if (pos == std::string::npos) {
        fields.push_back(value.substr(start));
        break;
      }
      fields.push_back(value.substr(start, pos - start));
      start = pos + 1;
    }
    if (fields.size() != 6 || fields[0] != "hc1" || fields[3].empty()) {
      return std::nullopt;
    }
    for (char c : fields[3]) {
      if (!std::isdigit(static_cast<unsigned char>(c))) {
        return std::nullopt;
      }
    }
    try {
      ControlToken tok;
      tok.controller_instance_id = fields[1];
      tok.session_id = fields[2];
      tok.epoch = std::stoll(fields[3]);
      tok.source = fields[4];
      tok.intervention_id = fields[5];
      return tok;
    } catch (...) {
      return std::nullopt;
    }
  }
};

struct StageTimingStats {
  int64_t count = 0;
  double max_wall_ms = 0.0;
  double max_cpu_ms = 0.0;
  double max_preempt_ms = 0.0;
  double last_wall_ms = 0.0;
  double last_cpu_ms = 0.0;

  void record(int64_t wall_ns, int64_t cpu_ns) {
    const double w = static_cast<double>(std::max<int64_t>(0, wall_ns)) / 1e6;
    const double c = static_cast<double>(std::max<int64_t>(0, cpu_ns)) / 1e6;
    const double p = std::max(0.0, w - c);
    ++count;
    last_wall_ms = w;
    last_cpu_ms = c;
    if (w > max_wall_ms) max_wall_ms = w;
    if (c > max_cpu_ms) max_cpu_ms = c;
    if (p > max_preempt_ms) max_preempt_ms = p;
  }

  void reset() { *this = StageTimingStats{}; }
};

builtin_interfaces::msg::Time ns_to_stamp(int64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return t;
}

bool parse_kv_bool(const std::unordered_map<std::string, std::string>& kv,
                   const std::string& key,
                   bool fallback) {
  const auto it = kv.find(key);
  if (it == kv.end()) return fallback;
  return it->second == "1" || it->second == "true";
}

std::unordered_map<std::string, std::string> parse_semicolon_kv(
    const std::string& text) {
  std::unordered_map<std::string, std::string> out;
  std::size_t start = 0;
  while (start < text.size()) {
    std::size_t end = text.find(';', start);
    if (end == std::string::npos) end = text.size();
    const std::size_t eq = text.find('=', start);
    if (eq != std::string::npos && eq < end) {
      out.emplace(text.substr(start, eq - start),
                  text.substr(eq + 1, end - eq - 1));
    }
    start = end + 1;
  }
  return out;
}

class ControllerV23Node : public rclcpp::Node {
 public:
  explicit ControllerV23Node(const std::string& config_path)
      : ControllerV23Node(std::make_unique<ControllerV23>(config_path)) {}

 private:
  explicit ControllerV23Node(std::unique_ptr<ControllerV23> controller)
      : rclcpp::Node(controller->ros_config().node_name),
        controller_(std::move(controller)) {
    const auto& ros_cfg = controller_->ros_config();
    if (ros_cfg.rate <= 0.0) {
      throw std::invalid_argument("ros_interface.rate must be positive");
    }

    auto latest_reliable_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    auto feedback_reliable_qos =
        rclcpp::QoS(rclcpp::KeepLast(4)).reliable();
    auto source_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        ros_cfg.pub_joint_target, latest_reliable_qos);
    if (!ros_cfg.pub_solver_state.empty()) {
      solver_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
          ros_cfg.pub_solver_state, latest_reliable_qos);
    }
    reset_ack_pub_ = this->create_publisher<std_msgs::msg::Header>(
        ros_cfg.pub_reset_ack, feedback_reliable_qos);

    for (const auto& name : controller_->free_joint_names()) {
      free_joint_set_.insert(name);
    }
    for (const auto& task : controller_->pose_tasks()) {
      ee_pose_order_.emplace_back(task.root, task.frame);
    }

    const auto& peer = controller_->peer_teleop_config();
    std::unordered_set<std::string> arm_name_set(peer.arm_joint_names.begin(),
                                                 peer.arm_joint_names.end());
    for (int i = 0; i < static_cast<int>(controller_->free_joint_names().size());
         ++i) {
      if (arm_name_set.count(controller_->free_joint_names()[i]) > 0) {
        clutch_columns_.push_back(i);
        clutch_q_indices_.push_back(controller_->interface().q_indices()[i]);
      }
    }

    if (!ros_cfg.sub_reset.empty()) {
      reset_sub_ = this->create_subscription<std_msgs::msg::Bool>(
          ros_cfg.sub_reset, feedback_reliable_qos,
          [this](const std_msgs::msg::Bool::SharedPtr msg) {
            on_reset(*msg);
          });
    }
    if (!ros_cfg.sub_tf_target.empty()) {
      tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
          ros_cfg.sub_tf_target, rclcpp::QoS(rclcpp::KeepLast(10)),
          [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
            on_tf_target(*msg);
          });
    }
    if (!ros_cfg.sub_ee_target.empty()) {
      ee_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
          ros_cfg.sub_ee_target, latest_reliable_qos,
          [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
            on_ee_target(*msg, false);
          });
    }

    control_source_sub_ = this->create_subscription<std_msgs::msg::String>(
        ros_cfg.sub_control_source, source_qos,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          on_control_source(*msg);
        });

    clutch_sub_ = this->create_subscription<std_msgs::msg::Header>(
        "/control/solver/clutch", feedback_reliable_qos,
        [this](const std_msgs::msg::Header::SharedPtr msg) {
          on_clutch(*msg);
        });

    if (peer.legacy_intervention) {
      intervention_enabled_ = true;
      intervention_instance_ = generate_uuid_hex();
      gripper_limits_ = peer.gripper_limits;

      ack_pub_ = this->create_publisher<std_msgs::msg::String>(
          "/status/control/ack", rclcpp::QoS(rclcpp::KeepLast(10)));
      record_ee_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
          "/internal/recording/control/solver/ee_targets",
          rclcpp::QoS(rclcpp::KeepLast(10)));
      record_joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
          "/internal/recording/control/solver/joint_targets",
          rclcpp::QoS(rclcpp::KeepLast(10)));
      owned_output_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
          "/internal/control/joint_targets", rclcpp::QoS(rclcpp::KeepLast(10)));

      permit_sub_ = this->create_subscription<std_msgs::msg::Header>(
          "/control/motion/permit", rclcpp::QoS(rclcpp::KeepLast(1)),
          [this](const std_msgs::msg::Header::SharedPtr msg) {
            on_permit(*msg);
          });
      owned_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
          "/internal/vr/owned_poses", rclcpp::QoS(rclcpp::KeepLast(1)),
          [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
            on_owned_pose(*msg);
          });
      owned_home_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
          "/internal/vr/owned_home", rclcpp::QoS(rclcpp::KeepLast(1)),
          [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            on_owned_home(*msg);
          });
      owned_aux_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
          "/internal/vr/aux_joint_targets", rclcpp::QoS(rclcpp::KeepLast(1)),
          [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            on_owned_aux(*msg);
          });
      heartbeat_timer_ = this->create_wall_timer(
          std::chrono::milliseconds(50), [this]() { publish_heartbeat(); });
    }

    init_cpp_full_body_pipeline(peer, latest_reliable_qos, feedback_reliable_qos);

    const char* mode = std::getenv("HC_V23_JOINT_FEEDBACK_QOS");
    feedback_best_effort_ = hc::v23::best_effort_feedback(
        cpp_full_body_enabled_, mode ? trim_lower(mode) : "");
    auto joint_qos = latest_reliable_qos;
    if (feedback_best_effort_) joint_qos.best_effort();
    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        ros_cfg.sub_joint_state, joint_qos,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          on_joint_state(*msg);
        });
    RCLCPP_INFO(get_logger(), "V23 joint feedback qos=%s depth=1",
                feedback_best_effort_ ? "best_effort" : "reliable");

    rt_metrics_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/status/solver/rt_metrics", source_qos);
    rt_metrics_reset_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/control/solver/reset_rt_metrics", feedback_reliable_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data) {
            tick_timing_.reset();
            feedback_timing_.reset();
            feedback_window_ = {};
            feedback_report_ticks_ = 0;
            max_vr_pub_gap_ms_ = 0.0;
            vr_gap_over_50ms_ = 0;
            last_vr_pub_mono_ns_ = 0;
          }
        });
    rt_metrics_timer_ = this->create_wall_timer(
        std::chrono::seconds(1), [this]() { publish_rt_metrics(); });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / ros_cfg.rate));
    tick_timer_ = this->create_wall_timer(period, [this]() { on_tick(); });

    RCLCPP_INFO(this->get_logger(),
                "reconstructed controller_v2_3 started: %zu free "
                "joints, %d tasks, rate=%.1f Hz, backend=cpp17, intervention=%s, "
                "cpp_full_body=%s (%zu joints)",
                controller_->free_joint_names().size(),
                controller_->total_task_count(), ros_cfg.rate,
                intervention_enabled_ ? "enabled" : "disabled",
                cpp_full_body_enabled_ ? "enabled" : "disabled",
                peer.full_action_joints.size());
  }

  bool intervention_active() const {
    return intervention_enabled_ && iv_active_;
  }

  bool stamp_fresh(int64_t stamp_ns) {
    if (stamp_ns <= 0) return false;
    const double age_s =
        static_cast<double>(this->get_clock()->now().nanoseconds() - stamp_ns) *
        1e-9;
    return age_s >= -0.05 && age_s <= 0.25;
  }

  bool intervention_authorized() const {
    if (!intervention_active() || !iv_ready_ || !iv_error_.empty() ||
        iv_phase_ != "grant" || !iv_token_.has_value() ||
        iv_token_->source != "vr") {
      return false;
    }
    const double now = monotonic_seconds();
    return hc::motion::output_permit_fresh(now, iv_permit_time_) &&
           (now - iv_feedback_time_ <= 0.25) &&
           (now - iv_target_time_ <= 0.2);
  }

  bool validate_joint_message_fields(
      const sensor_msgs::msg::JointState& msg) const {
    if (msg.name.size() != msg.position.size()) return false;
    std::unordered_set<std::string> seen;
    seen.reserve(msg.name.size());
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      if (!std::isfinite(msg.position[i])) return false;
      if (!seen.insert(msg.name[i]).second) return false;
    }
    for (const auto& req : free_joint_set_) {
      if (seen.count(req) == 0) return false;
    }
    return true;
  }

  void reset_references() {
    clutch_held_ = false;
    clutch_reset_pending_ = false;
    reset_pending_ = true;
    reset_cutoff_ns_ = this->get_clock()->now().nanoseconds();
    clutch_event_ns_ = std::max(clutch_event_ns_, reset_cutoff_ns_);
    source_target_pending_ = true;
    controller_->targets().clear();
    full_feedback_.reset();
    clear_full_body_holds();
  }

  void on_control_source(const std_msgs::msg::String& msg) {
    const std::string source = trim_lower(msg.data);
    if ((source != "vr" && source != "motion" && source != "exoskeleton") ||
        source == control_source_) {
      return;
    }
    control_source_ = source;
    clutch_held_ = false;
    clutch_reset_pending_ = false;
    if (intervention_active()) {
      return;
    }
    reset_references();
  }

  void on_clutch(const std_msgs::msg::Header& msg) {
    if (control_source_ != "vr" || intervention_active()) {
      return;
    }
    const int64_t stamp_ns = stamp_to_ns(msg.stamp);
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    if ((msg.frame_id != "hold" && msg.frame_id != "resume" &&
         msg.frame_id != "clear") ||
        (now_ns - stamp_ns < -50000000LL) ||
        (now_ns - stamp_ns > 250000000LL)) {
      return;
    }
    if (stamp_ns <= clutch_event_ns_) {
      return;
    }
    clutch_event_ns_ = stamp_ns;
    if (msg.frame_id == "clear") {
      clutch_held_ = false;
      clutch_reset_pending_ = false;
    } else if (msg.frame_id == "hold") {
      clutch_held_ = true;
      clutch_reset_pending_ = false;
      for (int col : clutch_columns_) {
        controller_->previous_velocity()[col] = 0.0;
      }
    } else {
      clutch_held_ = true;
      clutch_reset_pending_ = true;
      clutch_feedback_cutoff_ns_ = now_ns;
      source_target_pending_ = true;
      source_target_cutoff_ns_ = now_ns;
    }
    RCLCPP_INFO(this->get_logger(), "arm clutch %s: event_ns=%ld, held=%s",
                msg.frame_id.c_str(), static_cast<long>(stamp_ns),
                clutch_held_ ? "true" : "false");
  }

  void on_joint_state(const sensor_msgs::msg::JointState& msg) {
    const int64_t t0_wall = hc::rt::monotonic_time_ns();
    const int64_t t0_cpu = hc::rt::thread_cpu_time_ns();
    struct TimingGuard {
      StageTimingStats& stats;
      int64_t w0;
      int64_t c0;
      ~TimingGuard() {
        stats.record(hc::rt::monotonic_time_ns() - w0,
                     hc::rt::thread_cpu_time_ns() - c0);
      }
    } guard{feedback_timing_, t0_wall, t0_cpu};

    ++feedback_received_total_;
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    const int64_t stamp_ns = stamp_to_ns(msg.header.stamp);
    feedback_window_.observe(t0_wall, now_ns - stamp_ns);
    last_feedback_receive_ns_ = now_ns;
    last_feedback_source_ns_ = stamp_ns;

    const bool resetting = reset_pending_ && !intervention_active();
    std::string reason;
    if (msg.name.size() != msg.position.size()) {
      reason = "length_mismatch";
    } else {
      std::unordered_set<std::string> seen;
      seen.reserve(msg.name.size());
      bool duplicate = false;
      bool nonfinite = false;
      for (std::size_t i = 0; i < msg.name.size(); ++i) {
        if (!seen.insert(msg.name[i]).second) duplicate = true;
        if (!std::isfinite(msg.position[i])) nonfinite = true;
      }
      if (duplicate) {
        reason = "duplicate_names";
      } else {
        if (!hc::v23::feedback_axes_valid(seen, free_joint_set_, full_action_joint_set_,
                                          feedback_best_effort_)) {
          reason = "incomplete_joints";
        } else if (nonfinite) {
          reason = "nonfinite_position";
        } else if ((now_ns - stamp_ns < -50000000LL) ||
                   (now_ns - stamp_ns > 250000000LL)) {
          reason = "stale_or_future_feedback";
        } else if (resetting && stamp_ns <= reset_cutoff_ns_) {
          reason = "before_reset_cutoff";
        } else if (cpp_full_body_enabled_ &&
                   full_feedback_.out_of_order(stamp_ns, now_ns, feedback_best_effort_)) {
          reason = "out_of_order_source";
        } else if (clutch_reset_pending_ &&
                   stamp_ns <= clutch_feedback_cutoff_ns_) {
          reason = "before_clutch_cutoff";
        }
      }
    }

    if (!reason.empty()) {
      ++feedback_window_.rejected;
      ++feedback_rejections_[reason];
      const double now = monotonic_seconds();
      if (now - last_feedback_rejection_log_ >= 2.0) {
        last_feedback_rejection_log_ = now;
        RCLCPP_WARN(
            this->get_logger(),
            "joint feedback rejected before state update: reason=%s, "
            "source_ns=%ld, receive_ns=%ld, age_ms=%.3f, reset_pending=%s, "
            "reset_cutoff_ns=%ld",
            reason.c_str(), static_cast<long>(stamp_ns),
            static_cast<long>(now_ns),
            static_cast<double>(now_ns - stamp_ns) / 1e6,
            reset_pending_ ? "true" : "false",
            static_cast<long>(reset_cutoff_ns_));
      }
      return;
    }

    try {
      controller_->update_joint_state(msg.name, msg.position);
      if (cpp_full_body_enabled_) {
        full_feedback_.update(msg.name, msg.position, full_action_joint_set_, stamp_ns,
                              monotonic_seconds());
      }
      if (resetting) {
        controller_->reset_to_feedback();
        reset_pending_ = false;
        if (source_target_pending_) {
          source_target_cutoff_ns_ = now_ns;
        }
        std_msgs::msg::Header ack;
        ack.stamp = this->get_clock()->now();
        reset_ack_pub_->publish(ack);
        RCLCPP_WARN(this->get_logger(),
                    "retarget integrator reset to fresh joint feedback");
      }
      if (clutch_reset_pending_ && !resetting) {
        for (std::size_t i = 0; i < clutch_columns_.size(); ++i) {
          controller_->command_q()[clutch_q_indices_[i]] =
              controller_->q()[clutch_q_indices_[i]];
          controller_->previous_velocity()[clutch_columns_[i]] = 0.0;
        }
        clutch_reset_pending_ = false;
        clutch_held_ = false;
        source_target_cutoff_ns_ = now_ns;
        std_msgs::msg::Header ack;
        ack.stamp = this->get_clock()->now();
        ack.frame_id = "clutch";
        reset_ack_pub_->publish(ack);
        RCLCPP_INFO(this->get_logger(),
                    "arm clutch integrators reset to fresh feedback; waiting "
                    "for new targets");
      }
      if (intervention_enabled_) {
        on_intervention_feedback(msg);
      }
    } catch (const std::exception& exc) {
      RCLCPP_WARN(this->get_logger(), "ignoring invalid joint feedback: %s",
                  exc.what());
    }
  }

  void on_reset(const std_msgs::msg::Bool& msg) {
    if (intervention_active()) {
      return;
    }
    if (msg.data) {
      reset_references();
    }
  }

  void on_tf_target(const tf2_msgs::msg::TFMessage& msg) {
    if (intervention_active()) return;
    if (control_source_ != "vr" || reset_pending_) return;
    if (source_target_pending_) {
      if (msg.transforms.empty()) return;
      for (const auto& tf : msg.transforms) {
        if (stamp_to_ns(tf.header.stamp) <= source_target_cutoff_ns_) {
          return;
        }
      }
    }
    std::map<TargetStore::Key, TargetTransform> targets;
    try {
      for (const auto& tf : msg.transforms) {
        const std::string parent = strip_leading_slashes(tf.header.frame_id);
        const std::string child = strip_leading_slashes(tf.child_frame_id);
        const auto& tr = tf.transform.translation;
        const auto& rot = tf.transform.rotation;
        TargetTransform tt;
        tt.translation = Eigen::Vector3d(tr.x, tr.y, tr.z);
        tt.rotation = quaternion_to_rotation(rot.x, rot.y, rot.z, rot.w);
        targets[{parent, child}] = tt;
      }
    } catch (const std::exception& exc) {
      RCLCPP_WARN(this->get_logger(), "ignoring invalid TF target: %s",
                  exc.what());
      return;
    }
    controller_->update_tf_targets(targets);
    bool all_present = true;
    for (const auto& task : controller_->pose_tasks()) {
      if (!controller_->targets().relative_target(task.root, task.frame)) {
        all_present = false;
        break;
      }
    }
    if (all_present) {
      source_target_pending_ = false;
    }
  }

  bool on_ee_target(const geometry_msgs::msg::PoseArray& msg, bool owned) {
    if (intervention_active() && !owned) return false;
    if (!owned) {
      if (control_source_ != "vr" || reset_pending_) return false;
      const int64_t stamp_ns = stamp_to_ns(msg.header.stamp);
      if (source_target_pending_ && stamp_ns <= source_target_cutoff_ns_) {
        return false;
      }
    }
    if (msg.poses.size() != ee_pose_order_.size()) {
      RCLCPP_WARN(this->get_logger(), "ignoring %zu EE targets; expected %zu",
                  msg.poses.size(), ee_pose_order_.size());
      return false;
    }
    std::map<TargetStore::Key, TargetTransform> targets;
    try {
      for (std::size_t i = 0; i < ee_pose_order_.size(); ++i) {
        const auto& pose = msg.poses[i];
        TargetTransform tt;
        tt.translation = Eigen::Vector3d(pose.position.x, pose.position.y,
                                         pose.position.z);
        tt.rotation = quaternion_to_rotation(
            pose.orientation.x, pose.orientation.y, pose.orientation.z,
            pose.orientation.w);
        targets[ee_pose_order_[i]] = tt;
      }
    } catch (const std::exception& exc) {
      RCLCPP_WARN(this->get_logger(), "ignoring invalid EE target: %s",
                  exc.what());
      return false;
    }
    controller_->update_tf_targets(targets);
    source_target_pending_ = false;
    if (!owned) {
      last_ee_target_mono_ = monotonic_seconds();
    }
    return true;
  }

  // ---- V23Intervention methods ----
  void on_permit(const std_msgs::msg::Header& msg) {
    if (msg.frame_id.rfind("hc1:", 0) != 0) return;
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (true) {
      const std::size_t pos = msg.frame_id.find('#', start);
      if (pos == std::string::npos) {
        parts.push_back(msg.frame_id.substr(start));
        break;
      }
      parts.push_back(msg.frame_id.substr(start, pos - start));
      start = pos + 1;
    }
    if (parts.size() != 4) return;
    const auto token_opt = ControlToken::from_key(parts[0]);
    if (!token_opt.has_value()) return;
    const std::string& phase = parts[1];
    const std::string& instance = parts[2];
    const int64_t stamp = stamp_to_ns(msg.stamp);

    if (instance != intervention_instance_ ||
        (phase != "revoke" && phase != "grant" && phase != "off") ||
        stamp <= iv_permit_stamp_ || !stamp_fresh(stamp)) {
      return;
    }
    if (phase == "grant" &&
        (!iv_token_.has_value() || *token_opt != *iv_token_ ||
         (iv_phase_ != "revoke" && iv_phase_ != "grant") || !iv_ready_)) {
      return;
    }
    const bool changed =
        (!iv_token_.has_value() || *token_opt != *iv_token_ ||
         phase != iv_phase_);
    const double received = monotonic_seconds();
    // A renewal may overtake the heartbeat timer after a scheduling stall.
    // Never let such a renewal revive a target from the expired grant.
    if (!changed && phase == "grant" &&
        !hc::motion::output_permit_fresh(received, iv_permit_time_)) {
      publish_heartbeat();
      return;
    }
    const int64_t delay_ns = this->get_clock()->now().nanoseconds() - stamp;
    iv_permit_stamp_ = stamp;
    iv_permit_time_ = received - std::max<int64_t>(0, delay_ns) / 1e9;
    if (changed) {
      iv_token_ = *token_opt;
      iv_phase_ = phase;
      iv_active_ = (phase != "off");
      if (phase == "grant") {
        control_source_ = iv_token_->source;
        source_target_pending_ = false;
      }
      iv_cutoff_ = stamp;
      iv_ready_ = false;
      iv_error_.clear();
      iv_target_stamp_ = 0;
      iv_target_time_ = -std::numeric_limits<double>::infinity();
      iv_homing_ = false;
      iv_home_command_.reset();
      iv_auxiliary_.reset();
      if (phase == "off") {
        control_source_.clear();
        std_msgs::msg::String vr_msg;
        vr_msg.data = "vr";
        on_control_source(vr_msg);
      }
      reset_pending_ = true;
    }
    publish_heartbeat();
  }

  void on_intervention_feedback(const sensor_msgs::msg::JointState& msg) {
    const int64_t stamp = stamp_to_ns(msg.header.stamp);
    if (!stamp_fresh(stamp) || !validate_joint_message_fields(msg)) {
      return;
    }
    iv_feedback_time_ = monotonic_seconds();
    if (iv_token_.has_value() && !iv_ready_ && stamp > iv_cutoff_) {
      try {
        controller_->reset_to_feedback();
        reset_pending_ = false;
        iv_ready_ = true;
      } catch (const std::exception& exc) {
        iv_error_ = exc.what();
      }
      publish_heartbeat();
    }
  }

  void on_owned_home(const sensor_msgs::msg::JointState& msg) {
    const std::size_t sep = msg.header.frame_id.find('#');
    if (sep == std::string::npos) return;
    const std::string key = msg.header.frame_id.substr(0, sep);
    const std::string frame = msg.header.frame_id.substr(sep + 1);
    const int64_t stamp = stamp_to_ns(msg.header.stamp);
    if (!iv_active_ || !iv_ready_ || iv_phase_ != "grant" ||
        !iv_token_.has_value() || iv_token_->source != "vr" ||
        key != iv_token_->key() || frame != "home" ||
        stamp <= std::max(iv_cutoff_, iv_target_stamp_) ||
        !stamp_fresh(stamp) || !hc::motion::output_permit_fresh(monotonic_seconds(), iv_permit_time_) ||
        !validate_joint_message_fields(msg)) {
      return;
    }
    if (!iv_homing_) {
      controller_->reset_to_feedback();
    }
    iv_homing_ = true;
    iv_home_command_ = msg;
    iv_auxiliary_.reset();
    iv_target_stamp_ = stamp;
    iv_target_time_ = monotonic_seconds();
  }

  void on_owned_aux(const sensor_msgs::msg::JointState& msg) {
    const std::size_t sep = msg.header.frame_id.find('#');
    if (sep == std::string::npos) return;
    const std::string key = msg.header.frame_id.substr(0, sep);
    const std::string frame = msg.header.frame_id.substr(sep + 1);
    const int64_t stamp = stamp_to_ns(msg.header.stamp);
    const int64_t prev_stamp =
        iv_auxiliary_.has_value() ? stamp_to_ns(iv_auxiliary_->header.stamp)
                                  : iv_cutoff_;
    if (!iv_active_ || !iv_ready_ || iv_phase_ != "grant" ||
        !iv_token_.has_value() || iv_token_->source != "vr" ||
        key != iv_token_->key() || !frame.empty() || iv_homing_ ||
        stamp <= std::max(iv_cutoff_, prev_stamp) || !stamp_fresh(stamp) ||
        !hc::motion::output_permit_fresh(monotonic_seconds(), iv_permit_time_) || msg.name.empty() ||
        msg.name.size() != msg.position.size()) {
      return;
    }
    std::unordered_set<std::string> seen;
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      if (!seen.insert(msg.name[i]).second) return;
      auto it = gripper_limits_.find(msg.name[i]);
      if (it == gripper_limits_.end()) return;
      const double v = msg.position[i];
      if (!std::isfinite(v) || v < 0.0 || v > it->second) return;
    }
    iv_auxiliary_ = msg;
  }

  void on_owned_pose(const geometry_msgs::msg::PoseArray& msg) {
    const std::size_t sep = msg.header.frame_id.find('#');
    if (sep == std::string::npos) return;
    const std::string key = msg.header.frame_id.substr(0, sep);
    const std::string frame = msg.header.frame_id.substr(sep + 1);
    const int64_t stamp = stamp_to_ns(msg.header.stamp);
    if (!iv_active_ || !iv_ready_ || iv_phase_ != "grant" ||
        !iv_token_.has_value() || iv_token_->source != "vr" ||
        key != iv_token_->key() || frame != "generic_task_bases" ||
        stamp <= std::max(iv_cutoff_, iv_target_stamp_) ||
        !stamp_fresh(stamp) || !hc::motion::output_permit_fresh(monotonic_seconds(), iv_permit_time_)) {
      return;
    }
    if (on_ee_target(msg, true)) {
      if (iv_homing_) {
        controller_->reset_to_feedback();
      }
      iv_homing_ = false;
      iv_home_command_.reset();
      iv_target_stamp_ = stamp;
      iv_target_time_ = monotonic_seconds();
      if (record_ee_pub_->get_subscription_count() > 0) {
        geometry_msgs::msg::PoseArray rec;
        rec.header.stamp = msg.header.stamp;
        rec.header.frame_id = frame;
        rec.poses = msg.poses;
        record_ee_pub_->publish(rec);
      }
    }
  }

  bool publish_owned(const sensor_msgs::msg::JointState& msg) {
    sensor_msgs::msg::JointState target;
    target.header.stamp = msg.header.stamp;
    target.header.frame_id = iv_token_->key() + "#";
    target.name = msg.name;
    target.position = msg.position;
    if (iv_auxiliary_.has_value()) {
      const int64_t aux_stamp = stamp_to_ns(iv_auxiliary_->header.stamp);
      if (stamp_fresh(aux_stamp)) {
        target.name.insert(target.name.end(), iv_auxiliary_->name.begin(),
                           iv_auxiliary_->name.end());
        target.position.insert(target.position.end(),
                               iv_auxiliary_->position.begin(),
                               iv_auxiliary_->position.end());
      }
    }
    if (!intervention_authorized()) return false;  // IK may span the lease boundary.
    owned_output_pub_->publish(target);
    return true;
  }

  void publish_heartbeat() {
    if (!intervention_enabled_) return;
    if (iv_active_ && iv_phase_ == "grant" &&
        !hc::motion::output_permit_fresh(monotonic_seconds(), iv_permit_time_)) {
      iv_error_ = "v23 control permit expired";
      iv_target_time_ = -std::numeric_limits<double>::infinity();
      iv_home_command_.reset();
      iv_auxiliary_.reset();
    }
    std::ostringstream oss;
    oss << "{\"participant\":\"solver\",\"instance\":\""
        << json_escape(intervention_instance_) << "\",\"stamp_ns\":"
        << this->get_clock()->now().nanoseconds() << ",\"token\":\""
        << json_escape((iv_token_.has_value() && iv_ready_) ? iv_token_->key()
                                                            : std::string())
        << "\",\"phase\":\"" << json_escape(iv_phase_)
        << "\",\"success\":" << (iv_error_.empty() ? "true" : "false")
        << ",\"reason\":\"" << json_escape(iv_error_) << "\"}";
    std_msgs::msg::String msg;
    msg.data = oss.str();
    ack_pub_->publish(msg);
  }

  void init_cpp_full_body_pipeline(
      const hc::v23::PeerTeleopConfig& peer,
      const rclcpp::QoS& latest_reliable_qos,
      const rclcpp::QoS& feedback_reliable_qos) {
    bool enabled = peer.cpp_full_body_output;
    if (const char* env_flag = std::getenv("HC_CPP_FULL_BODY_OUTPUT")) {
      const std::string flag = trim_lower(env_flag);
      if (flag == "1" || flag == "true" || flag == "on") enabled = true;
      if (flag == "0" || flag == "false" || flag == "off") enabled = false;
    }
    if (!enabled || peer.full_action_joints.empty() || peer.include_sim_joints) {
      cpp_full_body_enabled_ = false;
      return;
    }
    cpp_full_body_enabled_ = true;
    teleop_enabled_ = peer.enabled_on_start;
    if (const char* start_dis = std::getenv("HC_CONTROL_START_DISABLED")) {
      if (std::string(start_dis) == "1") {
        teleop_enabled_ = false;
      }
    }
    for (const auto& name : peer.full_action_joints) {
      full_action_joint_set_.insert(name);
    }
    for (const auto& name : peer.arm_joint_names) {
      arm_joint_set_.insert(name);
    }
    full_feedback_.joints.reserve(peer.full_action_joints.size() + 8);

    auto state_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto cmd_pub_qos = rclcpp::QoS(rclcpp::KeepLast(4)).reliable();

    vr_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        peer.vr_command_topic, cmd_pub_qos);
    for (const auto& [side, topic] : peer.hand_output_topics) {
      vr_hand_pubs_[side] = this->create_publisher<sensor_msgs::msg::JointState>(
          topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    }

    hardware_ready_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        peer.hardware_ready_topic, state_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          const bool ready = msg->data;
          if (!ready || !hardware_ready_) {
            clear_full_body_holds();
          }
          hardware_ready_ = ready;
        });
    emergency_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        peer.safety_stop_topic, feedback_reliable_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data) {
            teleop_enabled_ = false;
            stop_active_ = true;
            last_direct_stop_ns_ = this->get_clock()->now().nanoseconds();
            clear_full_body_holds();
            clear_hand_targets();
          }
        });
    teleop_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        peer.teleop_enable_topic, feedback_reliable_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (intervention_active()) return;
          if (msg->data) {
            teleop_enabled_ = true;
            stop_active_ = false;
          } else {
            teleop_enabled_ = false;
            clear_full_body_holds();
          }
        });
    low_rate_state_sub_ =
        this->create_subscription<sensor_msgs::msg::JointState>(
            peer.vr_low_rate_state_topic, state_qos,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
              on_low_rate_state(*msg);
            });
    low_rate_hands_sub_ =
        this->create_subscription<sensor_msgs::msg::JointState>(
            peer.vr_low_rate_hands_topic, latest_reliable_qos,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
              on_low_rate_hands(*msg);
            });
  }

  void clear_full_body_holds() {
    latched_arm_right_.clear();
    latched_arm_left_.clear();
    release_latched_aux_holds_.clear();
    last_published_full_body_.clear();
    last_vr_pub_mono_ns_ = 0;
  }

  void clear_hand_targets() {
    hand_targets_.clear();
  }

  void on_low_rate_state(const sensor_msgs::msg::JointState& msg) {
    const int64_t stamp_ns = stamp_to_ns(msg.header.stamp);
    const auto kv = parse_semicolon_kv(msg.header.frame_id);
    const bool next_enabled = parse_kv_bool(kv, "enabled", teleop_enabled_);
    const bool next_stop = parse_kv_bool(kv, "stop", stop_active_);
    if (next_stop) {
      stop_active_ = true;
      teleop_enabled_ = false;
    } else if (stamp_ns == 0 || stamp_ns >= last_direct_stop_ns_) {
      stop_active_ = false;
      teleop_enabled_ = next_enabled;
    }
    py_homing_ = parse_kv_bool(kv, "homing", false);
    py_manual_right_ = parse_kv_bool(kv, "right", false);
    py_manual_left_ = parse_kv_bool(kv, "left", false);
    py_body_active_ = parse_kv_bool(kv, "body", false);
    py_collision_blocked_ = parse_kv_bool(kv, "collision", false);
    py_rearm_blocked_ = parse_kv_bool(kv, "rearm_blocked", false);
    py_source_feedback_pending_ = parse_kv_bool(kv, "src_pending", false);
    if (parse_kv_bool(kv, "clear_hands", false)) {
      clear_hand_targets();
    }
    if (!teleop_enabled_ || stop_active_ || py_source_feedback_pending_) {
      clear_full_body_holds();
    }

    py_aux_targets_.clear();
    if (msg.name.size() == msg.position.size()) {
      for (std::size_t i = 0; i < msg.name.size(); ++i) {
        if (std::isfinite(msg.position[i])) {
          py_aux_targets_[msg.name[i]] = msg.position[i];
        }
      }
    }
    py_state_mono_ = monotonic_seconds();
  }

  void on_low_rate_hands(const sensor_msgs::msg::JointState& msg) {
    if (msg.name.size() != msg.position.size() || msg.name.empty()) {
      return;
    }
    // frame_id format: "<side>#<proof>" (e.g. "right#" or "left#hc1:...")
    const std::size_t sep = msg.header.frame_id.find('#');
    const std::string side =
        (sep == std::string::npos) ? msg.header.frame_id
                                   : msg.header.frame_id.substr(0, sep);
    const std::string proof =
        (sep == std::string::npos) ? std::string()
                                   : msg.header.frame_id.substr(sep + 1);
    if (side != "right" && side != "left") {
      return;
    }
    for (double v : msg.position) {
      if (!std::isfinite(v)) return;
    }
    HandTargetState state;
    state.names = msg.name;
    state.positions = msg.position;
    state.proof = proof;
    state.updated_mono = monotonic_seconds();
    hand_targets_[side] = std::move(state);
  }

  const std::unordered_map<std::string, double>& latched_arm_hold(
      const std::string& side, const std::vector<std::string>& joint_names) {
    auto& slot = (side == "right") ? latched_arm_right_ : latched_arm_left_;
    bool ready = (slot.size() == joint_names.size());
    if (ready) {
      for (const auto& jn : joint_names) {
        if (slot.find(jn) == slot.end()) {
          ready = false;
          break;
        }
      }
    }
    if (!ready) {
      slot.clear();
      for (const auto& jn : joint_names) {
        const auto it = full_feedback_.joints.find(jn);
        if (it != full_feedback_.joints.end()) {
          slot.emplace(jn, it->second);
        }
      }
    }
    return slot;
  }

  // Smoothly converge from the previous published action command to the latched
  // measured hold pose on clutch release so /action/joint_states has no >0.15 rad
  // single-step discontinuity while still monotonically decelerating straight to OBS.
  std::unordered_map<std::string, double> ramped_arm_hold(
      const std::string& side, const std::vector<std::string>& joint_names) {
    static constexpr double kMaxHoldTransitionStepRad = 0.08;
    const auto& target = latched_arm_hold(side, joint_names);
    std::unordered_map<std::string, double> out;
    out.reserve(target.size());
    for (const auto& [jn, target_val] : target) {
      const auto prev_it = last_published_full_body_.find(jn);
      if (prev_it == last_published_full_body_.end() ||
          !std::isfinite(prev_it->second)) {
        out.emplace(jn, target_val);
        continue;
      }
      const double diff = target_val - prev_it->second;
      if (std::abs(diff) <= kMaxHoldTransitionStepRad) {
        out.emplace(jn, target_val);
      } else {
        out.emplace(
            jn, prev_it->second +
                    std::clamp(diff, -kMaxHoldTransitionStepRad,
                               kMaxHoldTransitionStepRad));
      }
    }
    return out;
  }

  int64_t next_monotonic_ros_stamp_ns() {
    int64_t now_ns = this->get_clock()->now().nanoseconds();
    if (now_ns <= last_vr_pub_stamp_ns_) {
      now_ns = last_vr_pub_stamp_ns_ + 1000LL;
    }
    last_vr_pub_stamp_ns_ = now_ns;
    return now_ns;
  }

  void publish_full_body_vr_command(
      const std::unordered_map<std::string, double>& commanded,
      const std::string& frame_id) {
    const auto& peer = controller_->peer_teleop_config();
    sensor_msgs::msg::JointState out;
    out.header.stamp = ns_to_stamp(next_monotonic_ros_stamp_ns());
    out.header.frame_id = frame_id;
    out.name = peer.full_action_joints;
    out.position.reserve(peer.full_action_joints.size());

    std::unordered_map<std::string, double> next_aux_holds;
    next_aux_holds.reserve(peer.waist_joint_names.size() +
                           peer.neck_joint_names.size());

    for (const auto& jn : peer.full_action_joints) {
      const auto cmd_it = commanded.find(jn);
      if (cmd_it != commanded.end() && std::isfinite(cmd_it->second)) {
        out.position.push_back(cmd_it->second);
        continue;
      }
      if (arm_joint_set_.count(jn) > 0) {
        // Arm joints must always be explicitly supplied by IK or latched_arm_hold.
        return;
      }
      const auto hold_it = release_latched_aux_holds_.find(jn);
      if (hold_it != release_latched_aux_holds_.end() &&
          std::isfinite(hold_it->second)) {
        out.position.push_back(hold_it->second);
        next_aux_holds.emplace(jn, hold_it->second);
        continue;
      }
      const auto obs_it = full_feedback_.joints.find(jn);
      if (obs_it != full_feedback_.joints.end() &&
          std::isfinite(obs_it->second)) {
        out.position.push_back(obs_it->second);
        next_aux_holds.emplace(jn, obs_it->second);
        continue;
      }
      return;
    }

    release_latched_aux_holds_ = std::move(next_aux_holds);
    for (std::size_t i = 0; i < out.name.size(); ++i) {
      last_published_full_body_[out.name[i]] = out.position[i];
    }
    const int64_t pub_mono_ns = hc::rt::monotonic_time_ns();
    vr_command_pub_->publish(out);
    if (last_vr_pub_mono_ns_ > 0 && pub_mono_ns > last_vr_pub_mono_ns_) {
      const double gap_ms =
          static_cast<double>(pub_mono_ns - last_vr_pub_mono_ns_) / 1e6;
      if (gap_ms > max_vr_pub_gap_ms_) max_vr_pub_gap_ms_ = gap_ms;
      if (gap_ms > 50.0) ++vr_gap_over_50ms_;
    }
    last_vr_pub_mono_ns_ = pub_mono_ns;
    ++vr_published_total_;
    ++feedback_window_.published;
  }

  void publish_100hz_vr_hands() {
    if (vr_hand_pubs_.empty() || hand_targets_.empty()) {
      return;
    }
    for (const auto& [side, pub] : vr_hand_pubs_) {
      const auto it = hand_targets_.find(side);
      if (it == hand_targets_.end() || it->second.names.empty()) {
        continue;
      }
      int64_t hand_stamp_ns = this->get_clock()->now().nanoseconds();
      auto& last_hand_ns = last_hand_pub_stamp_ns_[side];
      if (hand_stamp_ns <= last_hand_ns) {
        hand_stamp_ns = last_hand_ns + 1000LL;
      }
      last_hand_ns = hand_stamp_ns;

      sensor_msgs::msg::JointState msg;
      msg.header.stamp = ns_to_stamp(hand_stamp_ns);
      msg.header.frame_id = it->second.proof;
      msg.name = it->second.names;
      msg.position = it->second.positions;
      pub->publish(msg);
    }
  }

  void publish_rt_metrics() {
    if (!rt_metrics_pub_) return;
    // Report from the existing 1 Hz timer, never from the 100 Hz hold loop.
    // A carried callback timestamp preserves gaps straddling a report boundary.
    if (cpp_full_body_enabled_) {
      auto& w = feedback_window_;
      const bool alert = w.hold_stale || w.not_ready || w.reset_wait || w.rejected;
      if (++feedback_report_ticks_ >= 10 || alert) {
        RCLCPP_INFO(
            get_logger(),
            "[v23-feedback] qos=%s ticks=%u callbacks=%u rejected=%u "
            "rx_gap_max_ms=%.3f source_age_max_ms=%.3f tick_age_max_ms=%.3f "
            "hold_stale=%u not_ready=%u reset_wait=%u published=%u "
            "vr_gap_over_50ms=%ld",
            feedback_best_effort_ ? "best_effort" : "reliable",
            w.ticks, w.callbacks, w.rejected, w.max_gap_ns / 1e6,
            w.max_age_ns / 1e6, w.max_tick_age_ns / 1e6, w.hold_stale,
            w.not_ready, w.reset_wait, w.published, static_cast<long>(vr_gap_over_50ms_));
        w.next_window();
        feedback_report_ticks_ = 0;
      }
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "{\"tid\":" << static_cast<int>(hc::rt::current_tid())
        << ",\"cpp_full_body\":" << (cpp_full_body_enabled_ ? "true" : "false")
        << ",\"vr_published_total\":" << vr_published_total_
        << ",\"max_vr_pub_gap_ms\":" << max_vr_pub_gap_ms_
        << ",\"vr_gap_over_50ms\":" << vr_gap_over_50ms_
        << ",\"on_tick\":{\"count\":" << tick_timing_.count
        << ",\"max_wall_ms\":" << tick_timing_.max_wall_ms
        << ",\"max_cpu_ms\":" << tick_timing_.max_cpu_ms
        << ",\"max_preempt_ms\":" << tick_timing_.max_preempt_ms << "}"
        << ",\"on_joint_state\":{\"count\":" << feedback_timing_.count
        << ",\"max_wall_ms\":" << feedback_timing_.max_wall_ms
        << ",\"max_cpu_ms\":" << feedback_timing_.max_cpu_ms
        << ",\"max_preempt_ms\":" << feedback_timing_.max_preempt_ms << "}}";
    std_msgs::msg::String msg;
    msg.data = oss.str();
    rt_metrics_pub_->publish(msg);
  }

  void on_tick() {
    const int64_t t0_wall = hc::rt::monotonic_time_ns();
    const int64_t t0_cpu = hc::rt::thread_cpu_time_ns();
    struct TimingGuard {
      StageTimingStats& stats;
      int64_t w0;
      int64_t c0;
      ~TimingGuard() {
        stats.record(hc::rt::monotonic_time_ns() - w0,
                     hc::rt::thread_cpu_time_ns() - c0);
      }
    } guard{tick_timing_, t0_wall, t0_cpu};

    const bool owned = intervention_active();
    if (owned && !intervention_authorized()) {
      return;
    }
    if (!owned && cpp_full_body_enabled_) {
      on_tick_cpp_full_body();
      return;
    }
    if (reset_pending_) {
      const double now = monotonic_seconds();
      if (now - last_reset_wait_log_ >= 2.0) {
        last_reset_wait_log_ = now;
        const int64_t now_ns = this->get_clock()->now().nanoseconds();
        const double rx_age =
            last_feedback_receive_ns_
                ? static_cast<double>(now_ns - last_feedback_receive_ns_) / 1e6
                : -1.0;
        const double src_age =
            last_feedback_source_ns_
                ? static_cast<double>(now_ns - last_feedback_source_ns_) / 1e6
                : -1.0;
        RCLCPP_WARN(
            this->get_logger(),
            "solver reset waiting for fresh feedback: cutoff_ns=%ld, "
            "feedback_received=%ld, receive_age_ms=%.3f, source_age_ms=%.3f; "
            "output remains blocked",
            static_cast<long>(reset_cutoff_ns_),
            static_cast<long>(feedback_received_total_), rx_age, src_age);
      }
      return;
    }
    if (!owned && (control_source_ != "vr" || source_target_pending_)) {
      return;
    }
    if (owned && iv_homing_) {
      if (iv_home_command_.has_value() && intervention_authorized()) {
        owned_output_pub_->publish(*iv_home_command_);
        iv_home_command_.reset();
      }
      return;
    }

    std::vector<double> held_q;
    if (clutch_held_ && !owned) {
      held_q.resize(clutch_q_indices_.size());
      for (std::size_t i = 0; i < clutch_q_indices_.size(); ++i) {
        held_q[i] = controller_->command_q()[clutch_q_indices_[i]];
      }
    }

    std::vector<std::string> names;
    Eigen::VectorXd positions;
    try {
      if (!controller_->have_feedback()) {
        return;
      }
      std::tie(names, positions) = controller_->step();
      if (!held_q.empty()) {
        for (std::size_t i = 0; i < clutch_columns_.size(); ++i) {
          controller_->command_q()[clutch_q_indices_[i]] = held_q[i];
          controller_->previous_velocity()[clutch_columns_[i]] = 0.0;
          positions[clutch_columns_[i]] = held_q[i];
        }
      }
    } catch (const std::exception& exc) {
      ++failure_count_;
      const double now = monotonic_seconds();
      if (now - last_failure_log_ >= 1.0) {
        last_failure_log_ = now;
        RCLCPP_ERROR(this->get_logger(),
                     "controller step failed; holding feedback: %s",
                     exc.what());
      }
      return;
    }

    failure_count_ = 0;
    sensor_msgs::msg::JointState message;
    message.header.stamp = this->get_clock()->now();
    if (clutch_held_ && !owned) {
      message.header.frame_id = "solver_clutch_hold";
    }
    message.name = std::move(names);
    message.position.resize(static_cast<std::size_t>(positions.size()));
    for (Eigen::Index i = 0; i < positions.size(); ++i) {
      message.position[static_cast<std::size_t>(i)] = positions[i];
    }

    if (owned) {
      if (!publish_owned(message)) return;
      if (record_joint_pub_->get_subscription_count() > 0) {
        sensor_msgs::msg::JointState rec;
        rec.header.stamp = message.header.stamp;
        rec.name = message.name;
        rec.position = message.position;
        record_joint_pub_->publish(rec);
      }
    } else {
      command_pub_->publish(message);
    }
    if (solver_pub_) {
      solver_pub_->publish(message);
    }
  }

  void on_tick_cpp_full_body() {
    const auto& peer = controller_->peer_teleop_config();
    const double now_mono = monotonic_seconds();
    const int64_t now_ns = this->get_clock()->now().nanoseconds();

    // Step Pinocchio solver whenever VR feedback & targets are ready so
    // /status/solver/joint_states and /control/solver/joint_targets stay warm.
    std::unordered_map<std::string, double> solved_map;
    bool solver_step_ok = false;
    if (control_source_ == "vr" && !reset_pending_ && !source_target_pending_ &&
        controller_->have_feedback()) {
      std::vector<double> held_q;
      if (clutch_held_) {
        held_q.resize(clutch_q_indices_.size());
        for (std::size_t i = 0; i < clutch_q_indices_.size(); ++i) {
          held_q[i] = controller_->command_q()[clutch_q_indices_[i]];
        }
      }
      try {
        auto [names, positions] = controller_->step();
        if (!held_q.empty()) {
          for (std::size_t i = 0; i < clutch_columns_.size(); ++i) {
            controller_->command_q()[clutch_q_indices_[i]] = held_q[i];
            controller_->previous_velocity()[clutch_columns_[i]] = 0.0;
            positions[clutch_columns_[i]] = held_q[i];
          }
        }
        failure_count_ = 0;
        sensor_msgs::msg::JointState solver_msg;
        solver_msg.header.stamp = ns_to_stamp(now_ns);
        if (clutch_held_) {
          solver_msg.header.frame_id = "solver_clutch_hold";
        }
        solver_msg.name = std::move(names);
        solver_msg.position.resize(static_cast<std::size_t>(positions.size()));
        solved_map.reserve(solver_msg.name.size());
        for (Eigen::Index i = 0; i < positions.size(); ++i) {
          const double v = positions[i];
          solver_msg.position[static_cast<std::size_t>(i)] = v;
          solved_map.emplace(solver_msg.name[static_cast<std::size_t>(i)], v);
        }
        command_pub_->publish(solver_msg);
        if (solver_pub_) {
          solver_pub_->publish(solver_msg);
        }
        solver_step_ok = !clutch_held_;
      } catch (const std::exception& exc) {
        ++failure_count_;
        if (now_mono - last_failure_log_ >= 1.0) {
          last_failure_log_ = now_mono;
          RCLCPP_ERROR(this->get_logger(),
                       "controller step failed; falling back to measured hold: %s",
                       exc.what());
        }
      }
    } else if (reset_pending_ && now_mono - last_reset_wait_log_ >= 2.0) {
      last_reset_wait_log_ = now_mono;
      RCLCPP_WARN(this->get_logger(),
                  "solver reset waiting for fresh feedback (cutoff_ns=%ld)",
                  static_cast<long>(reset_cutoff_ns_));
    }

    const int64_t feedback_age_ns = now_ns - full_feedback_.source_ns;
    ++feedback_window_.ticks;
    if (full_feedback_.complete) {
      feedback_window_.max_tick_age_ns =
          std::max(feedback_window_.max_tick_age_ns, feedback_age_ns);
    }
    // A cached pre-reset pose can still be younger than the hold limit.
    // Resume only after on_joint_state accepts feedback beyond reset_cutoff_ns_.
    const bool feedback_complete_and_fresh = hc::v23::full_feedback_ready(
        reset_pending_, full_feedback_.complete, now_mono - full_feedback_.received_sec,
        peer.joint_state_timeout_sec, feedback_age_ns);

    const bool can_retain_hold =
        teleop_enabled_ && !stop_active_ && hardware_ready_ &&
        !py_collision_blocked_ && control_source_ == "vr" &&
        !py_source_feedback_pending_ && !intervention_active();

    if (!py_homing_ && !can_retain_hold) {
      clear_full_body_holds();
      return;
    }
    if (!teleop_enabled_ || stop_active_ || !hardware_ready_ ||
        control_source_ != "vr" || py_source_feedback_pending_) {
      return;
    }
    if (!feedback_complete_and_fresh) {
      if (reset_pending_) ++feedback_window_.reset_wait;
      else ++feedback_window_.not_ready;
      return;
    }

    // 100 Hz C++ hand output (zero Python GIL)
    publish_100hz_vr_hands();

    // Case 1: Homing trajectory generated by low-rate state machine
    if (py_homing_) {
      if (!py_collision_blocked_ && (now_mono - py_state_mono_ <= 0.25) &&
          !py_aux_targets_.empty()) {
        std::unordered_map<std::string, double> home_cmd = py_aux_targets_;

        bool right_in_home = !peer.right_arm_joints.empty();
        for (const auto& jn : peer.right_arm_joints) {
          const auto it = py_aux_targets_.find(jn);
          if (it == py_aux_targets_.end() || !std::isfinite(it->second)) {
            right_in_home = false;
            break;
          }
        }
        if (right_in_home) {
          latched_arm_right_.clear();
          for (const auto& jn : peer.right_arm_joints) {
            latched_arm_right_.emplace(jn, py_aux_targets_.at(jn));
          }
        } else {
          const auto& held_r = latched_arm_hold("right", peer.right_arm_joints);
          if (held_r.size() != peer.right_arm_joints.size()) return;
          for (const auto& [jn, val] : held_r) {
            home_cmd[jn] = val;
          }
        }

        bool left_in_home = !peer.left_arm_joints.empty();
        for (const auto& jn : peer.left_arm_joints) {
          const auto it = py_aux_targets_.find(jn);
          if (it == py_aux_targets_.end() || !std::isfinite(it->second)) {
            left_in_home = false;
            break;
          }
        }
        if (left_in_home) {
          latched_arm_left_.clear();
          for (const auto& jn : peer.left_arm_joints) {
            latched_arm_left_.emplace(jn, py_aux_targets_.at(jn));
          }
        } else {
          const auto& held_l = latched_arm_hold("left", peer.left_arm_joints);
          if (held_l.size() != peer.left_arm_joints.size()) return;
          for (const auto& [jn, val] : held_l) {
            home_cmd[jn] = val;
          }
        }

        publish_full_body_vr_command(home_cmd, "home");
      }
      return;
    }

    if (py_collision_blocked_) {
      return;
    }

    const bool ee_fresh = (now_mono - last_ee_target_mono_ <= 0.5);
    const bool active_right = solver_step_ok && !py_rearm_blocked_ &&
                              !clutch_reset_pending_ && ee_fresh &&
                              py_manual_right_;
    const bool active_left = solver_step_ok && !py_rearm_blocked_ &&
                             !clutch_reset_pending_ && ee_fresh &&
                             py_manual_left_;

    std::unordered_map<std::string, double> merged;
    merged.reserve(peer.full_action_joints.size());

    if (active_right || active_left) {
      // Active IK on clutched arm(s); partner holds latched pose if single-arm tracked.
      if (active_right) {
        for (const auto& jn : peer.right_arm_joints) {
          const auto it = solved_map.find(jn);
          if (it == solved_map.end()) return;
          merged.emplace(jn, it->second);
        }
        latched_arm_right_.clear();
      } else {
        const auto held = ramped_arm_hold("right", peer.right_arm_joints);
        if (held.size() != peer.right_arm_joints.size()) return;
        merged.insert(held.begin(), held.end());
      }

      if (active_left) {
        for (const auto& jn : peer.left_arm_joints) {
          const auto it = solved_map.find(jn);
          if (it == solved_map.end()) return;
          merged.emplace(jn, it->second);
        }
        latched_arm_left_.clear();
      } else {
        const auto held = ramped_arm_hold("left", peer.left_arm_joints);
        if (held.size() != peer.left_arm_joints.size()) return;
        merged.insert(held.begin(), held.end());
      }
    } else {
      // Idle / unclutched C++ measured_arm_hold at 100 Hz
      const int64_t hold_max_age_ns = static_cast<int64_t>(
          std::llround(peer.measured_arm_hold_max_age_ms * 1000000.0));
      const bool hold_sample_fresh = (feedback_age_ns <= hold_max_age_ns);
      const bool body_fresh =
          py_body_active_ && (now_mono - py_state_mono_ <= 0.25);
      if (!hold_sample_fresh && !body_fresh) {
        ++feedback_window_.hold_stale;
        return;
      }
      const auto held_r = ramped_arm_hold("right", peer.right_arm_joints);
      const auto held_l = ramped_arm_hold("left", peer.left_arm_joints);
      if (held_r.size() != peer.right_arm_joints.size() ||
          held_l.size() != peer.left_arm_joints.size()) {
        return;
      }
      merged.insert(held_r.begin(), held_r.end());
      merged.insert(held_l.begin(), held_l.end());
    }

    if (py_body_active_ && (now_mono - py_state_mono_ <= 0.25)) {
      for (const auto& jn : peer.waist_joint_names) {
        const auto it = py_aux_targets_.find(jn);
        if (it != py_aux_targets_.end()) {
          merged[jn] = it->second;
        }
      }
    }
    for (const auto& jn : peer.neck_joint_names) {
      const auto it = py_aux_targets_.find(jn);
      if (it != py_aux_targets_.end() && (now_mono - py_state_mono_ <= 0.25)) {
        merged[jn] = it->second;
      }
    }

    publish_full_body_vr_command(merged, "");
  }

  std::unique_ptr<ControllerV23> controller_;
  std::unordered_set<std::string> free_joint_set_;
  std::vector<TargetStore::Key> ee_pose_order_;
  std::vector<int> clutch_columns_;
  std::vector<int> clutch_q_indices_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr solver_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr reset_ack_pub_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr ee_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_source_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr clutch_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;

  // Intervention pubs/subs/state
  bool intervention_enabled_ = false;
  std::string intervention_instance_;
  bool iv_active_ = false;
  std::optional<ControlToken> iv_token_;
  std::string iv_phase_;
  bool iv_ready_ = false;
  std::string iv_error_;
  int64_t iv_permit_stamp_ = 0;
  int64_t iv_cutoff_ = 0;
  double iv_permit_time_ = -std::numeric_limits<double>::infinity();
  double iv_feedback_time_ = -std::numeric_limits<double>::infinity();
  double iv_target_time_ = -std::numeric_limits<double>::infinity();
  int64_t iv_target_stamp_ = 0;
  bool iv_homing_ = false;
  std::optional<sensor_msgs::msg::JointState> iv_home_command_;
  std::optional<sensor_msgs::msg::JointState> iv_auxiliary_;
  std::unordered_map<std::string, double> gripper_limits_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ack_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr record_ee_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr record_joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr owned_output_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr permit_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr owned_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr owned_home_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr owned_aux_sub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  int failure_count_ = 0;
  double last_failure_log_ = 0.0;
  bool reset_pending_ = false;
  bool clutch_held_ = false;
  bool clutch_reset_pending_ = false;
  int64_t clutch_event_ns_ = 0;
  int64_t clutch_feedback_cutoff_ns_ = 0;
  int64_t feedback_received_total_ = 0;
  int64_t last_feedback_receive_ns_ = 0;
  int64_t last_feedback_source_ns_ = 0;
  double last_reset_wait_log_ = -std::numeric_limits<double>::infinity();
  std::unordered_map<std::string, int64_t> feedback_rejections_;
  double last_feedback_rejection_log_ = -std::numeric_limits<double>::infinity();
  int64_t reset_cutoff_ns_ = 0;
  std::string control_source_ = "vr";
  bool source_target_pending_ = false;
  int64_t source_target_cutoff_ns_ = 0;

  // C++ 100 Hz measured_arm_hold + full-body assembly + hand stream state
  struct HandTargetState {
    std::vector<std::string> names;
    std::vector<double> positions;
    std::string proof;
    double updated_mono = 0.0;
  };
  bool cpp_full_body_enabled_ = false;
  bool teleop_enabled_ = false;
  bool stop_active_ = false;
  bool hardware_ready_ = false;
  int64_t last_direct_stop_ns_ = 0;
  hc::v23::FullBodyFeedback full_feedback_;
  double last_ee_target_mono_ = -std::numeric_limits<double>::infinity();
  std::unordered_set<std::string> full_action_joint_set_;
  std::unordered_set<std::string> arm_joint_set_;
  std::unordered_map<std::string, double> latched_arm_right_;
  std::unordered_map<std::string, double> latched_arm_left_;
  std::unordered_map<std::string, double> release_latched_aux_holds_;
  std::unordered_map<std::string, double> last_published_full_body_;
  std::unordered_map<std::string, HandTargetState> hand_targets_;
  std::unordered_map<std::string, int64_t> last_hand_pub_stamp_ns_;
  int64_t last_vr_pub_stamp_ns_ = 0;
  int64_t last_vr_pub_mono_ns_ = 0;
  int64_t vr_published_total_ = 0;
  int64_t vr_gap_over_50ms_ = 0;
  double max_vr_pub_gap_ms_ = 0.0;

  bool py_homing_ = false;
  bool py_manual_right_ = false;
  bool py_manual_left_ = false;
  bool py_body_active_ = false;
  bool py_collision_blocked_ = false;
  bool py_rearm_blocked_ = false;
  bool py_source_feedback_pending_ = false;
  double py_state_mono_ = -std::numeric_limits<double>::infinity();
  std::unordered_map<std::string, double> py_aux_targets_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr vr_command_pub_;
  std::unordered_map<std::string,
                     rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr>
      vr_hand_pubs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hardware_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr teleop_enable_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      low_rate_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      low_rate_hands_sub_;

  StageTimingStats tick_timing_;
  StageTimingStats feedback_timing_;
  hc::v23::FeedbackWindow feedback_window_;
  unsigned feedback_report_ticks_ = 0;
  bool feedback_best_effort_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr rt_metrics_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rt_metrics_reset_sub_;
  rclcpp::TimerBase::SharedPtr rt_metrics_timer_;
};

}  // namespace

namespace hc::v23 {

int run_v23_solver_node(const std::string& config_path, int argc, char** argv) {
  if (config_path.empty()) {
    std::cerr << "Usage: humanoid_motion_control_node --v23-config "
                 "<controller_v23.yml> [--ros-args ...]\n";
    return 2;
  }

  const int rt_cpu = hc::rt::resolve_rt_cpu("HC_V23_CPU", 2);
  const auto support_cpus = hc::rt::resolve_support_cpus(rt_cpu);
  if (!support_cpus.empty()) {
    // Bind initial process to support_cpus BEFORE rclcpp::init() so all
    // FastDDS background threads inherit support_cpus (e.g. CPUs 4-5).
    hc::rt::set_thread_affinity(0, support_cpus);
  }

  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ControllerV23Node>(config_path);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const int target_rtprio = hc::rt::env_int("HC_V23_RTPRIO", 42);
    const int target_nice = hc::rt::env_int("HC_V23_NICE", -15);
    const auto setup = hc::rt::pin_main_rt_thread(
        rt_cpu, support_cpus, target_rtprio, target_nice);
    RCLCPP_INFO(
        node->get_logger(),
        "[RT-Affinity] main_tid=%d pinned_rt_cpu=%d support_cpus=[%s] "
        "moved_aux=%d sched_fifo=%s(rtprio=%d) nice=%d",
        static_cast<int>(setup.main_tid), setup.pinned_rt_cpu,
        hc::rt::format_cpu_set(setup.support_cpus).c_str(),
        setup.moved_aux_threads, setup.fifo_ok ? "on" : "off",
        setup.applied_rtprio, setup.applied_nice);

    executor.spin();
    executor.remove_node(node);
  } catch (const std::exception& exc) {
    std::cerr << "humanoid_motion_control_node (v23 mode) fatal error: "
              << exc.what() << "\n";
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}

}  // namespace hc::v23
