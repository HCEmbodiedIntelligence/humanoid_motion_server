#include "humanoid_motion_server/pinocchio_ik_core.hpp"
#include "humanoid_motion_server/pinocchio_kinematics_model.hpp"

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <locale>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace {

using PosePair = std::pair<Eigen::Vector3d, Eigen::Vector4d>;

double steady_seconds() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

PosePair compose_poses(const PosePair& parent, const PosePair& local) {
  const Eigen::Matrix3d rp = hc::v23::quaternion_to_rotation(
      parent.second[0], parent.second[1], parent.second[2], parent.second[3]);
  const Eigen::Matrix3d rl = hc::v23::quaternion_to_rotation(
      local.second[0], local.second[1], local.second[2], local.second[3]);
  const Eigen::Vector3d pos = parent.first + rp * local.first;
  const Eigen::Vector4d ori = hc::v23::rotation_to_quaternion_xyzw(rp * rl);
  return {pos, ori};
}

PosePair pose_msg_to_pair(const geometry_msgs::msg::Pose& msg) {
  Eigen::Vector3d p(msg.position.x, msg.position.y, msg.position.z);
  Eigen::Vector4d q(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
  if (!p.allFinite() || !q.allFinite() || q.norm() < 1e-9) {
    return {p, Eigen::Vector4d(0.0, 0.0, 0.0, 1.0)};
  }
  q.normalize();
  return {p, q};
}

bool pose_pair_finite(const PosePair& p) {
  return p.first.allFinite() && p.second.allFinite() && p.second.norm() >= 1e-8;
}

void json_escape_string(std::ostringstream& os, const std::string& s) {
  os << '"';
  for (unsigned char c : s) {
    switch (c) {
      case '"': os << "\\\""; break;
      case '\\': os << "\\\\"; break;
      case '\n': os << "\\n"; break;
      case '\r': os << "\\r"; break;
      case '\t': os << "\\t"; break;
      default:
        if (c < 0x20) {
          os << "\\u00" << std::hex << std::setw(2) << std::setfill('0')
             << static_cast<int>(c) << std::dec << std::setfill(' ');
        } else {
          os << static_cast<char>(c);
        }
    }
  }
  os << '"';
}

void json_append_pose(std::ostringstream& os, const PosePair& p) {
  auto safe = [](double v) { return std::isfinite(v) ? v : 0.0; };
  os << "[[" << safe(p.first[0]) << ',' << safe(p.first[1]) << ',' << safe(p.first[2])
     << "],[" << safe(p.second[0]) << ',' << safe(p.second[1]) << ','
     << safe(p.second[2]) << ',' << safe(p.second[3]) << "]]";
}

struct SimArmSpec {
  std::string side;
  std::vector<int> joint_indices;
  std::vector<double> home_positions;
  int ee_index = -1;
  int base_index = -1;
};

struct SimGripperSpec {
  std::vector<int> finger_indices;
  std::vector<std::pair<double, double>> ranges;
};

struct SimOptions {
  fs::path profile_arg;
  bool init_debug = false;
  bool headless = false;
  bool stream_viewer = false;
  std::string viewer_demand_file;
  std::string viewer_frame_sock;
};

bool is_unified_profile(const fs::path& profile_dir, const YAML::Node& teleop_cfg) {
  if (!fs::is_regular_file(profile_dir / "robot_api.yaml")) {
    return false;
  }
  std::string backend = "v23";
  const char* env_backend = std::getenv("HC_CONTROL_BACKEND");
  if (env_backend != nullptr && *env_backend != '\0') {
    backend = env_backend;
  } else if (teleop_cfg && teleop_cfg.IsMap() && teleop_cfg["control"] &&
             teleop_cfg["control"]["backend"]) {
    backend = teleop_cfg["control"]["backend"].as<std::string>("v23");
  }
  return backend == "motion";
}

class PinocchioSimNode : public rclcpp::Node {
 public:
  explicit PinocchioSimNode(const SimOptions& opts)
      : rclcpp::Node("sim_robot_controller_node"),
        opts_(opts) {
    if (opts_.viewer_frame_sock.empty()) {
      const char* env_sock = std::getenv("HC_SIMULATION_FRAME_SOCK");
      if (env_sock != nullptr && *env_sock != '\0') {
        opts_.viewer_frame_sock = env_sock;
      }
    }

    fs::path config_file = fs::weakly_canonical(opts_.profile_arg);
    if (fs::is_directory(config_file)) {
      const fs::path arm_cand = config_file / "arm_teleop.yaml";
      const fs::path vr_cand = config_file / "vr_configs.yml";
      if (fs::is_regular_file(arm_cand)) {
        config_file = arm_cand;
      } else if (fs::is_regular_file(vr_cand)) {
        config_file = vr_cand;
      } else {
        throw std::runtime_error("Simulation profile missing arm_teleop.yaml or vr_configs.yml: " +
                                 config_file.string());
      }
    }
    if (!fs::is_regular_file(config_file)) {
      throw std::runtime_error("Simulation profile does not exist: " + config_file.string());
    }

    profile_dir_ = config_file.parent_path();
    configs_ = YAML::LoadFile(config_file.string());
    if (!configs_ || !configs_.IsMap()) {
      throw std::runtime_error("Invalid YAML in simulation profile: " + config_file.string());
    }

    const fs::path teleop_file = profile_dir_ / "arm_teleop.yaml";
    if (fs::is_regular_file(teleop_file)) {
      teleop_config_ = YAML::LoadFile(teleop_file.string());
    } else if (configs_["robot"] && configs_["arms"]) {
      teleop_config_ = configs_;
    }

    initialize_model_and_groups();
    initialize_ros_interfaces();

    RCLCPP_INFO(
        get_logger(),
        "C++ Pinocchio simulation ready: urdf=%s, dofs=%zu, unified=%s",
        urdf_path_.c_str(),
        feedback_joint_indices_.size(),
        unified_ ? "true" : "false");
  }

  ~PinocchioSimNode() override {
    close_frame_socket();
  }

 private:
  int resolve_index(const YAML::Node& node, const std::string& label, bool is_link) const {
    if (!node || node.IsNull()) {
      throw std::invalid_argument(label + " is null");
    }
    const std::string raw = node.as<std::string>();
    // Check integer first
    char* endptr = nullptr;
    const long parsed_int = std::strtol(raw.c_str(), &endptr, 10);
    if (endptr != raw.c_str() && *endptr == '\0') {
      const int val = static_cast<int>(parsed_int);
      if (val == -1) {
        return -1;
      }
      if (joint_index_order_ == "urdf") {
        const auto& map = kin_->urdf_order_to_dfs_index();
        auto it = map.find(val);
        if (it == map.end()) {
          throw std::invalid_argument(label + " references missing URDF joint index " +
                                      std::to_string(val));
        }
        return it->second;
      }
      if (val < 0 || val >= kin_->num_joints()) {
        throw std::invalid_argument(label + " references out-of-range joint index " +
                                    std::to_string(val));
      }
      return val;
    }

    if (raw == "-1" || raw == "base" || raw == "root" || raw == "world_base") {
      return -1;
    }
    if (is_link) {
      const int lidx = kin_->link_index(raw);
      if (lidx >= -1) return lidx;
      const int jidx = kin_->joint_index(raw);
      if (jidx >= 0) return jidx;
      throw std::invalid_argument(label + " specifies unknown link name: '" + raw + "'");
    }
    const int jidx = kin_->joint_index(raw);
    if (jidx >= 0) return jidx;
    const int lidx = kin_->link_index(raw);
    if (lidx >= 0) return lidx;
    throw std::invalid_argument(label + " specifies unknown joint name: '" + raw + "'");
  }

  std::vector<int> resolve_index_list(const YAML::Node& seq,
                                      const std::string& label,
                                      bool is_link) const {
    std::vector<int> out;
    if (!seq) return out;
    if (!seq.IsSequence()) {
      out.push_back(resolve_index(seq, label, is_link));
      return out;
    }
    out.reserve(seq.size());
    for (std::size_t i = 0; i < seq.size(); ++i) {
      out.push_back(
          resolve_index(seq[i], label + "[" + std::to_string(i) + "]", is_link));
    }
    return out;
  }

  double clamp_joint_position(int joint_idx, double pos) {
    if (joint_idx < 0 || joint_idx >= kin_->num_joints()) {
      return pos;
    }
    const auto& meta = kin_->joints()[joint_idx];
    if (meta.lower < meta.upper) {
      if (pos < meta.lower) return meta.lower;
      if (pos > meta.upper) return meta.upper;
    }
    return pos;
  }

  void set_clamped_joint(int joint_idx, double pos) {
    if (!std::isfinite(pos)) {
      return;
    }
    if (joint_idx < 0 || joint_idx >= kin_->num_joints()) {
      return;
    }
    if (kin_->joints()[joint_idx].is_fixed) {
      return;
    }
    kin_->set_joint_by_index(joint_idx, clamp_joint_position(joint_idx, pos));
  }

  void initialize_model_and_groups() {
    // 1. Resolve URDF path
    std::string urdf_rel;
    if (configs_["urdf_path"]) {
      urdf_rel = configs_["urdf_path"].as<std::string>();
    } else if (configs_["robot"] && configs_["robot"]["urdf_path"]) {
      urdf_rel = configs_["robot"]["urdf_path"].as<std::string>();
    } else if (teleop_config_ && teleop_config_["robot"] &&
               teleop_config_["robot"]["urdf_path"]) {
      urdf_rel = teleop_config_["robot"]["urdf_path"].as<std::string>();
    }
    if (urdf_rel.empty()) {
      throw std::runtime_error("No urdf_path specified in simulation configs");
    }
    urdf_path_ = fs::weakly_canonical(profile_dir_ / urdf_rel);

    // 2. Resolve base_position & base_orientation
    Eigen::Vector3d base_pos = Eigen::Vector3d::Zero();
    Eigen::Vector4d base_ori(0.0, 0.0, 0.0, 1.0);
    YAML::Node robot_node = configs_["robot"] ? configs_["robot"]
                                              : (teleop_config_ ? teleop_config_["robot"] : YAML::Node());
    if (configs_["base_pose"] && configs_["base_pose"].IsMap()) {
      const auto bp = configs_["base_pose"]["position"];
      const auto bo = configs_["base_pose"]["orientation"];
      if (bp && bp.IsSequence() && bp.size() == 3) {
        base_pos = Eigen::Vector3d(bp[0].as<double>(), bp[1].as<double>(), bp[2].as<double>());
      }
      if (bo && bo.IsSequence() && bo.size() == 4) {
        base_ori = Eigen::Vector4d(bo[0].as<double>(), bo[1].as<double>(),
                                   bo[2].as<double>(), bo[3].as<double>());
      }
    } else if (robot_node && robot_node.IsMap()) {
      const auto bp = robot_node["base_position"];
      const auto bo = robot_node["base_orientation"];
      if (bp && bp.IsSequence() && bp.size() == 3) {
        base_pos = Eigen::Vector3d(bp[0].as<double>(), bp[1].as<double>(), bp[2].as<double>());
      }
      if (bo && bo.IsSequence() && bo.size() == 4) {
        base_ori = Eigen::Vector4d(bo[0].as<double>(), bo[1].as<double>(),
                                   bo[2].as<double>(), bo[3].as<double>());
      }
    }

    // 3. Resolve initial_joints
    auto load_init_map = [&](const YAML::Node& map_node) {
      if (!map_node || !map_node.IsMap()) return false;
      for (const auto& kv : map_node) {
        initial_joints_[kv.first.as<std::string>()] = kv.second.as<double>();
      }
      return !initial_joints_.empty();
    };
    if (!(configs_["robot"] && load_init_map(configs_["robot"]["initial_joints"]))) {
      if (!load_init_map(configs_["initial_joints"])) {
        if (teleop_config_ && teleop_config_["robot"]) {
          load_init_map(teleop_config_["robot"]["initial_joints"]);
        }
      }
    }

    // 4. Resolve joint_index_order and base_command_mode
    if (configs_["joint_index_order"]) {
      joint_index_order_ = configs_["joint_index_order"].as<std::string>("pybullet");
    }
    if (configs_["base_command_mode"]) {
      base_command_mode_ = configs_["base_command_mode"].as<std::string>("delta");
    } else if (configs_["body"] && configs_["body"]["base_command_mode"]) {
      base_command_mode_ = configs_["body"]["base_command_mode"].as<std::string>("delta");
    } else if (teleop_config_ && teleop_config_["body"] &&
               teleop_config_["body"]["base_command_mode"]) {
      base_command_mode_ = teleop_config_["body"]["base_command_mode"].as<std::string>("delta");
    }
    has_fixed_link_ = static_cast<bool>(configs_["fixed_link"]);

    // 5. Build C++ Pinocchio kinematics model
    kin_ = std::make_unique<hc::v23::PinocchioKinematicsModel>(
        urdf_path_, base_pos, base_ori);

    for (const auto& meta : kin_->joints()) {
      if (!meta.is_fixed) {
        feedback_joint_indices_.push_back(meta.index);
        feedback_joint_names_.push_back(meta.joint_name);
      }
    }

    // 6. Resolve arms (right, left)
    YAML::Node arms_node = configs_["arms"] ? configs_["arms"]
                                            : (teleop_config_ ? teleop_config_["arms"] : YAML::Node());
    auto add_arm_from_yaml = [&](const std::string& side, const YAML::Node& arm_cfg, int idx) {
      SimArmSpec spec;
      spec.side = side;
      const std::string lbl = "arms[" + std::to_string(idx) + "]";
      if (arm_cfg["joint_index"]) {
        spec.joint_indices = resolve_index_list(arm_cfg["joint_index"], lbl + ".joint_index", false);
      } else if (arm_cfg["joint_names"]) {
        spec.joint_indices = resolve_index_list(arm_cfg["joint_names"], lbl + ".joint_names", false);
      }
      if (arm_cfg["ee_index"]) {
        spec.ee_index = resolve_index(arm_cfg["ee_index"], lbl + ".ee_index", true);
      } else if (arm_cfg["ee_link"]) {
        spec.ee_index = resolve_index(arm_cfg["ee_link"], lbl + ".ee_link", true);
      }
      if (arm_cfg["base_link"]) {
        spec.base_index = resolve_index(arm_cfg["base_link"], lbl + ".base_link", true);
      } else {
        spec.base_index = -1;
      }

      const YAML::Node rest = arm_cfg["rest_j_pos"];
      spec.home_positions.reserve(spec.joint_indices.size());
      for (std::size_t k = 0; k < spec.joint_indices.size(); ++k) {
        const std::string& jname = kin_->joints()[spec.joint_indices[k]].joint_name;
        auto it = initial_joints_.find(jname);
        if (it != initial_joints_.end()) {
          spec.home_positions.push_back(it->second);
        } else if (rest && rest.IsSequence() && k < rest.size()) {
          spec.home_positions.push_back(rest[k].as<double>(0.0));
        } else if (rest && rest.IsScalar()) {
          spec.home_positions.push_back(rest.as<double>(0.0));
        } else {
          spec.home_positions.push_back(0.0);
        }
      }
      arms_.push_back(std::move(spec));
    };

    if (arms_node && arms_node.IsMap()) {
      int arm_idx = 0;
      for (const char* s_cstr : {"right", "left"}) {
        const std::string s(s_cstr);
        if (arms_node[s] && arms_node[s].IsMap()) {
          add_arm_from_yaml(s, arms_node[s], arm_idx++);
        }
      }
    } else if (arms_node && arms_node.IsSequence()) {
      for (std::size_t i = 0; i < arms_node.size(); ++i) {
        const std::string s = (i == 0) ? "right" : (i == 1 ? "left" : std::to_string(i));
        add_arm_from_yaml(s, arms_node[i], static_cast<int>(i));
      }
    }

    if (configs_["controller_indices"] && configs_["controller_indices"]["base"]) {
      const auto bases = resolve_index_list(
          configs_["controller_indices"]["base"], "controller_indices.base", true);
      for (std::size_t i = 0; i < std::min(arms_.size(), bases.size()); ++i) {
        arms_[i].base_index = bases[i];
      }
    }

    // 7. Resolve optional body/head/waist/dorsal groups
    for (const char* gname_cstr : {"head", "dorsal", "waist", "folding_waist"}) {
      const std::string gname(gname_cstr);
      const YAML::Node g = configs_[gname];
      if (!g || !g.IsMap()) continue;
      YAML::Node jnode = g["joint_index"] ? g["joint_index"] : g["joint_names"];
      if (!jnode) continue;
      std::vector<int> raw_indices;
      if (jnode.IsSequence()) {
        for (std::size_t i = 0; i < jnode.size(); ++i) {
          const int ridx = resolve_index(jnode[i], gname + "[" + std::to_string(i) + "]", false);
          raw_indices.push_back(ridx);
        }
      } else {
        raw_indices.push_back(resolve_index(jnode, gname, false));
      }
      const YAML::Node rest = g["rest_j_pos"];
      for (std::size_t k = 0; k < raw_indices.size(); ++k) {
        const int jidx = raw_indices[k];
        if (jidx < 0) continue;
        const std::string& jname = kin_->joints()[jidx].joint_name;
        double val = 0.0;
        auto it = initial_joints_.find(jname);
        if (it != initial_joints_.end()) {
          val = it->second;
        } else if (rest && rest.IsSequence() && k < rest.size()) {
          val = rest[k].as<double>(0.0);
        } else if (rest && rest.IsScalar()) {
          val = rest.as<double>(0.0);
        }
        extra_group_homes_.emplace_back(jidx, val);
      }
    }

    // 8. Resolve grippers & finger topics
    std::unordered_set<std::string> seen_topics;
    if (configs_["finger_command_topics"] && configs_["finger_command_topics"].IsSequence()) {
      for (const auto& t : configs_["finger_command_topics"]) {
        const std::string topic = t.as<std::string>("");
        if (!topic.empty() && seen_topics.insert(topic).second) {
          finger_topics_.push_back(topic);
        }
      }
    }

    YAML::Node grip_cfg = configs_["grippers"] ? configs_["grippers"]
                                               : (teleop_config_ ? teleop_config_["grippers"] : YAML::Node());
    if (grip_cfg && grip_cfg.IsMap()) {
      for (const char* side_cstr : {"right", "left"}) {
        const std::string side(side_cstr);
        const YAML::Node g = grip_cfg[side];
        if (!g || !g.IsMap()) continue;
        for (const char* tkey : {"finger_topic", "output_topic"}) {
          if (g[tkey]) {
            const std::string topic = g[tkey].as<std::string>("");
            if (!topic.empty() && seen_topics.insert(topic).second) {
              finger_topics_.push_back(topic);
            }
          }
        }
        std::vector<int> f_indices;
        if (g["finger_joint_names"] && g["finger_joint_names"].IsSequence()) {
          for (const auto& fn : g["finger_joint_names"]) {
            const int jidx = kin_->joint_index(fn.as<std::string>(""));
            if (jidx >= 0 && !kin_->joints()[jidx].is_fixed) {
              f_indices.push_back(jidx);
            }
          }
        }
        if (f_indices.empty() && g["sim_joint"]) {
          const int jidx = kin_->joint_index(g["sim_joint"].as<std::string>(""));
          if (jidx >= 0 && !kin_->joints()[jidx].is_fixed) {
            f_indices.push_back(jidx);
          }
        }
        if (!f_indices.empty()) {
          SimGripperSpec gspec;
          gspec.finger_indices = f_indices;
          for (int jidx : f_indices) {
            gspec.ranges.emplace_back(kin_->joints()[jidx].lower, kin_->joints()[jidx].upper);
          }
          grippers_.push_back(std::move(gspec));
        }
      }
    } else if (grip_cfg && grip_cfg.IsSequence()) {
      for (std::size_t i = 0; i < grip_cfg.size(); ++i) {
        const YAML::Node g = grip_cfg[i];
        if (!g || !g.IsMap()) continue;
        const YAML::Node jnode = g["joint_index"] ? g["joint_index"] : g["joint_names"];
        if (!jnode) continue;
        std::vector<int> f_indices;
        for (int idx : resolve_index_list(jnode, "grippers", false)) {
          if (idx >= 0 && !kin_->joints()[idx].is_fixed) {
            f_indices.push_back(idx);
          }
        }
        if (!f_indices.empty()) {
          SimGripperSpec gspec;
          gspec.finger_indices = f_indices;
          for (int jidx : f_indices) {
            gspec.ranges.emplace_back(kin_->joints()[jidx].lower, kin_->joints()[jidx].upper);
          }
          grippers_.push_back(std::move(gspec));
        }
      }
    }

    // 9. Resolve camera link name for viewer markers
    camera_link_name_ = "camera_head";
    const YAML::Node body_cfg =
        (teleop_config_ && teleop_config_["body"]) ? teleop_config_["body"] : configs_["body"];
    if (body_cfg && body_cfg.IsMap()) {
      if (body_cfg["visualization_head_link"]) {
        camera_link_name_ = body_cfg["visualization_head_link"].as<std::string>("camera_head");
      } else if (body_cfg["camera_link"]) {
        camera_link_name_ = body_cfg["camera_link"].as<std::string>("camera_head");
      }
    } else if (teleop_config_ && teleop_config_["neck"] &&
               teleop_config_["neck"]["camera_link"]) {
      camera_link_name_ = teleop_config_["neck"]["camera_link"].as<std::string>("camera_head");
    }

    unified_ = is_unified_profile(profile_dir_, teleop_config_);
    base_update_stamp_ = steady_seconds();
    reset_home_locked();
  }

  void initialize_ros_interfaces() {
    const std::string js_topic =
        unified_ ? "/internal/robot/joint_states" : "/io_teleop/joint_states";
    const std::string cmd_topic =
        unified_ ? "/internal/robot/joint_commands" : "/io_teleop/joint_cmd";

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(js_topic, 10);
    base_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/observation/base/pose", 10);
    hardware_ready_pub_ = create_publisher<std_msgs::msg::Bool>("/io_teleop/hardware_ready", 10);

    auto js_cb = [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mu_);
      const std::size_t n = std::min(msg->name.size(), msg->position.size());
      for (std::size_t i = 0; i < n; ++i) {
        const double pos = msg->position[i];
        if (!std::isfinite(pos)) {
          continue;
        }
        const int jidx = kin_->joint_index(msg->name[i]);
        if (jidx >= 0) {
          set_clamped_joint(jidx, pos);
        }
      }
    };

    joint_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(cmd_topic, 10, js_cb);
    target_finger_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/io_teleop/target_finger_joints", 10, js_cb);
    vr_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/io_teleop/target_joint_from_vr", 10, js_cb);

    for (const auto& ftopic : finger_topics_) {
      extra_finger_subs_.push_back(
          create_subscription<sensor_msgs::msg::JointState>(ftopic, 10, js_cb));
    }

    gripper_status_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/io_teleop/target_gripper_status", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mu_);
          const std::size_t n = std::min(grippers_.size(), msg->position.size());
          for (std::size_t i = 0; i < n; ++i) {
            if (!std::isfinite(msg->position[i])) continue;
            apply_gripper_status_locked(grippers_[i], msg->position[i]);
          }
        });

    if (!has_fixed_link_) {
      base_move_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
          "/action/base/command", 10,
          [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            std::lock_guard<std::mutex> lk(mu_);
            if (msg->data.size() != 3 || !std::isfinite(msg->data[0]) ||
                !std::isfinite(msg->data[1]) || !std::isfinite(msg->data[2])) {
              base_velocity_ = {0.0, 0.0, 0.0};
              return;
            }
            if (base_command_mode_ == "velocity") {
              base_velocity_ = {msg->data[0], msg->data[1], msg->data[2]};
              base_command_stamp_ = steady_seconds();
              return;
            }
            // Historical delta profiles use local Y for forward motion.
            move_base_locked(msg->data[0], msg->data[2], msg->data[1]);
          });
    }

    target_ee_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
        "/io_teleop/target_ee_poses", 10,
        [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mu_);
          if (msg->poses.size() >= arms_.size() && !arms_.empty()) {
            target_ee_poses_ = msg->poses;
            has_target_ee_poses_ = true;
          }
        });

    head_tracking_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
        "/status/head/tracking_poses", 10,
        [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
          if (msg->header.frame_id != "robot_base" || msg->poses.size() != 2) {
            return;
          }
          const PosePair p0 = pose_msg_to_pair(msg->poses[0]);
          const PosePair p1 = pose_msg_to_pair(msg->poses[1]);
          if (!pose_pair_finite(p0) || !pose_pair_finite(p1)) {
            return;
          }
          std::lock_guard<std::mutex> lk(mu_);
          head_tracking_poses_ = std::array<PosePair, 2>{p0, p1};
          head_tracking_stamp_ = steady_seconds();
        });

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "io_teleop_reset_robot",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          std::cout << "===========================Reset robot to home request received==========================="
                    << std::endl;
          std_msgs::msg::Bool not_ready;
          not_ready.data = false;
          {
            std::lock_guard<std::mutex> lk(mu_);
            hardware_ready_ = false;
          }
          hardware_ready_pub_->publish(not_ready);
          {
            std::lock_guard<std::mutex> lk(mu_);
            reset_home_locked();
            hardware_ready_ = true;
          }
          std_msgs::msg::Bool ready_msg;
          ready_msg.data = true;
          hardware_ready_pub_->publish(ready_msg);
          response->success = true;
          response->message = "Service successfully triggered!";
        });

    std_msgs::msg::Bool ready_init;
    ready_init.data = true;
    hardware_ready_pub_->publish(ready_init);

    timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&PinocchioSimNode::on_tick, this));
  }

  void apply_gripper_status_locked(const SimGripperSpec& g, double status) {
    const double s = std::clamp(status, 0.0, 1.0);
    for (std::size_t i = 0; i < g.finger_indices.size(); ++i) {
      const auto [lo, hi] = g.ranges[i];
      const double target = (lo < hi) ? (lo + (hi - lo) * s) : 0.0;
      set_clamped_joint(g.finger_indices[i], target);
    }
  }

  void reset_home_locked() {
    for (const auto& arm : arms_) {
      for (std::size_t i = 0; i < arm.joint_indices.size(); ++i) {
        set_clamped_joint(arm.joint_indices[i], arm.home_positions[i]);
      }
    }
    for (const auto& g : grippers_) {
      apply_gripper_status_locked(g, 0.0);
    }
    for (const auto& [jidx, val] : extra_group_homes_) {
      set_clamped_joint(jidx, val);
    }
    for (const auto& [name, val] : initial_joints_) {
      const int jidx = kin_->joint_index(name);
      if (jidx >= 0) {
        set_clamped_joint(jidx, val);
      }
    }
  }

  void move_base_locked(double delta_yaw, double delta_pos, double delta_lateral) {
    const double half = 0.5 * delta_yaw;
    const PosePair delta{
        Eigen::Vector3d(delta_pos, delta_lateral, 0.0),
        Eigen::Vector4d(0.0, 0.0, std::sin(half), std::cos(half))};
    const PosePair next = compose_poses(kin_->base_control_pose(), delta);
    kin_->set_base_control_pose(next.first, next.second);
  }

  void update_base_velocity_locked(double now_mono) {
    const double dt = std::clamp(now_mono - base_update_stamp_, 0.0, 0.05);
    base_update_stamp_ = now_mono;
    if (now_mono - base_command_stamp_ > 0.2) {
      base_velocity_ = {0.0, 0.0, 0.0};
    }
    if (base_velocity_[0] != 0.0 || base_velocity_[1] != 0.0 || base_velocity_[2] != 0.0) {
      move_base_locked(base_velocity_[0] * dt, base_velocity_[1] * dt, base_velocity_[2] * dt);
    }
  }

  void on_tick() {
    const auto ros_stamp = now();
    const double mono_now = steady_seconds();

    sensor_msgs::msg::JointState js_msg;
    geometry_msgs::msg::PoseStamped base_msg;
    bool publish_base = false;
    bool hw_ready = true;
    std::string viewer_payload;

    {
      std::lock_guard<std::mutex> lk(mu_);
      update_base_velocity_locked(mono_now);

      const PosePair ctrl_pose = kin_->base_control_pose();
      if (pose_pair_finite(ctrl_pose)) {
        Eigen::Vector4d q = ctrl_pose.second.normalized();
        base_msg.header.stamp = ros_stamp;
        base_msg.header.frame_id = "world";
        base_msg.pose.position.x = ctrl_pose.first[0];
        base_msg.pose.position.y = ctrl_pose.first[1];
        base_msg.pose.position.z = ctrl_pose.first[2];
        base_msg.pose.orientation.x = q[0];
        base_msg.pose.orientation.y = q[1];
        base_msg.pose.orientation.z = q[2];
        base_msg.pose.orientation.w = q[3];
        publish_base = true;
      }

      js_msg.header.stamp = ros_stamp;
      js_msg.name = feedback_joint_names_;
      js_msg.position = kin_->all_dof_positions();
      js_msg.velocity.assign(js_msg.position.size(), 0.0);
      hw_ready = hardware_ready_;

      const bool viewer_enabled =
          opts_.stream_viewer ||
          (!opts_.viewer_demand_file.empty() && fs::is_regular_file(opts_.viewer_demand_file));
      if (viewer_enabled && mono_now >= next_viewer_frame_) {
        viewer_payload = build_viewer_frame_json_locked(mono_now, js_msg.name, js_msg.position);
        next_viewer_frame_ = mono_now + (1.0 / 30.0);
      }
    }

    if (publish_base) {
      base_pose_pub_->publish(base_msg);
    }
    joint_state_pub_->publish(js_msg);
    std_msgs::msg::Bool ready_msg;
    ready_msg.data = hw_ready;
    hardware_ready_pub_->publish(ready_msg);

    if (!viewer_payload.empty()) {
      emit_viewer_frame(viewer_payload);
    }
  }

  std::string build_viewer_frame_json_locked(
      double mono_now,
      const std::vector<std::string>& names,
      const std::vector<double>& positions) {
    const PosePair root_com = kin_->root_com_pose();
    const PosePair base_ctrl = kin_->base_control_pose();

    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(9);
    os << "{\"positions\":{";
    for (std::size_t i = 0; i < names.size() && i < positions.size(); ++i) {
      if (i > 0) os << ',';
      json_escape_string(os, names[i]);
      os << ':' << (std::isfinite(positions[i]) ? positions[i] : 0.0);
    }
    os << "},\"base_pose\":";
    json_append_pose(os, root_com);
    os << ",\"markers\":{\"base\":";
    json_append_pose(os, base_ctrl);

    for (std::size_t i = 0; i < arms_.size(); ++i) {
      const auto& arm = arms_[i];
      if (arm.ee_index >= -1) {
        os << ',';
        json_escape_string(os, "ee_actual_" + arm.side);
        os << ':';
        json_append_pose(os, kin_->link_pose(arm.ee_index));
      }
      if (has_target_ee_poses_ && i < target_ee_poses_.size()) {
        const PosePair arm_base =
            (arm.base_index != -1) ? kin_->link_pose(arm.base_index) : base_ctrl;
        const PosePair target_world =
            compose_poses(arm_base, pose_msg_to_pair(target_ee_poses_[i]));
        os << ',';
        json_escape_string(os, "ee_target_" + arm.side);
        os << ':';
        json_append_pose(os, target_world);
      }
    }

    bool wrote_camera_actual = false;
    const int cam_idx = kin_->link_index(camera_link_name_);
    if (cam_idx >= -1) {
      const PosePair cam_pose = (cam_idx != -1) ? kin_->link_pose(cam_idx) : root_com;
      os << ",\"camera_actual\":";
      json_append_pose(os, cam_pose);
      wrote_camera_actual = true;
    }

    if (head_tracking_poses_.has_value()) {
      if (mono_now - head_tracking_stamp_ <= 0.5) {
        if (!wrote_camera_actual) {
          os << ",\"camera_actual\":";
          json_append_pose(os, compose_poses(root_com, (*head_tracking_poses_)[0]));
        }
        os << ",\"camera_target\":";
        json_append_pose(os, compose_poses(root_com, (*head_tracking_poses_)[1]));
      } else {
        head_tracking_poses_.reset();
      }
    }

    os << "}}";
    return os.str();
  }

  void close_frame_socket() {
    if (frame_sock_fd_ >= 0) {
      ::close(frame_sock_fd_);
      frame_sock_fd_ = -1;
    }
  }

  void emit_viewer_frame(const std::string& payload) {
    if (opts_.viewer_frame_sock.empty()) {
      std::cout << "HC_SIMULATION_FRAME " << payload << std::endl;
      return;
    }
    if (frame_sock_fd_ < 0) {
      const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
      if (fd < 0) {
        return;
      }
      struct timeval tv {};
      tv.tv_sec = 0;
      tv.tv_usec = 50000;
      (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

      struct sockaddr_un addr {};
      addr.sun_family = AF_UNIX;
      if (opts_.viewer_frame_sock.size() >= sizeof(addr.sun_path)) {
        ::close(fd);
        return;
      }
      std::strncpy(addr.sun_path, opts_.viewer_frame_sock.c_str(), sizeof(addr.sun_path) - 1);
      if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return;
      }
      frame_sock_fd_ = fd;
    }

    const std::string line = payload + "\n";
    const char* ptr = line.data();
    std::size_t rem = line.size();
    while (rem > 0) {
      const ssize_t sent = ::send(frame_sock_fd_, ptr, rem, MSG_NOSIGNAL);
      if (sent <= 0) {
        close_frame_socket();
        return;
      }
      ptr += sent;
      rem -= static_cast<std::size_t>(sent);
    }
  }

  SimOptions opts_;
  fs::path profile_dir_;
  fs::path urdf_path_;
  YAML::Node configs_;
  YAML::Node teleop_config_;

  std::mutex mu_;
  std::unique_ptr<hc::v23::PinocchioKinematicsModel> kin_;
  std::string joint_index_order_ = "pybullet";
  std::string base_command_mode_ = "delta";
  std::string camera_link_name_ = "camera_head";
  bool has_fixed_link_ = false;
  bool unified_ = false;
  bool hardware_ready_ = true;

  std::unordered_map<std::string, double> initial_joints_;
  std::vector<int> feedback_joint_indices_;
  std::vector<std::string> feedback_joint_names_;
  std::vector<SimArmSpec> arms_;
  std::vector<SimGripperSpec> grippers_;
  std::vector<std::pair<int, double>> extra_group_homes_;
  std::vector<std::string> finger_topics_;

  std::array<double, 3> base_velocity_{0.0, 0.0, 0.0};
  double base_command_stamp_ = 0.0;
  double base_update_stamp_ = 0.0;

  bool has_target_ee_poses_ = false;
  std::vector<geometry_msgs::msg::Pose> target_ee_poses_;
  std::optional<std::array<PosePair, 2>> head_tracking_poses_;
  double head_tracking_stamp_ = 0.0;

  double next_viewer_frame_ = 0.0;
  int frame_sock_fd_ = -1;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr base_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hardware_ready_pub_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_finger_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr vr_joint_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr> extra_finger_subs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gripper_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr base_move_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr target_ee_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr head_tracking_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

SimOptions parse_cli(const std::vector<std::string>& args) {
  SimOptions opts;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string& a = args[i];
    if (a == "--profile" && i + 1 < args.size()) {
      opts.profile_arg = args[++i];
    } else if (a.rfind("--profile=", 0) == 0) {
      opts.profile_arg = a.substr(10);
    } else if (a == "--init_debug") {
      opts.init_debug = true;
    } else if (a == "--headless") {
      opts.headless = true;
    } else if (a == "--stream-viewer") {
      opts.stream_viewer = true;
    } else if (a == "--viewer-demand-file" && i + 1 < args.size()) {
      opts.viewer_demand_file = args[++i];
    } else if (a.rfind("--viewer-demand-file=", 0) == 0) {
      opts.viewer_demand_file = a.substr(21);
    } else if (a == "--viewer-frame-sock" && i + 1 < args.size()) {
      opts.viewer_frame_sock = args[++i];
    } else if (a.rfind("--viewer-frame-sock=", 0) == 0) {
      opts.viewer_frame_sock = a.substr(20);
    }
  }
  if (opts.profile_arg.empty()) {
    throw std::invalid_argument("--profile is required for hc_pinocchio_sim_node");
  }
  return opts;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::vector<std::string> non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
    const SimOptions opts = parse_cli(non_ros_args);

    const char* dom_env = std::getenv("ROS_DOMAIN_ID");
    const std::string dom_str = (dom_env != nullptr && *dom_env != '\0') ? dom_env : "0";
    const std::string lock_path =
        "/tmp/hc-pybullet-" + std::to_string(::getuid()) + "-" + dom_str + ".lock";
    const int sim_lock_fd = ::open(lock_path.c_str(), O_CREAT | O_APPEND | O_RDWR, 0666);
    if (sim_lock_fd < 0) {
      throw std::runtime_error("Unable to open domain lock file: " + lock_path);
    }
    if (::flock(sim_lock_fd, LOCK_EX | LOCK_NB) != 0) {
      ::close(sim_lock_fd);
      throw std::runtime_error(
          "Simulation is already running in this ROS domain; stop it before launching another model");
    }

    std::shared_ptr<PinocchioSimNode> node;
    {
      const int part_lock_fd =
          ::open("/tmp/hc_fastrtps_participant.lock", O_CREAT | O_RDWR, 0666);
      if (part_lock_fd >= 0) {
        (void)::flock(part_lock_fd, LOCK_EX);
      }
      rclcpp::init(argc, argv);
      node = std::make_shared<PinocchioSimNode>(opts);
      if (part_lock_fd >= 0) {
        (void)::flock(part_lock_fd, LOCK_UN);
        ::close(part_lock_fd);
      }
    }

    std::cout << "HC_SIMULATION_READY" << std::endl;
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    (void)::flock(sim_lock_fd, LOCK_UN);
    ::close(sim_lock_fd);
    return 0;
  } catch (const std::exception& exc) {
    std::cerr << "[hc_pinocchio_sim_node] Fatal error: " << exc.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
