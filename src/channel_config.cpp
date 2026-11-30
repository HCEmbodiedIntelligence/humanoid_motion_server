#include "humanoid_motion_server/channel_config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

namespace hc::motion {

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDegToRad = kPi / 180.0;

std::string to_lower(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return s;
}

std::string to_upper(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  }
  return s;
}

}  // namespace

bool ChannelConfig::is_vr_channel() const {
  if (!source.empty()) {
    return to_lower(source) == "vr";
  }
  return endpoint.find("/vr/") != std::string::npos ||
         name.rfind("vr_", 0) == 0;
}

bool RobotApiConfig::to_model(const std::string& name,
                              double value,
                              std::string& out_model_name,
                              double& out_model_value) const {
  if (!loaded) {
    out_model_name = name;
    out_model_value = value;
    return true;
  }
  auto pit = by_public.find(name);
  if (pit != by_public.end()) {
    out_model_name = pit->second.model_name;
    out_model_value = value * pit->second.scale + pit->second.offset;
    return true;
  }
  auto mit = by_model.find(name);
  if (mit != by_model.end()) {
    out_model_name = mit->second.model_name;
    out_model_value = value;
    return true;
  }
  return false;
}

bool RobotApiConfig::to_public(const std::string& model_name,
                               double model_value,
                               std::string& out_public_name,
                               double& out_public_value) const {
  if (!loaded) {
    out_public_name = model_name;
    out_public_value = model_value;
    return true;
  }
  auto mit = by_model.find(model_name);
  if (mit == by_model.end()) {
    return false;
  }
  out_public_name = mit->second.public_name;
  const double s = std::abs(mit->second.scale) > 1e-12 ? mit->second.scale : 1.0;
  out_public_value = (model_value - mit->second.offset) / s;
  return true;
}

std::vector<ChannelConfig> load_channels(const std::filesystem::path& config_path) {
  if (!std::filesystem::is_regular_file(config_path)) {
    throw std::runtime_error("channels config file not found: " + config_path.string());
  }
  const YAML::Node root = YAML::LoadFile(config_path.string());
  std::vector<ChannelConfig> channels;
  if (!root || !root["channels"] || !root["channels"].IsSequence()) {
    return channels;
  }
  for (const auto& item : root["channels"]) {
    if (!item.IsMap()) continue;
    ChannelConfig ch;
    ch.name = item["name"] ? item["name"].as<std::string>() : "";
    ch.kind = to_lower(item["kind"] ? item["kind"].as<std::string>() : "");
    ch.endpoint = item["endpoint"] ? item["endpoint"].as<std::string>() : "";
    ch.priority = item["priority"] ? item["priority"].as<int>() : 0;
    ch.group = item["group"] ? item["group"].as<std::string>() : "";
    ch.base_frame = item["base_frame"] ? item["base_frame"].as<std::string>() : "";
    ch.tip_frame = item["tip_frame"] ? item["tip_frame"].as<std::string>() : "";
    ch.fk_pose_topic =
        (item["fk_pose_topic"] && !item["fk_pose_topic"].IsNull())
            ? item["fk_pose_topic"].as<std::string>()
            : "";
    ch.source = (item["source"] && !item["source"].IsNull())
                    ? to_lower(item["source"].as<std::string>())
                    : "";
    if (!ch.endpoint.empty()) {
      channels.push_back(std::move(ch));
    }
  }
  return channels;
}

std::vector<ToolFrameConfig> load_tools(const std::filesystem::path& config_path) {
  std::vector<ToolFrameConfig> tools;
  if (config_path.empty() || !std::filesystem::is_regular_file(config_path)) {
    return tools;
  }
  const YAML::Node root = YAML::LoadFile(config_path.string());
  if (!root || !root["tools"] || !root["tools"].IsSequence()) {
    return tools;
  }
  for (const auto& item : root["tools"]) {
    if (!item.IsMap()) continue;
    ToolFrameConfig tc;
    tc.name = item["name"] ? item["name"].as<std::string>() : "";
    tc.parent_frame = item["parent_frame"] ? item["parent_frame"].as<std::string>() : "";
    tc.child_frame = item["child_frame"] ? item["child_frame"].as<std::string>() : tc.name;
    Eigen::Vector3d trans = Eigen::Vector3d::Zero();
    if (item["translation_m"] && item["translation_m"].IsSequence() &&
        item["translation_m"].size() == 3) {
      trans = Eigen::Vector3d(item["translation_m"][0].as<double>(),
                              item["translation_m"][1].as<double>(),
                              item["translation_m"][2].as<double>());
    }
    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
    if (item["rotation_xyzw"] && item["rotation_xyzw"].IsSequence() &&
        item["rotation_xyzw"].size() == 4) {
      rot = hc::v23::quaternion_to_rotation(
          item["rotation_xyzw"][0].as<double>(),
          item["rotation_xyzw"][1].as<double>(),
          item["rotation_xyzw"][2].as<double>(),
          item["rotation_xyzw"][3].as<double>());
    }
    tc.placement = pinocchio::SE3(rot, trans);
    if (!tc.parent_frame.empty() && !tc.child_frame.empty()) {
      tools.push_back(std::move(tc));
    }
  }
  return tools;
}

RobotApiConfig load_robot_api(const std::filesystem::path& config_path) {
  RobotApiConfig out;
  if (config_path.empty() || !std::filesystem::is_regular_file(config_path)) {
    return out;
  }
  const YAML::Node root = YAML::LoadFile(config_path.string());
  if (!root || !root.IsMap()) {
    return out;
  }
  out.loaded = true;
  if (root["profile_id"] && root["profile_id"].IsScalar()) {
    out.profile_id = root["profile_id"].as<std::string>();
  }
  if (root["joints"] && root["joints"].IsSequence()) {
    for (const auto& item : root["joints"]) {
      if (!item.IsMap()) continue;
      JointMapping jm;
      jm.model_name = item["model_name"] ? item["model_name"].as<std::string>() : "";
      jm.public_name = item["public_name"] ? item["public_name"].as<std::string>() : jm.model_name;
      jm.scale = item["scale"] ? item["scale"].as<double>() : 1.0;
      jm.offset = item["offset"] ? item["offset"].as<double>() : 0.0;
      if (item["model_lower"] && !item["model_lower"].IsNull()) {
        jm.model_lower = item["model_lower"].as<double>();
      }
      if (item["model_upper"] && !item["model_upper"].IsNull()) {
        jm.model_upper = item["model_upper"].as<double>();
      }
      if (!jm.model_name.empty()) {
        out.by_model[jm.model_name] = jm;
        out.by_public[jm.public_name] = jm;
      }
    }
  }
  if (root["groups"] && root["groups"].IsMap()) {
    for (const auto& kv : root["groups"]) {
      if (!kv.second.IsSequence()) continue;
      std::vector<std::string> names;
      for (const auto& j : kv.second) {
        names.push_back(j.as<std::string>());
      }
      out.groups[kv.first.as<std::string>()] = std::move(names);
    }
  }
  return out;
}

SolverTuningConfig load_solver_tuning(
    const std::filesystem::path& sdk_config_path,
    const std::filesystem::path& controller_v23_path) {
  SolverTuningConfig cfg;

  // 1. Optional sdk.yaml (degrees/mm conventions used by RobotApiProfile.write_runtime)
  if (!sdk_config_path.empty() && std::filesystem::is_regular_file(sdk_config_path)) {
    const YAML::Node sdk = YAML::LoadFile(sdk_config_path.string());
    if (sdk && sdk.IsMap()) {
      std::unordered_map<std::string, std::vector<std::string>> sdk_groups;
      if (sdk["joint_groups"] && sdk["joint_groups"].IsMap()) {
        for (const auto& kv : sdk["joint_groups"]) {
          if (!kv.second.IsSequence()) continue;
          std::vector<std::string> names;
          for (const auto& item : kv.second) {
            names.push_back(item.as<std::string>());
          }
          sdk_groups[kv.first.as<std::string>()] = std::move(names);
        }
      }

      if (sdk["planning"] && sdk["planning"]["ik"] && sdk["planning"]["ik"]["placo"]) {
        const auto placo = sdk["planning"]["ik"]["placo"];
        if (placo["frame_position_weight"]) {
          cfg.frame_position_cost = std::max(1.0, placo["frame_position_weight"].as<double>() * 10.0);
        }
        if (placo["frame_orientation_weight"]) {
          cfg.frame_orientation_cost = std::max(0.1, placo["frame_orientation_weight"].as<double>());
        }
        if (placo["regularization_task_weight"]) {
          cfg.damping = std::max(1e-4, placo["regularization_task_weight"].as<double>() * 10.0);
        }
        if (placo["enable_joint_task"]) {
          cfg.enable_joint_posture_task = placo["enable_joint_task"].as<bool>();
        }
      }

      if (sdk["execution"] && sdk["execution"]["initial_state"] &&
          sdk["execution"]["initial_state"]["joint_groups"]) {
        const auto init_groups = sdk["execution"]["initial_state"]["joint_groups"];
        if (init_groups.IsMap()) {
          for (const auto& kv : init_groups) {
            const std::string gname = kv.first.as<std::string>();
            auto git = sdk_groups.find(gname);
            if (git == sdk_groups.end() || !kv.second.IsSequence()) continue;
            const auto& jnames = git->second;
            for (std::size_t i = 0; i < jnames.size() && i < kv.second.size(); ++i) {
              // sdk.yaml stores angles in degrees
              cfg.initial_joints[jnames[i]] = kv.second[i].as<double>() * kDegToRad;
            }
          }
        }
      }

      if (sdk["rmp"] && sdk["rmp"]["groups"] && sdk["rmp"]["groups"].IsMap()) {
        for (const auto& kv : sdk["rmp"]["groups"]) {
          const std::string gname = kv.first.as<std::string>();
          auto git = sdk_groups.find(gname);
          if (git == sdk_groups.end() || !kv.second.IsMap()) continue;
          const auto& jnames = git->second;
          if (kv.second["joint_max_velocity"] && kv.second["joint_max_velocity"].IsSequence()) {
            const auto vels = kv.second["joint_max_velocity"];
            for (std::size_t i = 0; i < jnames.size() && i < vels.size(); ++i) {
              const double v_rad = vels[i].as<double>() * kDegToRad;
              if (std::isfinite(v_rad) && v_rad > 0.0) {
                cfg.joint_max_velocity_rad_s[jnames[i]] = v_rad;
              }
            }
          }
          if (kv.second["joint_max_acceleration"] && kv.second["joint_max_acceleration"].IsSequence()) {
            const auto accs = kv.second["joint_max_acceleration"];
            for (std::size_t i = 0; i < jnames.size() && i < accs.size(); ++i) {
              const double a_rad = accs[i].as<double>() * kDegToRad;
              if (std::isfinite(a_rad) && a_rad > 0.0) {
                cfg.joint_max_acceleration_rad_s2[jnames[i]] = a_rad;
              }
            }
          }
        }
      }
    }
  }

  // 2. Optional controller_v23.yml overrides (exact posture preference, weights, AxisTask, accel limits)
  if (!controller_v23_path.empty() &&
      std::filesystem::is_regular_file(controller_v23_path)) {
    const YAML::Node v23 = YAML::LoadFile(controller_v23_path.string());
    if (v23 && v23.IsMap()) {
      if (v23["control"] && v23["control"].IsMap()) {
        const auto ctrl = v23["control"];
        if (ctrl["damping"]) {
          cfg.damping = ctrl["damping"].as<double>();
        }
        if (ctrl["joints_init"] && ctrl["joints_init"].IsMap()) {
          for (const auto& kv : ctrl["joints_init"]) {
            cfg.initial_joints[kv.first.as<std::string>()] = kv.second.as<double>();
          }
        }
      }
      if (v23["task"] && v23["task"].IsMap()) {
        const auto tasks = v23["task"];
        if (tasks["pose"] && tasks["pose"].IsSequence() && tasks["pose"].size() > 0) {
          const auto first = tasks["pose"][0];
          if (first.IsSequence() && first.size() >= 4) {
            cfg.frame_position_cost = first[1].as<double>();
            cfg.frame_orientation_cost = first[2].as<double>();
            cfg.frame_gain = first[3].as<double>();
          }
        }
        if (tasks["axis"] && tasks["axis"].IsSequence()) {
          for (const auto& item : tasks["axis"]) {
            if (!item.IsSequence() || item.size() < 4) continue;
            const auto pair = item[0];
            if (!pair.IsSequence() || pair.size() != 2) continue;
            hc::v23::AxisTaskSpec ax;
            ax.root = pair[0].as<std::string>();
            ax.frame = pair[1].as<std::string>();
            const std::string axis = to_upper(item[1].as<std::string>());
            if (axis == "X") ax.axis_index = 0;
            else if (axis == "Y") ax.axis_index = 1;
            else if (axis == "Z") ax.axis_index = 2;
            else continue;
            ax.cost = item[2].as<double>();
            ax.gain = item[3].as<double>();
            cfg.extra_axis_tasks.push_back(std::move(ax));
          }
        }
        if (tasks["joint"] && tasks["joint"].IsSequence()) {
          for (const auto& item : tasks["joint"]) {
            if (!item.IsSequence() || item.size() < 3) continue;
            hc::v23::JointTaskSpec jt;
            for (const auto& jn : item[0]) {
              jt.joint_names.push_back(jn.as<std::string>());
            }
            jt.cost = item[1].as<double>();
            jt.gain = item[2].as<double>();
            if (item.size() >= 4 && item[3].IsSequence()) {
              for (const auto& v : item[3]) {
                jt.target.push_back(v.as<double>());
              }
              jt.has_target = (jt.target.size() == jt.joint_names.size());
            } else {
              bool all_found = !jt.joint_names.empty();
              for (const auto& n : jt.joint_names) {
                auto it = cfg.initial_joints.find(n);
                if (it == cfg.initial_joints.end()) {
                  all_found = false;
                  break;
                }
                jt.target.push_back(it->second);
              }
              jt.has_target = all_found;
            }
            if (jt.has_target) {
              cfg.extra_joint_tasks.push_back(std::move(jt));
            }
          }
        }
      }
      if (v23["model"] && v23["model"]["free_joints"] && v23["model"]["free_joints"].IsSequence() &&
          v23["limit"] && v23["limit"].IsMap()) {
        std::vector<std::string> fj;
        for (const auto& n : v23["model"]["free_joints"]) {
          fj.push_back(n.as<std::string>());
        }
        const auto lim = v23["limit"];
        if (lim["velocity"] && lim["velocity"].IsSequence()) {
          for (std::size_t i = 0; i < fj.size() && i < lim["velocity"].size(); ++i) {
            const double v = lim["velocity"][i].as<double>() * kDegToRad;
            if (std::isfinite(v) && v > 0.0) {
              cfg.joint_max_velocity_rad_s[fj[i]] = v;
            }
          }
        }
        if (lim["acceleration_rad_s2"]) {
          const auto acc = lim["acceleration_rad_s2"];
          if (acc.IsScalar()) {
            const double a = acc.as<double>();
            if (std::isfinite(a) && a > 0.0) {
              for (const auto& name : fj) {
                cfg.joint_max_acceleration_rad_s2[name] = a;
              }
            }
          } else if (acc.IsSequence()) {
            for (std::size_t i = 0; i < fj.size() && i < acc.size(); ++i) {
              const double a = acc[i].as<double>();
              if (std::isfinite(a) && a > 0.0) {
                cfg.joint_max_acceleration_rad_s2[fj[i]] = a;
              }
            }
          }
        }
      }
    }
  }

  return cfg;
}

}  // namespace hc::motion

