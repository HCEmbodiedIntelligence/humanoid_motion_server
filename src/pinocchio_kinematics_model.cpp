#include "humanoid_motion_server/pinocchio_kinematics_model.hpp"
#include "humanoid_motion_server/pinocchio_ik_core.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace hc::v23 {

namespace {

struct XmlJointRecord {
  int xml_order = 0;
  std::string name;
  std::string type;
  std::string parent_link;
  std::string child_link;
  bool has_mimic = false;
  std::string axis_str = "1 0 0";
  std::string origin_xyz_str = "0 0 0";
  std::string origin_rpy_str = "0 0 0";
};

std::string strip_xml_comments(const std::string& xml) {
  std::string out;
  out.reserve(xml.size());
  std::size_t pos = 0;
  while (pos < xml.size()) {
    if (pos + 4 <= xml.size() && xml.compare(pos, 4, "<!--") == 0) {
      const std::size_t end = xml.find("-->", pos + 4);
      if (end == std::string::npos) {
        break;
      }
      pos = end + 3;
      continue;
    }
    out.push_back(xml[pos++]);
  }
  return out;
}

std::string extract_xml_attr(const std::string& tag, const std::string& attr_name) {
  std::size_t search_from = 0;
  while (search_from < tag.size()) {
    const std::size_t pos = tag.find(attr_name, search_from);
    if (pos == std::string::npos) {
      return {};
    }
    if (pos > 0) {
      const char prev = tag[pos - 1];
      if (std::isalnum(static_cast<unsigned char>(prev)) || prev == '_' || prev == '-' || prev == ':') {
        search_from = pos + attr_name.size();
        continue;
      }
    }
    std::size_t eq = pos + attr_name.size();
    while (eq < tag.size() && std::isspace(static_cast<unsigned char>(tag[eq]))) {
      ++eq;
    }
    if (eq >= tag.size() || tag[eq] != '=') {
      search_from = eq;
      continue;
    }
    ++eq;
    while (eq < tag.size() && std::isspace(static_cast<unsigned char>(tag[eq]))) {
      ++eq;
    }
    if (eq >= tag.size() || (tag[eq] != '"' && tag[eq] != '\'')) {
      search_from = eq;
      continue;
    }
    const char quote = tag[eq++];
    const std::size_t close_q = tag.find(quote, eq);
    if (close_q == std::string::npos) {
      return {};
    }
    return tag.substr(eq, close_q - eq);
  }
  return {};
}

std::vector<XmlJointRecord> parse_urdf_xml_joints(const std::filesystem::path& urdf_path) {
  std::ifstream ifs(urdf_path);
  if (!ifs) {
    throw std::invalid_argument("Unable to open URDF file: " + urdf_path.string());
  }
  std::ostringstream buffer;
  buffer << ifs.rdbuf();
  const std::string clean = strip_xml_comments(buffer.str());

  std::vector<XmlJointRecord> records;
  std::size_t pos = 0;
  int order = 0;
  while (pos < clean.size()) {
    const std::size_t jstart = clean.find("<joint", pos);
    if (jstart == std::string::npos) {
      break;
    }
    const char after = (jstart + 6 < clean.size()) ? clean[jstart + 6] : '\0';
    if (!std::isspace(static_cast<unsigned char>(after)) && after != '>') {
      pos = jstart + 6;
      continue;
    }
    const std::size_t open_end = clean.find('>', jstart + 6);
    if (open_end == std::string::npos) {
      break;
    }
    const std::string open_tag = clean.substr(jstart, open_end - jstart + 1);
    if (open_end > jstart && clean[open_end - 1] == '/') {
      pos = open_end + 1;
      continue;
    }
    const std::size_t jclose = clean.find("</joint>", open_end + 1);
    if (jclose == std::string::npos) {
      break;
    }
    const std::string body = clean.substr(open_end + 1, jclose - (open_end + 1));

    XmlJointRecord rec;
    rec.xml_order = order++;
    rec.name = extract_xml_attr(open_tag, "name");
    rec.type = extract_xml_attr(open_tag, "type");

    auto find_subtag = [&body](const std::string& tag_prefix) -> std::string {
      std::size_t p = 0;
      while (p < body.size()) {
        const std::size_t s = body.find("<" + tag_prefix, p);
        if (s == std::string::npos) return {};
        const char ch = (s + 1 + tag_prefix.size() < body.size())
                            ? body[s + 1 + tag_prefix.size()]
                            : '\0';
        if (!std::isspace(static_cast<unsigned char>(ch)) && ch != '/' && ch != '>') {
          p = s + 1 + tag_prefix.size();
          continue;
        }
        const std::size_t e = body.find('>', s);
        if (e == std::string::npos) return {};
        return body.substr(s, e - s + 1);
      }
      return {};
    };

    const std::string parent_tag = find_subtag("parent");
    const std::string child_tag = find_subtag("child");
    const std::string mimic_tag = find_subtag("mimic");
    const std::string axis_tag = find_subtag("axis");
    const std::string origin_tag = find_subtag("origin");

    rec.parent_link = extract_xml_attr(parent_tag, "link");
    rec.child_link = extract_xml_attr(child_tag, "link");
    rec.has_mimic = !mimic_tag.empty();
    if (!axis_tag.empty()) {
      const std::string ax = extract_xml_attr(axis_tag, "xyz");
      if (!ax.empty()) rec.axis_str = ax;
    }
    if (!origin_tag.empty()) {
      const std::string ox = extract_xml_attr(origin_tag, "xyz");
      const std::string orpy = extract_xml_attr(origin_tag, "rpy");
      if (!ox.empty()) rec.origin_xyz_str = ox;
      if (!orpy.empty()) rec.origin_rpy_str = orpy;
    }

    if (!rec.name.empty() && !rec.parent_link.empty() && !rec.child_link.empty()) {
      records.push_back(std::move(rec));
    }
    pos = jclose + 8;
  }
  return records;
}

bool parse_three_doubles(const std::string& text, std::array<double, 3>& out) {
  std::istringstream iss(text);
  double a = 0.0, b = 0.0, c = 0.0;
  std::string extra;
  if (!(iss >> a >> b >> c) || (iss >> extra)) {
    return false;
  }
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c)) {
    return false;
  }
  out = {a, b, c};
  return true;
}

Eigen::Vector4d normalize_quat_xyzw(const Eigen::Vector4d& q) {
  const double n = q.norm();
  if (!std::isfinite(n) || n < 1e-12) {
    throw std::invalid_argument("invalid quaternion");
  }
  return q / n;
}

Eigen::Vector4d quat_mul_xyzw(const Eigen::Vector4d& l, const Eigen::Vector4d& r) {
  const Eigen::Vector4d ln = normalize_quat_xyzw(l);
  const Eigen::Vector4d rn = normalize_quat_xyzw(r);
  const double x1 = ln[0], y1 = ln[1], z1 = ln[2], w1 = ln[3];
  const double x2 = rn[0], y2 = rn[1], z2 = rn[2], w2 = rn[3];
  Eigen::Vector4d prod(
      w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
      w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
      w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
      w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2);
  return normalize_quat_xyzw(prod);
}

pinocchio::SE3 pose_to_se3(const Eigen::Vector3d& position,
                           const Eigen::Vector4d& orientation_xyzw) {
  const Eigen::Vector4d q = normalize_quat_xyzw(orientation_xyzw);
  const Eigen::Matrix3d rot = quaternion_to_rotation(q[0], q[1], q[2], q[3]);
  return pinocchio::SE3(rot, position);
}

std::pair<Eigen::Vector3d, Eigen::Vector4d> se3_to_pose(const pinocchio::SE3& m) {
  return {m.translation(), rotation_to_quaternion_xyzw(m.rotation())};
}

}  // namespace

Eigen::Vector4d rotation_to_quaternion_xyzw(const Eigen::Matrix3d& r) {
  const double r00 = r(0, 0), r01 = r(0, 1), r02 = r(0, 2);
  const double r10 = r(1, 0), r11 = r(1, 1), r12 = r(1, 2);
  const double r20 = r(2, 0), r21 = r(2, 1), r22 = r(2, 2);
  const double trace = r00 + r11 + r22;
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (r21 - r12) / s;
    y = (r02 - r20) / s;
    z = (r10 - r01) / s;
  } else if (r00 > r11 && r00 > r22) {
    const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
    w = (r21 - r12) / s;
    x = 0.25 * s;
    y = (r01 + r10) / s;
    z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
    w = (r02 - r20) / s;
    x = (r01 + r10) / s;
    y = 0.25 * s;
    z = (r12 + r21) / s;
  } else {
    const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
    w = (r10 - r01) / s;
    x = (r02 + r20) / s;
    y = (r12 + r21) / s;
    z = 0.25 * s;
  }
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (norm <= 1e-12) {
    return Eigen::Vector4d(0.0, 0.0, 0.0, 1.0);
  }
  return Eigen::Vector4d(x / norm, y / norm, z / norm, w / norm);
}

Eigen::Vector3d quat_orientation_error_xyzw(const Eigen::Vector4d& target_xyzw,
                                            const Eigen::Vector4d& current_xyzw) {
  const Eigen::Vector4d cur_n = normalize_quat_xyzw(current_xyzw);
  const Eigen::Vector4d cur_inv(-cur_n[0], -cur_n[1], -cur_n[2], cur_n[3]);
  Eigen::Vector4d diff = quat_mul_xyzw(target_xyzw, cur_inv);
  if (diff[3] < 0.0) {
    diff = -diff;
  }
  const double vnorm = diff.head<3>().norm();
  if (vnorm < 1e-9) {
    return Eigen::Vector3d::Zero();
  }
  const double angle = 2.0 * std::atan2(vnorm, diff[3]);
  return diff.head<3>() * (angle / vnorm);
}

PinocchioKinematicsModel::PinocchioKinematicsModel(
    const std::filesystem::path& urdf_path,
    const Eigen::Vector3d& base_position,
    const Eigen::Vector4d& base_orientation_xyzw) {
  const auto resolved = std::filesystem::weakly_canonical(urdf_path);
  if (!std::filesystem::is_regular_file(resolved)) {
    throw std::invalid_argument("URDF file does not exist: " + urdf_path.string());
  }

  auto urdf_model = ::urdf::parseURDFFile(resolved.string());
  if (!urdf_model || !urdf_model->getRoot()) {
    throw std::invalid_argument("Failed to parse URDF model: " + resolved.string());
  }

  pinocchio::urdf::buildModel(resolved.string(), model_);
  data_ = pinocchio::Data(model_);
  scratch_data_ = pinocchio::Data(model_);
  q_ = pinocchio::neutral(model_);
  jac_buf_.resize(6, model_.nv);

  world_urdf_root_ = pose_to_se3(base_position, base_orientation_xyzw);

  const auto root_link = urdf_model->getRoot();
  base_link_name_ = root_link->name;
  link_by_name_[base_link_name_] = -1;

  if (root_link->inertial != nullptr) {
    const auto& p = root_link->inertial->origin;
    Eigen::Quaterniond q_in(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z);
    if (q_in.squaredNorm() > 1e-18) {
      q_in.normalize();
    } else {
      q_in = Eigen::Quaterniond::Identity();
    }
    root_inertial_ = pinocchio::SE3(
        q_in.toRotationMatrix(),
        Eigen::Vector3d(p.position.x, p.position.y, p.position.z));
  }
  if (root_link->collision != nullptr || !root_link->collision_array.empty()) {
    collision_link_indices_.push_back(-1);
  }

  const auto xml_joints = parse_urdf_xml_joints(resolved);
  std::unordered_map<std::string, std::vector<const XmlJointRecord*>> children_by_parent;
  for (const auto& rec : xml_joints) {
    children_by_parent[rec.parent_link].push_back(&rec);
  }

  joints_.reserve(xml_joints.size());
  int next_dof = 0;

  auto visit_dfs = [&](auto& self, const std::string& parent_link_name, int parent_idx) -> void {
    auto it = children_by_parent.find(parent_link_name);
    if (it == children_by_parent.end()) {
      return;
    }
    for (const XmlJointRecord* rec : it->second) {
      const int idx = static_cast<int>(joints_.size());
      DfsJointMetadata meta;
      meta.index = idx;
      meta.joint_name = rec->name;
      meta.child_link_name = rec->child_link;
      meta.parent_link_index = parent_idx;

      const auto uj = urdf_model->getJoint(rec->name);
      if (!uj) {
        throw std::invalid_argument("Joint missing from parsed URDF tree: " + rec->name);
      }

      switch (uj->type) {
        case ::urdf::Joint::REVOLUTE:
          meta.joint_type = 0;
          meta.is_fixed = false;
          meta.is_continuous = false;
          if (uj->limits != nullptr) {
            meta.lower = uj->limits->lower;
            meta.upper = uj->limits->upper;
            meta.max_force = uj->limits->effort;
            meta.max_velocity = uj->limits->velocity;
          }
          break;
        case ::urdf::Joint::CONTINUOUS:
          meta.joint_type = 0;
          meta.is_fixed = false;
          meta.is_continuous = true;
          meta.lower = 0.0;
          meta.upper = -1.0;
          if (uj->limits != nullptr) {
            meta.max_force = uj->limits->effort;
            meta.max_velocity = uj->limits->velocity;
          }
          break;
        case ::urdf::Joint::PRISMATIC:
          meta.joint_type = 1;
          meta.is_fixed = false;
          meta.is_continuous = false;
          if (uj->limits != nullptr) {
            meta.lower = uj->limits->lower;
            meta.upper = uj->limits->upper;
            meta.max_force = uj->limits->effort;
            meta.max_velocity = uj->limits->velocity;
          }
          break;
        case ::urdf::Joint::FLOATING:
          meta.joint_type = 2;
          meta.is_fixed = false;
          break;
        case ::urdf::Joint::PLANAR:
          meta.joint_type = 3;
          meta.is_fixed = false;
          break;
        case ::urdf::Joint::FIXED:
        default:
          meta.joint_type = 4;
          meta.is_fixed = true;
          break;
      }

      if (!meta.is_fixed) {
        const pinocchio::JointIndex pjid = model_.getJointId(meta.joint_name);
        if (pjid == 0 || pjid >= model_.joints.size()) {
          throw std::invalid_argument("Active joint missing from Pinocchio model: " + meta.joint_name);
        }
        const auto& pj = model_.joints[pjid];
        meta.pin_joint_id = pjid;
        meta.idx_q = pj.idx_q();
        meta.nq = pj.nq();
        meta.idx_v = pj.idx_v();
        meta.dof_index = next_dof++;
        dof_joint_indices_.push_back(idx);
        dof_positions_.push_back(0.0);
      }

      const pinocchio::FrameIndex fid = model_.getFrameId(meta.child_link_name);
      if (fid >= model_.frames.size()) {
        throw std::invalid_argument("Link frame missing from Pinocchio model: " + meta.child_link_name);
      }
      meta.link_frame_id = fid;

      const auto clink = urdf_model->getLink(meta.child_link_name);
      if (clink && (clink->collision != nullptr || !clink->collision_array.empty())) {
        collision_link_indices_.push_back(idx);
      }

      joint_by_name_[meta.joint_name] = idx;
      link_by_name_[meta.child_link_name] = idx;
      urdf_order_to_dfs_[rec->xml_order] = idx;
      joints_.push_back(meta);

      self(self, rec->child_link, idx);
    }
  };

  visit_dfs(visit_dfs, base_link_name_, -1);
}

int PinocchioKinematicsModel::joint_index(const std::string& name) const {
  auto it = joint_by_name_.find(name);
  return (it != joint_by_name_.end()) ? it->second : -2;
}

int PinocchioKinematicsModel::link_index(const std::string& name) const {
  auto it = link_by_name_.find(name);
  return (it != link_by_name_.end()) ? it->second : -2;
}

void PinocchioKinematicsModel::set_base_control_pose(
    const Eigen::Vector3d& position,
    const Eigen::Vector4d& orientation_xyzw) {
  world_urdf_root_ = pose_to_se3(position, orientation_xyzw);
}

void PinocchioKinematicsModel::set_root_com_pose(
    const Eigen::Vector3d& position,
    const Eigen::Vector4d& orientation_xyzw) {
  const pinocchio::SE3 com = pose_to_se3(position, orientation_xyzw);
  world_urdf_root_ = com * root_inertial_.inverse();
}

std::pair<Eigen::Vector3d, Eigen::Vector4d>
PinocchioKinematicsModel::base_control_pose() const {
  return se3_to_pose(world_urdf_root_);
}

std::pair<Eigen::Vector3d, Eigen::Vector4d>
PinocchioKinematicsModel::root_com_pose() const {
  return se3_to_pose(world_urdf_root_ * root_inertial_);
}

std::pair<Eigen::Vector3d, Eigen::Vector4d>
PinocchioKinematicsModel::root_inertial_offset() const {
  return se3_to_pose(root_inertial_);
}

void PinocchioKinematicsModel::apply_dof_to_q(const DfsJointMetadata& meta,
                                              double value,
                                              Eigen::VectorXd& q_vec) const {
  if (meta.nq == 1) {
    q_vec[meta.idx_q] = value;
  } else if (meta.nq == 2) {
    q_vec[meta.idx_q] = std::cos(value);
    q_vec[meta.idx_q + 1] = std::sin(value);
  }
}

void PinocchioKinematicsModel::set_joint_by_index(int joint_idx, double position) {
  if (joint_idx < 0 || joint_idx >= static_cast<int>(joints_.size())) {
    return;
  }
  const auto& meta = joints_[joint_idx];
  if (meta.is_fixed || meta.dof_index < 0) {
    return;
  }
  if (!std::isfinite(position)) {
    throw std::invalid_argument("Non-finite joint position for " + meta.joint_name);
  }
  dof_positions_[meta.dof_index] = position;
  apply_dof_to_q(meta, position, q_);
  fk_dirty_ = true;
  jac_dirty_ = true;
}

void PinocchioKinematicsModel::set_joint_by_name(const std::string& name, double position) {
  auto it = joint_by_name_.find(name);
  if (it != joint_by_name_.end()) {
    set_joint_by_index(it->second, position);
  }
}

void PinocchioKinematicsModel::set_joints_by_indices(
    const std::vector<int>& indices,
    const std::vector<double>& positions) {
  if (indices.size() != positions.size()) {
    throw std::invalid_argument("Joint index/position size mismatch");
  }
  for (std::size_t i = 0; i < indices.size(); ++i) {
    set_joint_by_index(indices[i], positions[i]);
  }
}

double PinocchioKinematicsModel::get_joint_by_index(int joint_idx) const {
  if (joint_idx < 0 || joint_idx >= static_cast<int>(joints_.size())) {
    return 0.0;
  }
  const auto& meta = joints_[joint_idx];
  if (meta.is_fixed || meta.dof_index < 0) {
    return 0.0;
  }
  return dof_positions_[meta.dof_index];
}

std::vector<double> PinocchioKinematicsModel::get_joints_by_indices(
    const std::vector<int>& indices) const {
  std::vector<double> out;
  out.reserve(indices.size());
  for (int idx : indices) {
    out.push_back(get_joint_by_index(idx));
  }
  return out;
}

void PinocchioKinematicsModel::ensure_fk() {
  if (fk_dirty_) {
    pinocchio::forwardKinematics(model_, data_, q_);
    pinocchio::updateFramePlacements(model_, data_);
    fk_dirty_ = false;
  }
}

void PinocchioKinematicsModel::ensure_jacobians() {
  if (jac_dirty_) {
    pinocchio::computeJointJacobians(model_, data_, q_);
    pinocchio::updateFramePlacements(model_, data_);
    fk_dirty_ = false;
    jac_dirty_ = false;
  }
}

std::pair<Eigen::Vector3d, Eigen::Vector4d>
PinocchioKinematicsModel::link_pose(int link_index) {
  if (link_index == -1) {
    return se3_to_pose(world_urdf_root_);
  }
  if (link_index < 0 || link_index >= static_cast<int>(joints_.size())) {
    throw std::out_of_range("link_index out of range: " + std::to_string(link_index));
  }
  ensure_fk();
  const pinocchio::SE3 world_link =
      world_urdf_root_ * data_.oMf[joints_[link_index].link_frame_id];
  return se3_to_pose(world_link);
}

std::pair<Eigen::Vector3d, Eigen::Vector4d>
PinocchioKinematicsModel::link_pose_by_name(const std::string& link_name) {
  const int idx = link_index(link_name);
  if (idx < -1) {
    throw std::invalid_argument("Link not found in URDF: " + link_name);
  }
  return link_pose(idx);
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd>
PinocchioKinematicsModel::jacobian(
    int link_index,
    const std::optional<std::vector<double>>& dof_positions) {
  const int ndof = num_dofs();
  Eigen::MatrixXd lin = Eigen::MatrixXd::Zero(3, ndof);
  Eigen::MatrixXd ang = Eigen::MatrixXd::Zero(3, ndof);
  if (link_index == -1 || ndof == 0) {
    return {lin, ang};
  }
  if (link_index < 0 || link_index >= static_cast<int>(joints_.size())) {
    throw std::out_of_range("link_index out of range in jacobian: " + std::to_string(link_index));
  }

  pinocchio::Data* active_data = &data_;
  if (dof_positions.has_value()) {
    if (static_cast<int>(dof_positions->size()) != ndof) {
      throw std::invalid_argument("dof_positions length mismatch in jacobian");
    }
    Eigen::VectorXd q_tmp = pinocchio::neutral(model_);
    for (int d = 0; d < ndof; ++d) {
      apply_dof_to_q(joints_[dof_joint_indices_[d]], (*dof_positions)[d], q_tmp);
    }
    pinocchio::computeJointJacobians(model_, scratch_data_, q_tmp);
    pinocchio::updateFramePlacements(model_, scratch_data_);
    active_data = &scratch_data_;
  } else {
    ensure_jacobians();
  }

  jac_buf_.setZero();
  pinocchio::getFrameJacobian(
      model_, *active_data, joints_[link_index].link_frame_id,
      pinocchio::LOCAL_WORLD_ALIGNED, jac_buf_);

  // PyBullet calculateJacobian expresses linear/angular rows in the root COM frame:
  // R_com^T * (R_world_urdf_root * J_lwa) = R_root_inertial^T * J_lwa.
  const Eigen::Matrix3d urdf_to_com = root_inertial_.rotation().transpose();
  for (int col = 0; col < ndof; ++col) {
    const int v_idx = joints_[dof_joint_indices_[col]].idx_v;
    if (v_idx >= 0 && v_idx < model_.nv) {
      lin.col(col) = urdf_to_com * jac_buf_.block<3, 1>(0, v_idx);
      ang.col(col) = urdf_to_com * jac_buf_.block<3, 1>(3, v_idx);
    }
  }
  return {lin, ang};
}

WaistSolveResult PinocchioKinematicsModel::solve_waist(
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
    const Eigen::VectorXd& seed) {
  const int n_waist = static_cast<int>(waist_joint_indices.size());
  if (seed.size() != n_waist || lower_all.size() != n_waist || upper_all.size() != n_waist) {
    throw std::invalid_argument("Waist IK array size mismatch");
  }

  Eigen::VectorXd q(n_waist);
  for (int i = 0; i < n_waist; ++i) {
    double val = seed[i];
    if (lower_all[i] <= upper_all[i]) {
      val = std::clamp(val, lower_all[i], upper_all[i]);
    }
    q[i] = val;
  }

  std::vector<int> pitch_offsets;
  std::vector<int> pitch_v_indices;
  pitch_offsets.reserve(n_waist);
  pitch_v_indices.reserve(n_waist);
  for (int i = 0; i < n_waist; ++i) {
    if (yaw_offset.has_value() && i == *yaw_offset) {
      continue;
    }
    const int j_idx = waist_joint_indices[i];
    if (j_idx < 0 || j_idx >= static_cast<int>(joints_.size()) || joints_[j_idx].is_fixed) {
      throw std::invalid_argument("Invalid waist joint index in solve_waist");
    }
    pitch_offsets.push_back(i);
    pitch_v_indices.push_back(joints_[j_idx].idx_v);
  }

  const int n_pitch = static_cast<int>(pitch_offsets.size());
  if (q_home_pitch.size() != n_pitch) {
    throw std::invalid_argument("q_home_pitch size mismatch in solve_waist");
  }

  Eigen::VectorXd lower_p(n_pitch);
  Eigen::VectorXd upper_p(n_pitch);
  for (int k = 0; k < n_pitch; ++k) {
    lower_p[k] = lower_all[pitch_offsets[k]];
    upper_p[k] = upper_all[pitch_offsets[k]];
  }

  const double pnorm = pitch_axis_world.norm();
  if (!std::isfinite(pnorm) || pnorm < 1e-12) {
    throw std::invalid_argument("pitch_axis_world must be non-zero");
  }
  const Eigen::Vector3d pitch_axis = pitch_axis_world / pnorm;

  const Eigen::Matrix3d com_rotation = (world_urdf_root_ * root_inertial_).rotation();
  const Eigen::Vector3d fwd_axis = com_rotation.col(0);
  const Eigen::Vector3d up_axis(0.0, 0.0, 1.0);
  const Eigen::Matrix3d& world_urdf_rot = world_urdf_root_.rotation();

  auto apply_q = [&]() {
    for (int i = 0; i < n_waist; ++i) {
      set_joint_by_index(waist_joint_indices[i], q[i]);
    }
  };

  bool has_converged = false;
  Eigen::Vector3d final_pos = Eigen::Vector3d::Zero();
  Eigen::Vector4d final_ori(0.0, 0.0, 0.0, 1.0);
  Eigen::Vector3d final_rot_delta = Eigen::Vector3d::Zero();

  for (int iter = 0; iter < max_iterations; ++iter) {
    apply_q();
    auto [position, orientation] = link_pose(target_link_index);
    const Eigen::Vector3d rotation_delta =
        quat_orientation_error_xyzw(target_orientation_xyzw, orientation);

    double fwd_error = 0.0;
    double height_error = 0.0;
    double pitch_error = 0.0;
    Eigen::Vector4d error4 = Eigen::Vector4d::Zero();

    if (ik_mode == "3dof") {
      fwd_error = fwd_axis.dot(target_position - position);
      height_error = up_axis.dot(target_position - position);
      pitch_error = pitch_axis.dot(rotation_delta);
      if (std::abs(fwd_error) < 0.002 && std::abs(height_error) < 0.002 &&
          std::abs(pitch_error) < 0.002) {
        has_converged = true;
        final_pos = position;
        final_ori = orientation;
        final_rot_delta = rotation_delta;
        break;
      }
    } else if (ik_mode == "2dof") {
      height_error = target_position[2] - position[2];
      pitch_error = pitch_axis.dot(rotation_delta);
      if (std::abs(height_error) < 0.002 && std::abs(pitch_error) < 0.002) {
        has_converged = true;
        final_pos = position;
        final_ori = orientation;
        final_rot_delta = rotation_delta;
        break;
      }
    } else {
      error4.head<3>() = target_position - position;
      error4[3] = pitch_axis.dot(rotation_delta);
      if (error4.norm() < 0.002) {
        has_converged = true;
        final_pos = position;
        final_ori = orientation;
        final_rot_delta = rotation_delta;
        break;
      }
    }

    if (n_pitch == 0) {
      break;
    }

    ensure_jacobians();
    jac_buf_.setZero();
    if (target_link_index >= 0) {
      pinocchio::getFrameJacobian(
          model_, data_, joints_[target_link_index].link_frame_id,
          pinocchio::LOCAL_WORLD_ALIGNED, jac_buf_);
    }

    Eigen::MatrixXd linear_world(3, n_pitch);
    Eigen::MatrixXd angular_world(3, n_pitch);
    for (int k = 0; k < n_pitch; ++k) {
      const int v_idx = pitch_v_indices[k];
      linear_world.col(k) = world_urdf_rot * jac_buf_.block<3, 1>(0, v_idx);
      angular_world.col(k) = world_urdf_rot * jac_buf_.block<3, 1>(3, v_idx);
    }

    Eigen::VectorXd q_pitch(n_pitch);
    for (int k = 0; k < n_pitch; ++k) {
      q_pitch[k] = q[pitch_offsets[k]];
    }

    Eigen::VectorXd update = Eigen::VectorXd::Zero(n_pitch);
    const double damp_sq = damping * damping;
    if (ik_mode == "3dof") {
      Eigen::Vector3d err(fwd_error * fwd_weight, height_error, pitch_error);
      Eigen::MatrixXd mat(3, n_pitch);
      mat.row(0) = (fwd_axis.transpose() * linear_world) * fwd_weight;
      mat.row(1) = up_axis.transpose() * linear_world;
      mat.row(2) = pitch_axis.transpose() * angular_world;
      if (posture_gain > 0.0) {
        const Eigen::VectorXd posture = q_home_pitch - q_pitch;
        const Eigen::MatrixXd reg =
            mat.transpose() * mat +
            (damp_sq + posture_gain) * Eigen::MatrixXd::Identity(n_pitch, n_pitch);
        update = reg.ldlt().solve(mat.transpose() * err + posture_gain * posture);
      } else {
        const Eigen::Matrix3d reg = mat * mat.transpose() + damp_sq * Eigen::Matrix3d::Identity();
        update = mat.transpose() * reg.ldlt().solve(err);
      }
    } else if (ik_mode == "2dof") {
      Eigen::Vector2d err(height_error, pitch_error);
      Eigen::MatrixXd mat(2, n_pitch);
      mat.row(0) = linear_world.row(2);
      mat.row(1) = pitch_axis.transpose() * angular_world;
      const Eigen::Matrix2d reg = mat * mat.transpose() + damp_sq * Eigen::Matrix2d::Identity();
      const Eigen::MatrixXd pinv = mat.transpose() * reg.ldlt().solve(Eigen::Matrix2d::Identity());
      update = pinv * err;
      if (posture_gain > 0.0) {
        const Eigen::MatrixXd nullspace =
            Eigen::MatrixXd::Identity(n_pitch, n_pitch) - pinv * mat;
        const Eigen::VectorXd posture = q_home_pitch - q_pitch;
        update += nullspace * (posture * posture_gain);
      }
    } else {
      Eigen::MatrixXd mat(4, n_pitch);
      mat.topRows<3>() = linear_world;
      mat.row(3) = pitch_axis.transpose() * angular_world;
      const Eigen::Matrix4d reg = mat * mat.transpose() + damp_sq * Eigen::Matrix4d::Identity();
      update = mat.transpose() * reg.ldlt().solve(error4);
    }

    const double unorm = update.norm();
    if (unorm > max_update && unorm > 1e-12) {
      update *= (max_update / unorm);
    }

    double step_max = 0.0;
    for (int k = 0; k < n_pitch; ++k) {
      const double prev_val = q_pitch[k];
      double next_val = prev_val + update[k];
      if (lower_p[k] <= upper_p[k]) {
        next_val = std::clamp(next_val, lower_p[k], upper_p[k]);
      }
      step_max = std::max(step_max, std::abs(next_val - prev_val));
      q[pitch_offsets[k]] = next_val;
    }

    if (step_max < 1e-6) {
      if (step_max == 0.0) {
        has_converged = true;
        final_pos = position;
        final_ori = orientation;
        final_rot_delta = rotation_delta;
      }
      break;
    }
  }

  if (!has_converged) {
    apply_q();
    std::tie(final_pos, final_ori) = link_pose(target_link_index);
    final_rot_delta = quat_orientation_error_xyzw(target_orientation_xyzw, final_ori);
  }

  WaistSolveResult res;
  res.q = q;
  res.forward_error = std::abs(fwd_axis.dot(target_position - final_pos));
  res.lift_error = std::abs(target_position[2] - final_pos[2]);
  res.pitch_error = std::abs(pitch_axis.dot(final_rot_delta));
  return res;
}

PinocchioArmKinematics::PinocchioArmKinematics(
    const std::filesystem::path& urdf_path,
    const std::string& base_link,
    const std::vector<std::pair<std::string, std::string>>& arm_ee_links)
    : base_link_(base_link) {
  const auto resolved = std::filesystem::weakly_canonical(urdf_path);
  const auto xml_joints = parse_urdf_xml_joints(resolved);
  std::unordered_map<std::string, const XmlJointRecord*> by_child;
  for (const auto& rec : xml_joints) {
    by_child[rec.child_link] = &rec;
  }

  // Validate chains identically to Python UrdfArmKinematics before building Pinocchio model.
  std::unordered_map<std::string, std::vector<std::string>> active_names_by_side;
  for (const auto& [side, ee_link] : arm_ee_links) {
    std::vector<std::string> active_names;
    std::unordered_set<std::string> visited;
    std::string cursor = ee_link;
    while (cursor != base_link_) {
      if (visited.count(cursor) || by_child.find(cursor) == by_child.end()) {
        throw std::invalid_argument(ee_link + " is not a descendant of " + base_link_);
      }
      visited.insert(cursor);
      const XmlJointRecord* jrec = by_child.at(cursor);
      if ((jrec->type != "fixed" && jrec->type != "revolute" &&
           jrec->type != "continuous" && jrec->type != "prismatic") ||
          jrec->has_mimic) {
        throw std::invalid_argument("unsupported joint in arm chain: " + jrec->name);
      }
      std::array<double, 3> xyz{}, rpy{}, axis{};
      if (!parse_three_doubles(jrec->origin_xyz_str, xyz) ||
          !parse_three_doubles(jrec->origin_rpy_str, rpy) ||
          !parse_three_doubles(jrec->axis_str, axis)) {
        throw std::invalid_argument("invalid origin/axis on joint " + jrec->name);
      }
      if (jrec->type != "fixed") {
        const double anorm =
            std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
        if (anorm <= 1e-12) {
          throw std::invalid_argument("zero joint axis on " + jrec->name);
        }
        active_names.push_back(jrec->name);
      }
      cursor = jrec->parent_link;
    }
    std::reverse(active_names.begin(), active_names.end());
    active_names_by_side[side] = std::move(active_names);
  }

  pinocchio::urdf::buildModel(resolved.string(), model_);
  data_ = pinocchio::Data(model_);
  q_ = pinocchio::neutral(model_);
  jac_buf_.resize(6, model_.nv);

  base_frame_id_ = model_.getFrameId(base_link_);
  if (base_frame_id_ >= model_.frames.size()) {
    throw std::invalid_argument("base_link frame not found in URDF: " + base_link_);
  }

  for (const auto& [side, ee_link] : arm_ee_links) {
    ArmChainSpec spec;
    spec.side = side;
    spec.ee_link = ee_link;
    spec.ee_frame_id = model_.getFrameId(ee_link);
    if (spec.ee_frame_id >= model_.frames.size()) {
      throw std::invalid_argument("ee_link frame not found in URDF: " + ee_link);
    }
    for (const auto& jname : active_names_by_side[side]) {
      const pinocchio::JointIndex jid = model_.getJointId(jname);
      if (jid == 0 || jid >= model_.joints.size()) {
        throw std::invalid_argument("joint not found in Pinocchio model: " + jname);
      }
      const auto& pj = model_.joints[jid];
      spec.active_joints.push_back(
          ArmChainJointSlice{jname, pj.idx_q(), pj.nq(), pj.idx_v()});
    }
    chains_.emplace(side, std::move(spec));
  }
}

const ArmChainSpec* PinocchioArmKinematics::find_chain(const std::string& side) const {
  auto it = chains_.find(side);
  return (it != chains_.end()) ? &it->second : nullptr;
}

ArmFkTwistResult PinocchioArmKinematics::compute_fk_from_chain_q(
    const ArmChainSpec& chain, const double* chain_q) {
  for (std::size_t i = 0; i < chain.active_joints.size(); ++i) {
    const auto& js = chain.active_joints[i];
    const double val = chain_q[i];
    if (js.nq == 1) {
      q_[js.idx_q] = val;
    } else if (js.nq == 2) {
      q_[js.idx_q] = std::cos(val);
      q_[js.idx_q + 1] = std::sin(val);
    }
  }
  pinocchio::forwardKinematics(model_, data_, q_);
  pinocchio::updateFramePlacement(model_, data_, base_frame_id_);
  pinocchio::updateFramePlacement(model_, data_, chain.ee_frame_id);

  const pinocchio::SE3 rel = data_.oMf[base_frame_id_].actInv(data_.oMf[chain.ee_frame_id]);
  const Eigen::Vector4d quat = rotation_to_quaternion_xyzw(rel.rotation());

  ArmFkTwistResult out;
  out.position = {rel.translation()[0], rel.translation()[1], rel.translation()[2]};
  out.orientation_xyzw = {quat[0], quat[1], quat[2], quat[3]};
  return out;
}

ArmFkTwistResult PinocchioArmKinematics::compute_fk_and_twist_from_chain_qv(
    const ArmChainSpec& chain,
    const double* chain_q,
    const double* chain_v) {
  for (std::size_t i = 0; i < chain.active_joints.size(); ++i) {
    const auto& js = chain.active_joints[i];
    const double val = chain_q[i];
    if (js.nq == 1) {
      q_[js.idx_q] = val;
    } else if (js.nq == 2) {
      q_[js.idx_q] = std::cos(val);
      q_[js.idx_q + 1] = std::sin(val);
    }
  }

  pinocchio::computeJointJacobians(model_, data_, q_);
  pinocchio::updateFramePlacement(model_, data_, base_frame_id_);
  pinocchio::updateFramePlacement(model_, data_, chain.ee_frame_id);

  const pinocchio::SE3& world_base = data_.oMf[base_frame_id_];
  const pinocchio::SE3& world_ee = data_.oMf[chain.ee_frame_id];
  const pinocchio::SE3 rel = world_base.actInv(world_ee);
  const Eigen::Vector4d quat = rotation_to_quaternion_xyzw(rel.rotation());

  jac_buf_.setZero();
  pinocchio::getFrameJacobian(
      model_, data_, chain.ee_frame_id, pinocchio::LOCAL_WORLD_ALIGNED, jac_buf_);

  Eigen::Vector3d v_world = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_world = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < chain.active_joints.size(); ++i) {
    const double dq = chain_v[i];
    if (dq == 0.0) {
      continue;
    }
    const int v_idx = chain.active_joints[i].idx_v;
    v_world += dq * jac_buf_.block<3, 1>(0, v_idx);
    w_world += dq * jac_buf_.block<3, 1>(3, v_idx);
  }

  const Eigen::Matrix3d world_to_base = world_base.rotation().transpose();
  const Eigen::Vector3d v_base = world_to_base * v_world;
  const Eigen::Vector3d w_base = world_to_base * w_world;

  ArmFkTwistResult out;
  out.position = {rel.translation()[0], rel.translation()[1], rel.translation()[2]};
  out.orientation_xyzw = {quat[0], quat[1], quat[2], quat[3]};
  out.linear_velocity = {v_base[0], v_base[1], v_base[2]};
  out.angular_velocity = {w_base[0], w_base[1], w_base[2]};
  return out;
}

std::optional<ArmFkTwistResult> PinocchioArmKinematics::fk(
    const std::string& side,
    const std::unordered_map<std::string, double>& positions) {
  const ArmChainSpec* chain = find_chain(side);
  if (chain == nullptr) {
    return std::nullopt;
  }
  std::vector<double> q_vals(chain->active_joints.size(), 0.0);
  for (std::size_t i = 0; i < chain->active_joints.size(); ++i) {
    auto it = positions.find(chain->active_joints[i].name);
    if (it == positions.end() || !std::isfinite(it->second)) {
      return std::nullopt;
    }
    q_vals[i] = it->second;
  }
  return compute_fk_from_chain_q(*chain, q_vals.data());
}

std::optional<ArmFkTwistResult> PinocchioArmKinematics::fk_and_twist(
    const std::string& side,
    const std::unordered_map<std::string, double>& positions,
    const std::unordered_map<std::string, double>& velocities) {
  const ArmChainSpec* chain = find_chain(side);
  if (chain == nullptr) {
    return std::nullopt;
  }
  const std::size_t n = chain->active_joints.size();
  std::vector<double> q_vals(n, 0.0);
  std::vector<double> v_vals(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    const auto& jname = chain->active_joints[i].name;
    auto it = positions.find(jname);
    if (it == positions.end() || !std::isfinite(it->second)) {
      return std::nullopt;
    }
    q_vals[i] = it->second;
    auto vit = velocities.find(jname);
    if (vit != velocities.end() && std::isfinite(vit->second)) {
      v_vals[i] = vit->second;
    }
  }
  return compute_fk_and_twist_from_chain_qv(*chain, q_vals.data(), v_vals.data());
}

}  // namespace hc::v23
