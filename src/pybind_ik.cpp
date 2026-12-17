#include "humanoid_motion_server/pinocchio_ik_core.hpp"
#include "humanoid_motion_server/pinocchio_kinematics_model.hpp"

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <unordered_map>
#include <vector>

namespace py = pybind11;

namespace {

class PyPinocchioArmKinematics {
 public:
  PyPinocchioArmKinematics(
      const std::string& urdf_path,
      const std::string& base_link,
      const std::unordered_map<std::string, std::string>& arm_ee_links)
      : core_(urdf_path, base_link, to_pairs(arm_ee_links)) {
    for (const auto& [side, spec] : core_.chains()) {
      std::vector<py::str> py_keys;
      py_keys.reserve(spec.active_joints.size());
      for (const auto& js : spec.active_joints) {
        py_keys.emplace_back(js.name);
      }
      py_keys_by_side_.emplace(side, std::move(py_keys));
    }
  }

  const std::string& base_link() const { return core_.base_link(); }

  py::dict required_joints() const {
    py::dict d;
    for (const auto& [side, spec] : core_.chains()) {
      py::tuple tup(spec.active_joints.size());
      for (std::size_t i = 0; i < spec.active_joints.size(); ++i) {
        tup[i] = py::str(spec.active_joints[i].name);
      }
      d[py::str(side)] = tup;
    }
    return d;
  }

  py::object fk(const std::string& side, const py::dict& positions) {
    const auto* chain = core_.find_chain(side);
    if (chain == nullptr) {
      return py::none();
    }
    const auto& py_keys = py_keys_by_side_.at(side);
    const std::size_t n = py_keys.size();
    thread_local std::vector<double> q_buf;
    q_buf.resize(n);

    PyObject* pos_obj = positions.ptr();
    for (std::size_t i = 0; i < n; ++i) {
      PyObject* item = PyDict_GetItem(pos_obj, py_keys[i].ptr());
      if (item == nullptr || item == Py_None) {
        return py::none();
      }
      const double val = PyFloat_AsDouble(item);
      if (val == -1.0 && PyErr_Occurred()) {
        PyErr_Clear();
        return py::none();
      }
      if (!std::isfinite(val)) {
        return py::none();
      }
      q_buf[i] = val;
    }

    const auto res = core_.compute_fk_from_chain_q(*chain, q_buf.data());
    return py::make_tuple(
        py::make_tuple(res.position[0], res.position[1], res.position[2]),
        py::make_tuple(res.orientation_xyzw[0], res.orientation_xyzw[1],
                       res.orientation_xyzw[2], res.orientation_xyzw[3]));
  }

  py::object fk_and_twist(const std::string& side,
                          const py::dict& positions,
                          const py::object& velocities_obj) {
    const auto* chain = core_.find_chain(side);
    if (chain == nullptr) {
      return py::none();
    }
    const auto& py_keys = py_keys_by_side_.at(side);
    const std::size_t n = py_keys.size();
    thread_local std::vector<double> q_buf;
    thread_local std::vector<double> v_buf;
    q_buf.resize(n);
    v_buf.assign(n, 0.0);

    PyObject* pos_ptr = positions.ptr();
    PyObject* vel_ptr = (!velocities_obj.is_none() && PyDict_Check(velocities_obj.ptr()))
                            ? velocities_obj.ptr()
                            : nullptr;

    for (std::size_t i = 0; i < n; ++i) {
      PyObject* kptr = py_keys[i].ptr();
      PyObject* item = PyDict_GetItem(pos_ptr, kptr);
      if (item == nullptr || item == Py_None) {
        return py::none();
      }
      const double val = PyFloat_AsDouble(item);
      if (val == -1.0 && PyErr_Occurred()) {
        PyErr_Clear();
        return py::none();
      }
      if (!std::isfinite(val)) {
        return py::none();
      }
      q_buf[i] = val;

      if (vel_ptr != nullptr) {
        PyObject* vitem = PyDict_GetItem(vel_ptr, kptr);
        if (vitem != nullptr && vitem != Py_None) {
          const double dq = PyFloat_AsDouble(vitem);
          if (dq == -1.0 && PyErr_Occurred()) {
            PyErr_Clear();
          } else if (std::isfinite(dq)) {
            v_buf[i] = dq;
          }
        }
      }
    }

    const auto res =
        core_.compute_fk_and_twist_from_chain_qv(*chain, q_buf.data(), v_buf.data());
    return py::make_tuple(
        py::make_tuple(
            py::make_tuple(res.position[0], res.position[1], res.position[2]),
            py::make_tuple(res.orientation_xyzw[0], res.orientation_xyzw[1],
                           res.orientation_xyzw[2], res.orientation_xyzw[3])),
        py::make_tuple(
            py::make_tuple(res.linear_velocity[0], res.linear_velocity[1],
                           res.linear_velocity[2]),
            py::make_tuple(res.angular_velocity[0], res.angular_velocity[1],
                           res.angular_velocity[2])));
  }

 private:
  static std::vector<std::pair<std::string, std::string>> to_pairs(
      const std::unordered_map<std::string, std::string>& m) {
    std::vector<std::pair<std::string, std::string>> out;
    out.reserve(m.size());
    for (const auto& kv : m) {
      out.emplace_back(kv.first, kv.second);
    }
    return out;
  }

  hc::v23::PinocchioArmKinematics core_;
  std::unordered_map<std::string, std::vector<py::str>> py_keys_by_side_;
};

}  // namespace

PYBIND11_MODULE(_v23_ik_cpp, m) {
  m.doc() = "C++17 Pinocchio + Eigen v23 differential IK and kinematics core";

  py::class_<hc::v23::TargetTransform>(m, "TargetTransform", py::module_local())
      .def(py::init<>())
      .def(py::init([](const Eigen::Vector3d& t, const Eigen::Matrix3d& r) {
        return hc::v23::TargetTransform{t, r};
      }))
      .def_readwrite("translation", &hc::v23::TargetTransform::translation)
      .def_readwrite("rotation", &hc::v23::TargetTransform::rotation);

  py::class_<hc::v23::SolveIKResult>(m, "SolveIKResult", py::module_local())
      .def_readonly("velocity", &hc::v23::SolveIKResult::velocity)
      .def_readonly("residual_norm", &hc::v23::SolveIKResult::residual_norm)
      .def_readonly("active_lower", &hc::v23::SolveIKResult::active_lower)
      .def_readonly("active_upper", &hc::v23::SolveIKResult::active_upper)
      .def_readonly("rows", &hc::v23::SolveIKResult::rows);

  m.def("solve_box_lsq", &hc::v23::solve_box_lsq,
        py::arg("matrix"), py::arg("target"), py::arg("damping"),
        py::arg("lower"), py::arg("upper"), py::arg("max_iter") = 0);

  m.def("quaternion_to_rotation", &hc::v23::quaternion_to_rotation);

  py::class_<hc::v23::DfsJointMetadata>(m, "DfsJointMetadata", py::module_local())
      .def_readonly("index", &hc::v23::DfsJointMetadata::index)
      .def_readonly("joint_name", &hc::v23::DfsJointMetadata::joint_name)
      .def_readonly("child_link_name", &hc::v23::DfsJointMetadata::child_link_name)
      .def_readonly("parent_link_index", &hc::v23::DfsJointMetadata::parent_link_index)
      .def_readonly("joint_type", &hc::v23::DfsJointMetadata::joint_type)
      .def_readonly("lower", &hc::v23::DfsJointMetadata::lower)
      .def_readonly("upper", &hc::v23::DfsJointMetadata::upper)
      .def_readonly("max_force", &hc::v23::DfsJointMetadata::max_force)
      .def_readonly("max_velocity", &hc::v23::DfsJointMetadata::max_velocity)
      .def_readonly("is_fixed", &hc::v23::DfsJointMetadata::is_fixed)
      .def_readonly("is_continuous", &hc::v23::DfsJointMetadata::is_continuous)
      .def_readonly("dof_index", &hc::v23::DfsJointMetadata::dof_index);

  py::class_<hc::v23::WaistSolveResult>(m, "WaistSolveResult", py::module_local())
      .def_readonly("q", &hc::v23::WaistSolveResult::q)
      .def_readonly("forward_error", &hc::v23::WaistSolveResult::forward_error)
      .def_readonly("lift_error", &hc::v23::WaistSolveResult::lift_error)
      .def_readonly("pitch_error", &hc::v23::WaistSolveResult::pitch_error);

  py::class_<hc::v23::PinocchioKinematicsModel>(m, "PinocchioKinematicsModel", py::module_local())
      .def(py::init([](const std::string& urdf_path,
                       const Eigen::Vector3d& base_position,
                       const Eigen::Vector4d& base_orientation_xyzw) {
             return hc::v23::PinocchioKinematicsModel(
                 urdf_path, base_position, base_orientation_xyzw);
           }),
           py::arg("urdf_path"),
           py::arg("base_position") = Eigen::Vector3d::Zero(),
           py::arg("base_orientation") = Eigen::Vector4d(0.0, 0.0, 0.0, 1.0))
      .def_property_readonly("base_link_name",
                             &hc::v23::PinocchioKinematicsModel::base_link_name)
      .def_property_readonly("num_joints",
                             &hc::v23::PinocchioKinematicsModel::num_joints)
      .def_property_readonly("num_dofs",
                             &hc::v23::PinocchioKinematicsModel::num_dofs)
      .def_property_readonly("joints",
                             &hc::v23::PinocchioKinematicsModel::joints)
      .def_property_readonly("dof_joint_indices",
                             &hc::v23::PinocchioKinematicsModel::dof_joint_indices)
      .def_property_readonly("collision_link_indices",
                             &hc::v23::PinocchioKinematicsModel::collision_link_indices)
      .def_property_readonly("urdf_order_to_dfs_index",
                             &hc::v23::PinocchioKinematicsModel::urdf_order_to_dfs_index)
      .def("joint_index", &hc::v23::PinocchioKinematicsModel::joint_index)
      .def("link_index", &hc::v23::PinocchioKinematicsModel::link_index)
      .def("set_base_control_pose",
           &hc::v23::PinocchioKinematicsModel::set_base_control_pose)
      .def("set_root_com_pose",
           &hc::v23::PinocchioKinematicsModel::set_root_com_pose)
      .def("base_control_pose",
           &hc::v23::PinocchioKinematicsModel::base_control_pose)
      .def("root_com_pose",
           &hc::v23::PinocchioKinematicsModel::root_com_pose)
      .def("root_inertial_offset",
           &hc::v23::PinocchioKinematicsModel::root_inertial_offset)
      .def("set_joint_by_index",
           &hc::v23::PinocchioKinematicsModel::set_joint_by_index)
      .def("set_joint_by_name",
           &hc::v23::PinocchioKinematicsModel::set_joint_by_name)
      .def("set_joints_by_indices",
           &hc::v23::PinocchioKinematicsModel::set_joints_by_indices)
      .def("set_joint_positions_dict",
           [](hc::v23::PinocchioKinematicsModel& self, const py::dict& values) {
             for (auto item : values) {
               PyObject* kptr = item.first.ptr();
               if (!PyUnicode_Check(kptr)) {
                 continue;
               }
               Py_ssize_t klen = 0;
               const char* kstr = PyUnicode_AsUTF8AndSize(kptr, &klen);
               if (kstr == nullptr) {
                 throw py::error_already_set();
               }
               const int jidx =
                   self.joint_index(std::string(kstr, static_cast<std::size_t>(klen)));
               if (jidx < 0) {
                 continue;
               }
               const double val = PyFloat_AsDouble(item.second.ptr());
               if (val == -1.0 && PyErr_Occurred()) {
                 throw py::error_already_set();
               }
               if (std::isfinite(val)) {
                 self.set_joint_by_index(jidx, val);
               }
             }
           })
      .def("get_joint_by_index",
           &hc::v23::PinocchioKinematicsModel::get_joint_by_index)
      .def("get_joints_by_indices",
           &hc::v23::PinocchioKinematicsModel::get_joints_by_indices)
      .def("all_dof_positions",
           &hc::v23::PinocchioKinematicsModel::all_dof_positions)
      .def("link_pose", &hc::v23::PinocchioKinematicsModel::link_pose)
      .def("link_pose_by_name",
           &hc::v23::PinocchioKinematicsModel::link_pose_by_name)
      .def("jacobian", &hc::v23::PinocchioKinematicsModel::jacobian,
           py::arg("link_index"), py::arg("dof_positions") = std::nullopt)
      .def("solve_waist", &hc::v23::PinocchioKinematicsModel::solve_waist,
           py::arg("waist_joint_indices"),
           py::arg("yaw_offset"),
           py::arg("lower_all"),
           py::arg("upper_all"),
           py::arg("q_home_pitch"),
           py::arg("pitch_axis_world"),
           py::arg("damping"),
           py::arg("posture_gain"),
           py::arg("ik_mode"),
           py::arg("fwd_weight"),
           py::arg("max_iterations"),
           py::arg("max_update"),
           py::arg("target_link_index"),
           py::arg("target_position"),
           py::arg("target_orientation_xyzw"),
           py::arg("seed"));

  py::class_<PyPinocchioArmKinematics>(m, "PinocchioArmKinematics", py::module_local())
      .def(py::init<const std::string&,
                    const std::string&,
                    const std::unordered_map<std::string, std::string>&>(),
           py::arg("urdf_path"), py::arg("base_link"), py::arg("arm_ee_links"))
      .def_property_readonly("base_link", &PyPinocchioArmKinematics::base_link)
      .def_property_readonly("required_joints",
                             &PyPinocchioArmKinematics::required_joints)
      .def("fk", &PyPinocchioArmKinematics::fk,
           py::arg("side"), py::arg("positions"))
      .def("fk_and_twist", &PyPinocchioArmKinematics::fk_and_twist,
           py::arg("side"), py::arg("positions"),
           py::arg("velocities") = py::none());

  py::class_<hc::v23::ControllerV23>(m, "ControllerV23Cpp", py::module_local())
      .def(py::init<const std::string&, std::optional<double>>(),
           py::arg("config_path"), py::arg("damping") = std::nullopt)
      .def("update_joint_state", &hc::v23::ControllerV23::update_joint_state)
      .def("update_tf_targets", &hc::v23::ControllerV23::update_tf_targets)
      .def("reset_to_feedback", &hc::v23::ControllerV23::reset_to_feedback)
      .def("step",
           [](hc::v23::ControllerV23& self, std::optional<double> dt) {
             py::gil_scoped_release release;
             return self.step(dt);
           },
           py::arg("dt") = std::nullopt)
      .def("relative_pose",
           [](hc::v23::ControllerV23& self, const std::string& root,
              const std::string& child,
              std::optional<Eigen::VectorXd> q) -> std::pair<Eigen::Vector3d, Eigen::Matrix3d> {
             const Eigen::VectorXd& use_q = q.has_value() ? *q : self.q();
             const auto se3 = self.interface().relative_pose(root, child, use_q);
             return {se3.translation(), se3.rotation()};
           },
           py::arg("root"), py::arg("child"), py::arg("q") = std::nullopt)
      .def("relative_jacobian",
           [](hc::v23::ControllerV23& self, const std::string& root,
              const std::string& child, std::optional<Eigen::VectorXd> q) {
             const Eigen::VectorXd& use_q = q.has_value() ? *q : self.q();
             return self.interface().relative_jacobian(root, child, use_q);
           },
           py::arg("root"), py::arg("child"), py::arg("q") = std::nullopt)
      .def("stack_tasks",
           [](hc::v23::ControllerV23& self, std::optional<Eigen::VectorXd> q) {
             const Eigen::VectorXd& use_q = q.has_value() ? *q : self.q();
             return self.stack_tasks(use_q);
           },
           py::arg("q") = std::nullopt)
      .def("free_configuration",
           [](const hc::v23::ControllerV23& self,
              std::optional<Eigen::VectorXd> q) {
             return q.has_value() ? self.interface().free_configuration(*q)
                                  : self.interface().free_configuration(self.q());
           },
           py::arg("q") = std::nullopt)
      .def_property_readonly("free_joint_names",
                             &hc::v23::ControllerV23::free_joint_names)
      .def_property_readonly("q", &hc::v23::ControllerV23::q)
      .def_property(
          "command_q",
          [](const hc::v23::ControllerV23& self) { return self.command_q(); },
          [](hc::v23::ControllerV23& self, const Eigen::VectorXd& v) {
            self.command_q() = v;
          })
      .def_property(
          "method", &hc::v23::ControllerV23::method,
          &hc::v23::ControllerV23::set_method)
      .def_property_readonly("dt", &hc::v23::ControllerV23::dt)
      .def_property_readonly("velocity_limits",
                             &hc::v23::ControllerV23::velocity_limits)
      .def_property_readonly("last_result",
                             &hc::v23::ControllerV23::last_result)
      .def_property_readonly("pose_task_keys", [](const hc::v23::ControllerV23& self) {
        std::vector<std::pair<std::string, std::string>> keys;
        for (const auto& t : self.pose_tasks()) {
          keys.emplace_back(t.root, t.frame);
        }
        return keys;
      });
}
