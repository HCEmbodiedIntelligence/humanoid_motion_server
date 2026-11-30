#include "humanoid_motion_server/collision_guard_core.hpp"

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;

namespace {

using hc::collision::CollisionGuardCore;
using hc::collision::CollisionHit;

void extract_updates(const CollisionGuardCore& core,
                     const py::dict& values,
                     std::vector<std::pair<int, double>>& out) {
  out.clear();
  if (out.capacity() < values.size()) {
    out.reserve(values.size());
  }
  for (auto item : values) {
    PyObject* k_ptr = item.first.ptr();
    if (!PyUnicode_Check(k_ptr)) continue;
    Py_ssize_t klen = 0;
    const char* kstr = PyUnicode_AsUTF8AndSize(k_ptr, &klen);
    if (kstr == nullptr) {
      throw py::error_already_set();
    }
    const int idx = core.joint_q_index(
        std::string_view(kstr, static_cast<std::size_t>(klen)));
    if (idx < 0) continue;
    const double val = PyFloat_AsDouble(item.second.ptr());
    if (val == -1.0 && PyErr_Occurred()) {
      throw py::error_already_set();
    }
    out.emplace_back(idx, val);
  }
}

py::object hit_to_py(const std::optional<CollisionHit>& hit) {
  if (!hit.has_value()) {
    return py::none();
  }
  return py::make_tuple(hit->link_a, hit->link_b, hit->distance, hit->clearance);
}

class PyCollisionGuard {
 public:
  PyCollisionGuard(
      const std::string& urdf_path,
      const std::unordered_map<std::string, double>& home_joints,
      const std::vector<std::pair<std::string, std::string>>& pair_names,
      double min_distance,
      double home_tolerance,
      double escape_epsilon,
      const std::optional<std::vector<double>>& explicit_clearances = std::nullopt)
      : core_(urdf_path, home_joints, pair_names, min_distance, home_tolerance,
              escape_epsilon, explicit_clearances) {}

  py::object evaluate(const py::dict& joint_values) {
    thread_local std::vector<std::pair<int, double>> updates;
    extract_updates(core_, joint_values, updates);
    std::optional<CollisionHit> hit;
    {
      py::gil_scoped_release release;
      hit = core_.evaluate_updates(updates);
    }
    return hit_to_py(hit);
  }

  py::object evaluate_overlay(const py::dict& base_values,
                              const py::dict& overlay_values) {
    thread_local std::vector<std::pair<int, double>> base_updates;
    thread_local std::vector<std::pair<int, double>> overlay_updates;
    extract_updates(core_, base_values, base_updates);
    extract_updates(core_, overlay_values, overlay_updates);
    std::optional<CollisionHit> hit;
    {
      py::gil_scoped_release release;
      hit = core_.evaluate_overlay_updates(base_updates, overlay_updates);
    }
    return hit_to_py(hit);
  }

  py::tuple check(const py::dict& measured, const py::dict& command) {
    thread_local std::vector<std::pair<int, double>> meas_updates;
    thread_local std::vector<std::pair<int, double>> cmd_updates;
    extract_updates(core_, measured, meas_updates);
    extract_updates(core_, command, cmd_updates);
    hc::collision::CollisionCheckResult res;
    {
      py::gil_scoped_release release;
      res = core_.check_updates(meas_updates, cmd_updates);
    }
    return py::make_tuple(res.allowed, hit_to_py(res.candidate),
                          res.current_in_collision);
  }

  auto pair_clearances() const { return core_.pair_clearances(); }
  auto joint_names() const { return core_.joint_names(); }
  auto collision_link_names() const { return core_.collision_link_names(); }
  std::size_t num_pairs() const { return core_.num_pairs(); }

 private:
  CollisionGuardCore core_;
};

}  // namespace

PYBIND11_MODULE(_collision_guard_cpp, m) {
  m.doc() = "C++17 Pinocchio + Bullet3 (float64) native self-collision guard";

  py::class_<PyCollisionGuard>(m, "CppCollisionGuard")
      .def(py::init<const std::string&,
                    const std::unordered_map<std::string, double>&,
                    const std::vector<std::pair<std::string, std::string>>&,
                    double,
                    double,
                    double,
                    const std::optional<std::vector<double>>&>(),
           py::arg("urdf_path"),
           py::arg("home_joints"),
           py::arg("pair_names"),
           py::arg("min_distance") = 0.02,
           py::arg("home_tolerance") = 0.008,
           py::arg("escape_epsilon") = 1e-5,
           py::arg("explicit_clearances") = std::nullopt)
      .def("evaluate", &PyCollisionGuard::evaluate, py::arg("joint_values"))
      .def("evaluate_overlay", &PyCollisionGuard::evaluate_overlay,
           py::arg("base_values"), py::arg("overlay_values"))
      .def("check", &PyCollisionGuard::check,
           py::arg("measured"), py::arg("command"))
      .def("pair_clearances", &PyCollisionGuard::pair_clearances)
      .def("joint_names", &PyCollisionGuard::joint_names)
      .def("collision_link_names", &PyCollisionGuard::collision_link_names)
      .def_property_readonly("num_pairs", &PyCollisionGuard::num_pairs);
}

