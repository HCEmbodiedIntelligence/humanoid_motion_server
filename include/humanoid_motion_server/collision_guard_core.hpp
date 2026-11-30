#pragma once

#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <btBulletCollisionCommon.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hc::collision {

struct CollisionHit {
  std::string link_a;
  std::string link_b;
  double distance = 0.0;
  double clearance = 0.0;

  double deficit() const { return clearance - distance; }
};

struct CollisionCheckResult {
  bool allowed = true;
  std::optional<CollisionHit> candidate;
  bool current_in_collision = false;
};

struct ProtectedPairOptions {
  int ignore_graph_distance = 2;
  bool check_intra_arm = true;
  bool check_inter_arm = true;
  bool check_arm_body = true;
};

/**
 * Derive protected self-collision link pairs directly from a URDF kinematic tree
 * and moving arm joint sets (matching adapters/core/collision_safety.py).
 */
std::vector<std::pair<std::string, std::string>> build_protected_pairs_from_urdf(
    const std::string& urdf_path,
    const std::vector<std::vector<std::string>>& arm_joint_groups,
    const ProtectedPairOptions& options = {});

/**
 * Thread-safe C++17 Pinocchio + Bullet3 (float64) self-collision guard.
 * Used directly by C++ motion nodes and wrapped via pybind11 for Python callers.
 */
class CollisionGuardCore {
 public:
  CollisionGuardCore(
      const std::string& urdf_path,
      const std::unordered_map<std::string, double>& home_joints,
      const std::vector<std::pair<std::string, std::string>>& pair_names,
      double min_distance = 0.02,
      double home_tolerance = 0.008,
      double escape_epsilon = 1e-5,
      const std::optional<std::vector<double>>& explicit_clearances = std::nullopt);

  std::vector<std::tuple<std::string, std::string, double>> pair_clearances() const;
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  const std::vector<std::string>& collision_link_names() const {
    return collision_link_names_;
  }
  std::size_t num_pairs() const { return pairs_.size(); }

  int joint_q_index(std::string_view name) const;

  std::optional<CollisionHit> evaluate_updates(
      const std::vector<std::pair<int, double>>& updates);
  std::optional<CollisionHit> evaluate_overlay_updates(
      const std::vector<std::pair<int, double>>& base_updates,
      const std::vector<std::pair<int, double>>& overlay_updates);
  CollisionCheckResult check_updates(
      const std::vector<std::pair<int, double>>& measured_updates,
      const std::vector<std::pair<int, double>>& command_updates);

  std::optional<CollisionHit> evaluate_named(
      const std::vector<std::string>& names,
      const std::vector<double>& positions);
  CollisionCheckResult check_named(
      const std::vector<std::string>& measured_names,
      const std::vector<double>& measured_positions,
      const std::vector<std::string>& command_names,
      const std::vector<double>& command_positions);

  CollisionCheckResult check_maps(
      const std::unordered_map<std::string, double>& measured,
      const std::unordered_map<std::string, double>& command);

 private:
  struct WorldAabb {
    btVector3 lo;
    btVector3 hi;
  };

  struct ShapeEntry {
    pinocchio::FrameIndex frame_id = 0;
    pinocchio::SE3 local_origin = pinocchio::SE3::Identity();
    std::unique_ptr<btConvexShape> shape;
    bool active = false;
  };

  struct ShapeSubPair {
    int shape_a = 0;
    int shape_b = 0;
    btVector3 cached_sep_axis;
  };

  struct ProtectedPair {
    std::string name_a;
    std::string name_b;
    std::vector<ShapeSubPair> subpairs;
    double clearance = 0.02;
  };

  void update_kinematics_and_aabbs(const Eigen::VectorXd& q);
  std::optional<double> pair_distance_if_within(ProtectedPair& pp, double clearance);
  std::optional<CollisionHit> evaluate_q_locked(const Eigen::VectorXd& q);

  pinocchio::Model model_;
  pinocchio::Data data_;

  Eigen::VectorXd q_home_;
  Eigen::VectorXd q_buf_;
  std::map<std::string, int, std::less<>> joint_q_idx_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> collision_link_names_;

  std::vector<ShapeEntry> shapes_;
  std::unordered_map<std::string, std::vector<int>> link_to_shapes_;
  std::vector<pinocchio::FrameIndex> active_frames_;
  std::vector<int> active_shape_indices_;
  std::vector<btTransform> world_tf_;
  std::vector<WorldAabb> world_aabbs_;
  std::vector<ProtectedPair> pairs_;

  btVoronoiSimplexSolver simplex_;
  btGjkEpaPenetrationDepthSolver epa_;

  double min_distance_ = 0.02;
  double home_tolerance_ = 0.008;
  double escape_epsilon_ = 1e-5;
  std::mutex mu_;
};

}  // namespace hc::collision

