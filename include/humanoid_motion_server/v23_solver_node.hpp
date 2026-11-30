#pragma once

#include <string>

namespace hc::v23 {

/**
 * Run the C++17 Pinocchio differential IK node driven by controller_v23.yml
 * (replaces adapters/v23/script/control_v2_3_ros2.py with native rclcpp + Pinocchio).
 */
int run_v23_solver_node(const std::string& config_path, int argc, char** argv);

}  // namespace hc::v23

