#include "humanoid_motion_server/motion_control_node.hpp"
#include "humanoid_motion_server/v23_solver_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  std::string v23_config_path;
  std::vector<char*> filtered_argv;
  filtered_argv.reserve(static_cast<std::size_t>(argc));
  filtered_argv.push_back(argv[0]);

  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--v23-config" && i + 1 < argc) {
      v23_config_path = argv[++i];
    } else if (arg.rfind("--v23-config=", 0) == 0) {
      v23_config_path = arg.substr(13);
    } else {
      filtered_argv.push_back(argv[i]);
    }
  }

  const int ros_argc = static_cast<int>(filtered_argv.size());
  if (!v23_config_path.empty()) {
    return hc::v23::run_v23_solver_node(
        v23_config_path, ros_argc, filtered_argv.data());
  }

  rclcpp::init(ros_argc, filtered_argv.data());
  try {
    auto node = std::make_shared<hc::motion::HumanoidMotionControlNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  } catch (const std::exception& exc) {
    std::cerr << "humanoid_motion_control_node fatal error: " << exc.what()
              << "\n";
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}

