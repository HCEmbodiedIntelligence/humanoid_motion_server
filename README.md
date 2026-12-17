# humanoid_motion_server (C++17 Pinocchio Backend)

本仓库提供通用、零闭源依赖的 ROS 2 C++17 人形/双臂机器人运动规划、差分逆解、自碰撞保护与伺服控制服务，底层直接由 **C++17 Pinocchio + Eigen + Bullet3 (float64)** 驱动。

## 核心能力

- **纯 C++17 `rclcpp` + `rclcpp_action` 节点 (`humanoid_motion_control_node`)**：
  - **标准 Motion Server 模式**（`ros2 launch humanoid_motion_server motion.launch.py` / `tools/motion.launch.py`）：
    - 动态加载 `channels.yaml`：`ServoP`、`ServoJ`、`MoveJ`、`MoveP`、`MoveL` 及各通道 `fk_pose_topic`。
    - **双臂/多任务同步 CLIK 求解**（`solve_multi_task_ik`）：单次求解同时叠加双臂 `FrameTask`、`AxisTask` 与零空间 `JointTask` 姿态正则，支持自适应奇异阻尼、逐关节速度/加速度限幅以及 `group_lower/upper_limits`。
    - **内置 C++17 Pinocchio + Bullet3 自碰撞护栏**（`CollisionGuardCore`）：带二进制 STL 凸包缓存与 Home 间隙标定。
    - **完整 DAgger 控制权握手**：支持 `/control/motion/permit`（`vr:*`/`motion:*` 及 `hc1:*` 令牌）、20 Hz `/status/control/ack` 心跳、`revoke`/时间戳栅栏与 `/internal/control/joint_targets` 令牌封装。
    - 接入许可发布方后，控制输出的许可最长为 300 ms，传输延迟计入该时限。参与者心跳超时只用于判断控制器身份切换，不能延长输出许可。许可断流、控制权换代或反馈过期时，待执行 MoveJ/P/L 与伺服目标会清空，恢复后需重新下发。未接入许可发布方的独立仿真模式保留原行为。
  - **v23 兼容求解模式**（`humanoid_motion_control_node --v23-config <controller_v23.yml>`）：
    - 直接替代旧 Python `adapters/v23/script/control_v2_3_ros2.py`，保留原有话题、20 Hz DAgger 握手与 `reconstructed controller_v2_3 started:` 就绪日志。
- **Python 公开兼容包 (`humanoid_motion_server`)**：
  - `humanoid_motion_server.servo_j.ServoJServer`：兼容 `HC-teleop-robotic` `统一规控` 与 LeRobot 客户端的公开 ServoJ 通道与状态发布。
  - `humanoid_motion_server._v23_ik_cpp` / `humanoid_motion_server._collision_guard_cpp`：C++17 pybind11 扩展，供上层中间件/适配器直接调用。
