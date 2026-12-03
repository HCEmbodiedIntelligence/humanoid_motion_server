"""Integration and parity tests for the C++17 Pinocchio humanoid_motion_server."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import pytest


PKG_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PKG_ROOT.parents[1]
X1_V23_YAML = WORKSPACE_ROOT / "adapters" / "robots" / "x1" / "controller_v23.yml"
X1_URDF = WORKSPACE_ROOT / "adapters" / "robots" / "x1" / "urdf" / "hc_tj_robot.urdf"


def _find_motion_binary() -> Path:
    from ament_index_python.packages import get_package_prefix

    prefix = Path(get_package_prefix("humanoid_motion_server"))
    binary = prefix / "lib" / "humanoid_motion_server" / "humanoid_motion_control_node"
    assert binary.is_file(), f"C++17 node binary not found: {binary}"
    return binary


def test_pybind_v23_ik_cpp_parity_x1():
    """Verify humanoid_motion_server._v23_ik_cpp matches Python ControllerV23 on X1."""
    if not X1_V23_YAML.is_file():
        pytest.skip("X1 controller_v23.yml not available in standalone checkout")

    from humanoid_motion_server import _v23_ik_cpp

    v23_src = WORKSPACE_ROOT / "adapters" / "v23" / "src"
    if str(v23_src) not in sys.path:
        sys.path.insert(0, str(v23_src))
    from controller_v2_3 import ControllerV23, TargetTransform as PyTargetTransform

    py_ctrl = ControllerV23(str(X1_V23_YAML))
    cpp_ctrl = _v23_ik_cpp.ControllerV23Cpp(str(X1_V23_YAML))

    assert list(cpp_ctrl.free_joint_names) == list(py_ctrl.free_joint_names)

    names = list(py_ctrl.free_joint_names)
    zeros = [0.0] * len(names)
    py_ctrl.update_joint_state(names, zeros)
    cpp_ctrl.update_joint_state(names, zeros)
    py_ctrl.reset_to_feedback()
    cpp_ctrl.reset_to_feedback()

    py_targets = {}
    cpp_targets = {}
    for root, frame in cpp_ctrl.pose_task_keys:
        t_cpp, r_cpp = cpp_ctrl.relative_pose(root, frame)
        se3_py = py_ctrl.interface.relative_pose(root, frame, py_ctrl.q)
        assert np.allclose(t_cpp, se3_py.translation, atol=1e-9)
        assert np.allclose(r_cpp, se3_py.rotation, atol=1e-9)
        shift = np.array([0.04, 0.02 if "left" in frame else -0.02, 0.03], dtype=np.float64)
        py_targets[(root, frame)] = PyTargetTransform(
            translation=se3_py.translation + shift, rotation=se3_py.rotation
        )
        cpp_targets[(root, frame)] = _v23_ik_cpp.TargetTransform(
            np.asarray(t_cpp, dtype=np.float64) + shift, np.asarray(r_cpp, dtype=np.float64)
        )

    py_ctrl.update_tf_targets(py_targets)
    cpp_ctrl.update_tf_targets(cpp_targets)

    for _ in range(25):
        names_py, q_py = py_ctrl.step()
        names_cpp, q_cpp = cpp_ctrl.step()
        assert list(names_cpp) == list(names_py)
        q_py_arr = np.asarray(q_py, dtype=np.float64)
        q_cpp_arr = np.asarray(q_cpp, dtype=np.float64)
        assert np.allclose(q_cpp_arr, q_py_arr, atol=1e-5), (
            f"C++/Python v23 IK mismatch: max_err={np.max(np.abs(q_cpp_arr - q_py_arr))}"
        )


def test_pybind_collision_guard_x1():
    """Verify humanoid_motion_server._collision_guard_cpp on X1 URDF."""
    if not X1_URDF.is_file():
        pytest.skip("X1 URDF not available in standalone checkout")

    from humanoid_motion_server import _collision_guard_cpp
    import yaml

    arm_cfg_path = WORKSPACE_ROOT / "adapters" / "robots" / "x1" / "arm_teleop.yaml"
    arm_cfg = yaml.safe_load(arm_cfg_path.read_text(encoding="utf-8"))
    home = {k: float(v) for k, v in arm_cfg["robot"]["initial_joints"].items()}

    # Build representative arm-to-body & inter-arm pairs
    pairs = [
        ("Link7_L", "Link7_R"),
        ("Link6_L", "Link6_R"),
        ("Link7_L", "zhi_Link"),
        ("Link7_R", "zhi_Link"),
    ]
    guard = _collision_guard_cpp.CppCollisionGuard(
        str(X1_URDF), home, pairs, 0.02, 0.008, 1e-5
    )
    assert len(guard.pair_clearances()) == len(pairs)
    assert guard.evaluate(home) is None

    allowed, candidate, in_collision = guard.check(home, home)
    assert allowed is True
    assert candidate is None
    assert in_collision is False


def test_servo_j_server_api_and_fault_transitions():
    """Verify preserved public ServoJServer interface."""
    from humanoid_motion_interfaces.msg import Status
    from humanoid_motion_server import ServoJServer

    published_status = []
    received_commands = []

    class FakePub:
        def publish(self, msg):
            published_status.append(msg)

    class FakeNode:
        def __init__(self):
            self.callbacks = {}

        def create_publisher(self, msg_type, topic, qos):
            return FakePub()

        def create_subscription(self, msg_type, topic, cb, qos, **kwargs):
            self.callbacks[topic] = cb
            return object()

    node = FakeNode()
    srv = ServoJServer(
        node,
        {"left_arm": "/control/motion/left_arm/servo_j"},
        lambda group, msg: received_commands.append((group, msg)),
    )
    srv.update_status(ready=False, fresh=False)
    assert published_status[-1].code == int(Status.DRIVER_FAULT)
    srv.update_status(ready=True, fresh=False)
    assert published_status[-1].code == int(Status.STATE_STALE)
    srv.update_status(ready=True, fresh=True)
    assert published_status[-1].code == int(Status.OK)

    node.callbacks["/control/motion/left_arm/servo_j"]("dummy_msg")
    assert received_commands == [("left_arm", "dummy_msg")]


def test_cpp_motion_node_fk_servop_and_dagger_heartbeat(tmp_path):
    """Spawn the real C++17 humanoid_motion_control_node and verify FK, DAgger ack, ServoP."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Header, String

    binary = _find_motion_binary()
    params_file = PKG_ROOT / "config" / "motion_control.yaml"
    import yaml
    channels = yaml.safe_load((PKG_ROOT / "config" / "channels.yaml").read_text())
    arm_topic = "/control/motion/left_arm"
    vr_pose_topic = "/internal/vr/left_arm/servo_p"
    for endpoint, kind in ((arm_topic + "/servo_p", "servo_p"), (arm_topic + "/servo_j", "servo_j"),
                           (vr_pose_topic, "servo_p")):
        channels["channels"].append(dict(name=endpoint, endpoint=endpoint, kind=kind,
                                         group="left_arm", base_frame="base_link", tip_frame="left_tool0"))
    channels_file = tmp_path / "channels.yaml"
    channels_file.write_text(yaml.safe_dump(channels))
    tools_file = PKG_ROOT / "config" / "tools.yaml"
    urdf_file = PKG_ROOT / "urdf" / "test_humanoid.urdf"

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "197")
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]

    proc = subprocess.Popen(
        [
            str(binary),
            "--ros-args",
            "--params-file",
            str(params_file),
            "-p",
            f"channel_config_file:={channels_file}",
            "-p",
            f"tool_config_file:={tools_file}",
            "-p",
            f"urdf_file:={urdf_file}",
            "-p",
            "joint_state_endpoint:=/hc_teleop/joint_states",
            "-p",
            "joint_command_endpoint:=/hc_teleop/joint_cmd",
            "-p",
            "collision_check_enabled:=false",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    rclpy.init()
    try:
        client = Node("test_cpp_motion_client")
        fk_msgs: list[PoseStamped] = []
        ack_msgs: list[dict] = []
        cmd_msgs: list[JointState] = []
        owned_cmd_msgs: list[JointState] = []

        client.create_subscription(
            PoseStamped, "/teleop/left_arm/fk_pose", lambda m: fk_msgs.append(m), 10
        )
        client.create_subscription(
            String,
            "/status/control/ack",
            lambda m: ack_msgs.append(json.loads(m.data)),
            20,
        )
        client.create_subscription(
            JointState, "/hc_teleop/joint_cmd", lambda m: cmd_msgs.append(m), 10
        )
        client.create_subscription(
            JointState,
            "/internal/control/joint_targets",
            lambda m: owned_cmd_msgs.append(m),
            10,
        )

        joint_pub = client.create_publisher(JointState, "/hc_teleop/joint_states", 10)
        permit_pub = client.create_publisher(Header, "/control/motion/permit", 10)
        servo_pub = client.create_publisher(PoseStamped, arm_topic + "/servo_p", 10)
        vr_pose_pub = client.create_publisher(PoseStamped, vr_pose_topic, 10)
        servo_j_pub = client.create_publisher(JointState, arm_topic + "/servo_j", 10)
        selected_poses, selected_joints = [], []
        client.create_subscription(PoseStamped, "/internal/recording" + arm_topic + "/servo_p",
                                   selected_poses.append, 20)
        client.create_subscription(JointState, "/internal/recording" + arm_topic + "/servo_j",
                                   selected_joints.append, 20)

        joint_names = [
            "torso_yaw",
            "neck_yaw",
            "left_shoulder_pitch",
            "left_elbow",
            "right_shoulder_pitch",
            "right_elbow",
        ]

        def publish_js():
            js = JointState()
            js.header.stamp = client.get_clock().now().to_msg()
            js.name = joint_names
            js.position = [0.0, 0.0, 0.1, -0.3, -0.1, -0.3]
            joint_pub.publish(js)

        # Wait for FK & idle heartbeat from C++ node
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (not fk_msgs or not ack_msgs):
            publish_js()
            rclpy.spin_once(client, timeout_sec=0.05)

        assert proc.poll() is None, f"C++ motion node exited prematurely: {proc.stderr.read()}"
        assert len(fk_msgs) > 0, "Expected FK PoseStamped on /teleop/left_arm/fk_pose"
        assert fk_msgs[-1].header.frame_id == "base_link"
        assert any(
            a.get("participant") == "motion" and a.get("success") is True for a in ack_msgs
        ), f"Expected motion ack, got {ack_msgs}"

        # 1. Legacy/non-DAgger ServoP publishes to joint_command_endpoint (/hc_teleop/joint_cmd)
        target = PoseStamped()
        target.header.frame_id = "base_link"
        target.pose = fk_msgs[-1].pose
        target.pose.position.x += 0.03
        target.pose.position.z += 0.02

        cmd_msgs.clear()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not cmd_msgs:
            now_msg = client.get_clock().now().to_msg()
            publish_js()
            target.header.stamp = now_msg
            servo_pub.publish(target)
            rclpy.spin_once(client, timeout_sec=0.04)

        assert len(cmd_msgs) > 0, "Expected standalone ServoP joint targets on /hc_teleop/joint_cmd"
        assert all(math.isfinite(p) for p in cmd_msgs[-1].position)

        def spin_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                publish_js()
                rclpy.spin_once(client, timeout_sec=.01)

        spin_for(.25)
        assert selected_poses and not selected_joints  # IK output never becomes a ServoJ input.
        selected_poses.clear()
        target.header.stamp = client.get_clock().now().to_msg()
        vr_pose_pub.publish(target)
        spin_for(.18)
        assert len(selected_poses) == 1
        assert selected_poses[0] == target

        # Wrong-group input has no applied axis. A fresh P for this group
        # suppresses a competing J even though both reach their ROS callbacks.
        candidate = JointState(name=["right_elbow"], position=[-.3])
        candidate.header.stamp = client.get_clock().now().to_msg()
        servo_j_pub.publish(candidate)
        spin_for(.15)
        assert not selected_joints

        candidate.name = ["left_elbow"]
        target.header.stamp = client.get_clock().now().to_msg()
        servo_pub.publish(target)
        spin_for(.025)
        candidate.header.stamp = client.get_clock().now().to_msg()
        servo_j_pub.publish(candidate)
        # Supersede the J while the P lease is still fresh.
        candidate.name = ["right_elbow"]
        servo_j_pub.publish(candidate)
        spin_for(.18)
        assert not selected_joints

        # The next request with the same target is a distinct event; repeated
        # control-loop ticks inside either lease do not duplicate the sample.
        candidate.name = ["left_elbow", "left_shoulder_pitch"]
        candidate.position = [-.3, .1]
        candidate.velocity = [.01, .02]
        candidate.effort = [.03, .04]
        for index in range(2):
            candidate.header.stamp = client.get_clock().now().to_msg()
            servo_j_pub.publish(candidate)
            spin_for(.15)
            assert len(selected_joints) == index + 1
            assert selected_joints[-1] == candidate

        # 2. DAgger permit grant routes ServoP to /internal/control/joint_targets wrapped with token
        token = "hc1:sess-test:1:motion"
        permit = Header()
        permit.stamp = client.get_clock().now().to_msg()
        permit.frame_id = f"{token}#grant#arm_teleop#motion"
        permit_pub.publish(permit)

        owned_cmd_msgs.clear()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not owned_cmd_msgs:
            now_msg = client.get_clock().now().to_msg()
            publish_js()
            permit.stamp = now_msg
            permit_pub.publish(permit)
            target.header.stamp = now_msg
            servo_pub.publish(target)
            rclpy.spin_once(client, timeout_sec=0.04)

        assert len(owned_cmd_msgs) > 0, "Expected DAgger-owned ServoP on /internal/control/joint_targets"
        latest = owned_cmd_msgs[-1]
        assert latest.header.frame_id.startswith(token)
        assert len(latest.name) == len(latest.position)
        assert all(math.isfinite(p) for p in latest.position)
        assert any(
            a.get("participant") == "motion"
            and a.get("token") == token
            and a.get("phase") == "grant"
            and a.get("success") is True
            for a in ack_msgs
        ), f"Expected active DAgger ack for {token}, got {ack_msgs[-5:]}"

        client.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)


def test_cpp_v23_solver_mode_startup_marker():
    """Verify --v23-config mode emits exact ControlRuntime readiness marker and exits cleanly."""
    if not X1_V23_YAML.is_file():
        pytest.skip("X1 controller_v23.yml not available in standalone checkout")

    binary = _find_motion_binary()
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "197")

    proc = subprocess.Popen(
        [str(binary), "--v23-config", str(X1_V23_YAML)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    output_lines: list[str] = []
    ready = False
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            line = proc.stdout.readline()
            if not line:
                if proc.poll() is not None:
                    break
                time.sleep(0.02)
                continue
            output_lines.append(line)
            if "reconstructed controller_v2_3 started:" in line:
                ready = True
                break
        assert ready, f"Missing ControlRuntime readiness marker. Output:\n{''.join(output_lines)}"
    finally:
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)
