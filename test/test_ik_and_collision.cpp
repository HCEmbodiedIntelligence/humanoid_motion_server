#include "humanoid_motion_server/channel_config.hpp"
#include "humanoid_motion_server/mesh_vertex.hpp"
#include "humanoid_motion_server/collision_guard_core.hpp"
#include "humanoid_motion_server/ownership_wire.hpp"
#include "humanoid_motion_server/pinocchio_ik_core.hpp"
#include "humanoid_motion_server/trajectory.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <vector>

namespace {

TEST(CollisionMeshTest, ReadsIdenticalVerticesFromBothLoaderLayouts) {
  const double legacy[] = {1.5, -0.5, 3.0};
  auto modern = std::make_shared<std::vector<double>>(legacy, legacy + 3);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(&hc::collision::mesh_vertex(legacy, i), &legacy[i]);
    EXPECT_EQ(&hc::collision::mesh_vertex(modern, i), &modern->at(i));
    EXPECT_EQ(hc::collision::mesh_vertex(legacy, i), hc::collision::mesh_vertex(modern, i));
  }
}

std::filesystem::path pkg_root() {
  return std::filesystem::path(__FILE__).parent_path().parent_path();
}

TEST(PinocchioIkCoreTest, DualArmSimultaneousSolveWithPostureAndLimits) {
  const auto urdf = pkg_root() / "urdf/test_humanoid.urdf";
  ASSERT_TRUE(std::filesystem::is_regular_file(urdf));

  const std::vector<std::string> free_joints = {
      "left_shoulder_pitch", "left_elbow",
      "right_shoulder_pitch", "right_elbow",
  };
  hc::v23::PinocchioInterfaceV3 iface(urdf, free_joints);
  for (const auto& tool : hc::motion::load_tools(pkg_root() / "config/tools.yaml")) {
    iface.add_tool_frame(tool.child_frame, tool.parent_frame, tool.placement);
  }
  iface.set_joint_bound("left_shoulder_pitch", -2.0, 2.0);
  iface.set_joint_bound("right_shoulder_pitch", -2.0, 2.0);

  const Eigen::VectorXd q0 = iface.copy_q();
  Eigen::VectorXd q_goal = q0;
  q_goal[iface.joints()[0].q_index] = 0.25;
  q_goal[iface.joints()[1].q_index] = -0.35;
  q_goal[iface.joints()[2].q_index] = -0.20;
  q_goal[iface.joints()[3].q_index] = -0.30;

  const auto left_target = iface.relative_pose("base_link", "left_tool0", q_goal);
  const auto right_target = iface.relative_pose("base_link", "right_tool0", q_goal);

  hc::v23::TargetStore targets;
  targets.set({"base_link", "left_tool0"}, {left_target.translation(), left_target.rotation()});
  targets.set({"base_link", "right_tool0"}, {right_target.translation(), right_target.rotation()});

  std::vector<hc::v23::FrameTaskSpec> pose_tasks(2);
  pose_tasks[0].root = "base_link";
  pose_tasks[0].frame = "left_tool0";
  pose_tasks[0].root_id = iface.frame_id("base_link");
  pose_tasks[0].frame_id = iface.frame_id("left_tool0");
  pose_tasks[0].position_cost = 10.0;
  pose_tasks[0].orientation_cost = 1.0;
  pose_tasks[0].gain = 10.0;

  pose_tasks[1].root = "base_link";
  pose_tasks[1].frame = "right_tool0";
  pose_tasks[1].root_id = iface.frame_id("base_link");
  pose_tasks[1].frame_id = iface.frame_id("right_tool0");
  pose_tasks[1].position_cost = 10.0;
  pose_tasks[1].orientation_cost = 1.0;
  pose_tasks[1].gain = 10.0;

  hc::v23::JointTaskSpec posture;
  posture.joint_names = free_joints;
  posture.free_columns = {0, 1, 2, 3};
  posture.cost = 0.05;
  posture.gain = 1.0;
  posture.target = {0.0, 0.0, 0.0, 0.0};
  posture.has_target = true;

  Eigen::VectorXd vel_lim = Eigen::VectorXd::Constant(4, 1.5);
  Eigen::VectorXd acc_lim = Eigen::VectorXd::Constant(4, 12.0);
  Eigen::VectorXd prev_vel = Eigen::VectorXd::Zero(4);

  Eigen::VectorXd q = q0;
  for (int iter = 0; iter < 150; ++iter) {
    const auto res = hc::v23::solve_multi_task_ik(
        iface, q, pose_tasks, {}, {posture}, targets, 0.01, 1e-3,
        vel_lim, acc_lim, &prev_vel, nullptr);
    q = iface.clip_configuration(iface.integrate_free(q, res.velocity, 0.01));
    prev_vel = res.velocity;
  }

  const auto left_final = iface.relative_pose("base_link", "left_tool0", q);
  const auto right_final = iface.relative_pose("base_link", "right_tool0", q);
  EXPECT_LT((left_final.translation() - left_target.translation()).norm(), 2e-3);
  EXPECT_LT((right_final.translation() - right_target.translation()).norm(), 2e-3);
}

TEST(PinocchioIkCoreTest, ActiveColumnsFreezeInactiveArm) {
  const auto urdf = pkg_root() / "urdf/test_humanoid.urdf";
  const std::vector<std::string> free_joints = {
      "left_shoulder_pitch", "left_elbow",
      "right_shoulder_pitch", "right_elbow",
  };
  hc::v23::PinocchioInterfaceV3 iface(urdf, free_joints);
  for (const auto& tool : hc::motion::load_tools(pkg_root() / "config/tools.yaml")) {
    iface.add_tool_frame(tool.child_frame, tool.parent_frame, tool.placement);
  }
  const Eigen::VectorXd q0 = iface.copy_q();
  Eigen::VectorXd q_goal = q0;
  q_goal[iface.joints()[0].q_index] = 0.25;
  q_goal[iface.joints()[1].q_index] = -0.35;
  const auto left_target = iface.relative_pose("base_link", "left_tool0", q_goal);

  hc::v23::TargetStore targets;
  targets.set({"base_link", "left_tool0"}, {left_target.translation(), left_target.rotation()});
  hc::v23::FrameTaskSpec task;
  task.root = "base_link";
  task.frame = "left_tool0";
  task.root_id = iface.frame_id("base_link");
  task.frame_id = iface.frame_id("left_tool0");
  task.position_cost = 10.0;
  task.orientation_cost = 1.0;
  task.gain = 10.0;

  std::vector<bool> active_cols = {true, true, false, false};
  const Eigen::VectorXd vel_lim = Eigen::VectorXd::Constant(4, 1.5);
  const auto res = hc::v23::solve_multi_task_ik(
      iface, q0, {task}, {}, {}, targets, 0.01, 1e-3,
      vel_lim, std::nullopt, nullptr, &active_cols);
  EXPECT_DOUBLE_EQ(res.velocity[2], 0.0);
  EXPECT_DOUBLE_EQ(res.velocity[3], 0.0);
  EXPECT_GT(res.velocity.head<2>().norm(), 1e-3);
}

TEST(TrajectoryTest, QuinticJointAndCartesianConverge) {
  Eigen::VectorXd start(2);
  start << 0.0, -0.5;
  Eigen::VectorXd goal(2);
  goal << 0.8, 0.3;
  hc::motion::JointTrajectory jt(start, goal, 0.8, 2.4, 1.0);
  EXPECT_GT(jt.duration(), 0.1);
  hc::motion::JointStepResult step;
  for (int i = 0; i < 500 && !step.done; ++i) {
    step = jt.step(0.01);
  }
  EXPECT_TRUE(step.done);
  EXPECT_NEAR((step.positions - goal).norm(), 0.0, 1e-9);

  pinocchio::SE3 p0 = pinocchio::SE3::Identity();
  pinocchio::SE3 p1(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                    Eigen::Vector3d(0.2, -0.1, 0.15));
  hc::motion::CartesianTrajectory ct(p0, p1, 0.2, 0.8, 1.0);
  hc::motion::CartesianStepResult cstep;
  for (int i = 0; i < 500 && !cstep.done; ++i) {
    cstep = ct.step(0.01);
  }
  EXPECT_TRUE(cstep.done);
  EXPECT_NEAR((cstep.pose.translation - p1.translation()).norm(), 0.0, 1e-9);
}

TEST(OwnershipWireTest, DaggerPermitHandshakeAndRevokeFencing) {
  hc::motion::OwnershipWire wire("motion", 1.0);
  EXPECT_TRUE(wire.channel_permitted(false, 10.0));  // standalone before permit

  const auto r1 = wire.on_permit("hc1:sess1:3:vr#revoke#m1#t1", 1000, 1000, 10.0, true);
  EXPECT_TRUE(r1.accepted);
  EXPECT_TRUE(r1.should_reset);
  EXPECT_TRUE(r1.should_send_ack);
  EXPECT_TRUE(r1.ack_success);
  EXPECT_FALSE(wire.channel_permitted(true, 10.1));
  EXPECT_FALSE(wire.channel_permitted(false, 10.1));

  const auto r2 = wire.on_permit("hc1:sess1:3:vr#grant#m1#t1", 2000, 2000, 10.2, true);
  EXPECT_TRUE(r2.accepted);
  EXPECT_TRUE(r2.should_send_ack);
  EXPECT_TRUE(wire.channel_permitted(true, 10.3));
  EXPECT_FALSE(wire.channel_permitted(false, 10.3));
  EXPECT_EQ(wire.wrap_owned_frame_id("base"), "hc1:sess1:3:vr#base");

  // Permit timeout > 1.0s revokes output authorization
  EXPECT_FALSE(wire.channel_permitted(true, 11.5));

  // Transition back to motion grant
  const auto r3 = wire.on_permit("hc1:sess1:4:motion#grant#m1#t1", 3000, 3000, 12.0, true);
  EXPECT_TRUE(r3.accepted);
  EXPECT_FALSE(wire.channel_permitted(true, 12.1));
  EXPECT_TRUE(wire.channel_permitted(false, 12.1));

  // Heartbeat JSON contains required participant & instance fields
  const auto ack_json = wire.format_ack_json(3000, true, "", true);
  EXPECT_NE(ack_json.find("\"participant\":\"motion\""), std::string::npos);
  EXPECT_NE(ack_json.find("\"token\":\"hc1:sess1:4:motion\""), std::string::npos);
}

TEST(OwnershipWireTest, RegisteredControllerBindsGrantsAndRecoversLostAck) {
  hc::motion::OwnershipWire wire("motion", 1.0, false);
  int64_t stamp = 1000000000;
  const auto send = [&](const std::string& token, const std::string& phase) {
    ++stamp;
    return wire.on_permit(token + "#" + phase + "#" + wire.instance_id() + "#teleop-boot",
                          stamp, stamp, 10.0, true);
  };
  const std::string hold = "hc1:controller:session:1::";
  const std::string automatic = "hc1:controller:session:2:motion:";
  const std::string manual = "hc1:controller:session:3:vr:grasp";
  EXPECT_FALSE(wire.channel_permitted(false, 10.0));
  EXPECT_FALSE(send("hc1:session:9:motion", "grant").accepted);
  EXPECT_TRUE(send(hold, "revoke").accepted);
  EXPECT_FALSE(send(hold, "grant").accepted);
  EXPECT_FALSE(send(automatic, "grant").accepted);
  EXPECT_TRUE(send(automatic, "revoke").should_reset);
  EXPECT_TRUE(send(automatic, "grant").should_send_ack);
  EXPECT_TRUE(wire.channel_permitted(false, 10.0));
  EXPECT_FALSE(wire.channel_permitted(true, 10.0));
  const auto fence = wire.cutoff_ns();
  const auto retry = send(automatic, "grant");
  EXPECT_TRUE(retry.should_send_ack);
  EXPECT_FALSE(retry.should_reset);
  EXPECT_EQ(wire.cutoff_ns(), fence);
  EXPECT_NE(wire.format_ack_json(stamp, true, "", true).find(automatic), std::string::npos);
  EXPECT_TRUE(send(manual, "revoke").should_reset);
  EXPECT_FALSE(send("hc1:controller:session:3:vr:other", "grant").accepted);
  EXPECT_FALSE(send(automatic, "revoke").accepted);
  EXPECT_TRUE(send(manual, "grant").accepted);
  EXPECT_TRUE(wire.channel_permitted(true, 10.0));
  EXPECT_FALSE(wire.channel_permitted(false, 10.0));
  EXPECT_EQ(wire.wrap_owned_frame_id("base"), manual + "#base");
  const auto stopped = send("hc1:controller:session:4::", "off");
  EXPECT_TRUE(stopped.should_reset);
  EXPECT_FALSE(wire.channel_permitted(false, 10.0));
  EXPECT_FALSE(send(manual, "grant").accepted);
  EXPECT_FALSE(send(manual, "revoke").accepted);
  ++stamp;
  EXPECT_TRUE(wire.on_permit("vr:7", stamp, stamp, 10.1, true).accepted);
  EXPECT_TRUE(wire.channel_permitted(true, 10.1));
}

TEST(OwnershipWireTest, RejectedPeerStampAndEpochLeaveTheActiveGrantUnchanged) {
  hc::motion::OwnershipWire wire("motion", 1.0);
  const std::string token = "hc1:controller:session:7:motion:";
  const auto peer = "#" + wire.instance_id() + "#teleop";
  const int64_t now = 2000000000;
  EXPECT_FALSE(wire.on_permit(token + "#revoke" + peer, 0, now, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit(token + "#revoke" + peer, now - 300000001, now, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit(token + "#revoke#other#teleop", now, now, 2., true).accepted);
  EXPECT_TRUE(wire.on_permit(token + "#revoke" + peer, now, now, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit(token + "#grant" + peer, now, now, 2., true).accepted);
  EXPECT_TRUE(wire.on_permit(token + "#grant" + peer, now+1, now+1, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit("hc1:session:8:vr#grant#m#t", now+2, now+2, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit("hc1:other:session:9:vr:n#grant" + peer, now+2, now+2, 2., true).accepted);
  EXPECT_FALSE(wire.on_permit("hc1:controller:session:6:vr:n#revoke" + peer, now+2, now+2, 2., true).accepted);
  EXPECT_TRUE(wire.channel_permitted(false, 2.1));
  EXPECT_FALSE(wire.channel_permitted(false, 3.1));
}

TEST(OwnershipWireTest, OnlyAFreshAcknowledgedGrantCanOpenOutput) {
  hc::motion::OwnershipWire wire("motion", 1.0, false);
  const std::string key = "hc1:c:s:3:motion:";
  const std::string peers = "#" + wire.instance_id() + "#teleop";
  const auto send = [&](const std::string& phase, int64_t stamp, bool fresh) {
    return wire.on_permit(key + "#" + phase + peers, stamp, stamp, 10., fresh);
  };
  EXPECT_TRUE(send("revoke", 1000, false).ack_success);
  EXPECT_FALSE(send("grant", 2000, false).ack_success);
  EXPECT_FALSE(wire.channel_permitted(false, 10.));
  EXPECT_NE(wire.heartbeat_ack(3000, 10., true).find("\"success\":false"), std::string::npos);
  EXPECT_FALSE(wire.output_authorized(false, 10.));
  const auto retry = send("grant", 4000, true);
  EXPECT_TRUE(retry.ack_success);
  EXPECT_TRUE(retry.should_reset);
  EXPECT_EQ(wire.cutoff_ns(), 4000);
  EXPECT_TRUE(wire.output_authorized(false, 10.));
  EXPECT_NE(wire.heartbeat_ack(5000, 10., false).find("\"success\":false"), std::string::npos);
  EXPECT_NE(wire.heartbeat_ack(6000, 10., true).find("\"success\":false"), std::string::npos);
  EXPECT_FALSE(wire.channel_permitted(false, 10.));
}

TEST(OwnershipWireTest, SixFieldTokenRoundTripRequiresCanonicalEpochAndVrIntervention) {
  for (const char* key : {"hc1:c:s:1:motion:", "hc1:c:s:2:vr:segment", "hc1:c:s:3::", "hc1:s:1:motion"}) {
    const auto token = hc::motion::parse_ownership_token(key);
    ASSERT_TRUE(token) << key;
    EXPECT_EQ(token->key(), key);
  }
  for (const char* key : {"hc1::s:1:motion:", "hc1:c::1:motion:", "hc1:c:s:-1:motion:",
                          "hc1:c:s:01:motion:", "hc1:c:s:9223372036854775808:motion:",
                          "hc1:c:s:1:other:", "hc1:c:s:1:motion:segment", "hc1:c:s:1:vr:",
                          "hc1:c:s:1::segment", "hc1:c:s:1:motion:extra:field"}) {
    EXPECT_FALSE(hc::motion::parse_ownership_token(key)) << key;
  }
}

TEST(ChannelConfigTest, LoadDefaultChannelsYaml) {
  const auto path = pkg_root() / "config/channels.yaml";
  const auto channels = hc::motion::load_channels(path);
  EXPECT_GE(channels.size(), 5U);
}

}  // namespace

