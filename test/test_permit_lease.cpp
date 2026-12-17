#include "humanoid_motion_server/ownership_wire.hpp"
#include "humanoid_motion_server/pending_move_goals.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <string>

namespace {

using hc::motion::OwnershipWire;

TEST(PermitLease, PeerHeartbeatCannotExtendMotionOrVrOutput) {
  for (const bool vr : {false, true}) {
    for (const double timeout : {1.0, 5.0}) {
      OwnershipWire wire("motion", timeout, false);
      const std::string key = vr ? "hc1:c:s:1:vr:demo" : "hc1:c:s:1:motion:";
      const std::string peers = "#" + wire.instance_id() + "#teleop";
      ASSERT_TRUE(wire.on_permit(key + "#revoke" + peers, 1, 1, 0., true).accepted);
      ASSERT_TRUE(wire.on_permit(key + "#grant" + peers, 2, 2, 0., true).accepted);
      EXPECT_TRUE(wire.channel_permitted(vr, .299));
      EXPECT_TRUE(wire.output_authorized(vr, .300));
      EXPECT_FALSE(wire.output_authorized(vr, .301));
      EXPECT_FALSE(wire.output_authorized(!vr, .301));
      // Losing an output lease must not accelerate another controller's takeover.
      EXPECT_FALSE(wire.on_permit("hc1:new:s:2:motion:#revoke" + peers, 3, 3, .4, true).accepted);
      EXPECT_NE(wire.heartbeat_ack(4, .4, true).find("\"success\":false"), std::string::npos);
      EXPECT_TRUE(wire.on_permit("hc1:new:s:2:motion:#revoke" + peers, 5, 5, timeout + .1, true).accepted);
    }
  }
}

TEST(PermitLease, SameGrantAfterGapFencesTargetsEvenBeforeHeartbeatRuns) {
  OwnershipWire wire("motion", 1., false);
  const std::string peers = "#" + wire.instance_id() + "#teleop";
  const std::string grant = "hc1:c:s:1:motion:#grant" + peers;
  ASSERT_TRUE(wire.on_permit("hc1:c:s:1:motion:#revoke" + peers, 1, 1, 0., true).accepted);
  ASSERT_TRUE(wire.on_permit(grant, 2, 2, .01, true).accepted);
  EXPECT_FALSE(wire.on_permit(grant, 3, 3, .02, true).should_reset);
  const auto resumed = wire.on_permit(grant, 4, 4, .33, true);
  EXPECT_TRUE(resumed.accepted);
  EXPECT_TRUE(resumed.should_reset);
  EXPECT_EQ(wire.cutoff_ns(), 4);
}

TEST(PermitLease, LegacyRenewalAfterGapResetsAndCannotReplayStamp) {
  OwnershipWire wire("motion", 1., false);
  EXPECT_FALSE(wire.output_authorized(false, 0.));
  ASSERT_TRUE(wire.on_permit("motion:3", 1, 1, 0., true).accepted);
  EXPECT_TRUE(wire.output_authorized(false, .299));
  EXPECT_FALSE(wire.on_permit("motion:3", 1, 2, .299, true).accepted);
  EXPECT_FALSE(wire.output_authorized(false, .301));
  EXPECT_TRUE(wire.on_permit("motion:3", 3, 3, .31, true).should_reset);
  EXPECT_EQ(wire.cutoff_ns(), 3);
  EXPECT_FALSE(wire.on_permit("vr:4", 4, 300000005, .32, true).accepted);
  EXPECT_FALSE(wire.on_permit("vr:4", 0, 5, .33, true).accepted);
}

TEST(PermitLease, DelayCountsAgainstBudgetAndFutureStampAddsNoTime) {
  OwnershipWire wire("motion", 1., false);
  ASSERT_TRUE(wire.on_permit("motion:10", 1000000000, 1200000000, 2., true).accepted);
  EXPECT_TRUE(wire.output_authorized(false, 2.099));
  EXPECT_FALSE(wire.output_authorized(false, 2.101));
  ASSERT_TRUE(wire.on_permit("motion:10", 1440000000, 1400000000, 2.2, true).accepted);
  EXPECT_FALSE(wire.output_authorized(false, 2.501));
}

TEST(PermitLease, TighterTimeoutAndInvalidClockFailClosed) {
  OwnershipWire wire("motion", .1, false);
  ASSERT_TRUE(wire.on_permit("vr:7", 1, 1, 1., true).accepted);
  EXPECT_TRUE(wire.output_authorized(true, 1.09));
  EXPECT_FALSE(wire.output_authorized(true, 1.11));
  EXPECT_FALSE(wire.output_authorized(true, .99));
  EXPECT_FALSE(wire.output_authorized(true, std::numeric_limits<double>::quiet_NaN()));
}

TEST(PendingMoveGoals, OldWorkerCannotReplaceNewGoalOrCancelOtherArm) {
  hc::motion::PendingMoveGoals<int> pending;
  pending.remember("left", 1);
  pending.remember("right", 2);
  pending.remember("left", 3);
  EXPECT_FALSE(pending.take("left", 1));
  EXPECT_FALSE(pending.take("right", 3));
  EXPECT_TRUE(pending.take("left", 3));
  EXPECT_FALSE(pending.take("left", 3));
  EXPECT_TRUE(pending.take("right", 2));
}

TEST(PendingMoveGoals, DelayedWorkerRejectedAfterGrantGapAndOwnerChange) {
  OwnershipWire wire("motion", 1., false);
  hc::motion::PendingMoveGoals<int> pending;
  auto permit = [&](const char* owner, int64_t stamp, double now) {
    const auto update = wire.on_permit(owner, stamp, stamp, now, true);
    ASSERT_TRUE(update.accepted);
    if (update.should_reset) pending.clear();
  };
  permit("motion:1", 1, 0.);
  pending.remember("arm", 1);
  permit("motion:1", 2, .05);
  EXPECT_TRUE(pending.take("arm", 1));
  pending.remember("arm", 2);
  permit("motion:1", 3, .36);
  ASSERT_TRUE(wire.channel_permitted(false, .36));
  EXPECT_FALSE(pending.take("arm", 2));
  pending.remember("arm", 3);
  permit("vr:2", 4, .37);
  permit("motion:3", 5, .38);
  ASSERT_TRUE(wire.channel_permitted(false, .38));
  EXPECT_FALSE(pending.take("arm", 3));
}

}  // namespace
