#include "humanoid_motion_server/v23_feedback.hpp"
#include <gtest/gtest.h>

namespace {
using namespace hc::v23;

TEST(V23Feedback, LatestModeIsExplicitAndLimitedToFullBody) {
  EXPECT_FALSE(best_effort_feedback(false, "best_effort"));
  EXPECT_FALSE(best_effort_feedback(true, ""));
  EXPECT_FALSE(best_effort_feedback(true, "reliable"));
  EXPECT_TRUE(best_effort_feedback(true, "best_effort"));
  EXPECT_THROW(best_effort_feedback(true, "other"), std::invalid_argument);
}

TEST(V23Feedback, PreResetCacheCannotResumeOutput) {
  EXPECT_FALSE(full_feedback_ready(true, true, .01, .5, 10000000));
  EXPECT_FALSE(full_feedback_ready(false, false, .01, .5, 10000000));
  EXPECT_TRUE(full_feedback_ready(false, true, .01, .5, 10000000));
}

TEST(V23Feedback, OriginalAgeLimitsRemainInclusive) {
  EXPECT_TRUE(full_feedback_ready(false, true, .5, .5, 250000000));
  EXPECT_TRUE(full_feedback_ready(false, true, .01, .5, -50000000));
  EXPECT_FALSE(full_feedback_ready(false, true, .51, .5, 0));
  EXPECT_FALSE(full_feedback_ready(false, true, .01, .5, 250000001));
  EXPECT_FALSE(full_feedback_ready(false, true, .01, .5, -50000001));
  EXPECT_FALSE(full_feedback_ready(false, true, .01, .5, 380153000));
}

TEST(V23Feedback, ArrivalGapSpanningTwoReportsIsNotLost) {
  FeedbackWindow stats;
  stats.observe(10000000, 3000000);
  EXPECT_EQ(stats.callbacks, 1u);
  EXPECT_EQ(stats.max_gap_ns, 0);
  stats.next_window();
  stats.observe(390000000, 380153000);
  stats.observe(400000000, 1000000);
  EXPECT_EQ(stats.callbacks, 2u);
  EXPECT_EQ(stats.max_gap_ns, 380000000);
  EXPECT_EQ(stats.max_age_ns, 380153000);
  stats.next_window();
  EXPECT_EQ(stats.callbacks, 0u);
  EXPECT_EQ(stats.max_gap_ns, 0);
  EXPECT_EQ(stats.max_age_ns, 0);
}

TEST(V23Feedback, OnlyBestEffortRequiresAllOutputAxesInEveryMessage) {
  const std::unordered_set<std::string> free{"arm"};
  const std::unordered_set<std::string> all{"arm", "waist"};
  EXPECT_TRUE(feedback_axes_valid({"arm"}, free, all, false));
  EXPECT_FALSE(feedback_axes_valid({"arm"}, free, all, true));
  for (bool best_effort : {false, true}) {
    EXPECT_FALSE(feedback_axes_valid({"waist"}, free, all, best_effort));
    EXPECT_TRUE(feedback_axes_valid({"arm", "waist", "extra"}, free, all, best_effort));
  }
}

TEST(V23Feedback, ResetDropsCachedAuxiliaryAxesUntilRefreshed) {
  FullBodyFeedback cache;
  const std::unordered_set<std::string> all{"arm", "waist"};
  cache.update({"arm", "waist"}, {1., 2.}, all, 10000000, 1.);
  ASSERT_TRUE(cache.complete);
  cache.reset();
  EXPECT_TRUE(cache.joints.empty());
  EXPECT_FALSE(cache.complete);
  EXPECT_EQ(cache.source_ns, 0);
  cache.update({"arm"}, {3.}, all, 20000000, 1.01);
  EXPECT_FALSE(full_feedback_ready(false, cache.complete, 0., .5, 0));
  EXPECT_EQ(cache.joints.count("waist"), 0u);
  EXPECT_TRUE(cache.out_of_order(10000000, 21000000, false));
  EXPECT_FALSE(cache.out_of_order(20000000, 21000000, false));
  cache.update({"arm", "waist"}, {3., 4.}, all, 20000000, 1.011);
  EXPECT_TRUE(full_feedback_ready(false, cache.complete, 0., .5, 0));
  EXPECT_DOUBLE_EQ(cache.joints.at("waist"), 4.);
}

TEST(V23Feedback, RejectsLateFramesAndUsesStrictStampsForBestEffort) {
  FullBodyFeedback cache;
  cache.update({"arm"}, {1.}, {"arm"}, 11000000, 1.);
  EXPECT_TRUE(cache.out_of_order(10000000, 12000000, true));
  EXPECT_TRUE(cache.out_of_order(11000000, 12000000, true));
  EXPECT_FALSE(cache.out_of_order(12000000, 12000000, true));
  EXPECT_FALSE(cache.out_of_order(11000000, 12000000, false));
}

TEST(V23Feedback, ClockRecoveryDropsValuesFromTheOldTimeBase) {
  FullBodyFeedback cache;
  const std::unordered_set<std::string> all{"arm", "waist"};
  cache.update({"arm", "waist"}, {1., 2.}, all, 90000000, 1.);
  EXPECT_TRUE(cache.out_of_order(12000000, 40000000, false));
  EXPECT_FALSE(cache.out_of_order(12000000, 12000000, true));
  EXPECT_FALSE(cache.out_of_order(12000000, 12000000, false));
  cache.update({"arm"}, {3.}, all, 12000000, 1.01);
  EXPECT_FALSE(cache.complete);
  EXPECT_EQ(cache.joints.count("waist"), 0u);
}
}  // namespace
