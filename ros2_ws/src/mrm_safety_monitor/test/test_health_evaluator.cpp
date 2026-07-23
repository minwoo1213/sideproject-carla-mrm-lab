#include <gtest/gtest.h>
#include "mrm_safety_monitor/health_evaluator.hpp"

using mrm::HealthEvaluator;
using mrm::HealthStatus;
using mrm::MonitorConfig;

MonitorConfig cfg() { return MonitorConfig{/*timeout_sec=*/0.2, /*consecutive_miss_threshold=*/3}; }

TEST(HealthEvaluator, FreshSampleIsOk) {
  HealthEvaluator e(cfg());
  EXPECT_EQ(e.update(/*now=*/1.0, /*last_seen=*/0.95), HealthStatus::OK);
}

TEST(HealthEvaluator, FirstStaleTickIsSuspectNotLost) {
  HealthEvaluator e(cfg());
  EXPECT_EQ(e.update(1.0, 0.5), HealthStatus::SUSPECT);  // age 0.5 > 0.2, miss=1 < 3
}

TEST(HealthEvaluator, LostAfterNConsecutiveStaleTicks) {
  HealthEvaluator e(cfg());
  e.update(1.0, 0.5);  // miss 1 -> SUSPECT
  e.update(1.1, 0.5);  // miss 2 -> SUSPECT
  EXPECT_EQ(e.update(1.2, 0.5), HealthStatus::LOST);  // miss 3 -> LOST
}

TEST(HealthEvaluator, RecoveryResetsMissCount) {
  HealthEvaluator e(cfg());
  e.update(1.0, 0.5);           // SUSPECT (miss 1)
  EXPECT_EQ(e.update(1.1, 1.09), HealthStatus::OK);  // fresh -> reset
  EXPECT_EQ(e.miss_count(), 0);
}
