#include <gtest/gtest.h>
#include "mrm_aeb/aeb_reflex.hpp"
using namespace mrm;
static const AebCfg CFG{1.5f, 3.0f};
TEST(Aeb, NoObstaclePassThrough) {
  CollisionRisk r; Cmd out = aeb_override(r, Cmd{8.0f, 0.2f}, CFG);
  EXPECT_FLOAT_EQ(out.v, 8.0f); EXPECT_FLOAT_EQ(out.w, 0.2f); }
TEST(Aeb, ImminentTtcHardBrake) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 1.0f; r.distance_m = 20.0f;
  Cmd out = aeb_override(r, Cmd{8.0f, 0.2f}, CFG);
  EXPECT_FLOAT_EQ(out.v, 0.0f); EXPECT_FLOAT_EQ(out.w, 0.2f); }   // hold steer
TEST(Aeb, CloseDistanceHardBrake) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 9.0f; r.distance_m = 2.0f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 0.0f); }
TEST(Aeb, TtcAtThresholdPassesThrough) {   // strict <, so ttc==thr is NOT imminent
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 1.5f; r.distance_m = 20.0f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 8.0f); }
TEST(Aeb, ObstacleFlagRequired) {   // present=false ignores ttc
  CollisionRisk r; r.obstacle_present = false; r.ttc_s = 0.1f; r.distance_m = 0.5f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 8.0f); }
TEST(Aeb, IndependenceOverridesAnyPlanned) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 0.5f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{99.0f, 5.0f}, CFG).v, 0.0f); }
