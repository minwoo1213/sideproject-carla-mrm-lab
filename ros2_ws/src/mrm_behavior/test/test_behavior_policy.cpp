#include <gtest/gtest.h>
#include "mrm_behavior/behavior_policy.hpp"
using namespace mrm;
static BehaviorContext valid() { BehaviorContext c; c.context_valid = true; c.in_odd = true; return c; }
static const BehaviorCfg CFG{8.0f};

TEST(Policy, NominalNone)   { EXPECT_EQ(select_maneuver(Mode::NOMINAL, FaultClass::NONE, valid(), CFG), Maneuver::NONE); }
TEST(Policy, DegradedBaselineReducedSpeed) {
  auto c = valid(); c.seek_safe_exit = false;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::REDUCED_SPEED_CONTINUE); }
TEST(Policy, DegradedSeekExitLimps) {
  auto c = valid(); c.sensor_redundancy = true; c.seek_safe_exit = true; c.dist_to_safe_stop_m = 30.0f;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::LIMP_TO_SAFE_EXIT); }
TEST(Policy, DegradedNoRedundancyBlocksLimp) {   // sensor_redundancy=false => cautious, even if exit sought & reachable
  auto c = valid(); c.sensor_redundancy = false; c.seek_safe_exit = true; c.dist_to_safe_stop_m = 30.0f;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::REDUCED_SPEED_CONTINUE); }
TEST(Policy, DegradedRedundancyWithoutSafePointReducedSpeed) {   // redundancy+exit sought but no reachable safe point
  auto c = valid(); c.sensor_redundancy = true; c.seek_safe_exit = true; c.dist_to_safe_stop_m = -1.0f;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::REDUCED_SPEED_CONTINUE); }
TEST(Policy, NoContextFallbackPromptStop) {
  BehaviorContext c; c.context_valid = false;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, JunctionOverridesCommsDeferred) {   // P1 beats P4
  auto c = valid(); c.in_junction = true; c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::CLEAR_CONFLICT_ZONE); }
TEST(Policy, ApproachingJunctionWithinMarginClears) {
  auto c = valid(); c.dist_to_junction_m = 5.0f;   // < 8
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::CLEAR_CONFLICT_ZONE); }
TEST(Policy, JunctionBoundaryAtMarginDoesNotClear) {
  auto c = valid(); c.dist_to_junction_m = 8.0f;    // not < 8
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, OddExitEmergency) {
  auto c = valid(); c.in_odd = false;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::EMERGENCY_STOP); }
TEST(Policy, CommsCriticalPromptStop) {
  auto c = valid(); c.comms_critical = true; c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, CommsDeferredToSafePoint) {
  auto c = valid(); c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::DEFERRED_TO_SAFE_POINT); }
TEST(Policy, CommsDeferredPrefersShoulder) {
  auto c = valid(); c.dist_to_safe_stop_m = 50.0f; c.shoulder_available = true; c.prefer_shoulder = true;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::CREEP_TO_SHOULDER_EDGE); }
TEST(Policy, CommsNoSafePointPromptStop) {
  auto c = valid(); c.dist_to_safe_stop_m = -1.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, SensorLossPromptStop) {
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, valid(), CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, SensorLossPrefersShoulder) {
  auto c = valid(); c.shoulder_available = true; c.prefer_shoulder = true;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::CREEP_TO_SHOULDER_EDGE); }
TEST(Policy, SensorLossShoulderAvailableButNotPreferredPromptStop) {   // shoulder_available alone is not sufficient
  auto c = valid(); c.shoulder_available = true; c.prefer_shoulder = false;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::PROMPT_STOP); }

// System-level fault-class placeholder cascade rows (never produced at runtime yet —
// no detection/injection wired up; enumerated taxonomy only). validCtx() avoids P1/P2
// pre-empting the cascade so these exercise the new placeholder rows specifically.
// Note: the four PROMPT_STOP cases pin the placeholder switch (without it they default
// to the P9 EMERGENCY_STOP net and fail); the two EMERGENCY_STOP cases are intentionally
// redundant with that net — they pin "not PROMPT_STOP", not switch presence.
static BehaviorContext validCtx(){ BehaviorContext c; c.context_valid=true; c.in_odd=true; return c; }
TEST(Policy, LocalizationLossPromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::LOCALIZATION_LOSS, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, PlanningFailurePromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::PLANNING_FAILURE, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, ControlActuatorFaultEmergency){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::CONTROL_ACTUATOR_FAULT, validCtx(), BehaviorCfg{8.0f}), Maneuver::EMERGENCY_STOP); }
TEST(Policy, ComputePowerFaultEmergency){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMPUTE_POWER_FAULT, validCtx(), BehaviorCfg{8.0f}), Maneuver::EMERGENCY_STOP); }
TEST(Policy, MapMismatchPromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::MAP_MISMATCH, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, PredictionFailurePromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::PREDICTION_FAILURE, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
