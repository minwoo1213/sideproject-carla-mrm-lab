#include <gtest/gtest.h>
#include "mrm_arbiter/arbiter.hpp"
using namespace mrm;

// Tunables mirror config/arbiter.yaml. emergency_decel (8.0) is intentionally
// far above max_decel (3.0) so EMERGENCY_STOP outruns the jerk-limited
// PROMPT_STOP ramp; reduced/clear/creep speeds are the per-maneuver targets.
ManeuverCfg cfg() {
  return ManeuverCfg{
      /*max_decel=*/3.0,
      /*max_jerk=*/5.0,
      /*emergency_decel=*/8.0,
      /*reduced_speed=*/6.0,
      /*clear_speed=*/4.0,
      /*creep_speed=*/1.0,
      /*creep_lateral_w=*/0.15};
}

TEST(Arbiter, NonePassesNominalThrough) {
  Arbiter a(cfg());
  Cmd out = a.step(Maneuver::NONE, Cmd{8.0, 0.1}, 8.0, 0.05);
  EXPECT_DOUBLE_EQ(out.v, 8.0);
  EXPECT_DOUBLE_EQ(out.w, 0.1);
}

TEST(Arbiter, PromptStopRampsDownJerkLimited) {
  Arbiter a(cfg());
  const double v_cur = 8.0, dt = 0.1;
  Cmd out = a.step(Maneuver::PROMPT_STOP, Cmd{8.0, 0.0}, v_cur, dt);
  EXPECT_LT(out.v, v_cur);   // slowing
  EXPECT_GE(out.v, 0.0);     // never negative
  // Jerk-limited: first-step decel is max_jerk*dt (0.5), NOT max_decel (3.0),
  // so v = 8 - 0.5*0.1 = 7.95 (a gentle ramp, not an instant 3 m/s^2 slam).
  EXPECT_NEAR(out.v, 7.95, 1e-9);
}

TEST(Arbiter, EmergencyStopDecelsFasterThanPromptStop) {
  Arbiter prompt(cfg()), emergency(cfg());
  const double v_cur = 8.0, dt = 0.1;
  Cmd p = prompt.step(Maneuver::PROMPT_STOP, Cmd{8.0, 0.0}, v_cur, dt);
  Cmd e = emergency.step(Maneuver::EMERGENCY_STOP, Cmd{8.0, 0.0}, v_cur, dt);
  EXPECT_LT(e.v, p.v);       // emergency sheds more speed in the same step
  // No jerk cap: full emergency_decel applied -> v = 8 - 8*0.1 = 7.2.
  EXPECT_NEAR(e.v, 7.2, 1e-9);
}

TEST(Arbiter, EmergencyStopClampsAtZero) {
  Arbiter a(cfg());
  // 0.5 - 8*0.1 would be negative -> clamped to 0.
  Cmd out = a.step(Maneuver::EMERGENCY_STOP, Cmd{0.5, 0.0}, 0.5, 0.1);
  EXPECT_DOUBLE_EQ(out.v, 0.0);
}

TEST(Arbiter, ReducedSpeedContinueNeverExceedsCurrent) {
  Arbiter a(cfg());
  // Non-re-accel invariant: v_cur=2 is below reduced_speed=6, so we must hold
  // 2 (min(6,2)) and NOT accelerate up to the 6 m/s profile target.
  Cmd out = a.step(Maneuver::REDUCED_SPEED_CONTINUE, Cmd{8.0, 0.2}, 2.0, 0.05);
  EXPECT_DOUBLE_EQ(out.v, 2.0);
  EXPECT_DOUBLE_EQ(out.w, 0.2);   // keeps nominal steering
}

TEST(Arbiter, ReducedSpeedContinueClampsToProfileTarget) {
  Arbiter a(cfg());
  // v_cur=10 above reduced_speed=6 -> slow down to the reduced target.
  Cmd out = a.step(Maneuver::REDUCED_SPEED_CONTINUE, Cmd{10.0, 0.0}, 10.0, 0.05);
  EXPECT_DOUBLE_EQ(out.v, 6.0);
}

TEST(Arbiter, DeferredAndLimpAlsoUseReducedSpeed) {
  Arbiter a(cfg()), b(cfg());
  Cmd d = a.step(Maneuver::DEFERRED_TO_SAFE_POINT, Cmd{10.0, 0.0}, 10.0, 0.05);
  Cmd l = b.step(Maneuver::LIMP_TO_SAFE_EXIT, Cmd{10.0, 0.0}, 10.0, 0.05);
  EXPECT_DOUBLE_EQ(d.v, 6.0);
  EXPECT_DOUBLE_EQ(l.v, 6.0);
}

TEST(Arbiter, ClearConflictZoneUsesClearSpeedClampedByCurrent) {
  Arbiter a(cfg()), b(cfg());
  // Above clear_speed -> clamp down to clear_speed (4).
  Cmd fast = a.step(Maneuver::CLEAR_CONFLICT_ZONE, Cmd{10.0, 0.0}, 10.0, 0.05);
  EXPECT_DOUBLE_EQ(fast.v, 4.0);
  // Below clear_speed -> non-re-accel holds current (3), never speeds up to 4.
  Cmd slow = b.step(Maneuver::CLEAR_CONFLICT_ZONE, Cmd{10.0, 0.0}, 3.0, 0.05);
  EXPECT_DOUBLE_EQ(slow.v, 3.0);
}

TEST(Arbiter, CreepUsesCreepSpeedAndLateralNudge) {
  Arbiter a(cfg());
  Cmd out = a.step(Maneuver::CREEP_TO_SHOULDER_EDGE, Cmd{8.0, 0.0}, 8.0, 0.05);
  EXPECT_DOUBLE_EQ(out.v, 1.0);    // creep_speed, clamped by v_cur (8)
  EXPECT_DOUBLE_EQ(out.w, 0.15);   // creep_lateral_w overrides nominal.w
}
