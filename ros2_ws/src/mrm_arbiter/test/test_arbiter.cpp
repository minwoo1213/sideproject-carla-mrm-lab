#include <gtest/gtest.h>
#include "mrm_arbiter/arbiter.hpp"
using namespace mrm;

ArbiterConfig cfg() { return ArbiterConfig{/*max_decel=*/3.0, /*max_jerk=*/5.0, /*comms_continue_sec=*/2.0}; }

TEST(Arbiter, NominalPassesThrough) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::NOMINAL, FaultClass::NONE, Cmd{8.0, 0.1}, 8.0, 0.05, 0.0);
  EXPECT_DOUBLE_EQ(out.v, 8.0);
  EXPECT_DOUBLE_EQ(out.w, 0.1);
}

TEST(Arbiter, SensorMrmDeceleratesTowardZero) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::MRM, FaultClass::SENSOR, Cmd{8.0, 0.0}, 8.0, 0.1, 0.1);
  EXPECT_LT(out.v, 8.0);       // slowing
  EXPECT_GE(out.v, 0.0);       // never negative
}

TEST(Arbiter, CommsMrmContinuesBeforeDeferredStop) {
  Arbiter a(cfg());
  // within comms_continue window -> keep nominal speed
  Cmd early = a.step(AdsMode::MRM, FaultClass::COMMS, Cmd{8.0, 0.0}, 8.0, 0.1, 1.0);
  EXPECT_DOUBLE_EQ(early.v, 8.0);
  // after the window -> begin decel
  Cmd late = a.step(AdsMode::MRM, FaultClass::COMMS, Cmd{8.0, 0.0}, 8.0, 0.1, 2.5);
  EXPECT_LT(late.v, 8.0);
}

TEST(Arbiter, MrcCommandsZero) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::MRC, FaultClass::SENSOR, Cmd{8.0, 0.0}, 0.0, 0.1, 3.0);
  EXPECT_DOUBLE_EQ(out.v, 0.0);
}
