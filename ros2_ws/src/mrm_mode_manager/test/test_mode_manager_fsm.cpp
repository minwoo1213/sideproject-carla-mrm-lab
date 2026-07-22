#include <gtest/gtest.h>
#include "mrm_mode_manager/mode_manager_fsm.hpp"
using namespace mrm;

TEST(ModeManagerFsm, SuspectGoesNominalToDegraded) {
  ModeManagerFsm f;
  f.update(HealthStatus::SUSPECT, FaultClass::SENSOR, false);
  EXPECT_EQ(f.mode(), AdsMode::DEGRADED);
  EXPECT_EQ(f.fault_class(), FaultClass::SENSOR);
}

TEST(ModeManagerFsm, DegradedRecoversToNominalOnOk) {
  ModeManagerFsm f;
  f.update(HealthStatus::SUSPECT, FaultClass::SENSOR, false);  // DEGRADED
  f.update(HealthStatus::OK, FaultClass::NONE, false);
  EXPECT_EQ(f.mode(), AdsMode::NOMINAL);
  EXPECT_EQ(f.fault_class(), FaultClass::NONE);
}

TEST(ModeManagerFsm, LostEntersMrm) {
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::COMMS, false);
  EXPECT_EQ(f.mode(), AdsMode::MRM);
  EXPECT_EQ(f.fault_class(), FaultClass::COMMS);
}

TEST(ModeManagerFsm, MrmDoesNotRevertWhenInputRecovers) {  // MRM-commit rule
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::SENSOR, false);  // MRM
  f.update(HealthStatus::OK, FaultClass::NONE, false);      // flap: input returns
  EXPECT_EQ(f.mode(), AdsMode::MRM);                        // still MRM
}

TEST(ModeManagerFsm, MrmReachesMrcWhenStopped) {
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::SENSOR, false);  // MRM
  f.update(HealthStatus::LOST, FaultClass::SENSOR, true);   // vehicle stopped
  EXPECT_EQ(f.mode(), AdsMode::MRC);
}
