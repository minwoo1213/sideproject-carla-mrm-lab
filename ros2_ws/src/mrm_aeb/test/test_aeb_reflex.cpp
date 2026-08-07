#include <gtest/gtest.h>
#include "mrm_aeb/aeb_reflex.hpp"
using namespace mrm;
// index: [UNKNOWN, VEHICLE, VRU, STATIC]
static const AebCfg CFG{ {2.5f, 1.5f, 3.0f, 1.5f}, {6.0f, 3.0f, 8.0f, 3.0f} };
static CollisionRisk risk(bool present, float dist, float closing, uint8_t cls) {
  CollisionRisk r; r.obstacle_present=present; r.distance_m=dist; r.closing_speed_mps=closing;
  r.obstacle_class=cls; r.ttc_s = closing>0.0f ? dist/closing : 1e9f; return r; }

TEST(Aeb, NoObstaclePassThrough){ EXPECT_FLOAT_EQ(aeb_override(risk(false,50,8,1), Cmd{8,0.2f}, CFG).v, 8.0f); }
TEST(Aeb, AbsentObstacleNeverBrakesEvenIfWouldTrip){ // present=false but closing/ttc/dist WOULD brake a VEHICLE if present -> pins the obstacle_present gate
  EXPECT_FLOAT_EQ(aeb_override(risk(false,1.0f,8.0f,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, RecedingDoesNotBrake){ // closing<=0 => never brake even if close
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,-1.0f,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, ApproachingVehicleTtcBrakes){ // ttc = 10/8 = 1.25 < 1.5
  Cmd o=aeb_override(risk(true,10,8,1), Cmd{8,0.2f}, CFG); EXPECT_FLOAT_EQ(o.v,0.0f); EXPECT_FLOAT_EQ(o.w,0.2f); }
TEST(Aeb, VehicleTtcAboveThresholdPasses){ // ttc = 20/8 = 2.5 > 1.5
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, VruBrakesEarlierThanVehicle){ // ttc=2.5: VRU thr 3.0 => brake; VEHICLE thr 1.5 => pass
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,2), Cmd{8,0}, CFG).v, 0.0f);
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, DistanceGateApproachingOnly){ // dist 2 < min_dist, but only when approaching
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,0.5f,1), Cmd{8,0}, CFG).v, 0.0f);   // approaching -> brake
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,-0.5f,1), Cmd{8,0}, CFG).v, 8.0f); } // receding -> pass
TEST(Aeb, UnknownAtLeastAsConservativeAsVehicle){
  EXPECT_GE(CFG.ttc_threshold[0], CFG.ttc_threshold[1]); EXPECT_GE(CFG.min_dist[0], CFG.min_dist[1]); }
TEST(Aeb, TtcAtThresholdPasses){ // strict < ; ttc=12/8=1.5 == VEHICLE thr
  EXPECT_FLOAT_EQ(aeb_override(risk(true,12,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, IndependenceOverridesAnyPlanned){
  EXPECT_FLOAT_EQ(aeb_override(risk(true,5,8,2), Cmd{99,5}, CFG).v, 0.0f); }
