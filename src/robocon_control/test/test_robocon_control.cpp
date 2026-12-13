#include <gtest/gtest.h>
#include "robocon_control/robot_controller.hpp"

using namespace robocon;

TEST(ControlTest, FreezeLatchLocksMotionAndNeverAutoResumes) {
  FreezeLatch latch;
  ActuatorCommand cmd;
  cmd.linear_v = 0.8;
  cmd.angular_w = 0.5;
  cmd.lift_z = 0.45;
  latch.Freeze(12.0, cmd);
  EXPECT_TRUE(latch.IsFrozen());

  ActuatorCommand desired;
  desired.linear_v = 1.1;
  desired.angular_w = -0.9;
  desired.lift_z = 0.90;
  auto filtered = latch.Filter(desired);
  EXPECT_DOUBLE_EQ(filtered.linear_v, 0.0);
  EXPECT_DOUBLE_EQ(filtered.angular_w, 0.0);
  EXPECT_DOUBLE_EQ(filtered.lift_z, 0.45);

  latch.Resume(false);
  EXPECT_TRUE(latch.IsFrozen());
  latch.Resume(true);
  EXPECT_FALSE(latch.IsFrozen());
  EXPECT_DOUBLE_EQ(latch.Filter(desired).linear_v, 1.1);
}

TEST(ControlTest, WatchdogDetectsStaleAndTilt) {
  SafetyWatchdog wd;
  wd.UpdateStreamTime("clock", 10.0);
  wd.UpdateStreamTime("scan", 10.0);
  EXPECT_TRUE(wd.IsHealthy(10.1));
  EXPECT_FALSE(wd.IsHealthy(10.6));
  EXPECT_FALSE(wd.IsHealthy(10.1, 0.45, 0.5, 0.0, false));
  EXPECT_TRUE(wd.IsHealthy(10.1, 0.45, 0.1, 0.15, false));
}

TEST(ControlTest, GripperEncoderVerification) {
  EXPECT_TRUE(GripperClassifier::VerifyGraspFromEncoders(0.025, 0.025, GripTarget::EARTH));
  EXPECT_FALSE(GripperClassifier::VerifyGraspFromEncoders(0.055, 0.055, GripTarget::EARTH));
  EXPECT_FALSE(GripperClassifier::VerifyGraspFromEncoders(0.175, 0.175, GripTarget::EARTH));
  EXPECT_TRUE(GripperClassifier::VerifyGraspFromEncoders(0.100, 0.100, GripTarget::SKY));
  EXPECT_FALSE(GripperClassifier::VerifyGraspFromEncoders(0.122, 0.122, GripTarget::SKY));
  EXPECT_TRUE(GripperClassifier::VerifyGraspFromEncoders(0.095, 0.095, GripTarget::MUSTIKA));
  EXPECT_FALSE(GripperClassifier::VerifyGraspFromEncoders(0.118, 0.118, GripTarget::MUSTIKA));
}

TEST(ControlTest, ClimbSequencerTransitionsCleanly) {
  ClimbSequencer cs;
  cs.Start(0.0);
  EXPECT_EQ(cs.Phase(), ClimbPhase::EXTEND_LEGS);
  auto c = cs.Step(0.7, -0.34, -0.34, 0.0, 0.0, 0.0);
  EXPECT_EQ(cs.Phase(), ClimbPhase::ADVANCE_FRONT_ONTO_L2);
  c = cs.Step(2.0, -0.34, -0.34, 0.0, 0.0, 0.36);
  EXPECT_EQ(cs.Phase(), ClimbPhase::RETRACT_FRONT_LEG);
  c = cs.Step(2.7, 0.0, -0.34, 0.0, 0.0, 0.36);
  EXPECT_EQ(cs.Phase(), ClimbPhase::ADVANCE_MID_ONTO_L2);
  c = cs.Step(3.8, 0.0, -0.34, 0.0, 0.0, 0.62);
  EXPECT_EQ(cs.Phase(), ClimbPhase::RETRACT_REAR_LEG);
  c = cs.Step(4.6, 0.0, 0.0, 0.0, 0.0, 0.65);
  EXPECT_EQ(cs.Phase(), ClimbPhase::DONE);
  (void)c;
}
