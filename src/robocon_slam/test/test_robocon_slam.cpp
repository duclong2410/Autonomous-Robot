#include <gtest/gtest.h>
#include "robocon_core/field_spec.hpp"
#include "robocon_slam/slam_engine.hpp"

#include <cmath>
#include <random>
#include <vector>

using namespace robocon;

namespace {
std::vector<float> RaycastArenaWalls(const Pose2D& gt, int n_rays = 360, unsigned seed = 7) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.008);
  std::vector<float> ranges(n_rays, 12.0f);
  // Simulate outer walls +-5.5m and inner L1 walls +-3.0m
  for (int i = 0; i < n_rays; ++i) {
    double ang = gt.yaw - M_PI + i * (2.0 * M_PI / n_rays);
    double dx = std::cos(ang), dy = std::sin(ang);
    double best_t = 12.0;
    // Outer fence x=+-5.5, y=+-5.5
    if (std::abs(dx) > 1e-6) {
      for (double wx : {-5.5, 5.5}) {
        double t = (wx - gt.x) / dx;
        double y = gt.y + t * dy;
        if (t > 0.1 && std::abs(y) <= 5.5) best_t = std::min(best_t, t);
      }
      // L1 west/east walls x=+-3.0, y in [-3,3]
      for (double wx : {-3.0, 3.0}) {
        double t = (wx - gt.x) / dx;
        double y = gt.y + t * dy;
        if (t > 0.1 && std::abs(y) <= 3.0) best_t = std::min(best_t, t);
      }
    }
    if (std::abs(dy) > 1e-6) {
      for (double wy : {-5.5, 5.5}) {
        double t = (wy - gt.y) / dy;
        double x = gt.x + t * dx;
        if (t > 0.1 && std::abs(x) <= 5.5) best_t = std::min(best_t, t);
      }
      for (double wy : {-3.0, 3.0}) {
        double t = (wy - gt.y) / dy;
        double x = gt.x + t * dx;
        if (t > 0.1 && std::abs(x) <= 3.0) best_t = std::min(best_t, t);
      }
    }
    ranges[i] = static_cast<float>(std::clamp(best_t + noise(rng), 0.1, 12.0));
  }
  return ranges;
}
}  // namespace

TEST(SlamTest, BuildsEmptyGridAndTracksNoisyOdomWithScanMatching) {
  SlamEngine slam;
  Pose2D gt{-4.5, -4.5, 0.5 * M_PI};
  slam.Initialize(gt, FloorLevel::GROUND);

  // Confirm grid starts completely unknown (-1)
  EXPECT_EQ(slam.Layer(FloorLevel::GROUND).CellValue(240, 240), -1);

  double sq_err_sum = 0.0;
  double yaw_err_sum = 0.0;
  int steps = 80;
  const double dt = 0.1;
  for (int k = 0; k < steps; ++k) {
    double v_true = 0.55;
    double w_true = (k > 35 && k < 50) ? 0.25 : 0.0;
    gt.x += v_true * std::cos(gt.yaw) * dt;
    gt.y += v_true * std::sin(gt.yaw) * dt;
    gt.yaw = NormalizeAngle(gt.yaw + w_true * dt);

    // Inject intentional wheel odometry drift (+6% scale error)
    slam.UpdateOdometryAndImu(dt, v_true * 1.06, w_true * 0.95, w_true, 0.0, 0.0);
    auto scan = RaycastArenaWalls(gt, 360, static_cast<unsigned>(k + 1));
    slam.ProcessScan(scan, -M_PI, static_cast<float>(2.0 * M_PI / 360.0), 0.08f, 12.0f, 0.0);

    auto est = slam.EstimatePose();
    sq_err_sum += std::pow(est.x - gt.x, 2) + std::pow(est.y - gt.y, 2);
    yaw_err_sum += std::pow(NormalizeAngle(est.yaw - gt.yaw), 2);
  }
  double rmse_xy = std::sqrt(sq_err_sum / steps);
  double rmse_yaw_deg = std::sqrt(yaw_err_sum / steps) * 180.0 / M_PI;
  EXPECT_LE(rmse_xy, 0.08);
  EXPECT_LE(rmse_yaw_deg, 4.0);
  // L1 wall at x=-3.0, y=0.0 should be marked occupied in the SLAM map
  EXPECT_GT(slam.Layer(FloorLevel::GROUND).OccupiedProb(-3.0, 0.0), 0.65);
}

TEST(SlamTest, ElevationStateMachineTransitionsWithHysteresis) {
  SlamEngine slam;
  slam.Initialize({-3.5, 2.7, -0.5 * M_PI}, FloorLevel::GROUND);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::GROUND);

  // Enter ramp (pitch ~ -0.17 rad, smoothed by IMU low-pass filter)
  for (int i = 0; i < 6; ++i) slam.UpdateOdometryAndImu(0.1, 0.6, 0.0, 0.0, 0.0, -0.17);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::RAMP);
  EXPECT_FALSE(slam.IsUpdatingMap());

  // Travel up 3.55m ramp and level out onto L1/Transfer
  for (int i = 0; i < 12; ++i) slam.UpdateOdometryAndImu(0.5, 0.6, 0.0, 0.0, 0.0, -0.16);
  for (int i = 0; i < 12; ++i) slam.UpdateOdometryAndImu(0.05, 0.2, 0.0, 0.0, 0.0, 0.0);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::LEVEL1);
  EXPECT_TRUE(slam.IsUpdatingMap());

  // Extend jack-legs -> STEP_CLIMB -> retract -> LEVEL2
  slam.UpdateOdometryAndImu(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, -0.35, -0.35);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::STEP_CLIMB);
  slam.UpdateOdometryAndImu(0.2, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::LEVEL2);
}

TEST(SlamTest, WheelAxleOffsetPivotKinematics) {
  SlamEngine slam;
  const double d_axle = 0.20;
  const double yaw0 = 0.5 * M_PI;
  const double w = -1.0;
  const double dt = 0.1;
  slam.SetWheelAxleOffset(d_axle);
  slam.Initialize({-4.0, 3.0, yaw0}, FloorLevel::GROUND);
  for (int i = 0; i < 31; ++i) {
    slam.UpdateOdometryAndImu(dt, 0.0, w, w, 0.0, 0.0);
  }
  auto est = slam.EstimatePose();
  double yaw1 = est.yaw;
  double exp_x = -4.0 - d_axle * (std::cos(yaw1) - std::cos(yaw0));
  double exp_y = 3.0 - d_axle * (std::sin(yaw1) - std::sin(yaw0));
  EXPECT_NEAR(est.x, exp_x, 1e-6);
  EXPECT_NEAR(est.y, exp_y, 1e-6);
}

TEST(SlamTest, RampClimbAndReverseReturnsToGround) {
  SlamEngine slam;
  slam.Initialize({-3.5, 2.7, -0.5 * M_PI}, FloorLevel::GROUND);

  // Climb ramp to crest without settling on L1
  for (int i = 0; i < 6; ++i) slam.UpdateOdometryAndImu(0.1, 0.6, 0.0, 0.0, 0.0, -0.17);
  ASSERT_EQ(slam.CurrentLevel(), FloorLevel::RAMP);
  for (int i = 0; i < 11; ++i) slam.UpdateOdometryAndImu(0.5, 0.6, 0.0, 0.0, 0.0, -0.17);
  EXPECT_GT(slam.EstimatedElevationZ(), 0.45);

  // Reverse back down the ramp onto flat ground
  for (int i = 0; i < 12; ++i) slam.UpdateOdometryAndImu(0.5, -0.6, 0.0, 0.0, 0.0, -0.17);
  for (int i = 0; i < 10; ++i) slam.UpdateOdometryAndImu(0.05, -0.2, 0.0, 0.0, 0.0, 0.0);
  EXPECT_EQ(slam.CurrentLevel(), FloorLevel::GROUND);
  EXPECT_TRUE(slam.IsUpdatingMap());
}
