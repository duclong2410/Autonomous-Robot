#include <gtest/gtest.h>
#include "robocon_nav/planner_nav.hpp"

#include <cmath>
#include <random>

using namespace robocon;

TEST(NavTest, PlanningBenchmark100PairsNoForbiddenCutAndOptimality) {
  const auto field = FieldSpec::V1_1();
  LayeredCostmap cm;
  // Build Ground costmap for RED TR with two active towers on L1 (TR is on Ground)
  cm.Build(field, Team::RED, RobotRole::TR, FloorLevel::GROUND, true, nullptr, {}, "", {});

  GlobalPlanner planner;
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> rx(-5.05, -3.55);
  std::uniform_real_distribution<double> ry(-5.05, 5.05);

  int feasible_tested = 0;
  int feasible_solved = 0;
  double max_p95_ms = 0.0;
  std::vector<double> times;

  for (int i = 0; i < 100; ++i) {
    Pose2D s{rx(rng), ry(rng), 0.0};
    Pose2D g{rx(rng), ry(rng), 0.0};
    if (!cm.IsWorldSafe(s.x, s.y) || !cm.IsWorldSafe(g.x, g.y)) {
      --i;
      continue;
    }
    feasible_tested++;
    auto path = planner.Plan2D(cm, s, g, FloorLevel::GROUND);
    double dijk = planner.DijkstraCost2D(cm, s, g);
    if (dijk > 0.0) {
      ASSERT_TRUE(path.found);
      feasible_solved++;
      times.push_back(path.planning_ms);
      EXPECT_LE(path.total_cost, 1.10 * dijk + 1e-6);
      // Verify 100% of returned segments never cut forbidden zones
      for (size_t k = 0; k + 1 < path.waypoints.size(); ++k) {
        EXPECT_TRUE(cm.IsSegmentSafe(path.waypoints[k].x, path.waypoints[k].y,
                                     path.waypoints[k + 1].x, path.waypoints[k + 1].y));
      }
    }
  }
  std::sort(times.begin(), times.end());
  max_p95_ms = times[static_cast<size_t>(0.95 * times.size())];
  EXPECT_GE(feasible_solved, static_cast<int>(0.95 * feasible_tested));
  EXPECT_LE(max_p95_ms, 200.0);

  // Infeasible goal (TR trying to go inside L1 or Blue side) must be safely rejected
  auto bad = planner.Plan2D(cm, {-4.5, -4.5, 0.0}, {2.0, 0.0, 0.0}, FloorLevel::GROUND);
  EXPECT_FALSE(bad.found);
  auto bad2 = planner.Plan2D(cm, {-4.5, -4.5, 0.0}, {-1.5, 0.0, 0.0}, FloorLevel::GROUND);
  EXPECT_FALSE(bad2.found);
}

TEST(NavTest, MultiLayerPlanningAndNavigationDocking20Routes) {
  const auto field = FieldSpec::V1_1();
  GlobalPlanner planner;
  auto route = planner.PlanMultiLayer(
      field, Team::RED, RobotRole::BR,
      {-4.35, -5.00, 1.57}, FloorLevel::GROUND,
      {-2.20, -2.55, 3.14}, FloorLevel::LEVEL1,
      nullptr, {}, "L1_RED_S");
  ASSERT_TRUE(route.found);
  EXPECT_GE(route.waypoints.size(), 5u);

  // Simulate 20 closed-loop routes with LocalNavigator + ComputeDock
  LayeredCostmap cm;
  cm.Build(field, Team::RED, RobotRole::BR, FloorLevel::LEVEL1, false, nullptr, {}, "L1_RED_S", {});
  LocalNavigator nav;
  std::mt19937 rng(99);
  std::uniform_real_distribution<double> lx(-2.45, -1.90);
  std::uniform_real_distribution<double> ly(-2.45, 2.45);

  int reached_cnt = 0;
  for (int trial = 0; trial < 20; ++trial) {
    Pose2D pose{-2.20, -0.50, 0.0};
    Pose2D goal{lx(rng), ly(rng), 0.5};
    auto p = planner.Plan2D(cm, pose, goal, FloorLevel::LEVEL1);
    if (!p.found) { --trial; continue; }
    nav.Reset();
    size_t wp = 0;
    double cur_v = 0.0;
    const double dt = 0.05;
    for (int step = 0; step < 300; ++step) {
      NavCommand c;
      if (std::hypot(goal.x - pose.x, goal.y - pose.y) < 0.20) {
        c = LocalNavigator::ComputeDock(pose, goal, 0.10, 0.022, 0.035);
      } else {
        c = nav.ComputeControl(pose, p.waypoints, wp, cur_v, dt, false, FloorLevel::LEVEL1, {}, goal.yaw, true);
      }
      pose.x += c.linear_v * std::cos(pose.yaw) * dt;
      pose.y += c.linear_v * std::sin(pose.yaw) * dt;
      pose.yaw = NormalizeAngle(pose.yaw + c.angular_w * dt);
      cur_v = c.linear_v;
      if (c.reached) break;
    }
    if (std::hypot(goal.x - pose.x, goal.y - pose.y) <= 0.030 &&
        std::abs(NormalizeAngle(goal.yaw - pose.yaw)) <= 3.0 * M_PI / 180.0) {
      reached_cnt++;
    }
  }
  EXPECT_GE(reached_cnt, 19);
}

TEST(NavTest, DynamicObstacleBrakingStopsSafely) {
  LocalNavigator nav;
  std::vector<Waypoint> path{{0.0, 0.0, 0.0, FloorLevel::GROUND, ""}, {2.0, 0.0, 0.0, FloorLevel::GROUND, ""}};
  size_t wp = 0;
  // Dynamic obstacle 0.25m dead ahead across all avoidance directions
  std::vector<Eigen::Vector2d> obs;
  for (double y = -0.45; y <= 0.45; y += 0.08) obs.emplace_back(0.25, y);
  auto cmd = nav.ComputeControl({0.0, 0.0, 0.0}, path, wp, 0.8, 0.05, true, FloorLevel::GROUND, obs);
  EXPECT_TRUE(cmd.blocked);
  EXPECT_DOUBLE_EQ(cmd.linear_v, 0.0);
}

TEST(NavTest, IgnoresCarriedLoadInFrontWhenCarrying) {
  LocalNavigator nav;
  std::vector<Waypoint> path{{0.0, 0.0, 0.0, FloorLevel::LEVEL1, ""}, {2.0, 0.0, 0.0, FloorLevel::LEVEL1, ""}};
  size_t wp_empty = 0, wp_carry = 0;
  std::vector<Eigen::Vector2d> obs{{0.40, 0.0}};

  auto cmd_empty = nav.ComputeControl({0.0, 0.0, 0.0}, path, wp_empty, 0.4, 0.05, false, FloorLevel::LEVEL1, obs);
  EXPECT_TRUE(cmd_empty.blocked);

  nav.Reset();
  auto cmd_carry = nav.ComputeControl({0.0, 0.0, 0.0}, path, wp_carry, 0.4, 0.05, true, FloorLevel::LEVEL1, obs);
  EXPECT_FALSE(cmd_carry.blocked);
  EXPECT_GT(cmd_carry.linear_v, 0.0);
}
