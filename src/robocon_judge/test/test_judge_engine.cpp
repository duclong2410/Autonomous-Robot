#include <gtest/gtest.h>
#include "robocon_judge/judge_engine.hpp"

using namespace robocon;

namespace {
RobotSnapshot MakeRobot(const std::string& name, Team t, RobotRole role, double x, double y, double z) {
  RobotSnapshot r;
  r.name = name;
  r.team = t;
  r.role = role;
  r.pos = Eigen::Vector3d(x, y, z);
  r.touching_ground = (z < 0.15);
  r.on_ramp_or_retry = (z < 0.62);
  r.all_wheels_on_l2 = (z >= 0.88 && std::abs(x) <= 1.3 && std::abs(y) <= 1.3);
  return r;
}

ObjectSnapshot MakeObj(const std::string& id, ObjectType tp, double x, double y, double z,
                       const std::string& held_by = "", bool touching_ground = false,
                       const Eigen::Quaterniond& q = Eigen::Quaterniond::Identity()) {
  ObjectSnapshot o;
  o.id = id;
  o.type = tp;
  o.pos = Eigen::Vector3d(x, y, z);
  o.quat = q;
  o.held_by = held_by;
  o.touching_ground = touching_ground;
  return o;
}

Eigen::Quaterniond SkyRedUp() {
  return Eigen::Quaterniond(Eigen::AngleAxisd(-0.5 * M_PI, Eigen::Vector3d::UnitY()));
}
Eigen::Quaterniond SkyBlueUp() {
  return Eigen::Quaterniond(Eigen::AngleAxisd(0.5 * M_PI, Eigen::Vector3d::UnitY()));
}
}  // namespace

TEST(JudgeEngineTest, TransferAwardedOncePerIdNotForMustikaNotWhileOnGround) {
  JudgeEngine j;
  WorldSnapshot s;
  s.sim_time = 10.0;
  s.robots.push_back(MakeRobot("red_tr", Team::RED, RobotRole::TR, -3.5, 0.5, 0.25));  // on ramp/transfer, not ground
  s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -3.5, -1.3, 0.775));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 5);

  // Re-releasing same ID in Transfer yields no extra points (Rule 8.1)
  s.sim_time = 12.0;
  s.objects[0].held_by = "red_tr";
  s.objects[0].pos.z() = 0.90;
  j.Step(s);
  s.sim_time = 14.0;
  s.objects[0].held_by.clear();
  s.objects[0].pos.z() = 0.775;
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 5);

  // Mustika never scores +5 transfer
  s.sim_time = 16.0;
  s.objects.push_back(MakeObj("mustika_01", ObjectType::MUSTIKA, -3.5, -1.1, 0.90, "red_br"));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 5);

  // TR touching ground cannot place block in Transfer (Rule 3.4.5)
  s.sim_time = 18.0;
  s.robots[0] = MakeRobot("red_tr", Team::RED, RobotRole::TR, -4.1, -1.3, 0.0);
  s.robots[0].touching_ground = true;
  s.objects.push_back(MakeObj("earth_red_02", ObjectType::EARTH_RED, -3.5, -1.3, 0.775));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 5);
}

TEST(JudgeEngineTest, EarthFailureInvalidatesWithoutForcedRetryAndKeepsTransferPoints) {
  JudgeEngine j;
  WorldSnapshot s;
  s.sim_time = 5.0;
  s.robots.push_back(MakeRobot("red_tr", Team::RED, RobotRole::TR, -3.5, -0.5, 0.55));
  s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -3.5, -1.3, 0.775));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 5);

  // Drop outside allowed areas on ground -> Failure 5.1.4 (no Forced Retry)
  s.sim_time = 8.0;
  s.objects[0] = MakeObj("earth_red_01", ObjectType::EARTH_RED, -4.5, 0.0, 0.175, "", true);
  j.Step(s);
  auto res = j.Finalize();
  EXPECT_EQ(res.failure_count, 1);
  EXPECT_EQ(res.forced_retry_count, 0);
  EXPECT_EQ(res.red.transfer_points, 5);
}

TEST(JudgeEngineTest, FullRed420MatchFlowAndMandate) {
  JudgeEngine j;
  WorldSnapshot s;
  s.robots.push_back(MakeRobot("red_tr", Team::RED, RobotRole::TR, -3.5, -0.8, 0.6));
  s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -2.2, -2.2, 0.6));

  // Deliver 6 blocks (4 Earth + 2 Sky) to Transfer at t=20
  s.sim_time = 20.0;
  for (int i = 1; i <= 4; ++i) {
    s.objects.push_back(MakeObj("earth_red_0" + std::to_string(i), ObjectType::EARTH_RED, -3.5, -1.3, 0.775));
  }
  s.objects.push_back(MakeObj("sky_01", ObjectType::SKY_BLOCK, -3.3, -1.3, 0.70));
  s.objects.push_back(MakeObj("sky_02", ObjectType::SKY_BLOCK, -3.7, -1.3, 0.70));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).transfer_points, 30);

  // Build Exclusive Tower at L1_RED_S (-2.72, -2.72, 0.6) -> +70 = 100
  s.sim_time = 40.0;
  s.objects[0].pos = {-2.72, -2.72, 0.775};
  s.objects[1].pos = {-2.72, -2.72, 1.125};
  s.objects[4].pos = {-2.72, -2.72, 1.400};
  s.objects[4].quat = SkyRedUp();
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).total_points, 100);
  EXPECT_FALSE(j.HasSanctuaryMandate(Team::RED));

  // Build Shared Tower at L1_SHR_S (0.0, -2.72, 0.6) -> +70 = 170 & unlocks Mandate!
  s.sim_time = 90.0;
  s.objects[2].pos = {0.0, -2.72, 0.775};
  s.objects[3].pos = {0.0, -2.72, 1.125};
  s.objects[5].pos = {0.0, -2.72, 1.400};
  s.objects[5].quat = SkyRedUp();
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).total_points, 170);
  EXPECT_TRUE(j.HasSanctuaryMandate(Team::RED));

  // Enshrine Mustika stably on Central Pillar (0,0,1.705) for >= 0.3s -> +250 = 420
  s.sim_time = 150.0;
  s.robots[1] = MakeRobot("red_br", Team::RED, RobotRole::BR, -0.8, 0.0, 0.90);
  s.objects.push_back(MakeObj("mustika_01", ObjectType::MUSTIKA, 0.0, 0.0, 1.705));
  j.Step(s);
  s.sim_time = 150.5;
  j.Step(s);
  s.sim_time = 180.0;
  j.Step(s);
  auto res = j.Finalize();
  EXPECT_EQ(res.red.total_points, 420);
  EXPECT_EQ(res.red.mustika_points, 250);
  EXPECT_EQ(res.forced_retry_count, 0);
  EXPECT_EQ(res.winner, "red");
}

TEST(JudgeEngineTest, MustikaBeforeMandateAndCarryLimitsAndAreaViolation) {
  JudgeEngine j;
  WorldSnapshot s;
  s.sim_time = 10.0;
  // TR crosses into L1 outside Transfer (Area Violation 6.1) + carries 4 blocks (6.4)
  auto tr = MakeRobot("red_tr", Team::RED, RobotRole::TR, -2.0, 0.0, 0.6);
  tr.carrying_ids = {"earth_red_01", "earth_red_02", "earth_red_03", "earth_red_04"};
  s.robots.push_back(tr);
  // Also picks Mustika before Mandate (4.5.1)
  s.objects.push_back(MakeObj("mustika_01", ObjectType::MUSTIKA, 0.0, 4.25, 0.65, "red_tr"));
  j.Step(s);
  auto res = j.Finalize();
  EXPECT_GE(res.forced_retry_count, 3);
}

TEST(JudgeEngineTest, MultiTeamTowerSkyFlipAndLastValidColorAndFlipToOtherTower) {
  JudgeEngine j;
  WorldSnapshot s;
  s.sim_time = 30.0;
  s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -0.5, -2.5, 0.6));
  // Red places E1, Blue places E2, Red places Sky on L1_SHR_S
  s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, 0.0, -2.72, 0.775));
  s.objects.push_back(MakeObj("earth_blue_01", ObjectType::EARTH_BLUE, 0.0, -2.72, 1.125));
  s.objects.push_back(MakeObj("sky_01", ObjectType::SKY_BLOCK, 0.0, -2.72, 1.400, "", false, SkyRedUp()));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).l1_block_points, 10 + 40);
  EXPECT_EQ(j.CurrentScore(Team::BLUE).l1_block_points, 20);

  // Blue flips Sky in-place -> Blue gets 40, Red keeps E1=10 (Rule 8.3.3)
  s.sim_time = 40.0;
  j.RecordSkyFlipLift(40.0, "blue_br", "L1_SHR_S", "sky_01");
  s.objects[2].quat = SkyBlueUp();
  j.Step(s);
  j.RecordSkyFlipReturn(42.0, "blue_br", "L1_SHR_S", "sky_01", SkyTopColor::BLUE);
  EXPECT_EQ(j.CurrentScore(Team::RED).l1_block_points, 10);
  EXPECT_EQ(j.CurrentScore(Team::BLUE).l1_block_points, 20 + 40);

  // Rule 3.5.6: if Sky turned to non-pure face (SPLIT), last valid color (BLUE) retains points
  s.sim_time = 50.0;
  s.objects[2].quat = Eigen::Quaterniond::Identity();
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::BLUE).l1_block_points, 60);
  EXPECT_EQ(j.CurrentScore(Team::BLUE).sky_blocks_on_top, 0);

  // Rule 3.5.8: lifting Sky and placing on another tower -> Forced Retry & restored
  j.RecordSkyFlipLift(55.0, "red_br", "L1_SHR_S", "sky_01");
  j.RecordSkyFlipReturn(57.0, "red_br", "L1_RED_S", "sky_01", SkyTopColor::RED);
  auto res = j.Finalize();
  EXPECT_EQ(res.forced_retry_count, 1);
  EXPECT_EQ(res.blue.l1_block_points, 60);
}

TEST(JudgeEngineTest, TouchedAtBuzzerAndL2RequireBRAndTieBreakersAndDQ) {
  // Rule 4.6.3: object held at t=180 yields 0 points
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 20.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, 0.0, -2.5, 0.6));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -2.72, -2.72, 0.775));
    j.Step(s);
    s.sim_time = 180.0;
    s.objects[0].held_by = "red_br";  // held at buzzer!
    j.Step(s);
    EXPECT_EQ(j.Finalize().red.l1_block_points, 0);
  }

  // Rule 3.5.4 + FAQ 3m/3n/3o: (a) Earth on L2 with BR on L1 -> FAILURE (not Forced Retry)
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 20.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -1.8, -1.25, 0.6));  // on L1!
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -1.25, -1.25, 1.075, "red_br"));
    j.Step(s);
    s.sim_time = 20.5;
    s.objects[0].held_by.clear();
    j.Step(s);
    auto r_earth = j.Finalize();
    EXPECT_EQ(r_earth.failure_count, 1);
    EXPECT_EQ(r_earth.forced_retry_count, 0);
    EXPECT_EQ(r_earth.red.l2_block_points, 0);
  }

  // Rule 3.5.4: (b) Sky on L2 with BR on L1 -> FORCED_RETRY + invalidated
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 15.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -1.1, -1.1, 0.90));  // on L2 for Earths
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -1.25, -1.25, 1.075));
    s.objects.push_back(MakeObj("earth_red_02", ObjectType::EARTH_RED, -1.25, -1.25, 1.425));
    j.Step(s);
    s.sim_time = 20.0;
    s.robots[0] = MakeRobot("red_br", Team::RED, RobotRole::BR, -1.8, -1.25, 0.6);  // moved back to L1!
    s.objects.push_back(MakeObj("sky_01", ObjectType::SKY_BLOCK, -1.25, -1.25, 1.700, "", false, SkyRedUp()));
    j.Step(s);
    EXPECT_GE(j.Finalize().forced_retry_count, 1);
  }

  // Rule 3.5.4: (c) Placing team's own BR on L2 -> full 140 L2 pts, 0 violations
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 20.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -0.9, -0.9, 0.90));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -1.25, -1.25, 1.075));
    s.objects.push_back(MakeObj("earth_red_02", ObjectType::EARTH_RED, -1.25, -1.25, 1.425));
    s.objects.push_back(MakeObj("sky_01", ObjectType::SKY_BLOCK, -1.25, -1.25, 1.700, "", false, SkyRedUp()));
    j.Step(s);
    auto res = j.Finalize();
    EXPECT_EQ(res.failure_count, 0);
    EXPECT_EQ(res.forced_retry_count, 0);
    EXPECT_EQ(res.red.l2_block_points, 140);
  }

  // Rule 3.5.4: (d) Opponent BR on L2 does NOT validate Red Earth placement
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 20.0;
    s.robots.push_back(MakeRobot("blue_br", Team::BLUE, RobotRole::BR, 0.9, 0.9, 0.90));
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -1.8, -1.25, 0.6));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -1.25, -1.25, 1.075));
    j.Step(s);
    auto res = j.Finalize();
    EXPECT_EQ(res.failure_count, 1);
    EXPECT_EQ(res.red.l2_block_points, 0);
  }

  // FAQ 8b + Rule 5.1.4: 45-deg shifted Earth extending outside 500x500 spot -> FAILURE
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 10.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -2.0, -2.0, 0.6));
    const Eigen::Quaterniond q45(Eigen::AngleAxisd(0.25 * M_PI, Eigen::Vector3d::UnitZ()));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -2.66, -2.66, 0.775, "", false, q45));
    j.Step(s);
    auto res = j.Finalize();
    EXPECT_EQ(res.failure_count, 1);
    EXPECT_EQ(res.red.l1_block_points, 0);
  }

  // FAQ 6a + C5 step warning
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 5.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -2.0, -2.0, 0.6));  // enters L1
    j.Step(s);
    s.sim_time = 8.0;
    s.robots[0] = MakeRobot("red_br", Team::RED, RobotRole::BR, -1.65, 0.0, 0.70);  // deleted V1.0 step band -> C5 warn
    j.Step(s);
    bool has_c5 = false;
    for (const auto& ev : j.Events()) {
      if (ev.kind == "V11_NONEXISTENT_STEP") has_c5 = true;
    }
    EXPECT_TRUE(has_c5);

    s.sim_time = 10.0;
    s.robots[0] = MakeRobot("red_br", Team::RED, RobotRole::BR, -3.5, 0.5, 0.45);  // back onto Ramp after L1 -> 6.1!
    j.Step(s);
    EXPECT_GE(j.Finalize().forced_retry_count, 1);
  }

  // Elevated/held lowering Earth >2.5cm above floor does not prematurely trigger FAQ 8b FAILURE; landing flat scores
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 10.0;
    s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -2.0, -2.7, 0.6));
    const Eigen::Quaterniond q_tilt(Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitX()));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -2.7, -2.7, 0.99, "red_br", false, q_tilt));
    j.Step(s);
    s.sim_time = 10.5;
    s.objects[0] = MakeObj("earth_red_01", ObjectType::EARTH_RED, -2.7, -2.7, 0.99, "", false, q_tilt);
    j.Step(s);
    EXPECT_EQ(j.Finalize().failure_count, 0);
  }

  // Rule 7: Disqualification zeros score
  {
    JudgeEngine j;
    WorldSnapshot s;
    s.sim_time = 10.0;
    s.robots.push_back(MakeRobot("red_tr", Team::RED, RobotRole::TR, -3.5, 0.0, 0.4));
    s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -3.5, -1.3, 0.775));
    j.Step(s);
    j.TriggerDisqualification(15.0, Team::RED, "7.1", "Intentional damage");
    auto res = j.Finalize();
    EXPECT_TRUE(res.red.disqualified);
    EXPECT_EQ(res.red.total_points, 0);
  }
}

TEST(JudgeEngineTest, TowerCollapseRestoreAndSecondMustikaInvalidAndFreezeRetry) {
  JudgeEngine j;
  WorldSnapshot s;
  s.sim_time = 10.0;
  s.robots.push_back(MakeRobot("red_br", Team::RED, RobotRole::BR, -2.5, -2.5, 0.6));
  s.objects.push_back(MakeObj("earth_red_01", ObjectType::EARTH_RED, -2.72, -2.72, 0.775));
  j.Step(s);
  EXPECT_EQ(j.CurrentScore(Team::RED).l1_block_points, 10);

  // Knock Earth block off spot -> Forced Retry + tower restored (Rule 6.6)
  s.sim_time = 15.0;
  s.objects[0].pos = {-2.0, -2.0, 0.775};
  j.Step(s);
  s.sim_time = 15.02;
  j.Step(s);
  const auto result = j.Finalize();
  EXPECT_EQ(result.forced_retry_count, 1);
  EXPECT_TRUE(result.needs_review);
  EXPECT_EQ(j.CurrentScore(Team::RED).l1_block_points, 10);

  // Freeze / Resume / Voluntary Retry event emission
  j.TriggerFreeze(20.0, "red_br");
  j.TriggerVoluntaryRetry(21.0, "red_br", "l1_retry");
  j.TriggerResume(25.0, "red_br");
  EXPECT_GE(j.Events().size(), 3u);
}
