#include <gtest/gtest.h>
#include "robocon_mission/mission_fsm.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#ifndef MISSION_SRC_DIR
#define MISSION_SRC_DIR "src"
#endif

namespace {
class DummyProbeNode : public robocon::RobotAgentBase {
 public:
  DummyProbeNode(const std::string& name, robocon::RobotRole role)
      : RobotAgentBase(name, role) {}
  void TestPoseHistoryAndMirror() {
    state_.clock_received = true;
    state_.sim_time = 10.05;
    state_.pose_history.clear();
    state_.pose_history.push_back({10.01, {1.0, 2.0, M_PI - 0.02}, 0.2, 0.05, 0.0, 0.04});
    state_.pose_history.push_back({10.03, {1.2, 2.2, -M_PI + 0.02}, 0.2, 0.05, 0.0, 0.04});
    robocon::StampedPose sp;
    ASSERT_TRUE(InterpolatePoseAt(10.02, sp));
    EXPECT_NEAR(sp.pose.x, 1.1, 1e-6);
    EXPECT_NEAR(std::abs(sp.pose.yaw), M_PI, 1e-4);
    EXPECT_FALSE(InterpolatePoseAt(9.90, sp));  // stale > 0.12s

    state_.pose_history.push_back({10.09, {1.4, 2.4, -M_PI + 0.04}, 0.2, 0.05, 0.0, 0.04});
    EXPECT_FALSE(InterpolatePoseAt(10.06, sp));  // gap > 0.04s

    const auto cur = slam_.EstimatePose();
    ApplyPoseCorrectionXY(cur.x + 0.05, cur.y - 0.03);
    ASSERT_TRUE(InterpolatePoseAt(10.02, sp));
    EXPECT_NEAR(sp.pose.x, 1.15, 1e-6);
    EXPECT_NEAR(sp.pose.y, 2.07, 1e-6);
  }
 protected:
  void OnControlStep(double) override {}
};
}  // namespace

TEST(MissionIsolationTest, ZeroInterRobotSubscriptionsAndNoGroundTruthTopics) {
  auto read_src = [](const std::string& path) {
    std::ifstream f(path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  const std::string base = std::string(MISSION_SRC_DIR) + "/";
  std::string tr_src = read_src(base + "tr_node.cpp");
  std::string br_src = read_src(base + "br_node.cpp");
  std::string mb_src = read_src(base + "mission_base.cpp");

  ASSERT_FALSE(tr_src.empty());
  ASSERT_FALSE(br_src.empty());
  EXPECT_EQ(tr_src.find("/br/"), std::string::npos);
  EXPECT_EQ(br_src.find("/tr/"), std::string::npos);
  EXPECT_EQ(mb_src.find("pose/info"), std::string::npos);
  EXPECT_EQ(mb_src.find("gz/transport"), std::string::npos);
  EXPECT_EQ(mb_src.find("robocon_judge"), std::string::npos);
}

TEST(MissionIsolationTest, LiveRclcppNodeEndpointAudit) {
  rclcpp::init(0, nullptr);
  {
    auto tr_probe = std::make_shared<DummyProbeNode>("tr_audit_probe", robocon::RobotRole::TR);
    tr_probe->TestPoseHistoryAndMirror();
    auto topics = tr_probe->get_topic_names_and_types();
    for (const auto& kv : topics) {
      EXPECT_EQ(kv.first.find("/br/"), std::string::npos) << "TR exposed BR topic: " << kv.first;
      EXPECT_EQ(kv.first.find("pose/info"), std::string::npos);
      EXPECT_EQ(kv.first.find("judge"), std::string::npos);
      EXPECT_EQ(kv.first.find("score"), std::string::npos);
    }
    auto br_probe = std::make_shared<DummyProbeNode>("br_audit_probe", robocon::RobotRole::BR);
    auto btopics = br_probe->get_topic_names_and_types();
    for (const auto& kv : btopics) {
      EXPECT_EQ(kv.first.find("pose/info"), std::string::npos);
      EXPECT_EQ(kv.first.find("judge"), std::string::npos);
      EXPECT_EQ(kv.first.find("score"), std::string::npos);
    }
  }
  rclcpp::shutdown();
}
