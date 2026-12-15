#pragma once

#include "robocon_core/field_spec.hpp"
#include "robocon_core/types.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace robocon {

struct ObjectSnapshot {
  std::string id;
  ObjectType type{ObjectType::EARTH_RED};
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d lin_vel{Eigen::Vector3d::Zero()};
  std::string held_by;       // robot name if physically held/supported by robot, else ""
  bool touching_ground{false};
  bool invalid{false};
};

struct RobotSnapshot {
  std::string name;  // e.g. "red_tr", "red_br"
  Team team{Team::RED};
  RobotRole role{RobotRole::TR};
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
  std::vector<Eigen::Vector2d> footprint_xy;  // vertical projection corners (Rule 4.3.3)
  bool touching_ground{true};
  bool on_ramp_or_retry{false};
  bool all_wheels_on_l2{false};
  bool has_entered_l1{false};
  bool frozen{false};
  bool in_retry{false};
  std::vector<std::string> carrying_ids;
  bool carrying_mustika{false};
};

struct WorldSnapshot {
  double sim_time{0.0};
  std::vector<ObjectSnapshot> objects;
  std::vector<RobotSnapshot> robots;
};

struct JudgeEvent {
  double time{0.0};
  std::string team{"neutral"};
  std::string robot;
  std::string object_id;
  std::string rule;
  std::string kind;  // TRANSFER, TOWER_LAYER, MANDATE, MUSTIKA, FAILURE, FORCED_RETRY, VOLUNTARY_RETRY, FREEZE, RESUME, DQ, NEEDS_REVIEW, SNAPSHOT
  std::string before_state;
  std::string after_state;
  std::string detail;
};

struct TowerSlotState {
  std::string spot_id;
  int level{1};
  bool is_shared{false};
  std::string earth1_id;
  std::optional<Team> earth1_owner;
  std::string earth2_id;
  std::optional<Team> earth2_owner;
  std::string sky_id;
  SkyTopColor sky_last_valid_color{SkyTopColor::UNKNOWN};
  SkyTopColor sky_current_color{SkyTopColor::UNKNOWN};
  bool sky_flipped_lifted{false};

  bool IsComplete() const {
    return !earth1_id.empty() && !earth2_id.empty() && !sky_id.empty() &&
           (sky_last_valid_color == SkyTopColor::RED || sky_last_valid_color == SkyTopColor::BLUE);
  }
  std::optional<Team> CompletingTeam() const {
    if (!IsComplete()) return std::nullopt;
    return (sky_last_valid_color == SkyTopColor::RED) ? Team::RED : Team::BLUE;
  }
};

struct MatchResult {
  ScoreBreakdown red;
  ScoreBreakdown blue;
  std::string winner{"tie"};  // "red", "blue", "tie", "needs_review"
  std::string tie_breaker_used{"none"};
  bool needs_review{false};
  std::vector<std::string> review_reasons;
  int failure_count{0};
  int forced_retry_count{0};
  int voluntary_retry_count{0};
};

class JudgeEngine {
 public:
  explicit JudgeEngine(FieldSpec field = FieldSpec::V1_1());

  void Reset(double match_duration_s = 180.0);

  // Setup checks before match start (Rule 11.5, 11.8)
  bool ValidateRobotSetup(const std::string& robot_name, const Eigen::Vector3d& dims,
                          double mass_kg, const Rect2D& start_zone, const Eigen::Vector2d& xy);
  bool ValidateCombinedMass(double tr_kg, double br_kg);

  // Step simulation physics observation
  void Step(const WorldSnapshot& snap);

  // External referee / operator events
  void TriggerVoluntaryRetry(double sim_time, const std::string& robot_name, const std::string& zone_name);
  void TriggerFreeze(double sim_time, const std::string& robot_name);
  void TriggerResume(double sim_time, const std::string& robot_name);
  void TriggerDisqualification(double sim_time, Team team, const std::string& rule, const std::string& reason);
  void RecordPushViolation(double sim_time, const std::string& robot_name, const std::string& object_id);
  void RecordSharedInterference(double sim_time, const std::string& robot_name);
  void RecordMustikaDrop(double sim_time, const std::string& robot_name, const std::string& mustika_id);
  void RecordSkyFlipLift(double sim_time, const std::string& robot_name, const std::string& spot_id, const std::string& sky_id);
  void RecordSkyFlipReturn(double sim_time, const std::string& robot_name, const std::string& target_spot_id,
                           const std::string& sky_id, SkyTopColor top_color);

  // Finalize exact score at buzzer (or forced end)
  MatchResult Finalize();

  const std::vector<JudgeEvent>& Events() const { return events_; }
  const std::map<std::string, TowerSlotState>& Towers() const { return towers_; }
  bool HasSanctuaryMandate(Team team) const {
    return (team == Team::RED) ? mandate_red_ : mandate_blue_;
  }
  bool IsMatchEnded() const { return match_ended_; }
  double SimTime() const { return last_time_; }
  ScoreBreakdown CurrentScore(Team team) const;

  std::string ScoreToJson(const MatchResult& res) const;
  std::string EventsToJsonl() const;

 private:
  FieldSpec field_;
  double match_duration_{180.0};
  double last_time_{0.0};
  bool match_ended_{false};
  bool needs_review_{false};
  std::vector<std::string> review_reasons_;

  std::set<std::string> transfer_awarded_red_;
  std::set<std::string> transfer_awarded_blue_;
  std::set<std::string> invalidated_objects_;
  std::set<std::string> ground_shared_exited_sky_;

  std::map<std::string, TowerSlotState> towers_;
  std::map<std::string, TowerSlotState> last_stable_towers_;
  std::set<std::string> displaced_towers_;
  std::map<std::string, Eigen::Vector3d> prev_obj_pos_;
  std::map<std::string, bool> obj_was_held_;

  bool mandate_red_{false};
  bool mandate_blue_{false};
  bool dq_red_{false};
  bool dq_blue_{false};

  std::optional<Team> mustika_enshrined_team_;
  std::string mustika_enshrined_id_;
  double mustika_stable_since_{-1.0};
  bool mustika_settled_{false};

  int failure_count_{0};
  int forced_retry_count_{0};
  int voluntary_retry_count_{0};
  std::vector<JudgeEvent> events_;
  WorldSnapshot last_snap_;
  std::map<std::string, bool> robot_entered_l1_;
  std::map<std::string, bool> robot_in_retry_;
  std::map<std::string, Team> last_holder_team_;
  std::set<std::string> step_warned_robots_;

  void Emit(double t, const std::string& team, const std::string& robot,
            const std::string& obj, const std::string& rule, const std::string& kind,
            const std::string& before_s, const std::string& after_s, const std::string& detail);
  static std::string TeamStr(Team t) { return (t == Team::RED) ? "red" : "blue"; }
  static Team RobotTeam(const std::string& robot_name);
  static RobotRole RobotRoleOf(const std::string& robot_name);
  void EvaluateMandate();
  void CheckAreaAndCarryLimits(const WorldSnapshot& snap);
  void CheckTowerProtectionAndRestore(const WorldSnapshot& snap);
  void CheckTransferAndPlacements(const WorldSnapshot& snap);
  void CheckMustikaState(const WorldSnapshot& snap);
};

}  // namespace robocon
