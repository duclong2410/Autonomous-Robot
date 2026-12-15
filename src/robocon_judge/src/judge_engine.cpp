#include "robocon_judge/judge_engine.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace robocon {

namespace {
std::string EscapeJson(const std::string& s) {
  std::ostringstream oss;
  for (char c : s) {
    if (c == '"') oss << "\\\"";
    else if (c == '\\') oss << "\\\\";
    else if (c == '\n') oss << "\\n";
    else oss << c;
  }
  return oss.str();
}
}  // namespace

JudgeEngine::JudgeEngine(FieldSpec field) : field_(std::move(field)) {
  Reset(180.0);
}

void JudgeEngine::Reset(double match_duration_s) {
  match_duration_ = match_duration_s;
  last_time_ = 0.0;
  match_ended_ = false;
  needs_review_ = false;
  review_reasons_.clear();
  transfer_awarded_red_.clear();
  transfer_awarded_blue_.clear();
  invalidated_objects_.clear();
  ground_shared_exited_sky_.clear();
  towers_.clear();
  for (const auto& s : field_.spots) {
    TowerSlotState ts;
    ts.spot_id = s.id;
    ts.level = s.level;
    ts.is_shared = (s.owner == "shared");
    towers_[s.id] = ts;
  }
  last_stable_towers_ = towers_;
  displaced_towers_.clear();
  prev_obj_pos_.clear();
  obj_was_held_.clear();
  mandate_red_ = false;
  mandate_blue_ = false;
  dq_red_ = false;
  dq_blue_ = false;
  mustika_enshrined_team_.reset();
  mustika_enshrined_id_.clear();
  mustika_stable_since_ = -1.0;
  mustika_settled_ = false;
  failure_count_ = 0;
  forced_retry_count_ = 0;
  voluntary_retry_count_ = 0;
  events_.clear();
  robot_entered_l1_.clear();
  robot_in_retry_.clear();
  last_holder_team_.clear();
  step_warned_robots_.clear();
}

Team JudgeEngine::RobotTeam(const std::string& robot_name) {
  if (robot_name.rfind("blue", 0) == 0) return Team::BLUE;
  return Team::RED;
}

RobotRole JudgeEngine::RobotRoleOf(const std::string& robot_name) {
  if (robot_name.find("_br") != std::string::npos || robot_name == "br") return RobotRole::BR;
  return RobotRole::TR;
}

void JudgeEngine::Emit(double t, const std::string& team, const std::string& robot,
                       const std::string& obj, const std::string& rule, const std::string& kind,
                       const std::string& before_s, const std::string& after_s, const std::string& detail) {
  events_.push_back({t, team, robot, obj, rule, kind, before_s, after_s, detail});
}

bool JudgeEngine::ValidateRobotSetup(const std::string& robot_name, const Eigen::Vector3d& dims,
                                       double mass_kg, const Rect2D& start_zone, const Eigen::Vector2d& xy) {
  (void)mass_kg;
  bool dims_ok = (dims.x() <= 0.700 + 1e-4) && (dims.y() <= 0.700 + 1e-4) && (dims.z() <= 0.700 + 1e-4);
  bool zone_ok = start_zone.contains(xy.x(), xy.y(), -0.5 * std::min(dims.x(), dims.y()) + 1e-4) ||
                 start_zone.contains(xy.x(), xy.y(), 0.0);
  if (!dims_ok || !zone_ok) {
    Emit(0.0, TeamStr(RobotTeam(robot_name)), robot_name, "", "4.1.2/11.5", "SETUP_VIOLATION",
         "setup", "invalid", "Setup bounds exceeded");
    return false;
  }
  return true;
}

bool JudgeEngine::ValidateCombinedMass(double tr_kg, double br_kg) {
  return (tr_kg + br_kg) <= 60.0 + 1e-4;
}

void JudgeEngine::Step(const WorldSnapshot& snap) {
  if (match_ended_) return;
  last_time_ = snap.sim_time;
  last_snap_ = snap;

  for (const auto& r : snap.robots) {
    if (r.role == RobotRole::BR &&
        (r.has_entered_l1 || (field_.L1Platform().contains(r.pos.x(), r.pos.y(), -0.35) && r.pos.z() >= 0.55))) {
      robot_entered_l1_[r.name] = true;
    }
  }
  for (const auto& o : snap.objects) {
    if (!o.held_by.empty()) {
      last_holder_team_[o.id] = RobotTeam(o.held_by);
    }
  }

  // Order matters per Rule 6.6.2: check tower protection/restore BEFORE individual drop penalties
  CheckAreaAndCarryLimits(snap);
  CheckTowerProtectionAndRestore(snap);
  CheckTransferAndPlacements(snap);
  CheckMustikaState(snap);
  EvaluateMandate();

  for (const auto& o : snap.objects) {
    prev_obj_pos_[o.id] = o.pos;
    obj_was_held_[o.id] = !o.held_by.empty();
  }
  last_stable_towers_ = towers_;

  if (snap.sim_time >= match_duration_ - 1e-6) {
    match_ended_ = true;
    Emit(snap.sim_time, "neutral", "", "", "9.1.1", "SNAPSHOT", "running", "ended", "Buzzer at 180.0s");
  }
}

void JudgeEngine::CheckAreaAndCarryLimits(const WorldSnapshot& snap) {
  for (const auto& r : snap.robots) {
    if (r.in_retry) continue;

    // Rule 6.1 Area Violation using vertical projection corners (Rule 4.3.3) & FAQ 6a corridor revocation
    const bool allow_br_corridor = (!robot_entered_l1_[r.name] && r.on_ramp_or_retry) || r.in_retry;
    bool area_ok = true;
    std::string viol_detail;
    if (r.footprint_xy.empty()) {
      area_ok = (r.role == RobotRole::TR)
                    ? field_.IsPointPermittedForTR(r.team, r.pos.x(), r.pos.y(), r.pos.z())
                    : field_.IsPointPermittedForBR(r.team, r.pos.x(), r.pos.y(), r.pos.z(), allow_br_corridor);
      if (!area_ok) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "Area boundary projection violation pos=(%.3f,%.3f,%.3f) ramp=%d",
                      r.pos.x(), r.pos.y(), r.pos.z(), allow_br_corridor ? 1 : 0);
        viol_detail = buf;
      }
    } else {
      for (const auto& pt : r.footprint_xy) {
        bool ok = (r.role == RobotRole::TR)
                      ? field_.IsPointPermittedForTR(r.team, pt.x(), pt.y(), r.pos.z())
                      : field_.IsPointPermittedForBR(r.team, pt.x(), pt.y(), r.pos.z(), allow_br_corridor);
        if (!ok) {
          area_ok = false;
          char buf[160];
          std::snprintf(buf, sizeof(buf), "Area boundary projection violation pos=(%.3f,%.3f,%.3f) pt=(%.3f,%.3f) ramp=%d",
                        r.pos.x(), r.pos.y(), r.pos.z(), pt.x(), pt.y(), allow_br_corridor ? 1 : 0);
          viol_detail = buf;
          break;
        }
      }
    }
    if (r.role == RobotRole::BR && r.pos.z() >= 0.58 && r.pos.z() <= 0.92) {
      auto in_v10_step = [](double px, double py) {
        return std::abs(px) >= 1.495 && std::abs(px) <= 1.800 && std::abs(py) <= 0.500;
      };
      bool hit_step = in_v10_step(r.pos.x(), r.pos.y());
      for (const auto& pt : r.footprint_xy) {
        if (in_v10_step(pt.x(), pt.y())) hit_step = true;
      }
      if (hit_step && step_warned_robots_.insert(r.name).second) {
        Emit(snap.sim_time, TeamStr(r.team), r.name, "", "V1.1/C5", "V11_NONEXISTENT_STEP",
             "l1", "l2_step_band", "BR entered deleted V1.0 L1->L2 step band |x| in [1.495,1.800], |y|<=0.500");
      }
    }
    if (!area_ok) {
      forced_retry_count_++;
      robot_in_retry_[r.name] = true;
      Emit(snap.sim_time, TeamStr(r.team), r.name, "", "6.1", "FORCED_RETRY",
           "active", "retry_required", viol_detail);
    }

    // Rule 6.4 Carry Limit (TR<=3, BR<=2, with Mustika=0 blocks)
    const size_t max_blocks = (r.role == RobotRole::TR) ? 3u : 2u;
    if (r.carrying_mustika && !r.carrying_ids.empty()) {
      forced_retry_count_++;
      for (const auto& bid : r.carrying_ids) {
        invalidated_objects_.insert(bid);
      }
      Emit(snap.sim_time, TeamStr(r.team), r.name, r.carrying_ids.back(), "6.4", "FORCED_RETRY",
           "carrying_mustika_and_block", "excess_invalidated", "Carrying block together with Mustika");
    } else if (r.carrying_ids.size() > max_blocks) {
      forced_retry_count_++;
      for (size_t i = max_blocks; i < r.carrying_ids.size(); ++i) {
        invalidated_objects_.insert(r.carrying_ids[i]);
      }
      Emit(snap.sim_time, TeamStr(r.team), r.name, r.carrying_ids.back(), "6.4", "FORCED_RETRY",
           "over_carry_limit", "excess_invalidated", "Exceeded carry limit");
    }
  }
}

void JudgeEngine::CheckTowerProtectionAndRestore(const WorldSnapshot& snap) {
  std::map<std::string, ObjectSnapshot> obj_map;
  for (const auto& o : snap.objects) obj_map[o.id] = o;

  for (auto& kv : towers_) {
    auto& ts = kv.second;
    Eigen::Vector3d spot_center = Eigen::Vector3d::Zero();
    for (const auto& sp : field_.spots) {
      if (sp.id == ts.spot_id) spot_center = sp.center;
    }

    auto displaced = [&](const std::string& id, double expected_z) -> bool {
      if (id.empty()) return false;
      auto it = obj_map.find(id);
      if (it == obj_map.end()) return true;
      const auto& o = it->second;
      double dx = std::abs(o.pos.x() - spot_center.x());
      double dy = std::abs(o.pos.y() - spot_center.y());
      double dz = std::abs(o.pos.z() - expected_z);
      return (dx > 0.25 || dy > 0.25 || dz > 0.12);
    };

    bool e1_bad = displaced(ts.earth1_id, spot_center.z() + 0.5 * field_.earth_size);
    bool e2_bad = displaced(ts.earth2_id, spot_center.z() + 1.5 * field_.earth_size);
    bool sky_bad = (!ts.sky_flipped_lifted) &&
                   displaced(ts.sky_id, spot_center.z() + 2.0 * field_.earth_size + 0.5 * field_.sky_size);

    if (!e1_bad && !e2_bad && !sky_bad) {
      displaced_towers_.erase(ts.spot_id);
    } else if (displaced_towers_.insert(ts.spot_id).second) {
      // Rule 6.6.1 & 6.6.2: Forced Retry on touching robot(s), restore tower snapshot
      std::vector<std::string> offending;
      for (const auto& r : snap.robots) {
        if ((r.pos.head<2>() - spot_center.head<2>()).norm() <= 1.05 && std::abs(r.pos.z() - spot_center.z()) < 0.35) {
          offending.push_back(r.name);
        }
      }
      if (offending.empty()) {
        std::string fallback_team = "neutral";
        if (ts.spot_id.find("RED") != std::string::npos) fallback_team = "red";
        else if (ts.spot_id.find("BLU") != std::string::npos) fallback_team = "blue";
        forced_retry_count_++;
        Emit(snap.sim_time, fallback_team, "unknown", ts.spot_id, "6.6.1", "FORCED_RETRY",
             "tower_intact", "restoration_required", "Tower displaced or collapsed");
      } else {
        for (const auto& rn : offending) {
          forced_retry_count_++;
          Emit(snap.sim_time, TeamStr(RobotTeam(rn)), rn, ts.spot_id, "6.6.1", "FORCED_RETRY",
               "tower_intact", "restoration_required", "Tower displaced or collapsed");
        }
      }
      // Restore tower state from last stable snapshot (objects restored by referee, NOT invalidated)
      ts = last_stable_towers_[ts.spot_id];
    }
  }
}

void JudgeEngine::CheckTransferAndPlacements(const WorldSnapshot& snap) {
  std::map<std::string, RobotSnapshot> rob_map;
  for (const auto& r : snap.robots) rob_map[r.name] = r;

  // Count how many Sky blocks exit Ground Shared in this step (Rule 6.3 single-invalidation rule)
  std::vector<std::string> sky_ground_violations;

  for (const auto& o : snap.objects) {
    if (invalidated_objects_.count(o.id)) continue;

    // 1. Check Transfer Points (Rule 8.1)
    if (o.type != ObjectType::MUSTIKA && o.held_by.empty()) {
      const double half_e = (o.type == ObjectType::SKY_BLOCK) ? 0.5 * field_.sky_size : 0.5 * field_.earth_size;
      for (Team t : {Team::RED, Team::BLUE}) {
        auto& awarded = (t == Team::RED) ? transfer_awarded_red_ : transfer_awarded_blue_;
        if (!awarded.count(o.id) && field_.IsInsideTransferPrism(t, o.pos.x(), o.pos.y(), o.pos.z(), half_e - 0.01)) {
          // Verify TR isn't touching Ground while placing (Rule 3.4.5)
          const std::string tr_name = (t == Team::RED) ? "red_tr" : "blue_tr";
          bool tr_on_ground = rob_map.count(tr_name) ? (rob_map[tr_name].pos.z() < 0.15 && rob_map[tr_name].touching_ground) : false;
          if (!tr_on_ground) {
            awarded.insert(o.id);
            Emit(snap.sim_time, TeamStr(t), tr_name, o.id, "8.1", "TRANSFER",
                 "in_transit", "in_transfer", "+5 Transfer points awarded once");
          }
        }
      }
    }

    // 2. Check Earth Block Failure (Rule 5.1.4)
    if (o.type == ObjectType::EARTH_RED || o.type == ObjectType::EARTH_BLUE) {
      bool on_ground_floor = (o.pos.z() <= 0.5 * field_.earth_size + 0.03) && o.touching_ground;
      if (on_ground_floor) {
        bool in_storage = field_.StorageArea(Team::RED).contains(o.pos.x(), o.pos.y(), 0.02) ||
                          field_.StorageArea(Team::BLUE).contains(o.pos.x(), o.pos.y(), 0.02);
        bool in_transfer = field_.IsInsideTransferPrism(Team::RED, o.pos.x(), o.pos.y(), o.pos.z(), 0.0) ||
                           field_.IsInsideTransferPrism(Team::BLUE, o.pos.x(), o.pos.y(), o.pos.z(), 0.0);
        if (!in_storage && !in_transfer) {
          invalidated_objects_.insert(o.id);
          failure_count_++;
          Emit(snap.sim_time, TeamStr(o.type == ObjectType::EARTH_RED ? Team::RED : Team::BLUE),
               o.held_by, o.id, "5.1.4", "FAILURE", "valid", "invalidated",
               "Earth Block touched floor outside allowed areas (no Forced Retry)");
          continue;
        }
      }
    }

    // 3. Check Sky Block invalidation on Ground outside Ground Shared / Transfer / Spot (Rule 6.3)
    if (o.type == ObjectType::SKY_BLOCK) {
      bool on_ground = (o.pos.z() <= 0.5 * field_.sky_size + 0.03) && o.touching_ground;
      if (on_ground) {
        bool in_shared = field_.GroundSharedSky().contains(o.pos.x(), o.pos.y(), 0.01);
        if (!in_shared) {
          // Check if not part of any tower spot and not held cleanly or dropped
          bool was_held = obj_was_held_[o.id];
          if (o.held_by.empty() || was_held) {
            sky_ground_violations.push_back(o.id);
          }
        }
      }
    }

    // 4. Check Building Spot placements when object is released & resting
    if (o.held_by.empty() && o.lin_vel.norm() < 0.08) {
      auto spot_opt = field_.FindBuildingSpot(o.pos.x(), o.pos.y(), o.pos.z());
      if (spot_opt.has_value()) {
        auto& ts = towers_[spot_opt->id];
        auto check_l2_br_present = [&](Team placer_team, bool is_sky) -> bool {
          if (spot_opt->level != 2) return true;
          bool present = false;
          for (const auto& r : snap.robots) {
            if (r.role == RobotRole::BR && r.team == placer_team && r.all_wheels_on_l2) {
              present = true;
              break;
            }
          }
          if (!present) {
            invalidated_objects_.insert(o.id);
            if (is_sky) {
              forced_retry_count_++;
              Emit(snap.sim_time, TeamStr(placer_team), "br", o.id, "3.5.4/FAQ3m", "FORCED_RETRY",
                   "placing_l2_sky", "invalidated", "Placing team BR not physically present on L2");
            } else {
              failure_count_++;
              Emit(snap.sim_time, TeamStr(placer_team), "br", o.id, "3.5.4/FAQ3n", "FAILURE",
                   "placing_l2_earth", "invalidated", "Placing team BR not physically present on L2");
            }
            return false;
          }
          return true;
        };
        if (o.type == ObjectType::EARTH_RED || o.type == ObjectType::EARTH_BLUE) {
          Team placer_team = last_holder_team_.count(o.id)
                                 ? last_holder_team_[o.id]
                                 : ((o.type == ObjectType::EARTH_RED) ? Team::RED : Team::BLUE);
          double z_rel = o.pos.z() - spot_opt->center.z();
          if (ts.earth1_id.empty() && std::abs(z_rel - 0.5 * field_.earth_size) < 0.025) {
            if (!check_l2_br_present(placer_team, false)) continue;
            const Eigen::Matrix3d R = o.quat.toRotationMatrix();
            const double max_vertical = std::max({std::abs(R(2, 0)), std::abs(R(2, 1)), std::abs(R(2, 2))});
            const bool flat = (max_vertical >= 0.9961947);  // cos(5 deg)
            const double hx = 0.5 * field_.earth_size * (std::abs(R(0, 0)) + std::abs(R(0, 1)) + std::abs(R(0, 2)));
            const double hy = 0.5 * field_.earth_size * (std::abs(R(1, 0)) + std::abs(R(1, 1)) + std::abs(R(1, 2)));
            const bool inside_spot = (std::abs(o.pos.x() - spot_opt->center.x()) + hx <= 0.25 + 1e-3) &&
                                     (std::abs(o.pos.y() - spot_opt->center.y()) + hy <= 0.25 + 1e-3);
            if (!flat || !inside_spot) {
              invalidated_objects_.insert(o.id);
              failure_count_++;
              Emit(snap.sim_time, TeamStr(placer_team), "", o.id, "5.1.4/FAQ8b", "FAILURE",
                   "placing", "invalidated",
                   !flat ? "Bottom Earth Block not flat on Building Spot"
                         : "Bottom Earth Block extends outside 500x500 Building Spot");
              continue;
            }
            ts.earth1_id = o.id;
            ts.earth1_owner = placer_team;
            Emit(snap.sim_time, TeamStr(placer_team), "", o.id, "8.2", "TOWER_LAYER",
                 "empty", "earth1", "Earth Block bottom layer placed on " + ts.spot_id);
          } else if (!ts.earth1_id.empty() && ts.earth2_id.empty() && o.id != ts.earth1_id &&
                     std::abs(z_rel - 1.5 * field_.earth_size) < 0.06) {
            if (!check_l2_br_present(placer_team, false)) continue;
            ts.earth2_id = o.id;
            ts.earth2_owner = placer_team;
            Emit(snap.sim_time, TeamStr(placer_team), "", o.id, "8.2", "TOWER_LAYER",
                 "earth1", "earth2", "Earth Block middle layer placed on " + ts.spot_id);
          } else if (o.id != ts.earth1_id && o.id != ts.earth2_id && z_rel > 2.0 * field_.earth_size) {
            // Out of sequence Earth (Rule 5.1.4)
            invalidated_objects_.insert(o.id);
            failure_count_++;
            Emit(snap.sim_time, TeamStr(placer_team), "", o.id, "5.1.4", "FAILURE",
                 "placing", "invalidated", "Earth Block placed out of sequence");
          }
        } else if (o.type == ObjectType::SKY_BLOCK) {
          double z_rel = o.pos.z() - spot_opt->center.z();
          double expected_sky_z = 2.0 * field_.earth_size + 0.5 * field_.sky_size;
          if (!ts.earth1_id.empty() && !ts.earth2_id.empty() && std::abs(z_rel - expected_sky_z) < 0.06) {
            if (ts.sky_id.empty()) {
              SkyTopColor col = FieldSpec::ClassifySkyTopFace(o.quat);
              Team placer_team = Team::RED;
              if (last_holder_team_.count(o.id)) placer_team = last_holder_team_[o.id];
              else if (col == SkyTopColor::BLUE) placer_team = Team::BLUE;
              else if (col != SkyTopColor::RED) {
                double best_d = 1e9;
                for (const auto& r : snap.robots) {
                  if (r.role == RobotRole::BR) {
                    double d = (r.pos.head<2>() - o.pos.head<2>()).norm();
                    if (d < best_d) { best_d = d; placer_team = r.team; }
                  }
                }
              }
              if (!check_l2_br_present(placer_team, true)) continue;
              ts.sky_id = o.id;
              ts.sky_current_color = col;
              if (col == SkyTopColor::RED || col == SkyTopColor::BLUE) {
                ts.sky_last_valid_color = col;
              }
              Emit(snap.sim_time, (col == SkyTopColor::RED ? "red" : (col == SkyTopColor::BLUE ? "blue" : "neutral")),
                   "", o.id, "3.5.6/8.2", "TOWER_LAYER", "earth2", "complete_tower",
                   "Sky Block placed on " + ts.spot_id);
            } else if (ts.sky_id == o.id) {
              // Update top color; Rule 3.5.6 preserves last valid color if rotated to non-pure face
              SkyTopColor col = FieldSpec::ClassifySkyTopFace(o.quat);
              ts.sky_current_color = col;
              if (col == SkyTopColor::RED || col == SkyTopColor::BLUE) {
                if (ts.sky_last_valid_color != col) {
                  ts.sky_last_valid_color = col;
                  Emit(snap.sim_time, (col == SkyTopColor::RED ? "red" : "blue"), "", o.id,
                       "3.5.8", "SKY_FLIP", "flipped", "flipped", "Sky Block flipped on " + ts.spot_id);
                }
              }
            }
          } else if (ts.earth1_id.empty() || ts.earth2_id.empty()) {
            // Sky placed out of sequence -> Forced Retry + invalidate Sky (Rule 6.3)
            forced_retry_count_++;
            invalidated_objects_.insert(o.id);
            Emit(snap.sim_time, "neutral", "", o.id, "6.3", "FORCED_RETRY",
                 "placing", "invalidated", "Sky Block placed out of sequence");
          }
        }
      }
    }
  }

  // Rule 6.3: if several Sky Blocks exit Ground Shared in one incident, invalidate only one
  if (!sky_ground_violations.empty()) {
    const std::string& victim = sky_ground_violations.front();
    invalidated_objects_.insert(victim);
    forced_retry_count_++;
    Emit(snap.sim_time, "neutral", "", victim, "6.3", "FORCED_RETRY",
         "ground_shared", "invalidated", "Sky Block touched floor outside allowed areas");
    for (size_t i = 1; i < sky_ground_violations.size(); ++i) {
      Emit(snap.sim_time, "neutral", "", sky_ground_violations[i], "6.3", "SKY_RESTORED",
           "exited_incident", "returned_to_shared", "Multiple Sky exited in one incident: restored without invalidating");
    }
  }
}

void JudgeEngine::CheckMustikaState(const WorldSnapshot& snap) {
  for (const auto& o : snap.objects) {
    if (o.type != ObjectType::MUSTIKA || invalidated_objects_.count(o.id)) continue;

    // Rule 4.5.1: Mustika retrieved from Mustika Pillar before Sanctuary Mandate
    double dist_mp = (o.pos.head<2>() - Eigen::Vector2d(field_.mustika_pillar_x, field_.mustika_pillar_y)).norm();
    if (!o.held_by.empty() && dist_mp < 0.8) {
      Team t = RobotTeam(o.held_by);
      if (!HasSanctuaryMandate(t)) {
        forced_retry_count_++;
        invalidated_objects_.insert(o.id);
        Emit(snap.sim_time, TeamStr(t), o.held_by, o.id, "4.5.1", "FORCED_RETRY",
             "pillar", "invalidated", "Mustika retrieved before Sanctuary Mandate");
        continue;
      }
    }

    // Rule 6.2: Dropped Mustika (touches Ground or Transfer floor)
    if (o.held_by.empty() && o.touching_ground) {
      bool on_ground_or_transfer = (o.pos.z() <= field_.mustika_radius + 0.03) ||
                                   (std::abs(o.pos.z() - (field_.l1_z + field_.mustika_radius)) < 0.03 &&
                                    (field_.TransferArea(Team::RED).contains(o.pos.x(), o.pos.y(), 0.05) ||
                                     field_.TransferArea(Team::BLUE).contains(o.pos.x(), o.pos.y(), 0.05)));
      if (on_ground_or_transfer) {
        invalidated_objects_.insert(o.id);
        forced_retry_count_++;
        Emit(snap.sim_time, "neutral", "", o.id, "6.2", "FORCED_RETRY",
             "in_handover", "invalidated_refill", "Mustika touched floor");
        continue;
      }
    }

    // Rule 3.6.8 & 8.5: Check Central Pillar enshrinement
    double dist_cp = (o.pos.head<2>() - Eigen::Vector2d(field_.central_pillar_x, field_.central_pillar_y)).norm();
    double target_z = (field_.central_pillar_top_z - field_.pillar_receptacle_depth) + field_.mustika_radius;
    bool in_receptacle = (dist_cp <= 0.08) && (std::abs(o.pos.z() - target_z) <= 0.06);

    if (in_receptacle && o.held_by.empty()) {
      if (o.lin_vel.norm() < 0.020) {
        if (mustika_stable_since_ < 0.0) mustika_stable_since_ = snap.sim_time;
        if (!mustika_settled_ && (snap.sim_time - mustika_stable_since_) >= 0.300) {
          // Determine team that placed it (nearest BR on L2 or only team with Mandate)
          Team enshrine_team = Team::RED;
          double best_d = 1e9;
          for (const auto& r : snap.robots) {
            if (r.role == RobotRole::BR) {
              double d = (r.pos.head<2>() - o.pos.head<2>()).norm();
              if (d < best_d) {
                best_d = d;
                enshrine_team = r.team;
              }
            }
          }
          if (!HasSanctuaryMandate(enshrine_team)) {
            needs_review_ = true;
            review_reasons_.push_back("Mustika in Central Pillar without clear Mandate team");
          }
          mustika_settled_ = true;
          mustika_enshrined_team_ = enshrine_team;
          mustika_enshrined_id_ = o.id;
          Emit(snap.sim_time, TeamStr(enshrine_team), "", o.id, "3.6.8/8.5", "MUSTIKA",
               "carried", "enshrined", "First Mustika stably enshrined on Central Pillar (+250)");
        }
      } else {
        mustika_stable_since_ = -1.0;
      }
    } else if (mustika_settled_ && o.id == mustika_enshrined_id_) {
      // Rule 6.6.3: Enshrined Mustika displaced
      forced_retry_count_++;
      Emit(snap.sim_time, "neutral", "", o.id, "6.6.3", "FORCED_RETRY",
           "enshrined", "restored", "Enshrined Mustika displaced -> restored");
    }
  }
}

void JudgeEngine::EvaluateMandate() {
  auto check_team = [&](Team t, bool& flag) {
    if (flag) return;  // Rule 3.6.2: permanently fulfilled
    int total_complete = 0;
    int shared_complete = 0;
    for (const auto& kv : towers_) {
      if (kv.second.CompletingTeam() == t) {
        total_complete++;
        if (kv.second.is_shared) shared_complete++;
      }
    }
    if (total_complete >= 2 && shared_complete >= 1) {
      flag = true;
      Emit(last_time_, TeamStr(t), "", "", "3.6.1", "MANDATE",
           "locked", "unlocked_permanent", "Sanctuary Mandate achieved (>=2 complete, >=1 shared)");
    }
  };
  check_team(Team::RED, mandate_red_);
  check_team(Team::BLUE, mandate_blue_);
}

void JudgeEngine::TriggerVoluntaryRetry(double sim_time, const std::string& robot_name, const std::string& zone_name) {
  voluntary_retry_count_++;
  robot_in_retry_[robot_name] = true;
  if (zone_name == "l1_retry" && !robot_entered_l1_[robot_name]) {
    needs_review_ = true;
    review_reasons_.push_back("BR used L1 Retry before fully entering L1");
  }
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, "", "5.2/5.3", "VOLUNTARY_RETRY",
       "active", "returned_" + zone_name, "Voluntary retry acknowledged");
}

void JudgeEngine::TriggerFreeze(double sim_time, const std::string& robot_name) {
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, "", "11.4", "FREEZE",
       "running", "frozen", "Actuators frozen via permitted Freeze switch");
}

void JudgeEngine::TriggerResume(double sim_time, const std::string& robot_name) {
  robot_in_retry_[robot_name] = false;
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, "", "11.4", "RESUME",
       "frozen", "running", "Resumed after referee permission");
}

void JudgeEngine::TriggerDisqualification(double sim_time, Team team, const std::string& rule, const std::string& reason) {
  if (team == Team::RED) dq_red_ = true;
  else dq_blue_ = true;
  Emit(sim_time, TeamStr(team), "", "", rule, "DQ", "competing", "disqualified", reason);
}

void JudgeEngine::RecordPushViolation(double sim_time, const std::string& robot_name, const std::string& object_id) {
  forced_retry_count_++;
  invalidated_objects_.insert(object_id);
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, object_id, "4.4.1/6.3", "FORCED_RETRY",
       "pushing", "invalidated", "Prohibited pushing/dragging of block");
}

void JudgeEngine::RecordSharedInterference(double sim_time, const std::string& robot_name) {
  forced_retry_count_++;
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, "", "6.5", "FORCED_RETRY",
       "shared_area", "retry_required", "Interference with opponent manipulation in Shared Area");
}

void JudgeEngine::RecordMustikaDrop(double sim_time, const std::string& robot_name, const std::string& mustika_id) {
  forced_retry_count_++;
  invalidated_objects_.insert(mustika_id);
  Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, mustika_id, "6.2", "FORCED_RETRY",
       "carrying_mustika", "invalidated_refill", "Mustika dropped or carried during retry");
}

void JudgeEngine::RecordSkyFlipLift(double sim_time, const std::string& robot_name,
                                    const std::string& spot_id, const std::string& sky_id) {
  if (towers_.count(spot_id) && towers_[spot_id].sky_id == sky_id) {
    towers_[spot_id].sky_flipped_lifted = true;
    Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, sky_id, "3.5.8", "SKY_FLIP_LIFT",
         "on_tower", "lifted_for_flip", "Sky Block lifted in-place for flipping on " + spot_id);
  }
}

void JudgeEngine::RecordSkyFlipReturn(double sim_time, const std::string& robot_name,
                                      const std::string& target_spot_id, const std::string& sky_id,
                                      SkyTopColor top_color) {
  // Find original spot where this sky_id was lifted
  std::string orig_spot;
  for (const auto& kv : towers_) {
    if (kv.second.sky_id == sky_id && kv.second.sky_flipped_lifted) {
      orig_spot = kv.first;
      break;
    }
  }
  if (!orig_spot.empty() && orig_spot != target_spot_id) {
    // Rule 3.5.8: placing lifted Sky Block on another tower -> Forced Retry & restore to original tower
    forced_retry_count_++;
    towers_[orig_spot].sky_flipped_lifted = false;
    Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, sky_id, "3.5.8", "FORCED_RETRY",
         orig_spot, "restored_to_" + orig_spot, "Moved flipped Sky Block to another tower (" + target_spot_id + ")");
    return;
  }
  if (!orig_spot.empty()) {
    auto& ts = towers_[orig_spot];
    ts.sky_flipped_lifted = false;
    ts.sky_current_color = top_color;
    if (top_color == SkyTopColor::RED || top_color == SkyTopColor::BLUE) {
      ts.sky_last_valid_color = top_color;
    }
    Emit(sim_time, TeamStr(RobotTeam(robot_name)), robot_name, sky_id, "3.5.8", "SKY_FLIP",
         "lifted", "returned", "Sky Block flipped and returned to " + orig_spot);
  }
}

ScoreBreakdown JudgeEngine::CurrentScore(Team team) const {
  ScoreBreakdown sb;
  sb.team = team;
  sb.disqualified = (team == Team::RED) ? dq_red_ : dq_blue_;
  if (sb.disqualified) return sb;

  // Objects still touched/held at evaluation instant yield zero for their specific task (Rule 4.6.3, 8.6.1, 9.4.2)
  std::set<std::string> touched_ids;
  for (const auto& o : last_snap_.objects) {
    if (!o.held_by.empty()) touched_ids.insert(o.id);
  }

  sb.transfer_deliveries = static_cast<int>((team == Team::RED) ? transfer_awarded_red_.size() : transfer_awarded_blue_.size());
  sb.transfer_points = 5 * sb.transfer_deliveries;
  sb.sanctuary_mandate = HasSanctuaryMandate(team);

  for (const auto& kv : towers_) {
    const auto& ts = kv.second;
    const int mult = (ts.level == 2) ? 2 : 1;
    if (!ts.earth1_id.empty() && ts.earth1_owner == team && !touched_ids.count(ts.earth1_id)) {
      int pts = 10 * mult;
      if (ts.level == 1) { sb.l1_block_points += pts; sb.l1_blocks_placed++; }
      else { sb.l2_block_points += pts; sb.l2_blocks_placed++; }
    }
    if (!ts.earth2_id.empty() && ts.earth2_owner == team && !touched_ids.count(ts.earth2_id)) {
      int pts = 20 * mult;
      if (ts.level == 1) { sb.l1_block_points += pts; sb.l1_blocks_placed++; }
      else { sb.l2_block_points += pts; sb.l2_blocks_placed++; }
    }
    if (!ts.sky_id.empty() && !ts.sky_flipped_lifted && !touched_ids.count(ts.sky_id)) {
      // Rule 3.5.6: last valid color receives points
      bool owns_sky = (team == Team::RED && ts.sky_last_valid_color == SkyTopColor::RED) ||
                      (team == Team::BLUE && ts.sky_last_valid_color == SkyTopColor::BLUE);
      if (owns_sky) {
        int pts = 40 * mult;
        if (ts.level == 1) { sb.l1_block_points += pts; sb.l1_blocks_placed++; }
        else { sb.l2_block_points += pts; sb.l2_blocks_placed++; }
        // Tie-breaker 9.3.2 counts Sky blocks showing team color facing up
        bool face_up = (team == Team::RED && ts.sky_current_color == SkyTopColor::RED) ||
                       (team == Team::BLUE && ts.sky_current_color == SkyTopColor::BLUE);
        if (face_up) sb.sky_blocks_on_top++;
      }
    }
  }

  if (mustika_settled_ && mustika_enshrined_team_ == team &&
      sb.sanctuary_mandate && !touched_ids.count(mustika_enshrined_id_)) {
    sb.mustika_enshrined = true;
    sb.mustika_points = 250;
  }

  sb.total_points = sb.transfer_points + sb.l1_block_points + sb.l2_block_points + sb.mustika_points;
  return sb;
}

MatchResult JudgeEngine::Finalize() {
  match_ended_ = true;
  MatchResult mr;
  mr.red = CurrentScore(Team::RED);
  mr.blue = CurrentScore(Team::BLUE);
  mr.needs_review = needs_review_;
  mr.review_reasons = review_reasons_;
  for (const auto& spot_id : displaced_towers_) {
    mr.needs_review = true;
    mr.review_reasons.push_back("Unconfirmed tower restoration at " + spot_id);
  }
  mr.failure_count = failure_count_;
  mr.forced_retry_count = forced_retry_count_;
  mr.voluntary_retry_count = voluntary_retry_count_;

  if (mr.red.total_points != mr.blue.total_points) {
    mr.winner = (mr.red.total_points > mr.blue.total_points) ? "red" : "blue";
    mr.tie_breaker_used = "total_score";
  } else if (mr.red.mustika_enshrined != mr.blue.mustika_enshrined) {
    mr.winner = mr.red.mustika_enshrined ? "red" : "blue";
    mr.tie_breaker_used = "9.3.1_mustika";
  } else if (mr.red.sky_blocks_on_top != mr.blue.sky_blocks_on_top) {
    mr.winner = (mr.red.sky_blocks_on_top > mr.blue.sky_blocks_on_top) ? "red" : "blue";
    mr.tie_breaker_used = "9.3.2_sky_count";
  } else if (mr.red.l2_blocks_placed != mr.blue.l2_blocks_placed) {
    mr.winner = (mr.red.l2_blocks_placed > mr.blue.l2_blocks_placed) ? "red" : "blue";
    mr.tie_breaker_used = "9.3.3_l2_blocks";
  } else if (mr.red.l1_blocks_placed != mr.blue.l1_blocks_placed) {
    mr.winner = (mr.red.l1_blocks_placed > mr.blue.l1_blocks_placed) ? "red" : "blue";
    mr.tie_breaker_used = "9.3.4_l1_blocks";
  } else {
    mr.winner = "needs_review";
    mr.tie_breaker_used = "9.3.5_judges_decision";
    mr.needs_review = true;
    mr.review_reasons.push_back("All quantitative tie-breakers tied (Rule 9.3.5)");
  }

  if (mr.needs_review) {
    const std::string rule = !displaced_towers_.empty() ? "6.6.2" : "9.3.5";
    Emit(last_time_, "neutral", "", "", rule, "NEEDS_REVIEW",
         "scoring", "needs_review", "Flagged for human/panel review");
  }
  return mr;
}

std::string JudgeEngine::ScoreToJson(const MatchResult& res) const {
  auto team_json = [](const ScoreBreakdown& s) {
    std::ostringstream o;
    o << "{"
      << "\"total_points\":" << s.total_points << ","
      << "\"transfer_points\":" << s.transfer_points << ","
      << "\"transfer_deliveries\":" << s.transfer_deliveries << ","
      << "\"l1_block_points\":" << s.l1_block_points << ","
      << "\"l2_block_points\":" << s.l2_block_points << ","
      << "\"mustika_points\":" << s.mustika_points << ","
      << "\"sanctuary_mandate\":" << (s.sanctuary_mandate ? "true" : "false") << ","
      << "\"mustika_enshrined\":" << (s.mustika_enshrined ? "true" : "false") << ","
      << "\"sky_blocks_on_top\":" << s.sky_blocks_on_top << ","
      << "\"l2_blocks_placed\":" << s.l2_blocks_placed << ","
      << "\"l1_blocks_placed\":" << s.l1_blocks_placed << ","
      << "\"disqualified\":" << (s.disqualified ? "true" : "false")
      << "}";
    return o.str();
  };

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "{\n"
      << "  \"sim_time\": " << last_time_ << ",\n"
      << "  \"winner\": \"" << EscapeJson(res.winner) << "\",\n"
      << "  \"tie_breaker_used\": \"" << EscapeJson(res.tie_breaker_used) << "\",\n"
      << "  \"needs_review\": " << (res.needs_review ? "true" : "false") << ",\n"
      << "  \"failure_count\": " << res.failure_count << ",\n"
      << "  \"forced_retry_count\": " << res.forced_retry_count << ",\n"
      << "  \"voluntary_retry_count\": " << res.voluntary_retry_count << ",\n"
      << "  \"red\": " << team_json(res.red) << ",\n"
      << "  \"blue\": " << team_json(res.blue) << "\n"
      << "}\n";
  return oss.str();
}

std::string JudgeEngine::EventsToJsonl() const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  for (const auto& e : events_) {
    oss << "{"
        << "\"time\":" << e.time << ","
        << "\"team\":\"" << EscapeJson(e.team) << "\","
        << "\"robot\":\"" << EscapeJson(e.robot) << "\","
        << "\"object_id\":\"" << EscapeJson(e.object_id) << "\","
        << "\"rule\":\"" << EscapeJson(e.rule) << "\","
        << "\"kind\":\"" << EscapeJson(e.kind) << "\","
        << "\"before\":\"" << EscapeJson(e.before_state) << "\","
        << "\"after\":\"" << EscapeJson(e.after_state) << "\","
        << "\"detail\":\"" << EscapeJson(e.detail) << "\""
        << "}\n";
  }
  return oss.str();
}

}  // namespace robocon
