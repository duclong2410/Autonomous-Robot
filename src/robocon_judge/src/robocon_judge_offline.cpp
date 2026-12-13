#include "robocon_judge/judge_engine.hpp"

#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {
robocon::ObjectType ParseObjType(const std::string& s) {
  if (s == "earth_red") return robocon::ObjectType::EARTH_RED;
  if (s == "earth_blue") return robocon::ObjectType::EARTH_BLUE;
  if (s == "sky_block") return robocon::ObjectType::SKY_BLOCK;
  return robocon::ObjectType::MUSTIKA;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "Usage: robocon_judge_offline <fixture_yaml> <output_dir>\n";
    return 2;
  }
  YAML::Node root = YAML::LoadFile(argv[1]);
  std::string out_dir = argv[2];

  double duration = root["duration_s"].as<double>(180.0);
  robocon::JudgeEngine engine(robocon::FieldSpec::V1_1());
  engine.Reset(duration);

  if (auto steps = root["steps"]) {
    for (const auto& st : steps) {
      std::string action = st["action"].as<std::string>("step");
      double t = st["t"].as<double>(0.0);
      if (action == "step") {
        robocon::WorldSnapshot snap;
        snap.sim_time = t;
        for (const auto& r : st["robots"]) {
          robocon::RobotSnapshot rs;
          rs.name = r["name"].as<std::string>();
          rs.team = (r["team"].as<std::string>("red") == "blue") ? robocon::Team::BLUE : robocon::Team::RED;
          rs.role = (r["role"].as<std::string>("tr") == "br") ? robocon::RobotRole::BR : robocon::RobotRole::TR;
          rs.pos = Eigen::Vector3d(r["pos"][0].as<double>(), r["pos"][1].as<double>(), r["pos"][2].as<double>());
          rs.touching_ground = r["touching_ground"].as<bool>(false);
          rs.on_ramp_or_retry = r["on_ramp_or_retry"].as<bool>(false);
          rs.all_wheels_on_l2 = r["all_wheels_on_l2"].as<bool>(false);
          rs.carrying_mustika = r["carrying_mustika"].as<bool>(false);
          if (r["carrying_ids"]) {
            for (const auto& cid : r["carrying_ids"]) rs.carrying_ids.push_back(cid.as<std::string>());
          }
          if (r["footprint_xy"]) {
            for (const auto& fp : r["footprint_xy"]) {
              rs.footprint_xy.emplace_back(fp[0].as<double>(), fp[1].as<double>());
            }
          }
          snap.robots.push_back(rs);
        }
        for (const auto& o : st["objects"]) {
          robocon::ObjectSnapshot os;
          os.id = o["id"].as<std::string>();
          os.type = ParseObjType(o["type"].as<std::string>());
          os.pos = Eigen::Vector3d(o["pos"][0].as<double>(), o["pos"][1].as<double>(), o["pos"][2].as<double>());
          if (o["quat"]) {
            os.quat = Eigen::Quaterniond(o["quat"][0].as<double>(), o["quat"][1].as<double>(),
                                         o["quat"][2].as<double>(), o["quat"][3].as<double>()).normalized();
          }
          if (o["vel"]) {
            os.lin_vel = Eigen::Vector3d(o["vel"][0].as<double>(), o["vel"][1].as<double>(), o["vel"][2].as<double>());
          }
          os.held_by = o["held_by"].as<std::string>("");
          os.touching_ground = o["touching_ground"].as<bool>(false);
          snap.objects.push_back(os);
        }
        engine.Step(snap);
      } else if (action == "sky_flip_lift") {
        engine.RecordSkyFlipLift(t, st["robot"].as<std::string>(), st["spot"].as<std::string>(), st["sky"].as<std::string>());
      } else if (action == "sky_flip_return") {
        std::string col = st["color"].as<std::string>("red");
        auto sc = (col == "red") ? robocon::SkyTopColor::RED :
                  ((col == "blue") ? robocon::SkyTopColor::BLUE : robocon::SkyTopColor::SPLIT);
        engine.RecordSkyFlipReturn(t, st["robot"].as<std::string>(), st["spot"].as<std::string>(), st["sky"].as<std::string>(), sc);
      } else if (action == "push_violation") {
        engine.RecordPushViolation(t, st["robot"].as<std::string>(), st["object"].as<std::string>());
      } else if (action == "freeze") {
        engine.TriggerFreeze(t, st["robot"].as<std::string>());
      } else if (action == "resume") {
        engine.TriggerResume(t, st["robot"].as<std::string>());
      } else if (action == "voluntary_retry") {
        engine.TriggerVoluntaryRetry(t, st["robot"].as<std::string>(), st["zone"].as<std::string>("start"));
      } else if (action == "dq") {
        auto tm = (st["team"].as<std::string>() == "blue") ? robocon::Team::BLUE : robocon::Team::RED;
        engine.TriggerDisqualification(t, tm, st["rule"].as<std::string>("7.1"), st["reason"].as<std::string>("DQ"));
      }
    }
  }

  auto res = engine.Finalize();
  std::ofstream(out_dir + "/score.json") << engine.ScoreToJson(res);
  std::ofstream(out_dir + "/events.jsonl") << engine.EventsToJsonl();
  return 0;
}
