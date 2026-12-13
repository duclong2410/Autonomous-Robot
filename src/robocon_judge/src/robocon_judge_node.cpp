#include "robocon_judge/judge_engine.hpp"

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <atomic>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;

namespace {
std::atomic<bool> g_running{true};
void OnSignal(int) { g_running = false; }

robocon::ObjectType ParseObjectType(const std::string& name) {
  if (name.rfind("earth_red_", 0) == 0) return robocon::ObjectType::EARTH_RED;
  if (name.rfind("earth_blue_", 0) == 0) return robocon::ObjectType::EARTH_BLUE;
  if (name.rfind("sky_", 0) == 0) return robocon::ObjectType::SKY_BLOCK;
  return robocon::ObjectType::MUSTIKA;
}

bool IsGameObjectName(const std::string& name) {
  return name.rfind("earth_red_", 0) == 0 || name.rfind("earth_blue_", 0) == 0 ||
         name.rfind("sky_", 0) == 0 || name.rfind("mustika_", 0) == 0;
}

bool IsRobotModelName(const std::string& name) {
  return name == "red_tr" || name == "red_br" || name == "blue_tr" || name == "blue_br";
}
}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  std::string world_name = "robocon2027";
  std::string output_dir = "artifacts/judge_run";
  double duration_s = 180.0;
  std::string field_yaml;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--world" && i + 1 < argc) world_name = argv[++i];
    else if (a == "--output" && i + 1 < argc) output_dir = argv[++i];
    else if (a == "--duration" && i + 1 < argc) duration_s = std::stod(argv[++i]);
    else if (a == "--field-yaml" && i + 1 < argc) field_yaml = argv[++i];
  }

  fs::create_directories(output_dir);
  auto field = field_yaml.empty() ? robocon::FieldSpec::V1_1() : robocon::FieldSpec::LoadFromYaml(field_yaml);
  robocon::JudgeEngine engine(field);
  engine.Reset(duration_s);

  std::mutex mtx;
  double sim_time = 0.0;
  std::map<std::string, robocon::Pose3D> latest_poses;
  std::map<std::string, robocon::Pose3D> prev_poses;
  double prev_pose_time = 0.0;
  uint64_t step_count = 0;

  std::ofstream trace_file(output_dir + "/trace.jsonl");

  gz::transport::Node node;
  node.Subscribe("/world/" + world_name + "/clock", std::function<void(const gz::msgs::Clock&)>(
    [&](const gz::msgs::Clock& msg) {
      std::lock_guard<std::mutex> lk(mtx);
      sim_time = static_cast<double>(msg.sim().sec()) + 1e-9 * static_cast<double>(msg.sim().nsec());
    }));

  node.Subscribe("/world/" + world_name + "/pose/info", std::function<void(const gz::msgs::Pose_V&)>(
    [&](const gz::msgs::Pose_V& msg) {
      std::lock_guard<std::mutex> lk(mtx);
      if (engine.IsMatchEnded()) return;
      double t = sim_time;
      if (msg.has_header() && msg.header().has_stamp()) {
        double ht = static_cast<double>(msg.header().stamp().sec()) +
                    1e-9 * static_cast<double>(msg.header().stamp().nsec());
        if (ht > 0.0) t = ht;
      }
      double dt = std::max(1e-3, t - prev_pose_time);

      robocon::WorldSnapshot snap;
      snap.sim_time = t;

      for (int i = 0; i < msg.pose_size(); ++i) {
        const auto& p = msg.pose(i);
        const std::string& n = p.name();
        if (n.find("::") != std::string::npos) continue;  // top-level models here

        robocon::Pose3D p3;
        p3.pos = Eigen::Vector3d(p.position().x(), p.position().y(), p.position().z());
        p3.quat = Eigen::Quaterniond(p.orientation().w(), p.orientation().x(),
                                     p.orientation().y(), p.orientation().z()).normalized();
        latest_poses[n] = p3;

        if (IsRobotModelName(n)) {
          robocon::RobotSnapshot rs;
          rs.name = n;
          rs.team = (n.rfind("blue", 0) == 0) ? robocon::Team::BLUE : robocon::Team::RED;
          rs.role = (n.find("_br") != std::string::npos) ? robocon::RobotRole::BR : robocon::RobotRole::TR;
          rs.pos = p3.pos;
          rs.quat = p3.quat;
          rs.touching_ground = (p3.pos.z() < 0.15);
          rs.on_ramp_or_retry = (p3.pos.z() < 0.62);
          rs.all_wheels_on_l2 = (p3.pos.z() >= 0.88 && field.L2Platform().contains(p3.pos.x(), p3.pos.y(), -0.22));
          double yaw = p3.yaw();
          double c = std::cos(yaw), s = std::sin(yaw);
          const double hx = (rs.role == robocon::RobotRole::TR) ? 0.27 : 0.28;
          const double hy = 0.25;
          for (auto corner : std::vector<Eigen::Vector2d>{{hx, hy}, {hx, -hy}, {-hx, hy}, {-hx, -hy}}) {
            rs.footprint_xy.emplace_back(p3.pos.x() + c * corner.x() - s * corner.y(),
                                         p3.pos.y() + s * corner.x() + c * corner.y());
          }
          snap.robots.push_back(rs);
        } else if (IsGameObjectName(n)) {
          robocon::ObjectSnapshot os;
          os.id = n;
          os.type = ParseObjectType(n);
          os.pos = p3.pos;
          os.quat = p3.quat;
          if (prev_poses.count(n)) {
            os.lin_vel = (p3.pos - prev_poses[n].pos) / dt;
          }
          double floor_z = field.FloorHeightAt(p3.pos.x(), p3.pos.y());
          double half_h = (os.type == robocon::ObjectType::EARTH_RED || os.type == robocon::ObjectType::EARTH_BLUE)
                              ? 0.5 * field.earth_size
                              : ((os.type == robocon::ObjectType::SKY_BLOCK) ? 0.5 * field.sky_size : field.mustika_radius);
          os.touching_ground = (floor_z < 0.05) && (p3.pos.z() <= half_h + 0.025);
          snap.objects.push_back(os);
        }
      }

      // Associate held objects if lifted above floor and inside a robot's gripper envelope (physical proximity + elevation)
      for (auto& o : snap.objects) {
        double floor_z = field.FloorHeightAt(o.pos.x(), o.pos.y());
        double half_h = (o.type == robocon::ObjectType::EARTH_RED || o.type == robocon::ObjectType::EARTH_BLUE)
                            ? 0.5 * field.earth_size
                            : ((o.type == robocon::ObjectType::SKY_BLOCK) ? 0.5 * field.sky_size : field.mustika_radius);
        for (auto& r : snap.robots) {
          double d_xy = (o.pos.head<2>() - r.pos.head<2>()).norm();
          if (d_xy < 0.52 && o.pos.z() > floor_z + half_h + 0.03) {
            o.held_by = r.name;
            if (o.type == robocon::ObjectType::MUSTIKA) r.carrying_mustika = true;
            else r.carrying_ids.push_back(o.id);
            break;
          }
        }
      }

      engine.Step(snap);
      step_count++;
      prev_poses = latest_poses;
      prev_pose_time = t;

      // Record trace snapshot at ~10 Hz (includes robot ground-truth poses for telemetry & SLAM verification)
      if (step_count % 5 == 1) {
        trace_file << "{\"t\":" << t << ",\"robots\":" << snap.robots.size()
                   << ",\"objects\":" << snap.objects.size() << ",\"poses\":{";
        for (size_t ri = 0; ri < snap.robots.size(); ++ri) {
          const auto& rr = snap.robots[ri];
          if (ri > 0) trace_file << ",";
          double ryaw = std::atan2(2.0 * (rr.quat.w() * rr.quat.z() + rr.quat.x() * rr.quat.y()),
                                   1.0 - 2.0 * (rr.quat.y() * rr.quat.y() + rr.quat.z() * rr.quat.z()));
          trace_file << "\"" << rr.name << "\":[" << rr.pos.x() << "," << rr.pos.y()
                     << "," << rr.pos.z() << "," << ryaw << "]";
        }
        trace_file << "},\"object_poses\":{";
        for (size_t oi = 0; oi < snap.objects.size(); ++oi) {
          const auto& object = snap.objects[oi];
          if (oi > 0) trace_file << ",";
          trace_file << "\"" << object.id << "\":["
                     << object.pos.x() << "," << object.pos.y() << "," << object.pos.z() << "]";
        }
        trace_file << "}}\n";
      }

      if (engine.IsMatchEnded()) {
        g_running = false;
      }
    }));

  while (g_running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  std::lock_guard<std::mutex> lk(mtx);
  auto res = engine.Finalize();
  {
    std::ofstream sf(output_dir + "/score.json");
    sf << engine.ScoreToJson(res);
  }
  {
    std::ofstream ef(output_dir + "/events.jsonl");
    ef << engine.EventsToJsonl();
  }
  {
    std::ofstream mf(output_dir + "/metrics.json");
    mf << "{\n"
       << "  \"pose_frames_processed\": " << step_count << ",\n"
       << "  \"final_sim_time\": " << engine.SimTime() << ",\n"
       << "  \"red_total\": " << res.red.total_points << ",\n"
       << "  \"blue_total\": " << res.blue.total_points << "\n"
       << "}\n";
  }

  std::cout << "Judge finalized at t=" << engine.SimTime()
            << "s | RED=" << res.red.total_points
            << " | BLUE=" << res.blue.total_points
            << " | WINNER=" << res.winner << std::endl;
  return 0;
}
