#include "robocon_core/field_spec.hpp"

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {

std::atomic<bool> g_running{true};
void OnSignal(int) { g_running = false; }

struct Ray {
  Eigen::Vector3d origin;
  Eigen::Vector3d dir;
};

struct HitInfo {
  double t{std::numeric_limits<double>::infinity()};
  Eigen::Vector3d normal{0, 0, 1};
  std::array<uint8_t, 3> rgb{120, 120, 120};
};

struct ObbBox {
  std::string name;
  Eigen::Vector3d center;
  Eigen::Vector3d half_extents;
  Eigen::Matrix3d R_world_box;
  Eigen::Matrix3d R_box_world;
  std::array<uint8_t, 3> rgb;
  bool is_sky_block{false};
  std::array<uint8_t, 3> sky_red{220, 52, 48};
  std::array<uint8_t, 3> sky_blue{42, 118, 224};
  bool lidar_visible{true};
};

struct CylinderPrim {
  std::string name;
  Eigen::Vector3d center;
  double radius;
  double half_height;
  std::array<uint8_t, 3> rgb;
};

struct SpherePrim {
  std::string name;
  Eigen::Vector3d center;
  double radius;
  Eigen::Matrix3d R_world_sph;
  std::array<uint8_t, 3> yellow{242, 198, 24};
  std::array<uint8_t, 3> blue{22, 92, 188};
};

bool IntersectOBB(const Ray& r, const ObbBox& b, double t_max, HitInfo& out) {
  const Eigen::Vector3d ro = b.R_box_world * (r.origin - b.center);
  const Eigen::Vector3d rd = b.R_box_world * r.dir;

  double tmin = 0.001;
  double tmax = std::min(t_max, out.t);
  int hit_axis = -1;
  int hit_sign = 1;

  for (int i = 0; i < 3; ++i) {
    const double he = b.half_extents[i];
    if (std::abs(rd[i]) < 1e-9) {
      if (ro[i] < -he || ro[i] > he) return false;
    } else {
      double inv = 1.0 / rd[i];
      double t1 = (-he - ro[i]) * inv;
      double t2 = (he - ro[i]) * inv;
      int s = -1;
      if (t1 > t2) {
        std::swap(t1, t2);
        s = 1;
      }
      if (t1 > tmin) {
        tmin = t1;
        hit_axis = i;
        hit_sign = s;
      }
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) return false;
    }
  }
  if (hit_axis < 0 || tmin >= out.t) return false;

  Eigen::Vector3d n_local = Eigen::Vector3d::Zero();
  n_local[hit_axis] = static_cast<double>(hit_sign);
  out.t = tmin;
  out.normal = b.R_world_box * n_local;

  if (b.is_sky_block) {
    const Eigen::Vector3d p_local = ro + tmin * rd;
    out.rgb = (p_local.x() >= 0.0) ? b.sky_red : b.sky_blue;
  } else {
    out.rgb = b.rgb;
  }
  return true;
}

bool IntersectCylinder(const Ray& r, const CylinderPrim& c, double t_max, HitInfo& out) {
  const Eigen::Vector3d ro = r.origin - c.center;
  const double a = r.dir.x() * r.dir.x() + r.dir.y() * r.dir.y();
  const double b = 2.0 * (ro.x() * r.dir.x() + ro.y() * r.dir.y());
  const double cc = ro.x() * ro.x() + ro.y() * ro.y() - c.radius * c.radius;
  double best_t = std::min(t_max, out.t);
  bool hit = false;
  Eigen::Vector3d best_n = Eigen::Vector3d::UnitZ();

  if (a > 1e-9) {
    double disc = b * b - 4.0 * a * cc;
    if (disc >= 0.0) {
      double sq = std::sqrt(disc);
      for (double t_cand : {(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)}) {
        if (t_cand > 0.001 && t_cand < best_t) {
          double z = ro.z() + t_cand * r.dir.z();
          if (std::abs(z) <= c.half_height) {
            best_t = t_cand;
            Eigen::Vector3d p = ro + t_cand * r.dir;
            best_n = Eigen::Vector3d(p.x(), p.y(), 0.0).normalized();
            hit = true;
          }
        }
      }
    }
  }
  // Caps
  if (std::abs(r.dir.z()) > 1e-9) {
    for (int s : {-1, 1}) {
      double zcap = s * c.half_height;
      double t_cand = (zcap - ro.z()) / r.dir.z();
      if (t_cand > 0.001 && t_cand < best_t) {
        double x = ro.x() + t_cand * r.dir.x();
        double y = ro.y() + t_cand * r.dir.y();
        if (x * x + y * y <= c.radius * c.radius) {
          best_t = t_cand;
          best_n = Eigen::Vector3d(0.0, 0.0, static_cast<double>(s));
          hit = true;
        }
      }
    }
  }
  if (hit) {
    out.t = best_t;
    out.normal = best_n;
    out.rgb = c.rgb;
  }
  return hit;
}

bool IntersectSphere(const Ray& r, const SpherePrim& s, double t_max, HitInfo& out) {
  const Eigen::Vector3d oc = r.origin - s.center;
  const double b = oc.dot(r.dir);
  const double c = oc.squaredNorm() - s.radius * s.radius;
  const double disc = b * b - c;
  if (disc < 0.0) return false;
  double t_cand = -b - std::sqrt(disc);
  if (t_cand <= 0.001 || t_cand >= std::min(t_max, out.t)) return false;
  out.t = t_cand;
  Eigen::Vector3d p = r.origin + t_cand * r.dir;
  out.normal = (p - s.center).normalized();
  Eigen::Vector3d n_local = s.R_world_sph.transpose() * out.normal;
  // Mikasa V300W yellow/blue panel pattern (independent of single viewing angle)
  double band = std::abs(n_local.z());
  double stripe = std::sin(3.0 * std::atan2(n_local.y(), n_local.x()));
  out.rgb = (band < 0.38 || stripe > 0.35) ? s.blue : s.yellow;
  return true;
}

struct SceneSnapshot {
  std::vector<ObbBox> boxes;
  std::vector<CylinderPrim> cylinders;
  std::vector<SpherePrim> spheres;
  std::map<std::string, std::pair<Eigen::Vector3d, Eigen::Quaterniond>> poses;
};

struct RobotSensorRig {
  std::string name;
  std::string topic_prefix;
  Eigen::Vector3d lidar_offset{0.22, 0.0, 0.22};
  Eigen::Vector3d cam_offset{0.18, 0.0, 0.54};
  double cam_pitch{0.15};
  gz::transport::Node::Publisher scan_pub;
  gz::transport::Node::Publisher rgb_pub;
  gz::transport::Node::Publisher depth_pub;
  gz::transport::Node::Publisher info_pub;
};

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  std::string world_name = "robocon2027";
  std::string team_mode = "red";
  std::string video_out;
  uint32_t seed = 41;
  double ambient_scale = 1.0;
  double noise_scale = 1.0;
  double rate_hz = 10.0;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--world" && i + 1 < argc) world_name = argv[++i];
    else if (a == "--team" && i + 1 < argc) team_mode = argv[++i];
    else if (a == "--video-out" && i + 1 < argc) video_out = argv[++i];
    else if (a == "--seed" && i + 1 < argc) seed = static_cast<uint32_t>(std::stoul(argv[++i]));
    else if (a == "--ambient" && i + 1 < argc) ambient_scale = std::stod(argv[++i]);
    else if (a == "--noise" && i + 1 < argc) noise_scale = std::stod(argv[++i]);
    else if (a == "--rate" && i + 1 < argc) rate_hz = std::stod(argv[++i]);
  }

  const auto field = robocon::FieldSpec::V1_1();
  std::vector<ObbBox> static_boxes;
  for (const auto& sb : field.static_boxes) {
    ObbBox b;
    b.name = sb.name;
    b.center = sb.center;
    b.half_extents = 0.5 * sb.size;
    Eigen::AngleAxisd rx(sb.rpy.x(), Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd ry(sb.rpy.y(), Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd rz(sb.rpy.z(), Eigen::Vector3d::UnitZ());
    b.R_world_box = (rz * ry * rx).toRotationMatrix();
    b.R_box_world = b.R_world_box.transpose();
    b.rgb = sb.rgb;
    b.lidar_visible = sb.collidable && (sb.name.rfind("ground_", 0) != 0);
    static_boxes.push_back(b);
  }
  std::vector<CylinderPrim> static_cyls;
  for (const auto& sc : field.static_cylinders) {
    static_cyls.push_back({sc.name, sc.center, sc.radius, 0.5 * sc.length, sc.rgb});
  }

  gz::transport::Node node;
  std::mutex mtx;
  double latest_sim_time = 0.0;
  std::map<std::string, std::pair<Eigen::Vector3d, Eigen::Quaterniond>> latest_poses;
  std::map<std::string, std::pair<double, double>> latest_joints;

  std::vector<RobotSensorRig> rigs;
  auto add_rig = [&](const std::string& rname, const std::string& prefix,
                     double cam_x, double cam_z, double pitch) {
    RobotSensorRig rig;
    rig.name = rname;
    rig.topic_prefix = prefix;
    rig.cam_offset = Eigen::Vector3d(cam_x, 0.0, cam_z);
    rig.cam_pitch = pitch;
    rig.scan_pub = node.Advertise<gz::msgs::LaserScan>(prefix + "/scan");
    rig.rgb_pub = node.Advertise<gz::msgs::Image>(prefix + "/rgbd/image");
    rig.depth_pub = node.Advertise<gz::msgs::Image>(prefix + "/rgbd/depth_image");
    rig.info_pub = node.Advertise<gz::msgs::CameraInfo>(prefix + "/rgbd/camera_info");
    rigs.push_back(rig);
    node.Subscribe(prefix + "/joint_states", std::function<void(const gz::msgs::Model&)>(
      [&, rname](const gz::msgs::Model& msg) {
        double lp = 0.0, tp = 0.0;
        bool has_l = false, has_t = false;
        for (int i = 0; i < msg.joint_size(); ++i) {
          const auto& j = msg.joint(i);
          if (j.name() == "lift_joint" && j.has_axis1()) {
            lp = j.axis1().position();
            has_l = true;
          } else if (j.name() == "cam_tilt_joint" && j.has_axis1()) {
            tp = j.axis1().position();
            has_t = true;
          }
        }
        std::lock_guard<std::mutex> lk(mtx);
        auto& cur = latest_joints[rname];
        if (has_l) cur.first = lp;
        if (has_t) cur.second = tp;
      }));
  };
  if (team_mode == "red" || team_mode == "both") {
    add_rig("red_tr", "/red/tr", 0.14, 0.44, 0.12);
    add_rig("red_br", "/red/br", 0.16, 0.50, 0.18);
  }
  if (team_mode == "blue" || team_mode == "both") {
    add_rig("blue_tr", "/blue/tr", 0.14, 0.44, 0.12);
    add_rig("blue_br", "/blue/br", 0.16, 0.50, 0.18);
  }

  node.Subscribe("/world/" + world_name + "/clock", std::function<void(const gz::msgs::Clock&)>(
    [&](const gz::msgs::Clock& msg) {
      std::lock_guard<std::mutex> lk(mtx);
      latest_sim_time = static_cast<double>(msg.sim().sec()) + 1e-9 * static_cast<double>(msg.sim().nsec());
    }));

  node.Subscribe("/world/" + world_name + "/pose/info", std::function<void(const gz::msgs::Pose_V&)>(
    [&](const gz::msgs::Pose_V& msg) {
      std::lock_guard<std::mutex> lk(mtx);
      for (int i = 0; i < msg.pose_size(); ++i) {
        const auto& p = msg.pose(i);
        Eigen::Vector3d pos(p.position().x(), p.position().y(), p.position().z());
        Eigen::Quaterniond q(p.orientation().w(), p.orientation().x(),
                             p.orientation().y(), p.orientation().z());
        latest_poses[p.name()] = {pos, q.normalized()};
      }
    }));

  cv::VideoWriter writer;
  if (!video_out.empty()) {
    writer.open(video_out, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), rate_hz, cv::Size(960, 540));
  }

  std::mt19937 rng(seed);
  std::normal_distribution<double> lidar_noise(0.0, 0.008 * noise_scale);
  std::normal_distribution<double> depth_noise(0.0, 0.006 * noise_scale);
  std::normal_distribution<double> rgb_noise(0.0, 4.0 * noise_scale);

  const int cam_w = 320, cam_h = 240;
  const double hfov = 1.04719755;
  const double fx = (0.5 * cam_w) / std::tan(0.5 * hfov);
  const double fy = fx;
  const double cx = 0.5 * cam_w;
  const double cy = 0.5 * cam_h;
  const Eigen::Vector3d light_dir = Eigen::Vector3d(-0.25, 0.15, 1.0).normalized();

  double next_pub_sim_time = 0.0;
  const double period = 1.0 / rate_hz;

  while (g_running) {
    double sim_t = 0.0;
    std::map<std::string, std::pair<Eigen::Vector3d, Eigen::Quaterniond>> poses_copy;
    std::map<std::string, std::pair<double, double>> joints_copy;
    {
      std::lock_guard<std::mutex> lk(mtx);
      sim_t = latest_sim_time;
      poses_copy = latest_poses;
      joints_copy = latest_joints;
    }

    if (poses_copy.empty() || sim_t + 1e-6 < next_pub_sim_time) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    next_pub_sim_time = sim_t + period;

    // Build dynamic scene
    SceneSnapshot scene;
    scene.boxes = static_boxes;
    scene.cylinders = static_cyls;
    for (const auto& kv : poses_copy) {
      const std::string& n = kv.first;
      if (n.find("::") != std::string::npos) continue;
      const Eigen::Vector3d& p = kv.second.first;
      const Eigen::Quaterniond& q = kv.second.second;
      if (n.rfind("earth_red_", 0) == 0 || n.rfind("earth_blue_", 0) == 0) {
        ObbBox b;
        b.name = n;
        b.center = p;
        b.half_extents = Eigen::Vector3d(0.175, 0.175, 0.175);
        b.R_world_box = q.toRotationMatrix();
        b.R_box_world = b.R_world_box.transpose();
        b.rgb = (n.rfind("earth_red_", 0) == 0) ? std::array<uint8_t, 3>{205, 42, 42}
                                                : std::array<uint8_t, 3>{36, 98, 210};
        scene.boxes.push_back(b);
      } else if (n.rfind("sky_", 0) == 0) {
        ObbBox b;
        b.name = n;
        b.center = p;
        b.half_extents = Eigen::Vector3d(0.100, 0.100, 0.100);
        b.R_world_box = q.toRotationMatrix();
        b.R_box_world = b.R_world_box.transpose();
        b.is_sky_block = true;
        scene.boxes.push_back(b);
      } else if (n.rfind("mustika_", 0) == 0) {
        scene.spheres.push_back({n, p, 0.105, q.toRotationMatrix(), {242, 198, 24}, {22, 92, 188}});
      } else if (n == "red_tr" || n == "red_br" || n == "blue_tr" || n == "blue_br") {
        ObbBox b;
        b.name = n;
        b.center = p + q * Eigen::Vector3d(0, 0, 0.22);
        b.half_extents = Eigen::Vector3d(0.28, 0.24, 0.20);
        b.R_world_box = q.toRotationMatrix();
        b.R_box_world = b.R_world_box.transpose();
        b.rgb = (n.rfind("red", 0) == 0) ? std::array<uint8_t, 3>{190, 45, 45}
                                         : std::array<uint8_t, 3>{45, 90, 200};
        scene.boxes.push_back(b);
      }
    }

    const int32_t sec = static_cast<int32_t>(std::floor(sim_t));
    const int32_t nsec = static_cast<int32_t>(std::round((sim_t - sec) * 1e9));

    for (auto& rig : rigs) {
      if (!poses_copy.count(rig.name)) continue;
      const auto& rp = poses_copy[rig.name];
      const Eigen::Vector3d& rpos = rp.first;
      const Eigen::Quaterniond& rquat = rp.second;

      // 1. 2D LiDAR raycast (360 samples)
      Eigen::Vector3d lidar_pos = rpos + rquat * rig.lidar_offset;
      Eigen::Matrix3d R_lidar = rquat.toRotationMatrix();
      if (poses_copy.count(rig.name + "::lidar_link")) {
        lidar_pos = poses_copy[rig.name + "::lidar_link"].first;
        R_lidar = poses_copy[rig.name + "::lidar_link"].second.toRotationMatrix();
      }

      gz::msgs::LaserScan scan;
      scan.mutable_header()->mutable_stamp()->set_sec(sec);
      scan.mutable_header()->mutable_stamp()->set_nsec(nsec);
      auto* f_pair = scan.mutable_header()->add_data();
      f_pair->set_key("frame_id");
      f_pair->add_value(rig.name + "/lidar_link");
      scan.set_frame(rig.name + "/lidar_link");
      scan.set_angle_min(-M_PI);
      scan.set_angle_max(M_PI);
      scan.set_angle_step(2.0 * M_PI / 360.0);
      scan.set_range_min(0.08);
      scan.set_range_max(12.0);
      scan.set_count(360);

      for (int i = 0; i < 360; ++i) {
        double ang = -M_PI + i * (2.0 * M_PI / 360.0);
        Ray ray{lidar_pos, R_lidar * Eigen::Vector3d(std::cos(ang), std::sin(ang), 0.0)};
        HitInfo hit;
        for (const auto& b : scene.boxes) {
          if (!b.lidar_visible || b.name == rig.name) continue;
          IntersectOBB(ray, b, 12.0, hit);
        }
        for (const auto& c : scene.cylinders) IntersectCylinder(ray, c, 12.0, hit);
        for (const auto& s : scene.spheres) IntersectSphere(ray, s, 12.0, hit);
        if (std::isfinite(hit.t) && hit.t >= 0.08 && hit.t <= 12.0) {
          scan.add_ranges(static_cast<double>(std::clamp(hit.t + lidar_noise(rng), 0.08, 12.0)));
        } else {
          scan.add_ranges(std::numeric_limits<double>::infinity());
        }
      }
      rig.scan_pub.Publish(scan);

      // 2. RGB-D raycast (parallel across CPU rows)
      double lift_p = 0.0, tilt_p = 0.0;
      if (joints_copy.count(rig.name)) {
        lift_p = joints_copy[rig.name].first;
        tilt_p = joints_copy[rig.name].second;
      }
      Eigen::Vector3d cam_pos = rpos + rquat * (rig.cam_offset + Eigen::Vector3d(0.0, 0.0, lift_p));
      Eigen::Matrix3d R_cam = (rquat * Eigen::AngleAxisd(rig.cam_pitch + tilt_p, Eigen::Vector3d::UnitY())).toRotationMatrix();
      if (poses_copy.count(rig.name + "::camera_link")) {
        cam_pos = poses_copy[rig.name + "::camera_link"].first;
        R_cam = poses_copy[rig.name + "::camera_link"].second.toRotationMatrix();
      }

      std::vector<uint8_t> rgb_buf(cam_w * cam_h * 3, 0);
      std::vector<float> depth_buf(cam_w * cam_h, std::numeric_limits<float>::quiet_NaN());

      const unsigned n_threads = 4;
      std::vector<std::thread> workers;
      for (unsigned tid = 0; tid < n_threads; ++tid) {
        workers.emplace_back([&, tid]() {
          std::mt19937 trng(seed + tid * 997 + static_cast<uint32_t>(sim_t * 100));
          std::normal_distribution<double> d_n(0.0, 0.006 * noise_scale);
          std::normal_distribution<double> c_n(0.0, 4.0 * noise_scale);
          for (int v = static_cast<int>(tid); v < cam_h; v += static_cast<int>(n_threads)) {
            for (int u = 0; u < cam_w; ++u) {
              // Optical forward = +X, left = +Y, up = +Z in ROS camera_link convention
              double yn = -(u - cx) / fx;
              double zn = -(v - cy) / fy;
              Eigen::Vector3d d_cam = Eigen::Vector3d(1.0, yn, zn).normalized();
              Ray ray{cam_pos, R_cam * d_cam};
              HitInfo hit;
              for (const auto& b : scene.boxes) {
                if (b.name == rig.name) continue;
                IntersectOBB(ray, b, 12.0, hit);
              }
              for (const auto& c : scene.cylinders) IntersectCylinder(ray, c, 12.0, hit);
              for (const auto& s : scene.spheres) IntersectSphere(ray, s, 12.0, hit);

              const size_t idx = static_cast<size_t>(v * cam_w + u);
              if (std::isfinite(hit.t) && hit.t >= 0.10 && hit.t <= 12.0) {
                double shade = ambient_scale * (0.45 + 0.55 * std::max(0.0, hit.normal.dot(light_dir)));
                for (int ch = 0; ch < 3; ++ch) {
                  double val = hit.rgb[ch] * shade + c_n(trng);
                  rgb_buf[3 * idx + ch] = static_cast<uint8_t>(std::clamp(val, 0.0, 255.0));
                }
                double z_depth = hit.t * d_cam.x() + d_n(trng);
                depth_buf[idx] = static_cast<float>(std::max(0.05, z_depth));
              } else {
                rgb_buf[3 * idx + 0] = 35;
                rgb_buf[3 * idx + 1] = 42;
                rgb_buf[3 * idx + 2] = 52;
              }
            }
          }
        });
      }
      for (auto& w : workers) w.join();

      gz::msgs::Image rgb_msg;
      rgb_msg.mutable_header()->mutable_stamp()->set_sec(sec);
      rgb_msg.mutable_header()->mutable_stamp()->set_nsec(nsec);
      auto* rf = rgb_msg.mutable_header()->add_data();
      rf->set_key("frame_id");
      rf->add_value(rig.name + "/camera_link");
      rgb_msg.set_width(cam_w);
      rgb_msg.set_height(cam_h);
      rgb_msg.set_pixel_format_type(gz::msgs::PixelFormatType::RGB_INT8);
      rgb_msg.set_step(cam_w * 3);
      rgb_msg.set_data(rgb_buf.data(), rgb_buf.size());
      rig.rgb_pub.Publish(rgb_msg);

      gz::msgs::Image depth_msg;
      depth_msg.mutable_header()->CopyFrom(rgb_msg.header());
      depth_msg.set_width(cam_w);
      depth_msg.set_height(cam_h);
      depth_msg.set_pixel_format_type(gz::msgs::PixelFormatType::R_FLOAT32);
      depth_msg.set_step(cam_w * sizeof(float));
      depth_msg.set_data(depth_buf.data(), depth_buf.size() * sizeof(float));
      rig.depth_pub.Publish(depth_msg);

      gz::msgs::CameraInfo info_msg;
      info_msg.mutable_header()->CopyFrom(rgb_msg.header());
      info_msg.set_width(cam_w);
      info_msg.set_height(cam_h);
      auto* intr = info_msg.mutable_intrinsics();
      for (double val : {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}) intr->add_k(val);
      auto* proj = info_msg.mutable_projection();
      for (double val : {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0}) proj->add_p(val);
      rig.info_pub.Publish(info_msg);
    }

    // Optional overhead broadcast video frame
    if (writer.isOpened()) {
      cv::Mat frame(540, 960, CV_8UC3, cv::Scalar(30, 34, 40));
      // Top-down arena schematic synchronized with real Gazebo poses (left 540x540)
      auto to_px = [](double wx, double wy) -> cv::Point {
        int px = static_cast<int>(std::round((wx + 5.7) / 11.4 * 520.0 + 10.0));
        int py = static_cast<int>(std::round((5.7 - wy) / 11.4 * 520.0 + 10.0));
        return cv::Point(px, py);
      };
      cv::rectangle(frame, to_px(-5.5, 5.5), to_px(0.0, -5.5), cv::Scalar(210, 210, 240), -1);
      cv::rectangle(frame, to_px(0.0, 5.5), to_px(5.5, -5.5), cv::Scalar(230, 210, 170), -1);
      cv::rectangle(frame, to_px(-3.0, 3.0), to_px(3.0, -3.0), cv::Scalar(160, 180, 235), -1);
      cv::rectangle(frame, to_px(-1.5, 1.5), to_px(1.5, -1.5), cv::Scalar(185, 190, 190), -1);
      for (const auto& sp : field.spots) {
        cv::rectangle(frame, to_px(sp.center.x() - 0.25, sp.center.y() + 0.25),
                      to_px(sp.center.x() + 0.25, sp.center.y() - 0.25), cv::Scalar(50, 100, 40), -1);
      }
      for (const auto& b : scene.boxes) {
        if (b.name.rfind("earth_", 0) == 0 || b.name.rfind("sky_", 0) == 0 || b.name.find("_tr") != std::string::npos || b.name.find("_br") != std::string::npos) {
          cv::Scalar col(b.rgb[2], b.rgb[1], b.rgb[0]);
          cv::rectangle(frame, to_px(b.center.x() - b.half_extents.x(), b.center.y() + b.half_extents.y()),
                        to_px(b.center.x() + b.half_extents.x(), b.center.y() - b.half_extents.y()), col, -1);
        }
      }
      for (const auto& s : scene.spheres) {
        cv::circle(frame, to_px(s.center.x(), s.center.y()), 6, cv::Scalar(24, 198, 242), -1);
      }
      char hud[128];
      std::snprintf(hud, sizeof(hud), "SIM TIME: %.1f / 180.0 s", sim_t);
      cv::putText(frame, hud, cv::Point(560, 45), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(240, 240, 240), 2);
      cv::putText(frame, "ABU ROBOCON 2027 - MUSTIKA NUSANTARA", cv::Point(560, 85), cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(120, 220, 255), 1);
      writer.write(frame);
    }
  }

  if (writer.isOpened()) writer.release();
  return 0;
}
