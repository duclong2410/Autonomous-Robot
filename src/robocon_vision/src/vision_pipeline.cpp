#include "robocon_vision/vision_pipeline.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace robocon {

namespace {

/// Return the minimum world Z above flat field decks, ramps, and curbs.
double FieldDeckZMin(const Eigen::Vector3d& pw, double deck_clearance) {
  if (std::abs(pw.x()) <= 1.52 && std::abs(pw.y()) <= 1.52) {
    return 0.90 + deck_clearance;
  }
  if ((std::abs(pw.x()) <= 3.05 && std::abs(pw.y()) <= 3.05) ||
      (std::abs(pw.x()) >= 2.95 && std::abs(pw.x()) <= 4.05 && pw.y() >= -1.85 && pw.y() <= -0.78)) {
    return 0.60 + deck_clearance;
  }
  if (std::abs(pw.x()) >= 2.95 && std::abs(pw.x()) <= 4.05 && pw.y() > -0.78 && pw.y() <= 2.75) {
    return std::clamp(0.60 * (2.70 - pw.y()) / 3.50, 0.0, 0.60) + deck_clearance + 0.020;
  }
  if (std::abs(pw.x()) >= 2.95 && std::abs(pw.x()) <= 4.05 && pw.y() >= -2.75 && pw.y() < -1.80) {
    return 0.52;
  }
  return deck_clearance;
}

/// Zero out pixels whose 3D back-projection lies on field decks or outer arena curbs.
template <typename OnRejected>
void RejectDeckAndCurbPixels(cv::Mat& primary_mask, const cv::Mat& depth_m,
                             const CameraIntrinsics& intr, const Eigen::Isometry3d& T_world_cam,
                             double deck_clearance, bool reject_outer_curb, OnRejected on_rejected) {
  if (T_world_cam.translation().z() <= 0.25) return;
  for (int v = 0; v < primary_mask.rows; ++v) {
    uint8_t* mrow = primary_mask.ptr<uint8_t>(v);
    const float* drow = depth_m.ptr<float>(v);
    for (int u = 0; u < primary_mask.cols; ++u) {
      if (!mrow[u]) continue;
      const float d = drow[u];
      if (!std::isfinite(d) || d <= 0.12f || d >= 7.5f) continue;
      const double pc_x = static_cast<double>(d);
      const double pc_y = -(static_cast<double>(u) - intr.cx) * pc_x / intr.fx;
      const double pc_z = -(static_cast<double>(v) - intr.cy) * pc_x / intr.fy;
      const Eigen::Vector3d pw = T_world_cam * Eigen::Vector3d(pc_x, pc_y, pc_z);
      const double z_min = FieldDeckZMin(pw, deck_clearance);
      const bool outer_curb = reject_outer_curb && (std::abs(pw.x()) > 3.92 && pw.z() < 0.72);
      if (pw.z() <= z_min || outer_curb) {
        mrow[u] = 0;
        on_rejected(v, u);
      }
    }
  }
}

}  // namespace

cv::Mat DecodeRgbImage(const sensor_msgs::msg::Image& msg) {
  if (msg.data.empty() || msg.height == 0 || msg.width == 0) return {};
  const int h = static_cast<int>(msg.height);
  const int w = static_cast<int>(msg.width);
  if (msg.encoding == "rgb8") {
    cv::Mat rgb(h, w, CV_8UC3, const_cast<uint8_t*>(msg.data.data()), msg.step);
    cv::Mat bgr;
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    return bgr;
  }
  if (msg.encoding == "bgr8") {
    cv::Mat bgr(h, w, CV_8UC3, const_cast<uint8_t*>(msg.data.data()), msg.step);
    return bgr.clone();
  }
  return {};
}

cv::Mat DecodeDepthImage(const sensor_msgs::msg::Image& msg) {
  if (msg.data.empty() || msg.height == 0 || msg.width == 0) return {};
  const int h = static_cast<int>(msg.height);
  const int w = static_cast<int>(msg.width);
  cv::Mat out(h, w, CV_32FC1, std::numeric_limits<float>::quiet_NaN());
  if (msg.encoding == "32FC1") {
    cv::Mat raw(h, w, CV_32FC1, const_cast<uint8_t*>(msg.data.data()), msg.step);
    for (int r = 0; r < h; ++r) {
      const float* src = raw.ptr<float>(r);
      float* dst = out.ptr<float>(r);
      for (int c = 0; c < w; ++c) {
        float d = src[c];
        if (std::isfinite(d) && d >= 0.08f && d <= 12.0f) dst[c] = d;
      }
    }
  } else if (msg.encoding == "16UC1") {
    cv::Mat raw(h, w, CV_16UC1, const_cast<uint8_t*>(msg.data.data()), msg.step);
    for (int r = 0; r < h; ++r) {
      const uint16_t* src = raw.ptr<uint16_t>(r);
      float* dst = out.ptr<float>(r);
      for (int c = 0; c < w; ++c) {
        float d = static_cast<float>(src[c]) * 0.001f;
        if (d >= 0.08f && d <= 12.0f) dst[c] = d;
      }
    }
  }
  return out;
}

CameraIntrinsics ParseCameraInfo(const sensor_msgs::msg::CameraInfo& info) {
  CameraIntrinsics intr;
  if (info.width > 0 && info.height > 0) {
    intr.width = static_cast<int>(info.width);
    intr.height = static_cast<int>(info.height);
    intr.fx = info.k[0] > 1.0 ? info.k[0] : intr.fx;
    intr.fy = info.k[4] > 1.0 ? info.k[4] : intr.fy;
    intr.cx = info.k[2] > 0.0 ? info.k[2] : 0.5 * intr.width;
    intr.cy = info.k[5] > 0.0 ? info.k[5] : 0.5 * intr.height;
  }
  return intr;
}

bool MandateObserver::Update(const std::vector<TowerObservation>& obs, double stamp_s) {
  (void)stamp_s;
  const TowerVisualStatus target_status =
      (team_ == Team::RED) ? TowerVisualStatus::EES_RED : TowerVisualStatus::EES_BLUE;
  int complete_count = 0;
  int shared_complete = 0;
  for (const auto& o : obs) {
    if (o.status == target_status && o.confidence >= 0.65) {
      complete_count++;
      if (o.is_shared) shared_complete++;
    }
  }
  if (complete_count >= 2 && shared_complete >= 1) {
    consecutive_ok_++;
    if (consecutive_ok_ >= req_frames_) confirmed_ = true;
  } else {
    consecutive_ok_ = 0;
  }
  return confirmed_;
}

VisionPipeline::VisionPipeline(Team team) : team_(team) {}

Eigen::Vector3d VisionPipeline::BackProject(int u, int v, float d, const CameraIntrinsics& intr) {
  // camera_link: +X forward, +Y left, +Z up
  double yn = -(static_cast<double>(u) - intr.cx) / intr.fx;
  double zn = -(static_cast<double>(v) - intr.cy) / intr.fy;
  return Eigen::Vector3d(d, yn * d, zn * d);
}

bool VisionPipeline::EstimateMask3D(const cv::Mat& mask, const cv::Mat& depth_m,
                                    const CameraIntrinsics& intr, const Eigen::Isometry3d& T_world_cam,
                                    Eigen::Vector3d& out_cam, Eigen::Vector3d& out_world,
                                    Eigen::Vector3d& out_dims, double& out_inlier_ratio) {
  std::vector<Eigen::Vector3d> pts_cam;
  std::vector<double> depths;
  for (int r = 0; r < mask.rows; ++r) {
    const uint8_t* mp = mask.ptr<uint8_t>(r);
    const float* dp = depth_m.ptr<float>(r);
    for (int c = 0; c < mask.cols; ++c) {
      if (mp[c] > 0 && std::isfinite(dp[c]) && dp[c] > 0.1f && dp[c] < 10.0f) {
        pts_cam.push_back(BackProject(c, r, dp[c], intr));
        depths.push_back(dp[c]);
      }
    }
  }
  if (pts_cam.size() < 12) return false;

  std::vector<double> sorted_d = depths;
  std::nth_element(sorted_d.begin(), sorted_d.begin() + sorted_d.size() / 2, sorted_d.end());
  double med_d = sorted_d[sorted_d.size() / 2];

  // Depth inlier filtering (reject foreground/background boundary bleed)
  std::vector<Eigen::Vector3d> inliers_world;
  Eigen::Vector3d sum_cam = Eigen::Vector3d::Zero();
  for (const auto& pc : pts_cam) {
    if (std::abs(pc.x() - med_d) <= 0.24) {
      sum_cam += pc;
      inliers_world.push_back(T_world_cam * pc);
    }
  }
  if (inliers_world.size() < 10) return false;
  out_inlier_ratio = static_cast<double>(inliers_world.size()) / static_cast<double>(pts_cam.size());
  out_cam = sum_cam / static_cast<double>(inliers_world.size());

  Eigen::Vector3d w_min(1e9, 1e9, 1e9), w_max(-1e9, -1e9, -1e9), w_sum = Eigen::Vector3d::Zero();
  for (const auto& pw : inliers_world) {
    w_min = w_min.cwiseMin(pw);
    w_max = w_max.cwiseMax(pw);
    w_sum += pw;
  }
  out_world = w_sum / static_cast<double>(inliers_world.size());
  out_dims = w_max - w_min;
  return true;
}

SkyTopColor VisionPipeline::ClassifySkyPatch(const cv::Mat& bgr_patch) {
  if (bgr_patch.empty()) return SkyTopColor::UNKNOWN;
  cv::Mat hsv;
  cv::cvtColor(bgr_patch, hsv, cv::COLOR_BGR2HSV);
  cv::Mat r1, r2, red_mask, blue_mask;
  cv::inRange(hsv, cv::Scalar(0, 90, 50), cv::Scalar(12, 255, 255), r1);
  cv::inRange(hsv, cv::Scalar(168, 90, 50), cv::Scalar(180, 255, 255), r2);
  cv::bitwise_or(r1, r2, red_mask);
  cv::inRange(hsv, cv::Scalar(98, 90, 50), cv::Scalar(132, 255, 255), blue_mask);

  double total = static_cast<double>(bgr_patch.rows * bgr_patch.cols);
  double rf = cv::countNonZero(red_mask) / total;
  double bf = cv::countNonZero(blue_mask) / total;
  if (rf >= 0.45 && bf <= 0.15) return SkyTopColor::RED;
  if (bf >= 0.45 && rf <= 0.15) return SkyTopColor::BLUE;
  if (rf >= 0.18 && bf >= 0.18) return SkyTopColor::SPLIT;
  return SkyTopColor::UNKNOWN;
}

std::optional<Eigen::Vector2d> VisionPipeline::LocateGroundSky(
    const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
    const Eigen::Isometry3d& world_from_camera, const Eigen::Vector2d& nominal,
    Team team, double approach_yaw) {
  if (bgr.empty() || bgr.size() != depth_m.size() || bgr.type() != CV_8UC3 ||
      depth_m.type() != CV_32FC1 || intr.fx <= 0.0 || intr.fy <= 0.0) return std::nullopt;

  const bool explicit_yaw = std::isfinite(approach_yaw);
  const Eigen::Vector2d u_vec = explicit_yaw
                                    ? Eigen::Vector2d(std::cos(approach_yaw), std::sin(approach_yaw))
                                    : Eigen::Vector2d((team == Team::RED) ? 1.0 : -1.0, 0.0);
  const Eigen::Vector2d v_vec = explicit_yaw
                                    ? Eigen::Vector2d(-std::sin(approach_yaw), std::cos(approach_yaw))
                                    : Eigen::Vector2d(0.0, 1.0);
  const double u_min = explicit_yaw ? -0.18 : -0.70;
  const double u_max = explicit_yaw ? 0.14 : 0.70;
  const double v_max = explicit_yaw ? 0.27 : 0.26;
  std::vector<Eigen::Vector2d> samples;
  for (int row = 0; row < bgr.rows; row += 2) {
    for (int col = 0; col < bgr.cols; col += 2) {
      const auto pixel = bgr.at<cv::Vec3b>(row, col);
      const bool is_rb = (std::max(pixel[0], pixel[2]) >= pixel[1] + 38);
      // Reject robot gold-amber jaws (0.85, 0.65, 0.15 => G/R=0.76) while accepting pure yellow Sky (1,1,0)
      const bool is_yellow = (pixel[2] >= 120 && pixel[1] >= 120 && pixel[0] <= 75 &&
                              pixel[1] >= static_cast<int>(0.85 * pixel[2]));
      if (!is_rb && !is_yellow) continue;
      const float depth = depth_m.at<float>(row, col);
      if (!std::isfinite(depth) || depth < 0.22f || depth > 2.20f) continue;
      const Eigen::Vector3d world = world_from_camera * BackProject(col, row, depth, intr);
      const Eigen::Vector2d dxy = world.head<2>() - nominal;
      const double u = u_vec.dot(dxy);
      const double v = v_vec.dot(dxy);
      if (world.z() >= 0.02 && world.z() <= 0.215 &&
          u >= u_min && u <= u_max && std::abs(v) <= v_max) {
        samples.emplace_back(u, v);
      }
    }
  }
  if (samples.size() < 12) return std::nullopt;
  std::sort(samples.begin(), samples.end(),
            [](const auto& a, const auto& b) { return a.x() < b.x(); });
  const double front = samples[samples.size() / 10].x();
  std::vector<double> face_v;
  for (const auto& p : samples) {
    if (std::abs(p.x() - front) <= 0.045) face_v.push_back(p.y());
  }
  if (face_v.size() < 8) return std::nullopt;
  std::sort(face_v.begin(), face_v.end());
  // Split into contiguous clusters separated by > 0.08 m so neighbor Sky blocks never merge
  bool found = false;
  double best_score = 1e9;
  double best_cv = 0.0;
  size_t c_start = 0;
  for (size_t i = 1; i <= face_v.size(); ++i) {
    if (i == face_v.size() || (face_v[i] - face_v[i - 1]) > 0.08) {
      const size_t n = i - c_start;
      if (n >= 8) {
        const size_t trim = n / 10;
        const double c_low = face_v[c_start + trim];
        const double c_high = face_v[i - 1 - trim];
        const double w = c_high - c_low;
        if (w >= 0.07 && w <= 0.28) {
          const double cv = 0.5 * (c_low + c_high);
          const double score = std::abs(cv);
          if (score < best_score) {
            best_score = score;
            best_cv = cv;
            found = true;
          }
        }
      }
      c_start = i;
    }
  }
  if (!found) return std::nullopt;
  return nominal + (front + 0.10) * u_vec + best_cv * v_vec;
}

int VisionPipeline::SampleBaseYellowBox(
    const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
    const Eigen::Isometry3d& base_from_camera,
    double x_min, double x_max, double y_abs_max, double z_min, double z_max,
    double* out_median_z) {
  if (bgr.empty() || bgr.size() != depth_m.size() || bgr.type() != CV_8UC3 ||
      depth_m.type() != CV_32FC1 || intr.fx <= 0.0 || intr.fy <= 0.0) {
    return 0;
  }
  std::vector<double> zs;
  for (int row = 0; row < bgr.rows; row += 2) {
    for (int col = 0; col < bgr.cols; col += 2) {
      const auto pixel = bgr.at<cv::Vec3b>(row, col);
      // Same jaw-rejected pure yellow Sky threshold as LocateGroundSky
      const bool is_yellow = (pixel[2] >= 120 && pixel[1] >= 120 && pixel[0] <= 75 &&
                              pixel[1] >= static_cast<int>(0.85 * pixel[2]));
      if (!is_yellow) continue;
      const float depth = depth_m.at<float>(row, col);
      if (!std::isfinite(depth) || depth < 0.18f || depth > 1.80f) continue;
      const Eigen::Vector3d pb = base_from_camera * BackProject(col, row, depth, intr);
      if (pb.x() >= x_min && pb.x() <= x_max && std::abs(pb.y()) < y_abs_max &&
          pb.z() >= z_min && pb.z() <= z_max) {
        zs.push_back(pb.z());
      }
    }
  }
  if (zs.empty()) return 0;
  if (out_median_z != nullptr) {
    std::sort(zs.begin(), zs.end());
    *out_median_z = zs[zs.size() / 2];
  }
  return static_cast<int>(zs.size());
}

std::vector<VisionDetection> VisionPipeline::ProcessFrame(
    const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
    const Eigen::Isometry3d& T_world_cam, double stamp_s) {
  std::vector<VisionDetection> out;
  if (bgr.empty() || depth_m.empty()) return out;

  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  // Color masks
  cv::Mat r1, r2, mask_red, mask_blue, mask_yellow, mask_green;
  cv::inRange(hsv, cv::Scalar(0, 95, 50), cv::Scalar(12, 255, 255), r1);
  cv::inRange(hsv, cv::Scalar(168, 95, 50), cv::Scalar(180, 255, 255), r2);
  cv::bitwise_or(r1, r2, mask_red);
  cv::inRange(hsv, cv::Scalar(98, 95, 50), cv::Scalar(132, 255, 255), mask_blue);
  cv::inRange(hsv, cv::Scalar(16, 75, 60), cv::Scalar(38, 255, 255), mask_yellow);
  cv::inRange(hsv, cv::Scalar(40, 70, 35), cv::Scalar(85, 255, 220), mask_green);

  // Reject yellow floor/ramp/curb surfaces in world Z (use >=6.0cm clearance on elevated decks so 0.64m tan-floor/curb bleed never merges with Sky)
  RejectDeckAndCurbPixels(mask_yellow, depth_m, intr, T_world_cam, 0.060, true, [](int, int) {});

  for (cv::Mat* m : {&mask_red, &mask_blue, &mask_yellow, &mask_green}) {
    cv::morphologyEx(*m, *m, cv::MORPH_OPEN, k3);
    cv::morphologyEx(*m, *m, cv::MORPH_CLOSE, k3);
  }

  // 1. Yellow blob -> Mustika candidate (210mm yellow-blue sphere)
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_yellow, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& cnt : contours) {
      if (cv::contourArea(cnt) < 35.0) continue;
      cv::Rect rect = cv::boundingRect(cnt);
      cv::Mat sub_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
      cv::drawContours(sub_mask, std::vector<std::vector<cv::Point>>{cnt}, 0, 255, -1);
      Eigen::Vector3d pc, pw, dims;
      double ratio = 0.0;
      if (EstimateMask3D(sub_mask, depth_m, intr, T_world_cam, pc, pw, dims, ratio)) {
        double max_d = dims.maxCoeff();
        if (max_d >= 0.08 && max_d <= 0.40) {
          VisionDetection d;
          d.track_id = next_track_id_++;
          // Support instructor competition_ws 0.20m yellow Sky cubes on South Ground, Transfer, or Tower tops
          const bool ground_sky_zone = (pw.y() < -3.0 && std::abs(pw.x()) < 1.2 && pw.z() < 0.28);
          const bool transfer_sky_zone = (std::abs(pw.x()) > 2.95 && pw.y() > -1.85 && pw.y() < -0.75 &&
                                          pw.z() > 0.58 && pw.z() < 0.88);
          const bool tower_sky_zone = (std::abs(pw.x()) < 3.05 && pw.y() < 3.05 && pw.z() > 1.22);
          if (ground_sky_zone || transfer_sky_zone || tower_sky_zone) {
            d.cls = VisualClass::SKY_BLOCK;
            d.sky_top = SkyTopColor::SPLIT;
          } else if (max_d <= 0.30) {
            d.cls = VisualClass::MUSTIKA;
          } else {
            continue;
          }
          d.bbox_2d = rect;
          d.pos_cam = pc;
          d.pos_world = pw;
          d.dims_est = dims;
          d.confidence = std::min(1.0, 0.5 + 0.5 * ratio);
          d.stamp_s = stamp_s;
          out.push_back(d);
        }
      }
    }
  }

  // 2. Merged Red+Blue mask for Sky Blocks (adjacent red & blue halves), plus pure Red/Blue Earth Blocks
  cv::Mat mask_rb;
  cv::bitwise_or(mask_red, mask_blue, mask_rb);
  // Reject flat painted floor/ramp/curb surfaces in world Z before morphology so Transfer floor doesn't merge with blocks
  RejectDeckAndCurbPixels(mask_rb, depth_m, intr, T_world_cam, 0.045, false,
                          [&](int v, int u) {
                            mask_red.at<uint8_t>(v, u) = 0;
                            mask_blue.at<uint8_t>(v, u) = 0;
                          });
  cv::Mat k5 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
  cv::dilate(mask_rb, mask_rb, k5);
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_rb, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& cnt : contours) {
      if (cv::contourArea(cnt) < 60.0) continue;
      cv::Rect rect = cv::boundingRect(cnt);
      cv::Mat sub_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
      cv::drawContours(sub_mask, std::vector<std::vector<cv::Point>>{cnt}, 0, 255, -1);
      // Intersect with actual red|blue pixels before 3D estimation
      cv::Mat orig_rb;
      cv::bitwise_or(mask_red, mask_blue, orig_rb);
      cv::bitwise_and(sub_mask, orig_rb, sub_mask);

      Eigen::Vector3d pc, pw, dims;
      double ratio = 0.0;
      if (!EstimateMask3D(sub_mask, depth_m, intr, T_world_cam, pc, pw, dims, ratio)) continue;

      // Filter flat floor decals (Ground/Start/Transfer decals have thickness ~0 and sit at z~0 or z~0.60)
      double min_dim = std::min({dims.x(), dims.y(), dims.z()});
      double max_dim = dims.maxCoeff();
      if (dims.z() < 0.04 && max_dim > 0.45) continue;  // flat painted floor area
      if (max_dim > 0.75) continue;  // robot body or big wall

      rect &= cv::Rect(0, 0, bgr.cols, bgr.rows);
      if (rect.width <= 0 || rect.height <= 0) continue;

      int r_cnt = cv::countNonZero(mask_red(rect));
      int b_cnt = cv::countNonZero(mask_blue(rect));
      double tot = std::max(1, r_cnt + b_cnt);
      double r_frac = r_cnt / tot;
      double b_frac = b_cnt / tot;

      VisionDetection det;
      det.track_id = next_track_id_++;
      det.bbox_2d = rect;
      det.pos_cam = pc;
      det.pos_world = pw;
      det.dims_est = dims;
      det.stamp_s = stamp_s;
      det.confidence = std::min(1.0, 0.55 + 0.45 * ratio);

      // Distinguish Sky Block (0.20m, often two-color or smaller extent) vs Earth Block (0.35m)
      bool dual_color = (r_frac > 0.16 && b_frac > 0.16);
      if (dual_color || (max_dim < 0.27 && min_dim < 0.25)) {
        det.cls = VisualClass::SKY_BLOCK;
        // Upper portion of bbox approximates top face
        cv::Rect top_roi = rect;
        top_roi.height = std::max(1, rect.height / 3);
        top_roi &= cv::Rect(0, 0, bgr.cols, bgr.rows);
        det.sky_top = (top_roi.width > 0 && top_roi.height > 0)
                          ? ClassifySkyPatch(bgr(top_roi))
                          : SkyTopColor::UNKNOWN;
        if (det.sky_top == SkyTopColor::UNKNOWN) {
          det.sky_top = dual_color ? SkyTopColor::SPLIT : (r_frac > b_frac ? SkyTopColor::RED : SkyTopColor::BLUE);
        }
      } else if (r_frac >= b_frac) {
        det.cls = VisualClass::EARTH_RED;
      } else {
        det.cls = VisualClass::EARTH_BLUE;
      }
      out.push_back(det);
    }
  }

  // 3. Green Building Spots
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_green, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& cnt : contours) {
      if (cv::contourArea(cnt) < 40.0) continue;
      cv::Rect rect = cv::boundingRect(cnt);
      cv::Mat sub_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
      cv::drawContours(sub_mask, std::vector<std::vector<cv::Point>>{cnt}, 0, 255, -1);
      Eigen::Vector3d pc, pw, dims;
      double ratio = 0.0;
      if (EstimateMask3D(sub_mask, depth_m, intr, T_world_cam, pc, pw, dims, ratio)) {
        VisionDetection d;
        d.track_id = next_track_id_++;
        d.cls = VisualClass::BUILDING_SPOT;
        d.bbox_2d = rect;
        d.pos_cam = pc;
        d.pos_world = pw;
        d.dims_est = dims;
        d.confidence = std::min(1.0, 0.5 + 0.5 * ratio);
        d.stamp_s = stamp_s;
        out.push_back(d);
      }
    }
  }

  return out;
}

std::vector<TowerObservation> VisionPipeline::EstimateTowers(
    const std::vector<VisionDetection>& dets, const FieldSpec& field,
    const Eigen::Vector3d& cam_pos_world, double stamp_s) const {
  std::vector<TowerObservation> obs;
  for (const auto& sp : field.spots) {
    // Only report spots within visible camera range (< 6.5m)
    if ((sp.center.head<2>() - cam_pos_world.head<2>()).norm() > 6.5) continue;
    bool has_e1 = false, has_e2 = false, has_sky = false;
    SkyTopColor sky_c = SkyTopColor::UNKNOWN;
    double best_conf = 0.0;

    for (const auto& d : dets) {
      if ((d.pos_world.head<2>() - sp.center.head<2>()).norm() > 0.32) continue;
      double z_rel = d.pos_world.z() - sp.center.z();
      if (d.cls == VisualClass::EARTH_RED || d.cls == VisualClass::EARTH_BLUE) {
        if (z_rel >= 0.05 && z_rel <= 0.34) {
          has_e1 = true;
          best_conf = std::max(best_conf, d.confidence);
        } else if (z_rel > 0.34 && z_rel <= 0.72) {
          has_e2 = true;
          best_conf = std::max(best_conf, d.confidence);
        }
      } else if (d.cls == VisualClass::SKY_BLOCK) {
        if (z_rel >= 0.65 && z_rel <= 0.98) {
          has_sky = true;
          sky_c = d.sky_top;
          best_conf = std::max(best_conf, d.confidence);
        }
      }
    }

    TowerObservation to;
    to.spot_id = sp.id;
    to.is_shared = (sp.owner == "shared");
    to.stamp_s = stamp_s;
    to.confidence = best_conf;
    if (has_e1 && has_e2 && has_sky) {
      if (sky_c == SkyTopColor::RED) to.status = TowerVisualStatus::EES_RED;
      else if (sky_c == SkyTopColor::BLUE) to.status = TowerVisualStatus::EES_BLUE;
      else to.status = TowerVisualStatus::UNCERTAIN;
    } else if (has_e1 && has_e2) {
      to.status = TowerVisualStatus::EE;
    } else if (has_e1) {
      to.status = TowerVisualStatus::E;
    } else {
      to.status = TowerVisualStatus::EMPTY;
    }
    obs.push_back(to);
  }
  return obs;
}

ServoError VisionPipeline::ComputeServoError(const cv::Mat& bgr, const cv::Mat& depth_m,
                                             const CameraIntrinsics& intr, VisualClass target_cls) const {
  ServoError err;
  auto dets = const_cast<VisionPipeline*>(this)->ProcessFrame(
      bgr, depth_m, intr, Eigen::Isometry3d::Identity(), 0.0);
  double best_dist = 1e9;
  for (const auto& d : dets) {
    if (d.cls != target_cls) continue;
    double dist = d.pos_cam.x();
    if (dist < 0.12 || dist > 1.20) continue;
    if (dist < best_dist) {
      best_dist = dist;
      err.valid = true;
      err.dx_forward = d.pos_cam.x();
      err.dy_lateral = d.pos_cam.y();
      err.dz_vertical = d.pos_cam.z();
      err.dyaw = std::atan2(d.pos_cam.y(), d.pos_cam.x());
    }
  }
  return err;
}

cv::Mat VisionPipeline::DrawOverlay(const cv::Mat& bgr, const std::vector<VisionDetection>& dets) {
  cv::Mat vis = bgr.clone();
  for (const auto& d : dets) {
    cv::Scalar col(0, 255, 0);
    std::string lbl = "OBJ";
    if (d.cls == VisualClass::EARTH_RED) { col = cv::Scalar(40, 40, 230); lbl = "EARTH_R"; }
    else if (d.cls == VisualClass::EARTH_BLUE) { col = cv::Scalar(230, 100, 30); lbl = "EARTH_B"; }
    else if (d.cls == VisualClass::SKY_BLOCK) { col = cv::Scalar(255, 220, 40); lbl = "SKY"; }
    else if (d.cls == VisualClass::MUSTIKA) { col = cv::Scalar(0, 220, 255); lbl = "MUSTIKA"; }
    else if (d.cls == VisualClass::BUILDING_SPOT) { col = cv::Scalar(60, 200, 60); lbl = "SPOT"; }

    cv::rectangle(vis, d.bbox_2d, col, 2);
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s (%.2f,%.2f,%.2f)", lbl.c_str(),
                  d.pos_world.x(), d.pos_world.y(), d.pos_world.z());
    cv::putText(vis, buf, cv::Point(d.bbox_2d.x, std::max(12, d.bbox_2d.y - 4)),
                cv::FONT_HERSHEY_SIMPLEX, 0.35, col, 1);
  }
  return vis;
}

}  // namespace robocon
