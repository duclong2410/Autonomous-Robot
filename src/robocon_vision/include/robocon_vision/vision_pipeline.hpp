#pragma once

#include "robocon_core/field_spec.hpp"
#include "robocon_core/types.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace robocon {

enum class VisualClass {
  UNKNOWN = 0,
  EARTH_RED = 1,
  EARTH_BLUE = 2,
  SKY_BLOCK = 3,
  MUSTIKA = 4,
  BUILDING_SPOT = 5
};

enum class TowerVisualStatus {
  EMPTY = 0,
  E = 1,
  EE = 2,
  EES_RED = 3,
  EES_BLUE = 4,
  UNCERTAIN = 5
};

struct VisionDetection {
  int track_id{0};
  VisualClass cls{VisualClass::UNKNOWN};
  cv::Rect bbox_2d;
  Eigen::Vector3d pos_cam{Eigen::Vector3d::Zero()};
  Eigen::Vector3d pos_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d dims_est{Eigen::Vector3d::Zero()};
  SkyTopColor sky_top{SkyTopColor::UNKNOWN};
  double split_yaw_rad{0.0};
  double confidence{0.0};
  double stamp_s{0.0};
};

struct TowerObservation {
  std::string spot_id;
  bool is_shared{false};
  TowerVisualStatus status{TowerVisualStatus::EMPTY};
  double confidence{0.0};
  double stamp_s{0.0};
};

struct ServoError {
  bool valid{false};
  double dx_forward{0.0};
  double dy_lateral{0.0};
  double dz_vertical{0.0};
  double dyaw{0.0};
};

struct CameraIntrinsics {
  int width{320};
  int height{240};
  double fx{277.128};
  double fy{277.128};
  double cx{160.0};
  double cy{120.0};
};

// Direct ROS2 Image -> OpenCV Mat decoder (no cv_bridge required)
cv::Mat DecodeRgbImage(const sensor_msgs::msg::Image& msg);
cv::Mat DecodeDepthImage(const sensor_msgs::msg::Image& msg);
CameraIntrinsics ParseCameraInfo(const sensor_msgs::msg::CameraInfo& info);

class MandateObserver {
 public:
  explicit MandateObserver(Team team, int required_consecutive_frames = 3)
      : team_(team), req_frames_(required_consecutive_frames) {}

  // Strictly checks simultaneous observation of >=2 complete team towers including >=1 shared
  // in the SAME frame for >= req_frames_ consecutive frames. Never infers from timer or counts.
  bool Update(const std::vector<TowerObservation>& obs, double stamp_s);
  bool IsMandateConfirmed() const { return confirmed_; }
  int ConsecutiveCount() const { return consecutive_ok_; }
  void Reset() {
    confirmed_ = false;
    consecutive_ok_ = 0;
  }

 private:
  Team team_;
  int req_frames_{3};
  int consecutive_ok_{0};
  bool confirmed_{false};
};

class VisionPipeline {
 public:
  explicit VisionPipeline(Team team = Team::RED);

  // Main RGB-D detection & 3D localization in world/map frame
  std::vector<VisionDetection> ProcessFrame(
      const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
      const Eigen::Isometry3d& T_world_cam, double stamp_s);

  // Classify Sky Block top face from image patch + 3D points
  static SkyTopColor ClassifySkyPatch(const cv::Mat& bgr_patch);

  // Localize a ground Sky Block without merging it with other blocks in the image.
  static std::optional<Eigen::Vector2d> LocateGroundSky(
      const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
      const Eigen::Isometry3d& world_from_camera, const Eigen::Vector2d& nominal,
      Team team, double approach_yaw = std::numeric_limits<double>::quiet_NaN());

  // Sample jaw-rejected yellow pixels projected into base frame inside an axis-aligned box; returns count and median Z
  static int SampleBaseYellowBox(
      const cv::Mat& bgr, const cv::Mat& depth_m, const CameraIntrinsics& intr,
      const Eigen::Isometry3d& base_from_camera,
      double x_min, double x_max, double y_abs_max, double z_min, double z_max,
      double* out_median_z = nullptr);

  // Estimate Tower status on known Building Spots from observed detections
  std::vector<TowerObservation> EstimateTowers(
      const std::vector<VisionDetection>& dets, const FieldSpec& field,
      const Eigen::Vector3d& cam_pos_world, double stamp_s) const;

  // ROI visual servoing (< 0.4 m) alignment error relative to camera frame
  ServoError ComputeServoError(const cv::Mat& bgr, const cv::Mat& depth_m,
                               const CameraIntrinsics& intr, VisualClass target_cls) const;

  // Render debug overlay image with 2D bounding boxes, class labels, and 3D coordinates
  static cv::Mat DrawOverlay(const cv::Mat& bgr, const std::vector<VisionDetection>& dets);

 private:
  Team team_;
  int next_track_id_{1};

  // Helper to back-project pixel (u,v) + depth d into ROS camera_link (+X forward, +Y left, +Z up)
  static Eigen::Vector3d BackProject(int u, int v, float d, const CameraIntrinsics& intr);

  // RANSAC median/inlier 3D centroid inside a binary mask
  static bool EstimateMask3D(const cv::Mat& mask, const cv::Mat& depth_m,
                             const CameraIntrinsics& intr, const Eigen::Isometry3d& T_world_cam,
                             Eigen::Vector3d& out_cam, Eigen::Vector3d& out_world,
                             Eigen::Vector3d& out_dims, double& out_inlier_ratio);
};

}  // namespace robocon
