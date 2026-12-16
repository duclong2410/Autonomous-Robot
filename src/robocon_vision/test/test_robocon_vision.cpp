#include <gtest/gtest.h>
#include "robocon_vision/vision_pipeline.hpp"

#include <opencv2/imgproc.hpp>
#include <cmath>

using namespace robocon;

namespace {
void RenderSyntheticScene(cv::Mat& bgr, cv::Mat& depth, const CameraIntrinsics& intr,
                          const Eigen::Vector3d& obj_cam, const cv::Scalar& color_bgr,
                          int box_px = 46, const cv::Scalar* second_half_bgr = nullptr) {
  bgr = cv::Mat(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  depth = cv::Mat(intr.height, intr.width, CV_32FC1, 4.0f);

  int u_c = static_cast<int>(std::round(intr.cx - intr.fx * obj_cam.y() / obj_cam.x()));
  int v_c = static_cast<int>(std::round(intr.cy - intr.fy * obj_cam.z() / obj_cam.x()));
  cv::Rect roi(u_c - box_px / 2, v_c - box_px / 2, box_px, box_px);
  roi &= cv::Rect(0, 0, intr.width, intr.height);

  if (second_half_bgr == nullptr) {
    cv::rectangle(bgr, roi, color_bgr, -1);
  } else {
    cv::Rect left(roi.x, roi.y, roi.width / 2, roi.height);
    cv::Rect right(roi.x + roi.width / 2, roi.y, roi.width - roi.width / 2, roi.height);
    cv::rectangle(bgr, left, color_bgr, -1);
    cv::rectangle(bgr, right, *second_half_bgr, -1);
  }
  cv::rectangle(depth, roi, cv::Scalar(static_cast<float>(obj_cam.x())), -1);
}
}  // namespace

TEST(VisionTest, LocalizesSkyFaceWithinTheGroundPickupRegion) {
  CameraIntrinsics intr;
  cv::Mat bgr, depth;
  RenderSyntheticScene(bgr, depth, intr, Eigen::Vector3d(1.0, -0.08, -0.20),
                       cv::Scalar(10, 30, 220), 53);
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();
  world_from_camera.translation() = Eigen::Vector3d(-1.5, -4.25, 0.30);
  const Eigen::Vector2d nominal(-0.40, -4.25);
  auto position = VisionPipeline::LocateGroundSky(
      bgr, depth, intr, world_from_camera, nominal, Team::RED);
  ASSERT_TRUE(position.has_value());
  EXPECT_NEAR(position->x(), -0.40, 0.01);
  EXPECT_NEAR(position->y(), -4.33, 0.01);
  EXPECT_FALSE(VisionPipeline::LocateGroundSky(
      bgr, depth, intr, world_from_camera, Eigen::Vector2d(-0.40, -3.85), Team::RED));
}

TEST(VisionTest, DirectImageDecodingWithoutCvBridge) {
  sensor_msgs::msg::Image rgb;
  rgb.width = 4; rgb.height = 4; rgb.encoding = "rgb8"; rgb.step = 12;
  rgb.data.assign(48, 0);
  rgb.data[0] = 200; rgb.data[1] = 30; rgb.data[2] = 10;
  cv::Mat bgr = DecodeRgbImage(rgb);
  ASSERT_EQ(bgr.rows, 4);
  EXPECT_EQ(bgr.at<cv::Vec3b>(0, 0)[2], 200);
  EXPECT_EQ(bgr.at<cv::Vec3b>(0, 0)[0], 10);

  sensor_msgs::msg::Image dep;
  dep.width = 2; dep.height = 2; dep.encoding = "16UC1"; dep.step = 4;
  dep.data = {0xe8, 0x03, 0x00, 0x00, 0xd0, 0x07, 0xff, 0xff};  // 1000mm, 0mm, 2000mm, 65535mm
  cv::Mat dmat = DecodeDepthImage(dep);
  EXPECT_NEAR(dmat.at<float>(0, 0), 1.0f, 1e-4);
  EXPECT_TRUE(std::isnan(dmat.at<float>(0, 1)));
  EXPECT_NEAR(dmat.at<float>(1, 0), 2.0f, 1e-4);
  EXPECT_TRUE(std::isnan(dmat.at<float>(1, 1)));
}

TEST(VisionTest, DetectsEarthSkyMustikaAnd3DPoseWithinTolerance) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr, depth;

  // 1. Earth Red at (0.85, 0.12, -0.05) -> 350mm cube
  Eigen::Vector3d gt_earth(0.85, 0.12, -0.05);
  RenderSyntheticScene(bgr, depth, intr, gt_earth, cv::Scalar(42, 42, 205), 95);
  auto dets = vp.ProcessFrame(bgr, depth, intr, Eigen::Isometry3d::Identity(), 1.0);
  ASSERT_FALSE(dets.empty());
  EXPECT_EQ(dets[0].cls, VisualClass::EARTH_RED);
  EXPECT_LE((dets[0].pos_cam - gt_earth).norm(), 0.020);

  // 2. Two-tone Sky Block at (0.75, -0.08, 0.0)
  cv::Scalar blue_bgr(224, 118, 42);
  Eigen::Vector3d gt_sky(0.75, -0.08, 0.0);
  RenderSyntheticScene(bgr, depth, intr, gt_sky, cv::Scalar(48, 52, 220), 65, &blue_bgr);
  dets = vp.ProcessFrame(bgr, depth, intr, Eigen::Isometry3d::Identity(), 2.0);
  ASSERT_FALSE(dets.empty());
  EXPECT_EQ(dets[0].cls, VisualClass::SKY_BLOCK);
  EXPECT_LE((dets[0].pos_cam - gt_sky).norm(), 0.020);

  // 3. Mustika yellow-blue sphere
  Eigen::Vector3d gt_mk(0.80, 0.05, 0.05);
  RenderSyntheticScene(bgr, depth, intr, gt_mk, cv::Scalar(24, 198, 242), 55);
  dets = vp.ProcessFrame(bgr, depth, intr, Eigen::Isometry3d::Identity(), 3.0);
  ASSERT_FALSE(dets.empty());
  EXPECT_EQ(dets[0].cls, VisualClass::MUSTIKA);
  EXPECT_LE((dets[0].pos_cam - gt_mk).norm(), 0.020);
}

TEST(VisionTest, MandateObserverRequiresSimultaneous3ConsecutiveFrames) {
  MandateObserver obs(Team::RED, 3);
  TowerObservation t_excl{"L1_RED_S", false, TowerVisualStatus::EES_RED, 0.9, 1.0};
  TowerObservation t_shr{"L1_SHR_S", true, TowerVisualStatus::EES_RED, 0.9, 1.0};
  TowerObservation t_excl2{"L1_RED_N", false, TowerVisualStatus::EES_RED, 0.9, 1.0};

  // Negative: 2 exclusive towers (no shared) -> never confirms
  for (int i = 0; i < 10; ++i) EXPECT_FALSE(obs.Update({t_excl, t_excl2}, i * 0.1));

  // Negative: alternating single sightings separated in time -> never confirms
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(obs.Update({(i % 2 == 0) ? t_excl : t_shr}, i * 0.1));
  }

  // Positive: simultaneous observation for 3 consecutive frames
  EXPECT_FALSE(obs.Update({t_excl, t_shr}, 2.0));
  EXPECT_FALSE(obs.Update({t_excl, t_shr}, 2.1));
  EXPECT_TRUE(obs.Update({t_excl, t_shr}, 2.2));
}

TEST(VisionTest, DetectsYellowSkyBlockInGroundAndTransferZones) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr, depth;

  // Instructor competition_ws yellow cube (0.95, 0.8, 0.05 -> BGR ~ 13, 204, 242) in South Ground Sky zone
  Eigen::Isometry3d world_from_cam = Eigen::Isometry3d::Identity();
  world_from_cam.translation() = Eigen::Vector3d(-1.4, -4.25, 0.30);
  RenderSyntheticScene(bgr, depth, intr, Eigen::Vector3d(1.0, 0.0, -0.20),
                       cv::Scalar(13, 204, 242), 53);
  auto dets = vp.ProcessFrame(bgr, depth, intr, world_from_cam, 1.0);
  ASSERT_FALSE(dets.empty());
  EXPECT_EQ(dets[0].cls, VisualClass::SKY_BLOCK);

  auto gnd = VisionPipeline::LocateGroundSky(
      bgr, depth, intr, world_from_cam, Eigen::Vector2d(-0.40, -4.25), Team::RED);
  ASSERT_TRUE(gnd.has_value());
  EXPECT_NEAR(gnd->y(), -4.25, 0.02);

  // Blue symmetry + 0.35m SLAM X drift (projected front at +0.05 instead of +0.50 -> x=+0.45)
  Eigen::Isometry3d blue_cam = Eigen::Isometry3d::Identity();
  blue_cam.translation() = Eigen::Vector3d(1.05, -4.25, 0.30);
  blue_cam.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto gnd_blue = VisionPipeline::LocateGroundSky(
      bgr, depth, intr, blue_cam, Eigen::Vector2d(0.40, -4.25), Team::BLUE);
  ASSERT_TRUE(gnd_blue.has_value());
  EXPECT_NEAR(gnd_blue->y(), -4.25, 0.02);
}

TEST(VisionTest, RejectsPaintedTransferFloorAndRampSurface) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 4.0f);

  // Camera at (-2.1, -1.25, 1.10) facing -X (yaw = pi) toward Red Transfer (-3.5, -1.25)
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation() = Eigen::Vector3d(-2.10, -1.25, 1.10);
  T_wc.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // Paint red Transfer floor pixels lying on horizontal z=0.60 plane (pw.z = 0.60 everywhere)
  int u_floor = static_cast<int>(std::round(intr.cx));
  int v_floor = static_cast<int>(std::round(intr.cy - intr.fy * (-0.50 / 1.40)));
  cv::Rect floor_roi(u_floor - 30, v_floor - 10, 60, 20);
  floor_roi &= cv::Rect(0, 0, intr.width, intr.height);
  cv::rectangle(bgr, floor_roi, cv::Scalar(35, 35, 210), -1);
  for (int v = floor_roi.y; v < floor_roi.y + floor_roi.height; ++v) {
    float plane_d = static_cast<float>(0.50 * intr.fy / std::max(1.0, static_cast<double>(v) - intr.cy));
    for (int u = floor_roi.x; u < floor_roi.x + floor_roi.width; ++u) {
      depth.at<float>(v, u) = plane_d;
    }
  }

  auto floor_only = vp.ProcessFrame(bgr, depth, intr, T_wc, 1.0);
  EXPECT_TRUE(floor_only.empty());

  // Add a real 0.35m red Earth block sitting on Transfer (z = 0.775, pc.x = 1.40, pc.y = 0.10, pc.z = -0.325)
  int u_blk = static_cast<int>(std::round(intr.cx - intr.fx * (0.10 / 1.40)));
  int v_blk = static_cast<int>(std::round(intr.cy - intr.fy * (-0.325 / 1.40)));
  cv::Rect blk_roi(u_blk - 34, v_blk - 34, 68, 68);
  blk_roi &= cv::Rect(0, 0, intr.width, intr.height);
  cv::rectangle(bgr, blk_roi, cv::Scalar(35, 35, 210), -1);
  cv::rectangle(depth, blk_roi, cv::Scalar(1.40f), -1);

  auto dets = vp.ProcessFrame(bgr, depth, intr, T_wc, 2.0);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_EQ(dets[0].cls, VisualClass::EARTH_RED);
  EXPECT_GT(dets[0].pos_world.z(), 0.70);
}

TEST(VisionTest, HandlesSkyBlockAtBottomImageEdgeWithoutCrashing) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 1.4f);

  // Camera slightly above ground looking horizontally so contour hugs bottom rows
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // 2-pixel-tall dual-color red+blue patch at the bottom border (rect.height == 2 < 4)
  cv::Rect bottom_red(120, intr.height - 2, 24, 2);
  cv::Rect bottom_blue(144, intr.height - 2, 24, 2);
  cv::rectangle(bgr, bottom_red, cv::Scalar(35, 35, 210), -1);
  cv::rectangle(bgr, bottom_blue, cv::Scalar(210, 45, 35), -1);

  EXPECT_NO_THROW({
    auto dets = vp.ProcessFrame(bgr, depth, intr, T_wc, 1.0);
    (void)dets;
  });
}

TEST(VisionTest, DetectsYellowSkyBlockOnYellowishTransferFloor) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 4.0f);

  // BR camera at (-2.15, -1.32, 0.95) facing west (yaw = pi) toward Transfer (-3.50, -1.30)
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation() = Eigen::Vector3d(-2.15, -1.32, 0.95);
  T_wc.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // Paint yellowish/tan Transfer floor lying on horizontal z=0.60 plane (BGR=(50, 180, 200))
  int u_floor = static_cast<int>(std::round(intr.cx));
  int v_floor = static_cast<int>(std::round(intr.cy - intr.fy * (-0.35 / 1.35)));
  cv::Rect floor_roi(u_floor - 50, v_floor - 20, 100, 40);
  floor_roi &= cv::Rect(0, 0, intr.width, intr.height);
  cv::rectangle(bgr, floor_roi, cv::Scalar(50, 180, 200), -1);
  for (int v = floor_roi.y; v < floor_roi.y + floor_roi.height; ++v) {
    float plane_d = static_cast<float>(0.35 * intr.fy / std::max(1.0, static_cast<double>(v) - intr.cy));
    for (int u = floor_roi.x; u < floor_roi.x + floor_roi.width; ++u) {
      depth.at<float>(v, u) = plane_d;
    }
  }

  // Paint 0.20m yellow Sky cube centered at (-3.50, -1.30, 0.70) => pc=(1.35, -0.02, -0.25)
  // Bottom of cube overlaps the floor ROI so morphology would merge them without Z-rejection
  int u_sky = static_cast<int>(std::round(intr.cx - intr.fx * (-0.02 / 1.35)));
  int v_sky = static_cast<int>(std::round(intr.cy - intr.fy * (-0.25 / 1.35)));
  cv::Rect sky_roi(u_sky - 18, v_sky - 18, 36, 36);
  sky_roi &= cv::Rect(0, 0, intr.width, intr.height);
  cv::rectangle(bgr, sky_roi, cv::Scalar(20, 205, 220), -1);
  cv::rectangle(depth, sky_roi, cv::Scalar(1.35f), -1);

  auto dets = vp.ProcessFrame(bgr, depth, intr, T_wc, 1.0);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_EQ(dets[0].cls, VisualClass::SKY_BLOCK);
  EXPECT_NEAR(dets[0].pos_world.x(), -3.50, 0.08);
  EXPECT_NEAR(dets[0].pos_world.y(), -1.30, 0.08);
  EXPECT_GT(dets[0].pos_world.z(), 0.635);
}

TEST(VisionTest, RejectsNeighborSkyRowAndDetectsTargetUnderSlamDrift) {
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 4.0f);

  // Blue TR camera with +0.15m SLAM Y drift (+1.20, -4.10, 0.25) facing West toward Sky cube at (0.20, -4.25, 0.10)
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation() = Eigen::Vector3d(1.20, -4.10, 0.25);
  T_wc.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // Target front face at x=0.30 (pc.x=0.90), drifted world y=-4.25 -> nominal -4.10 - 0.15 => pc.y=+0.15, w=0.20
  auto paint_sky = [&](double pc_y, double pc_x) {
    int u0 = static_cast<int>(std::round(intr.cx - intr.fx * ((pc_y + 0.09) / pc_x)));
    int u1 = static_cast<int>(std::round(intr.cx - intr.fx * ((pc_y - 0.09) / pc_x)));
    int v0 = static_cast<int>(std::round(intr.cy - intr.fy * (-0.07 / pc_x)));
    int v1 = static_cast<int>(std::round(intr.cy - intr.fy * (-0.23 / pc_x)));
    cv::Rect roi(std::min(u0, u1), std::min(v0, v1), std::abs(u1 - u0) + 1, std::abs(v1 - v0) + 1);
    roi &= cv::Rect(0, 0, intr.width, intr.height);
    cv::rectangle(bgr, roi, cv::Scalar(20, 205, 220), -1);
    cv::rectangle(depth, roi, cv::Scalar(static_cast<float>(pc_x)), -1);
  };
  paint_sky(+0.15, 0.90);   // Target cube (nominal y=-4.10 in drifted frame => -4.25)
  paint_sky(-0.25, 0.90);   // Neighbor Sky row 0.40m north (drifted pc.y=-0.25 => world y=-3.85)

  auto ref = VisionPipeline::LocateGroundSky(
      bgr, depth, intr, T_wc, Eigen::Vector2d(0.20, -4.10), Team::BLUE);
  ASSERT_TRUE(ref.has_value());
  EXPECT_NEAR(ref->x(), 0.20, 0.04);
  EXPECT_NEAR(ref->y(), -4.25, 0.04);
}

TEST(VisionTest, RejectsElevatedTransferCurbBleedUpTo655mmAdjacentToSky) {
  VisionPipeline vp(Team::RED);
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(180, 190, 200));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 4.0f);

  // Red BR camera at (-1.95, -1.41, 1.07) facing West toward Transfer (-3.50, -1.35)
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation() = Eigen::Vector3d(-1.95, -1.41, 1.07);
  T_wc.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // Paint a wide 0.60m yellow floor/curb band reaching z=0.650m (5cm above deck due to tilt/SLAM jitter)
  for (int v = 135; v < 210; ++v) {
    float d = static_cast<float>(0.42 * intr.fy / std::max(1.0, static_cast<double>(v) - intr.cy));
    for (int u = 40; u < 280; ++u) {
      bgr.at<cv::Vec3b>(v, u) = cv::Vec3b(30, 200, 210);
      depth.at<float>(v, u) = d;
    }
  }
  // Paint 0.20m yellow Sky cube centered at (-3.55, -1.35, 0.70) => pc=(1.60, -0.06, -0.37)
  int u_sky = static_cast<int>(std::round(intr.cx - intr.fx * (-0.06 / 1.60)));
  int v_sky = static_cast<int>(std::round(intr.cy - intr.fy * (-0.37 / 1.60)));
  cv::Rect sky_roi(u_sky - 16, v_sky - 16, 32, 32);
  sky_roi &= cv::Rect(0, 0, intr.width, intr.height);
  cv::rectangle(bgr, sky_roi, cv::Scalar(15, 225, 240), -1);
  cv::rectangle(depth, sky_roi, cv::Scalar(1.60f), -1);

  auto dets = vp.ProcessFrame(bgr, depth, intr, T_wc, 1.0);
  int sky_cnt = 0;
  for (const auto& d : dets) {
    if (d.cls == VisualClass::SKY_BLOCK) {
      sky_cnt++;
      EXPECT_NEAR(d.pos_world.x(), -3.55, 0.08);
      EXPECT_NEAR(d.pos_world.y(), -1.35, 0.08);
      EXPECT_LE(d.dims_est.maxCoeff(), 0.40);
    }
  }
  EXPECT_EQ(sky_cnt, 1);
}

TEST(VisionTest, SampleBaseYellowBoxRejectsJawsAndDetectsLift) {
  CameraIntrinsics intr;
  cv::Mat bgr(intr.height, intr.width, CV_8UC3, cv::Scalar(160, 160, 160));
  cv::Mat depth(intr.height, intr.width, CV_32FC1, 4.0f);

  // BR base camera: x=0.16, z=0.47, tilt=0.18 rad down
  Eigen::Isometry3d T_bc = Eigen::Isometry3d::Identity();
  T_bc.translation() = Eigen::Vector3d(0.16, 0.0, 0.47);
  T_bc.linear() = Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitY()).toRotationMatrix();

  // Helper to paint a patch at base-frame (bx, by, bz)
  auto paint_base_box = [&](double bx, double by, double bz, cv::Scalar col, int half_px) {
    const Eigen::Vector3d pc = T_bc.inverse() * Eigen::Vector3d(bx, by, bz);
    const int uc = static_cast<int>(std::round(intr.cx - intr.fx * (pc.y() / pc.x())));
    const int vc = static_cast<int>(std::round(intr.cy - intr.fy * (pc.z() / pc.x())));
    cv::Rect roi(uc - half_px, vc - half_px, 2 * half_px, 2 * half_px);
    roi &= cv::Rect(0, 0, intr.width, intr.height);
    cv::rectangle(bgr, roi, col, -1);
    cv::rectangle(depth, roi, cv::Scalar(static_cast<float>(pc.x())), -1);
  };

  // Paint orange-gold jaws inside lifted height (must be rejected by G/R >= 0.85)
  paint_base_box(0.60, 0.0, 0.35, cv::Scalar(38, 165, 217), 12);
  double z_jaws = 0.0;
  EXPECT_EQ(VisionPipeline::SampleBaseYellowBox(
                bgr, depth, intr, T_bc, 0.47, 0.77, 0.08, 0.241, 0.70, &z_jaws),
            0);

  // Resting Sky top/front face on Transfer deck (x=0.68, z=0.18): 0 samples in lifted box, >=12 in resting box
  paint_base_box(0.68, 0.0, 0.18, cv::Scalar(15, 225, 235), 14);
  EXPECT_EQ(VisionPipeline::SampleBaseYellowBox(
                bgr, depth, intr, T_bc, 0.47, 0.77, 0.08, 0.241, 0.70, nullptr),
            0);
  double z_rest = 0.0;
  EXPECT_GE(VisionPipeline::SampleBaseYellowBox(
                bgr, depth, intr, T_bc, 0.45, 0.85, 0.08, 0.02, 0.22, &z_rest),
            12);
  EXPECT_NEAR(z_rest, 0.18, 0.05);

  // Lifted pure yellow Sky (z=0.35): >=12 samples with median rise >= 0.10 m
  paint_base_box(0.62, 0.0, 0.35, cv::Scalar(15, 225, 235), 14);
  double z_lift = 0.0;
  EXPECT_GE(VisionPipeline::SampleBaseYellowBox(
                bgr, depth, intr, T_bc, 0.47, 0.77, 0.08, 0.241, 0.70, &z_lift),
            12);
  EXPECT_GE(z_lift, z_rest + 0.10);
}
