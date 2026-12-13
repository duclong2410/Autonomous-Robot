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
