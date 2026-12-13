#include <gtest/gtest.h>
#include "robocon_core/field_spec.hpp"
#include <cmath>

using namespace robocon;

TEST(FieldSpecTest, DimensionsAndSymmetry) {
  const auto f = FieldSpec::V1_1();
  EXPECT_NEAR(f.ground_size, 11.000, 1e-4);
  EXPECT_NEAR(f.l1_z, 0.600, 1e-4);
  EXPECT_NEAR(f.l2_z, 0.900, 1e-4);
  EXPECT_EQ(f.spots.size(), 10u);

  const auto tr_red = f.TransferArea(Team::RED);
  const auto tr_blue = f.TransferArea(Team::BLUE);
  EXPECT_NEAR(tr_red.cx(), -3.500, 1e-4);
  EXPECT_NEAR(tr_blue.cx(), 3.500, 1e-4);
  EXPECT_NEAR(tr_red.cy(), -1.300, 1e-4);
  EXPECT_NEAR(tr_blue.cy(), -1.300, 1e-4);
  EXPECT_NEAR(tr_red.width(), 1.000, 1e-4);
  EXPECT_NEAR(tr_red.height(), 1.000, 1e-4);
}

TEST(FieldSpecTest, FloorHeightsAndRampSlope) {
  const auto f = FieldSpec::V1_1();
  EXPECT_NEAR(f.FloorHeightAt(-4.5, 0.0), 0.0, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(-3.5, 2.7), 0.0, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(-3.5, 0.95), 0.300, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(-3.5, -0.8), 0.600, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(-3.5, -1.3), 0.600, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(-2.0, -2.0), 0.600, 1e-4);
  EXPECT_NEAR(f.FloorHeightAt(0.0, 0.0), 0.900, 1e-4);
}

TEST(FieldSpecTest, AreaPermissions) {
  const auto f = FieldSpec::V1_1();
  // TR permitted in Ground, Transfer, and Ground Shared
  EXPECT_TRUE(f.IsPointPermittedForTR(Team::RED, -4.5, 5.0, 0.0));
  EXPECT_TRUE(f.IsPointPermittedForTR(Team::RED, 0.0, -4.25, 0.0));
  EXPECT_TRUE(f.IsPointPermittedForTR(Team::RED, -3.5, -1.3, 0.6));
  // TR prohibited in L1 beyond Transfer, L2, or opponent area
  EXPECT_FALSE(f.IsPointPermittedForTR(Team::RED, -2.5, -1.3, 0.6));
  EXPECT_FALSE(f.IsPointPermittedForTR(Team::RED, 0.0, 0.0, 0.9));
  EXPECT_FALSE(f.IsPointPermittedForTR(Team::RED, 4.5, 5.0, 0.0));

  // BR permitted in L1, L2, Transfer, and L1 Shared; prohibited on opponent exclusive L1
  EXPECT_TRUE(f.IsPointPermittedForBR(Team::RED, -2.5, -1.3, 0.6, false));
  EXPECT_TRUE(f.IsPointPermittedForBR(Team::RED, 0.0, -2.72, 0.6, false));
  EXPECT_TRUE(f.IsPointPermittedForBR(Team::RED, 0.0, 0.0, 0.9, false));
  EXPECT_FALSE(f.IsPointPermittedForBR(Team::RED, 2.5, 0.0, 0.6, false));
}

TEST(FieldSpecTest, SkyTopClassification) {
  // Identity: +X is horizontal -> split face on top
  EXPECT_EQ(FieldSpec::ClassifySkyTopFace(Eigen::Quaterniond::Identity()), SkyTopColor::SPLIT);
  // Pitch -90 deg rotates +X up to +Z -> Red face on top
  Eigen::Quaterniond q_red(Eigen::AngleAxisd(-0.5 * M_PI, Eigen::Vector3d::UnitY()));
  EXPECT_EQ(FieldSpec::ClassifySkyTopFace(q_red), SkyTopColor::RED);
  // Pitch +90 deg rotates -X up to +Z -> Blue face on top
  Eigen::Quaterniond q_blue(Eigen::AngleAxisd(0.5 * M_PI, Eigen::Vector3d::UnitY()));
  EXPECT_EQ(FieldSpec::ClassifySkyTopFace(q_blue), SkyTopColor::BLUE);
}
