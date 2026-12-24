// Copyright 2024 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "obstacle_avoidance_planner/utils/utils.h"
#include <transform_frame_ac/tf2/utils.h>

#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

using namespace interpolation_utils;
using namespace transform_frame_ac;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using AC_ROS::geometry_msgs::msg::Point;


class Interpolate2DTrajectoryPointsTest : public ::testing::Test
{
protected:
  void SetUp() override {}

  // Helper function to create sample trajectory points
  std::vector<TrajectoryPoint> createSampleTrajectoryPoints()
  {
    std::vector<TrajectoryPoint> points;
    
    // Create a simple straight line trajectory
    for (int i = 0; i < 5; ++i) {
      TrajectoryPoint point;
      point.pose.position.x = static_cast<double>(i);
      point.pose.position.y = 0.0;
      point.pose.position.z = 0.0;
      point.pose.orientation = tier4_autoware_utils::createQuaternionFromYaw(0.0);
      points.push_back(point);
    }
    
    return points;
  }

  // Helper function to create diagonal trajectory points
  std::vector<TrajectoryPoint> createDiagonalTrajectoryPoints()
  {
    std::vector<TrajectoryPoint> points;
    
    // Create a diagonal line trajectory
    for (int i = 0; i < 5; ++i) {
      TrajectoryPoint point;
      point.pose.position.x = static_cast<double>(i);
      point.pose.position.y = static_cast<double>(i);
      point.pose.position.z = 0.0;
      point.pose.orientation = tier4_autoware_utils::createQuaternionFromYaw(M_PI / 4.0);
      points.push_back(point);
    }
    
    return points;
  }

  // Helper function to extract x, y, yaw from trajectory points
  std::tuple<std::vector<double>, std::vector<double>, std::vector<double>> extractXYAndYaw(
    const std::vector<TrajectoryPoint> & points)
  {
    std::vector<double> x, y, yaw;
    for (const auto & point : points) {
      x.push_back(point.pose.position.x);
      y.push_back(point.pose.position.y);
      yaw.push_back(tf2::getYaw(point.pose.orientation));
    }
    return {x, y, yaw};
  }
};

TEST_F(Interpolate2DTrajectoryPointsTest, EmptyInputReturnsEmptyOutput)
{
  std::vector<double> empty_x, empty_y, empty_yaw;
  double resolution = 1.0;

  // Test with yaw input
  auto result_with_yaw = interpolate2DTrajectoryPoints(empty_x, empty_y, empty_yaw, resolution);
  EXPECT_TRUE(result_with_yaw.empty());

  // Test without yaw input
  auto result_without_yaw = interpolate2DTrajectoryPoints(empty_x, empty_y, resolution);
  EXPECT_TRUE(result_without_yaw.empty());
}

TEST_F(Interpolate2DTrajectoryPointsTest, SinglePointInputReturnsEmptyOutput)
{
  std::vector<double> single_x = {1.0};
  std::vector<double> single_y = {2.0};
  std::vector<double> single_yaw = {0.0};
  double resolution = 1.0;

  // Test with yaw input
  auto result_with_yaw = interpolate2DTrajectoryPoints(single_x, single_y, single_yaw, resolution);
  EXPECT_TRUE(result_with_yaw.empty());

  // Test without yaw input
  auto result_without_yaw = interpolate2DTrajectoryPoints(single_x, single_y, resolution);
  EXPECT_TRUE(result_without_yaw.empty());
}

TEST_F(Interpolate2DTrajectoryPointsTest, StraightLineInterpolationWithYaw)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<double> base_yaw = {0.0, 0.0, 0.0, 0.0, 0.0};
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(result[0].pose.orientation), 0.0, 1e-6);

  // Check middle interpolated point
  EXPECT_NEAR(result[2].pose.position.x, 1.0, 1e-6);
  EXPECT_NEAR(result[2].pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(result[2].pose.orientation), 0.0, 1e-6);

  // Check last point
  EXPECT_NEAR(result.back().pose.position.x, 3.5, 1e-6);
  EXPECT_NEAR(result.back().pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(result.back().pose.orientation), 0.0, 1e-6);
}

TEST_F(Interpolate2DTrajectoryPointsTest, StraightLineInterpolationWithoutYaw)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);

  // Check middle interpolated point
  EXPECT_NEAR(result[2].pose.position.x, 1.0, 1e-6);
  EXPECT_NEAR(result[2].pose.position.y, 0.0, 1e-6);

  // Check last point
  EXPECT_NEAR(result.back().pose.position.x, 3.5, 1e-6);
  EXPECT_NEAR(result.back().pose.position.y, 0.0, 1e-6);

  // Yaw should be calculated from direction
  EXPECT_NEAR(tf2::getYaw(result[0].pose.orientation), 0.0, 1e-6);
}

TEST_F(Interpolate2DTrajectoryPointsTest, DiagonalLineInterpolationWithYaw)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_yaw = {M_PI/4.0, M_PI/4.0, M_PI/4.0, M_PI/4.0, M_PI/4.0};
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(result[0].pose.orientation), M_PI/4.0, 1e-6);

  // Check middle interpolated point (s=1.0)
  EXPECT_NEAR(result[2].pose.position.x, 0.707, 1e-3);
  EXPECT_NEAR(result[2].pose.position.y, 0.707, 1e-3);

  // Check last point (s=5.5)
  EXPECT_NEAR(result.back().pose.position.x, 3.889, 1e-3);
  EXPECT_NEAR(result.back().pose.position.y, 3.889, 1e-3);
  EXPECT_NEAR(tf2::getYaw(result.back().pose.orientation), M_PI/4.0, 1e-6);
}

TEST_F(Interpolate2DTrajectoryPointsTest, DiagonalLineInterpolationWithoutYaw)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 1.0, 2.0, 3.0, 4.0};
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);

  // Check middle interpolated point
  EXPECT_NEAR(result[2].pose.position.x, 0.707, 1e-3);
  EXPECT_NEAR(result[2].pose.position.y, 0.707, 1e-3);

  // Check last point
  EXPECT_NEAR(result.back().pose.position.x, 3.889, 1e-3);
  EXPECT_NEAR(result.back().pose.position.y, 3.889, 1e-3);

  // Yaw should be calculated from direction (approximately 45 degrees)
  EXPECT_NEAR(tf2::getYaw(result[0].pose.orientation), M_PI/4.0, 1e-2);
}

TEST_F(Interpolate2DTrajectoryPointsTest, CurvedPathInterpolationWithYaw)
{
  // Create a curved path (semicircle)
  std::vector<double> base_x, base_y, base_yaw;
  const int num_points = 10;
  const double radius = 5.0;
  
  for (int i = 0; i < num_points; ++i) {
    double angle = M_PI * i / (num_points - 1);
    base_x.push_back(radius * std::cos(angle));
    base_y.push_back(radius * std::sin(angle));
    base_yaw.push_back(angle + M_PI/2.0);  // Tangent to the circle
  }
  
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, radius, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(result[0].pose.orientation), M_PI/2.0, 1e-6);

  // Check that interpolation produces valid results
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());
  
  // Check that the path maintains semicircle characteristics
  // First point should be at (radius, 0)
  EXPECT_NEAR(result[0].pose.position.x, radius, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);
  
  // Last point should be in the left half-plane (negative x)
  EXPECT_LT(result.back().pose.position.x, 0.0);
  
  // All points should be approximately on the circle
  for (const auto& point : result) {
    double distance_from_origin = std::sqrt(
      point.pose.position.x * point.pose.position.x + 
      point.pose.position.y * point.pose.position.y);
    EXPECT_NEAR(distance_from_origin, radius, 1e-1);
  }
}

TEST_F(Interpolate2DTrajectoryPointsTest, CurvedPathInterpolationWithoutYaw)
{
  // Create a curved path (semicircle)
  std::vector<double> base_x, base_y;
  const int num_points = 10;
  const double radius = 5.0;
  
  for (int i = 0; i < num_points; ++i) {
    double angle = M_PI * i / (num_points - 1);
    base_x.push_back(radius * std::cos(angle));
    base_y.push_back(radius * std::sin(angle));
  }
  
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check first point
  EXPECT_NEAR(result[0].pose.position.x, radius, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);

  // Check that interpolation produces valid results
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());
  
  // Check that the path maintains semicircle characteristics
  // First point should be at (radius, 0)
  EXPECT_NEAR(result[0].pose.position.x, radius, 1e-6);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-6);
  
  // Last point should be in the left half-plane (negative x)
  EXPECT_LT(result.back().pose.position.x, 0.0);
  
  // All points should be approximately on the circle
  for (const auto& point : result) {
    double distance_from_origin = std::sqrt(
      point.pose.position.x * point.pose.position.x + 
      point.pose.position.y * point.pose.position.y);
    EXPECT_NEAR(distance_from_origin, radius, 1e-1);
  }
}

TEST_F(Interpolate2DTrajectoryPointsTest, DifferentResolutions)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<double> base_yaw = {0.0, 0.0, 0.0, 0.0, 0.0};

  // Test with different resolutions
  double resolution1 = 0.1;
  double resolution2 = 1.0;

  auto result1 = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution1);
  auto result2 = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution2);

  // Smaller resolution should produce more points
  EXPECT_GT(result1.size(), result2.size());

  // Both should have valid interpolated points
  EXPECT_FALSE(result1.empty());
  EXPECT_FALSE(result2.empty());

  // Check that both results maintain the same start and end points
  EXPECT_NEAR(result1[0].pose.position.x, result2[0].pose.position.x, 1e-6);
  EXPECT_NEAR(result1[0].pose.position.y, result2[0].pose.position.y, 1e-6);
  
  // Check that both results have correct end points for their respective resolutions
  // resolution1 = 0.1: should end around 3.9
  // resolution2 = 1.0: should end around 3.0
  EXPECT_NEAR(result1.back().pose.position.x, 3.9, 1e-6);
  EXPECT_NEAR(result2.back().pose.position.x, 3.0, 1e-6);
}

TEST_F(Interpolate2DTrajectoryPointsTest, MonotonicYawConversion)
{
  // Test with non-monotonic yaw angles that should be converted to monotonic
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<double> base_yaw = {0.0, M_PI/2.0, M_PI, -M_PI/2.0, 0.0};  // Non-monotonic
  double resolution = 0.5;

  auto result = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);

  // Should have interpolated points
  EXPECT_FALSE(result.empty());
  EXPECT_GT(result.size(), base_x.size());

  // Check that yaw values are normalized
  for (const auto & point : result) {
    double yaw = tf2::getYaw(point.pose.orientation);
    EXPECT_GE(yaw, -M_PI);
    EXPECT_LE(yaw, M_PI);
  }
}

TEST_F(Interpolate2DTrajectoryPointsTest, NaNHandling)
{
  // Test with NaN values in input
  std::vector<double> base_x = {0.0, 1.0, 2.0, std::nan(""), 4.0};
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<double> base_yaw = {0.0, 0.0, 0.0, 0.0, 0.0};
  double resolution = 0.5;

  // Should throw exception due to NaN
  EXPECT_THROW({
    interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);
  }, std::exception);
}

TEST_F(Interpolate2DTrajectoryPointsTest, DuplicatePointsHandling)
{
  // Test with duplicate consecutive points
  std::vector<double> base_x = {0.0, 1.0, 1.0, 2.0, 3.0};  // Duplicate at index 1,2
  std::vector<double> base_y = {0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<double> base_yaw = {0.0, 0.0, 0.0, 0.0, 0.0};
  double resolution = 0.5;

  // Should throw exception due to duplicate points causing non-monotonic arc length
  EXPECT_THROW({
    interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);
  }, std::exception);
}

TEST_F(Interpolate2DTrajectoryPointsTest, ComparisonBetweenOverloads)
{
  std::vector<double> base_x = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_y = {0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<double> base_yaw = {M_PI/4.0, M_PI/4.0, M_PI/4.0, M_PI/4.0, M_PI/4.0};
  double resolution = 0.5;

  auto result_with_yaw = interpolate2DTrajectoryPoints(base_x, base_y, base_yaw, resolution);
  auto result_without_yaw = interpolate2DTrajectoryPoints(base_x, base_y, resolution);

  // Both should produce results
  EXPECT_FALSE(result_with_yaw.empty());
  EXPECT_FALSE(result_without_yaw.empty());

  // Both should have the same number of points (same resolution)
  EXPECT_EQ(result_with_yaw.size(), result_without_yaw.size());

  // Check that positions are the same
  for (size_t i = 0; i < result_with_yaw.size(); ++i) {
    EXPECT_NEAR(result_with_yaw[i].pose.position.x, result_without_yaw[i].pose.position.x, 1e-6);
    EXPECT_NEAR(result_with_yaw[i].pose.position.y, result_without_yaw[i].pose.position.y, 1e-6);
  }

  // Yaw values should be similar but may differ due to different interpolation methods
  for (size_t i = 0; i < result_with_yaw.size(); ++i) {
    double yaw_with = tf2::getYaw(result_with_yaw[i].pose.orientation);
    double yaw_without = tf2::getYaw(result_without_yaw[i].pose.orientation);
    // Allow some tolerance for different interpolation methods
    EXPECT_NEAR(yaw_with, yaw_without, 1e-2);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
} 