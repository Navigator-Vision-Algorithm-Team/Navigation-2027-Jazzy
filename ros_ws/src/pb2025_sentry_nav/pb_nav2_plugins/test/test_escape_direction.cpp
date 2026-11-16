// Copyright 2026 lkigai486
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


#include <cmath>
#include "gtest/gtest.h"
#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"

namespace
{
class EscapeProbe : public pb_nav2_behaviors::BackUpFreeSpace
{
public:
  EscapeProbe() {visualize_ = false; twist_x_ = 0.0; twist_y_ = 0.0;}
  using BackUpFreeSpace::findBestDirection;
  geometry_msgs::msg::Twist project(double x, double y, double yaw)
  {
    twist_x_ = x; twist_y_ = y;
    return velocityInCommandFrame(yaw);
  }
};
nav2_msgs::msg::Costmap grid(unsigned char value = 0)
{
  nav2_msgs::msg::Costmap map;
  map.metadata.resolution = 0.05;
  map.metadata.size_x = 100; map.metadata.size_y = 100;
  // Put the test robot at a cell center, not a float32-resolution boundary.
  map.metadata.origin.position.x = -50.5 * map.metadata.resolution;
  map.metadata.origin.position.y = -50.5 * map.metadata.resolution;
  map.data.assign(10000, value);
  return map;
}
float direction(const nav2_msgs::msg::Costmap & map, double yaw = 0.0)
{
  geometry_msgs::msg::Pose2D pose;
  pose.theta = yaw;
  EscapeProbe probe;
  return probe.findBestDirection(map, pose, -M_PI, M_PI, 1.0, M_PI / 32.0);
}
TEST(ClassicRetreat, NoExitOrUnknownMustNotDefaultForward)
{
  EXPECT_FALSE(std::isfinite(direction(grid(254))));
  EXPECT_FALSE(std::isfinite(direction(grid(255))));
  EXPECT_FALSE(std::isfinite(direction(grid(253))));
}
TEST(ClassicRetreat, OpenSpacePrefersActualChassisRear)
{
  EXPECT_LT(std::cos(direction(grid())), -0.99);
  EXPECT_LT(std::sin(direction(grid(), M_PI / 2.0)), -0.99);
}
TEST(ClassicRetreat, FrontWallChoosesOppositeFreeSectorAcrossAngleWrap)
{
  auto map = grid();
  for (int y = 0; y < 100; ++y) {map.data[y * 100 + 61] = 254;}
  EXPECT_LT(std::cos(direction(map)), -0.8);
}
TEST(ClassicRetreat, RearWallChoosesFrontAndLeftWallChoosesRight)
{
  auto map = grid();
  for (int y = 0; y < 100; ++y) {map.data[y * 100 + 39] = 254;}
  EXPECT_GT(std::cos(direction(map)), 0.8);
  map = grid();
  for (int x = 0; x < 100; ++x) {map.data[61 * 100 + x] = 254;}
  EXPECT_LT(std::sin(direction(map)), -0.8);
}
TEST(ClassicRetreat, InitialInflationCanExitWithoutEnteringAnotherInflatedRegion)
{
  auto map = grid(); map.data[50 * 100 + 50] = 253;
  for (int y = 0; y < 100; ++y) {map.data[y * 100 + 61] = 254;}
  EXPECT_LT(std::cos(direction(map)), -0.8);
  map.data[50 * 100 + 50] = 254;
  EXPECT_FALSE(std::isfinite(direction(map)));
  map.data[50 * 100 + 50] = 255;
  EXPECT_FALSE(std::isfinite(direction(map)));
}
TEST(ClassicRetreat, ThinWallCannotBeCrossedAfterLeavingInitialInflation)
{
  auto map = grid(253);
  for (int x = 1; x < 99; ++x) {map.data[50 * 100 + x] = 0;}
  map.data[50 * 100 + 50] = 253;
  map.data[50 * 100 + 40] = 254;
  map.data[50 * 100 + 60] = 254;
  EXPECT_FALSE(std::isfinite(direction(map)));
}
TEST(ClassicRetreat, ReturnedDirectionItselfAvoidsObstacleBetweenAngularSamples)
{
  auto map = grid(); map.data[49 * 100 + 34] = 254;
  const double preferred = std::remainder(M_PI + 0.049, 2.0 * M_PI);
  const double selected = direction(map, 0.049);
  EXPECT_TRUE(std::isfinite(selected));
  EXPECT_GT(std::abs(std::remainder(selected - preferred, 2.0 * M_PI)), 0.01);
  for (int i = 0; i <= 1000; ++i) {
    const double r = i / 1000.0;
    const int x = static_cast<int>(std::floor(
        (r * std::cos(selected) - map.metadata.origin.position.x) / map.metadata.resolution));
    const int y = static_cast<int>(std::floor(
        (r * std::sin(selected) - map.metadata.origin.position.y) / map.metadata.resolution));
    EXPECT_LT(map.data[y * 100 + x], 253);
  }
}
TEST(ClassicRetreat, WorldVelocityRotatesBothAxesBeforeFinalChassisConversion)
{
  EscapeProbe probe;
  auto out = probe.project(-0.1, 0.0, M_PI / 2.0);
  EXPECT_NEAR(out.linear.x, 0.0, 1e-9); EXPECT_NEAR(out.linear.y, 0.1, 1e-9);
  out = probe.project(0.0, -0.1, M_PI / 2.0);
  EXPECT_NEAR(out.linear.x, -0.1, 1e-9); EXPECT_NEAR(out.linear.y, 0.0, 1e-9);
}
}  // namespace
