// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <vector>

#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/points/point_cloud.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp/util/normal_estimation.hpp"
#include "small_gicp_relocalization/birth_map.hpp"
#include "small_gicp_relocalization/startup_quality.hpp"
#include "small_gicp_relocalization/structure_support.hpp"

namespace
{
using namespace small_gicp_relocalization;
using Cloud = small_gicp::PointCloud;
using Tree = small_gicp::KdTree<Cloud>;
using Registration =
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction>;

int failures = 0;

void check(bool value, const char * message)
{
  if (!value) {
    std::cerr << message << '\n';
    ++failures;
  }
}

Eigen::Isometry3d planar(double x, double y, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, 0.0);
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

PlanarPose pose2d(const Eigen::Isometry3d & pose)
{
  return {pose.translation().x(), pose.translation().y(),
          std::atan2(pose.linear()(1, 0), pose.linear()(0, 0))};
}

std::vector<Eigen::Vector4d> mapWalls()
{
  std::vector<Eigen::Vector4d> walls;
  for (int u = 0; u < 22; ++u) {
    for (int v = 0; v < 12; ++v) {
      const double z = 0.2 + v * 0.09;
      walls.emplace_back(1.0, 2.0 + 0.10 * u, z, 1.0);
      walls.emplace_back(2.0 + 0.11 * u, 1.0, z, 1.0);
    }
  }
  return walls;
}

void test_registration()
{
  BirthMap calibration;
  calibration.map_from_pcd = planar(-1.7, 3.0, -0.6);
  calibration.map_from_birth_base = planar(2.0, 2.2, 0.43);
  calibration.structures = {{"west", {0.9, 1.9, 0.1}, {1.1, 4.2, 1.3}},
                            {"south", {1.9, 0.9, 0.1}, {4.5, 1.1, 1.3}}};
  const Eigen::Isometry3d odom_from_base = planar(0.8, -0.9, -0.33);
  const Eigen::Isometry3d truth =
    calibration.map_from_birth_base * planar(0.04, -0.03, 0.015) * odom_from_base.inverse();
  const Eigen::Isometry3d seed = calibration.map_from_birth_base * odom_from_base.inverse();

  const auto walls = mapWalls();
  std::vector<Eigen::Vector4d> raw_pcd;
  std::vector<Eigen::Vector4d> map_targets;
  for (const auto & wall : walls) {
    raw_pcd.push_back(calibration.map_from_pcd.inverse() * wall);
  }
  for (const auto & point : raw_pcd) {
    map_targets.push_back(calibration.map_from_pcd * point);
  }
  auto target = std::make_shared<Cloud>(map_targets);
  small_gicp::estimate_covariances(*target, 10);
  Tree tree(target);
  Registration registration;
  registration.rejector.max_dist_sq = 0.04;
  registration.criteria.translation_eps = 1e-6;
  registration.criteria.rotation_eps = 1e-6;
  StartupQuality gate(StartupQualityLimits{});
  constexpr std::size_t min_per_structure = 24;

  // 车停在同一处。前三批都能看到两面墙，第四批只剩一面，第五批完全错开。
  for (int batch = 1; batch <= 5; ++batch) {
    std::vector<Eigen::Vector4d> observed;
    for (std::size_t i = 0; i < walls.size(); ++i) {
      if ((i + batch) % 5 == 0 || (batch == 4 && i % 2 == 1)) {
        continue;
      }
      Eigen::Vector4d point = truth.inverse() * walls[i];
      if (batch == 5) {
        point.x() += 20.0;
      }
      observed.push_back(point);
    }
    Cloud source(observed);
    small_gicp::estimate_covariances(source, 10);
    const auto result = registration.align(*target, source, tree, seed);
    const auto structures = countMatchedStructures(
      source, result.T_target_source, *target, tree, calibration,
      registration.rejector.max_dist_sq, min_per_structure);
    const StartupCandidate candidate{
      batch, result.converged && structures >= 2, source.size(), result.num_inliers, result.error,
      pose2d(result.T_target_source * odom_from_base)};
    const bool ready = gate.observe(candidate, pose2d(calibration.map_from_birth_base));
    if (batch <= 3) {
      check(result.converged && structures == 2, "both calibrated walls must be observed");
      check(result.T_target_source.matrix().isApprox(truth.matrix(), 1e-4),
        "GICP must recover the planted map-to-odom offset");
      check(ready == (batch == 3), "only the third independent scan may release the goal");
    } else if (batch == 4) {
      check(result.converged && result.num_inliers >= 100 && structures == 1,
        "single-wall high-inlier fit must identify just one structure");
      check(!ready && gate.streak() == 0, "single-wall fit breaks the run");
    } else {
      check(result.num_inliers == 0 && structures == 0 && !ready, "no map overlap");
    }
  }

  Cloud repeated(std::vector<Eigen::Vector4d>(70, truth.inverse() * walls.front()));
  check(countMatchedStructures(repeated, truth, *target, tree, calibration, 0.04, 2) == 0,
    "one map voxel cannot support a structure twice");
}
}  // namespace

int main()
{
  test_registration();
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
