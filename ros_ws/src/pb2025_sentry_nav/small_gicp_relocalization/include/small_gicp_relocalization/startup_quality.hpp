// SPDX-License-Identifier: Apache-2.0

#ifndef SMALL_GICP_RELOCALIZATION__STARTUP_QUALITY_HPP_
#define SMALL_GICP_RELOCALIZATION__STARTUP_QUALITY_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace small_gicp_relocalization
{

struct PlanarPose
{
  double x;
  double y;
  double yaw;
};

struct StartupQualityLimits
{
  int min_source_points = 100;
  int min_inliers = 80;
  double min_inlier_ratio = 0.5;
  double max_error_per_inlier = 1.0;
  double max_birth_distance = 0.30;
  double max_birth_yaw = 0.17453292519943295;  // 离出生朝向最多 10°
  double max_batch_distance = 0.06;
  double max_batch_yaw = 0.03490658503988659;  // 连续几批之间最多差 2°
  int required_batches = 3;

  bool supported(std::size_t source_points, std::size_t inliers, double error) const
  {
    return source_points >= static_cast<std::size_t>(min_source_points) &&
           inliers >= static_cast<std::size_t>(min_inliers) && inliers <= source_points &&
           static_cast<double>(inliers) / source_points >= min_inlier_ratio &&
           std::isfinite(error) && error >= 0.0 && error / inliers <= max_error_per_inlier;
  }

  void validate() const
  {
    if (min_source_points <= 0 || min_inliers <= 0) {
      throw std::invalid_argument("Minimum source and inlier counts must be positive");
    }
    if (!(min_inlier_ratio > 0.0 && min_inlier_ratio <= 1.0)) {
      throw std::invalid_argument("Minimum inlier ratio must be in (0, 1]");
    }
    if (!(max_error_per_inlier > 0.0 && std::isfinite(max_error_per_inlier))) {
      throw std::invalid_argument("Maximum GICP error per inlier must be finite and positive");
    }
    if (
      !(max_birth_distance > 0.0 && std::isfinite(max_birth_distance)) ||
      !(max_batch_distance > 0.0 && std::isfinite(max_batch_distance))) {
      throw std::invalid_argument("Birth and inter-batch distance limits must be finite and positive");
    }
    const double pi = std::acos(-1.0);
    if (!(max_birth_yaw > 0.0 && max_birth_yaw <= pi && max_batch_yaw > 0.0 && max_batch_yaw <= pi)) {
      throw std::invalid_argument("Birth and inter-batch yaw limits must be in (0, pi] radians");
    }
    if (required_batches < 2) {
      throw std::invalid_argument("Startup requires at least two independent registration batches");
    }
  }
};

struct StartupCandidate
{
  std::int64_t stamp_ns;  // 这一批里最后一帧的时间
  bool converged;
  std::size_t source_points;  // 降采样后实际参与配准的点数
  std::size_t inliers;
  double error;  // GICP 内点的加权误差总和
  PlanarPose map_to_base;  // 用同一时刻的里程计换算出的底盘位姿
};

class StartupQuality
{
public:
  explicit StartupQuality(StartupQualityLimits limits) : limits_(limits) { limits_.validate(); }

  int streak() const { return streak_; }

  void reset()
  {
    last_stamp_ns_ = 0;
    streak_ = 0;
  }

  // 同一批点云重复算几次，也只能算一次通过。
  bool observe(const StartupCandidate & candidate, const PlanarPose & birth)
  {
    if (candidate.stamp_ns <= last_stamp_ns_) {
      return false;
    }
    last_stamp_ns_ = candidate.stamp_ns;
    if (
      !candidate.converged ||
      !limits_.supported(candidate.source_points, candidate.inliers, candidate.error) ||
      !near(candidate.map_to_base, birth, limits_.max_birth_distance, limits_.max_birth_yaw)) {
      streak_ = 0;
      return false;
    }

    // 还要和第一批比，免得每次只偏一点，几批下来已经漂远了。
    if (
      streak_ == 0 || !near(candidate.map_to_base, first_, limits_.max_batch_distance, limits_.max_batch_yaw) ||
      !near(candidate.map_to_base, previous_, limits_.max_batch_distance, limits_.max_batch_yaw)) {
      first_ = candidate.map_to_base;
      streak_ = 1;
    } else if (streak_ < limits_.required_batches) {
      ++streak_;
    }
    previous_ = candidate.map_to_base;
    return streak_ == limits_.required_batches;
  }

private:
  static bool near(const PlanarPose & lhs, const PlanarPose & rhs, double distance_limit, double yaw_limit)
  {
    const double distance = std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
    const double delta_yaw = std::remainder(lhs.yaw - rhs.yaw, 2.0 * std::acos(-1.0));
    return distance <= distance_limit && std::abs(delta_yaw) <= yaw_limit;
  }

  StartupQualityLimits limits_;
  std::int64_t last_stamp_ns_ = 0;
  int streak_ = 0;
  PlanarPose first_{};
  PlanarPose previous_{};
};

}  // namespace small_gicp_relocalization
#endif  // SMALL_GICP_RELOCALIZATION__STARTUP_QUALITY_HPP_
