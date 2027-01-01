// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "small_gicp_relocalization/startup_quality.hpp"

namespace
{
using small_gicp_relocalization::PlanarPose;
using small_gicp_relocalization::StartupCandidate;
using small_gicp_relocalization::StartupQuality;
using small_gicp_relocalization::StartupQualityLimits;

int failures = 0;
const double pi = std::acos(-1.0);
const PlanarPose birth{2.0, -3.0, pi - 0.01};

void check(bool value, const char * message)
{
  if (!value) {
    std::cerr << message << '\n';
    ++failures;
  }
}

StartupCandidate sample(std::int64_t stamp)
{
  return {stamp, true, 200, 160, 16.0, {2.01, -2.99, -pi + 0.005}};
}

void test_batches()
{
  StartupQuality quality(StartupQualityLimits{});
  check(!quality.observe(sample(0), birth), "zero stamp");
  check(!quality.observe(sample(10), birth) && quality.streak() == 1, "first batch");
  check(!quality.observe(sample(10), birth) && quality.streak() == 1, "duplicate stamp");
  check(!quality.observe(sample(9), birth) && quality.streak() == 1, "out-of-order stamp");
  check(!quality.observe(sample(11), birth) && quality.streak() == 2, "second batch");
  check(quality.observe(sample(12), birth) && quality.streak() == 3, "third batch (wrapped yaw)");
  check(quality.observe(sample(13), birth) && quality.streak() == 3, "streak saturates");
  auto rejected = sample(14);
  rejected.converged = false;
  check(!quality.observe(rejected, birth) && quality.streak() == 0, "failed registration resets");
  check(!quality.observe(sample(14), birth) && quality.streak() == 0, "cannot replay failure");
  quality.reset();
  check(!quality.observe(sample(1), birth) && quality.streak() == 1, "new session");
}

void test_rejection(StartupCandidate candidate, const char * message, PlanarPose prior = birth)
{
  StartupQuality quality(StartupQualityLimits{});
  quality.observe(sample(1), birth);
  check(!quality.observe(candidate, prior) && quality.streak() == 0, message);
}

void test_evidence()
{
  auto candidate = sample(2);
  candidate.source_points = 99;
  candidate.inliers = 99;
  test_rejection(candidate, "too few source points");
  candidate = sample(2);
  candidate.source_points = 100;
  candidate.inliers = 79;
  test_rejection(candidate, "too few inliers");
  candidate = sample(2);
  candidate.inliers = 99;
  test_rejection(candidate, "insufficient fraction of inliers");
  candidate = sample(2);
  candidate.inliers = 201;
  test_rejection(candidate, "impossible inlier count");
  candidate = sample(2);
  candidate.error = 161;
  test_rejection(candidate, "excessive error per inlier");
  candidate.error = -1;
  test_rejection(candidate, "negative error");
  candidate.error = std::numeric_limits<double>::quiet_NaN();
  test_rejection(candidate, "NaN residual");
  candidate = sample(2);
  candidate.map_to_base.y = std::numeric_limits<double>::infinity();
  test_rejection(candidate, "nonfinite position");
  candidate = sample(2);
  candidate.map_to_base.yaw = std::numeric_limits<double>::quiet_NaN();
  test_rejection(candidate, "nonfinite yaw");
  test_rejection(sample(2), "nonfinite prior", {0, 0, std::numeric_limits<double>::quiet_NaN()});
  candidate = sample(2);
  candidate.map_to_base.x = birth.x + 0.31;
  test_rejection(candidate, "position outside calibrated birth radius");
  candidate = sample(2);
  candidate.map_to_base.yaw = birth.yaw + 0.18;
  test_rejection(candidate, "yaw outside calibrated birth window");
}

void test_consistency()
{
  StartupQuality quality(StartupQualityLimits{});
  quality.observe(sample(1), birth);
  auto moving = sample(2);
  moving.map_to_base.x += 0.04;
  check(!quality.observe(moving, birth) && quality.streak() == 2, "small change");
  moving.stamp_ns = 3;
  moving.map_to_base.x += 0.04;
  check(!quality.observe(moving, birth) && quality.streak() == 1, "successive estimates drift");
  moving.stamp_ns = 4;
  moving.map_to_base.yaw += 0.05;
  check(!quality.observe(moving, birth) && quality.streak() == 1, "successive yaw estimates jump");
  moving.stamp_ns = 5;
  check(!quality.observe(moving, birth) && quality.streak() == 2, "rebuild after jump");
  moving.stamp_ns = 6;
  check(quality.observe(moving, birth), "new consistent run accepted");
}

void test_bad_limit(StartupQualityLimits limits, const char * message)
{
  try {
    StartupQuality quality(limits);
    check(false, message);
  } catch (const std::invalid_argument &) {
  }
}

void test_configuration()
{
  StartupQualityLimits limits;
  limits.min_source_points = 0;
  test_bad_limit(limits, "zero min_source_points");
  limits = {};
  limits.min_inliers = 0;
  test_bad_limit(limits, "zero min_inliers");
  limits = {};
  limits.min_inlier_ratio = 1.1;
  test_bad_limit(limits, "fraction above one");
  limits.min_inlier_ratio = 0.0;
  test_bad_limit(limits, "zero fraction");
  limits = {};
  limits.max_error_per_inlier = std::numeric_limits<double>::infinity();
  test_bad_limit(limits, "infinite error cap");
  limits = {};
  limits.max_batch_yaw = std::numeric_limits<double>::quiet_NaN();
  test_bad_limit(limits, "NaN yaw");
  limits = {};
  limits.max_birth_yaw = 4.0;
  test_bad_limit(limits, "invalid radian bound");
  limits = {};
  limits.max_batch_distance = -0.1;
  test_bad_limit(limits, "negative batch distance");
  limits = {};
  limits.max_birth_distance = 0.0;
  test_bad_limit(limits, "zero birth distance");
  limits = {};
  limits.required_batches = 1;
  test_bad_limit(limits, "requires independent repeat observations");
}
}  // namespace

int main()
{
  test_batches();
  test_evidence();
  test_consistency();
  test_configuration();
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
