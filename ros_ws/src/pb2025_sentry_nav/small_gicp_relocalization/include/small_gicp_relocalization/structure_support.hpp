// SPDX-License-Identifier: Apache-2.0

#ifndef SMALL_GICP_RELOCALIZATION__STRUCTURE_SUPPORT_HPP_
#define SMALL_GICP_RELOCALIZATION__STRUCTURE_SUPPORT_HPP_

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "small_gicp/ann/traits.hpp"
#include "small_gicp/points/traits.hpp"
#include "small_gicp_relocalization/birth_map.hpp"

namespace small_gicp_relocalization
{
// 多束激光打到同一个地图点只计一次，避免一小块墙面贡献过多匹配点。
template <typename Source, typename Target, typename Tree>
std::size_t countMatchedStructures(
  const Source & source, const Eigen::Isometry3d & map_from_source, const Target & target,
  const Tree & tree, const BirthMap & birth_map, double max_squared_distance,
  std::size_t min_inliers_per_structure)
{
  const auto target_size = small_gicp::traits::size(target);
  if (target_size == 0 || min_inliers_per_structure == 0 || birth_map.structures.empty() ||
    !(max_squared_distance > 0.0 && std::isfinite(max_squared_distance)) ||
    !map_from_source.matrix().allFinite())
  {
    return 0;
  }

  std::vector<bool> matched(target_size, false);
  std::vector<std::size_t> counts(birth_map.structures.size(), 0);
  for (std::size_t i = 0; i < small_gicp::traits::size(source); ++i) {
    const Eigen::Vector4d query = map_from_source * small_gicp::traits::point(source, i);
    if (!query.allFinite()) {
      continue;
    }
    std::size_t index;
    double squared_distance;
    if (small_gicp::traits::nearest_neighbor_search(tree, query, &index, &squared_distance) == 0 ||
      !(squared_distance <= max_squared_distance) || matched[index])
    {
      continue;
    }
    matched[index] = true;
    const Eigen::Vector3d map_point = small_gicp::traits::point(target, index).template head<3>();
    const int region = birth_map.structureIndex(map_point);
    if (region >= 0) {
      ++counts[static_cast<std::size_t>(region)];
    }
  }
  return std::count_if(counts.begin(), counts.end(), [min_inliers_per_structure](std::size_t n) {
    return n >= min_inliers_per_structure;
  });
}

}  // namespace small_gicp_relocalization
#endif  // SMALL_GICP_RELOCALIZATION__STRUCTURE_SUPPORT_HPP_
