#ifndef SMALL_GICP_RELOCALIZATION__BIRTH_MAP_HPP_
#define SMALL_GICP_RELOCALIZATION__BIRTH_MAP_HPP_

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace small_gicp_relocalization
{
struct BirthStructure
{
  std::string name;
  Eigen::Vector3d min;
  Eigen::Vector3d max;
};

struct BirthMap
{
  // 一份标定描述建图时的点云原点，另一份描述开赛时底盘停在哪。
  Eigen::Isometry3d map_from_pcd{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d map_from_birth_base{Eigen::Isometry3d::Identity()};
  std::vector<BirthStructure> structures;

  static BirthMap load(const std::string & prior_pcd_file)
  {
    const std::string sidecar = prior_pcd_file + ".birth.yaml";
    try {
      const auto document = YAML::LoadFile(sidecar);
      const auto separator = prior_pcd_file.find_last_of("/\\");
      const auto filename = prior_pcd_file.substr(
        separator == std::string::npos ? 0 : separator + 1);
      if (filename.empty() || document["pcd"].as<std::string>() != filename) {
        throw std::runtime_error("pcd must match the prior PCD filename");
      }

      BirthMap result;
      const auto calibration = document["map_from_pcd"];
      result.map_from_pcd.translation() = readVector<3>(calibration, "translation");
      const auto xyzw = readVector<4>(calibration, "quaternion_xyzw");
      Eigen::Quaterniond rotation(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
      if (std::abs(rotation.norm() - 1.0) > 1e-3) {
        throw std::runtime_error("map_from_pcd.quaternion_xyzw must be a unit quaternion");
      }
      result.map_from_pcd.linear() = rotation.normalized().toRotationMatrix();

      const auto pose = readVector<3>(document, "birth_pose");
      result.map_from_birth_base.translation() = Eigen::Vector3d(pose.x(), pose.y(), 0.0);
      result.map_from_birth_base.linear() =
        Eigen::AngleAxisd(pose.z(), Eigen::Vector3d::UnitZ()).toRotationMatrix();

      const auto regions = document["structures"];
      if (!regions.IsSequence() || regions.size() < 2) {
        throw std::runtime_error("at least two fixed structures are required");
      }
      for (const auto & region : regions) {
        const BirthStructure box{
          region["name"].as<std::string>(), readVector<3>(region, "min"),
          readVector<3>(region, "max")};
        if (box.name.find_first_not_of(" \t\n\r") == std::string::npos ||
          (box.min.array() >= box.max.array()).any())
        {
          throw std::runtime_error("each structure needs a name and min < max on all axes");
        }
        for (const auto & other : result.structures) {
          if (box.name == other.name) {
            throw std::runtime_error("duplicate structure name: " + box.name);
          }
          // 边界也算在框内。两个框贴在一起，同一个点就会落进两个框。
          if ((box.min.array() <= other.max.array()).all() &&
            (other.min.array() <= box.max.array()).all())
          {
            throw std::runtime_error("overlapping structures: " + box.name + " and " + other.name);
          }
        }
        result.structures.push_back(box);
      }
      return result;
    } catch (const std::exception & error) {
      throw std::runtime_error(sidecar + ": " + error.what());
    }
  }

  int structureIndex(const Eigen::Vector3d & map_point) const
  {
    for (std::size_t i = 0; i < structures.size(); ++i) {
      const auto & box = structures[i];
      if ((map_point.array() >= box.min.array()).all() &&
        (map_point.array() <= box.max.array()).all())
      {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

private:
  template <int Size>
  static Eigen::Matrix<double, Size, 1> readVector(const YAML::Node & parent, const char * field)
  {
    const auto values = parent[field];
    if (!values.IsSequence() || values.size() != Size) {
      throw std::runtime_error(std::string(field) + " must contain " + std::to_string(Size) +
                               " numbers");
    }
    Eigen::Matrix<double, Size, 1> result;
    for (int i = 0; i < Size; ++i) {
      result[i] = values[i].as<double>();
    }
    if (!result.allFinite()) {
      throw std::runtime_error(std::string(field) + " must contain finite numbers");
    }
    return result;
  }
};
}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__BIRTH_MAP_HPP_
