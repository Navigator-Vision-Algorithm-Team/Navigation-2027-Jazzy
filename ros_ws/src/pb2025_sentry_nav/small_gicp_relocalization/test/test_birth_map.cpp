#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include "small_gicp_relocalization/birth_map.hpp"

namespace
{
using small_gicp_relocalization::BirthMap;

class BirthMapTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto name = "birth-map-test-" + std::to_string(std::random_device{}());
    directory = std::filesystem::temp_directory_path() / name;
    owns_directory = std::filesystem::create_directory(directory);
    ASSERT_TRUE(owns_directory);
    prior = (directory / "arena.pcd").string();
    document = YAML::Load(R"(
pcd: arena.pcd
map_from_pcd:
  translation: [1, -2, 0.1]
  quaternion_xyzw: [0, 0, 0.7071068, 0.7071068]
birth_pose: [0.4, 0.5, -1.57079632679]
structures:
  - {name: wall, min: [0, 0, 0], max: [1, 3, 1]}
  - {name: pillar, min: [2, 2, 0], max: [3, 3, 2]}
)");
  }

  void TearDown() override
  {
    if (owns_directory) {
      std::filesystem::remove(prior + ".birth.yaml");
      std::filesystem::remove(directory);
    }
  }

  BirthMap load()
  {
    std::ofstream output(prior + ".birth.yaml");
    output << document;
    output.close();
    return BirthMap::load(prior);
  }

  YAML::Node document;
  std::filesystem::path directory;
  std::string prior;
  bool owns_directory{false};
};

TEST_F(BirthMapTest, TransformsPcdAndChassisIndependently)
{
  const auto config = load();
  EXPECT_TRUE((config.map_from_pcd * Eigen::Vector3d::UnitX())
                .isApprox(Eigen::Vector3d(1, -1, 0.1), 1e-6));
  EXPECT_TRUE((config.map_from_birth_base * Eigen::Vector3d::UnitX())
                .isApprox(Eigen::Vector3d(0.4, -0.5, 0), 1e-6));
  const Eigen::Isometry3d pcd_from_birth =
    config.map_from_pcd.inverse() * config.map_from_birth_base;
  EXPECT_TRUE((pcd_from_birth * Eigen::Vector3d::UnitX())
                .isApprox(Eigen::Vector3d(1.5, 0.6, -0.1), 1e-6));
  EXPECT_TRUE((config.map_from_pcd * pcd_from_birth).matrix().isApprox(
    config.map_from_birth_base.matrix(), 1e-6));
}

TEST_F(BirthMapTest, ClassifiesPointsInMapCoordinates)
{
  const auto config = load();
  ASSERT_EQ(config.structures.size(), 2u);
  EXPECT_EQ(config.structures[1].name, "pillar");
  EXPECT_EQ(config.structureIndex(Eigen::Vector3d(0, 0, 0)), 0);
  EXPECT_EQ(config.structureIndex(Eigen::Vector3d(3, 3, 2)), 1);
  EXPECT_EQ(config.structureIndex(Eigen::Vector3d(1.5, 2, 0.5)), -1);
  EXPECT_EQ(config.structureIndex(Eigen::Vector3d(0, 0, 3)), -1);
  EXPECT_EQ(config.structureIndex(Eigen::Vector3d(std::nan(""), 0, 0)), -1);
}

TEST_F(BirthMapTest, RequiresSidecarBoundToPriorFilename)
{
  EXPECT_THROW(BirthMap::load(prior), std::runtime_error);
  document["pcd"] = "wrong.pcd";
  EXPECT_THROW(load(), std::runtime_error);
  document.remove("pcd");
  EXPECT_THROW(load(), std::runtime_error);
}

TEST_F(BirthMapTest, RejectsMissingOrMalformedTransforms)
{
  const YAML::Node original = YAML::Clone(document);
  document.remove("map_from_pcd");
  EXPECT_THROW(load(), std::runtime_error);
  document = YAML::Clone(original);
  document["map_from_pcd"]["translation"] = YAML::Load("[1, 2]");
  EXPECT_THROW(load(), std::runtime_error);
  document["map_from_pcd"]["translation"] = YAML::Load("[0, 0, .inf]");
  EXPECT_THROW(load(), std::runtime_error);
  document = YAML::Clone(original);
  for (const auto * values : {"[0, 0, 0, 0]", "[0, 0, 0, 2]", "[0, 0, .nan, 1]"}) {
    document["map_from_pcd"]["quaternion_xyzw"] = YAML::Load(values);
    EXPECT_THROW(load(), std::runtime_error);
  }
  document = YAML::Clone(original);
  document.remove("birth_pose");
  EXPECT_THROW(load(), std::runtime_error);
  document["birth_pose"] = YAML::Load("[.inf, 0, 0]");
  EXPECT_THROW(load(), std::runtime_error);
}

TEST_F(BirthMapTest, RejectsAmbiguousOrInsufficientStructures)
{
  const YAML::Node original = YAML::Clone(document);
  document["structures"][1]["name"] = "wall";
  EXPECT_THROW(load(), std::runtime_error);
  document["structures"][1]["name"] = " ";
  EXPECT_THROW(load(), std::runtime_error);
  document = YAML::Clone(original);
  document["structures"][1]["min"] = YAML::Load("[1, 2, 0]");
  EXPECT_THROW(load(), std::runtime_error);
  document["structures"][1]["min"] = YAML::Load("[0.5, 2, 0]");
  EXPECT_THROW(load(), std::runtime_error);
  document["structures"][1]["min"] = YAML::Load("[2, 2, 2]");
  EXPECT_THROW(load(), std::runtime_error);
  document["structures"][1]["min"] = YAML::Load("[2, 2, 3]");
  EXPECT_THROW(load(), std::runtime_error);
  document["structures"].remove(1);
  EXPECT_THROW(load(), std::runtime_error);
}
}  // namespace
