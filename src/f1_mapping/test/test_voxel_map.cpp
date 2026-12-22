#include <gtest/gtest.h>

#include <cstdio>

#include "f1_mapping/voxel_map.hpp"

TEST(VoxelMap, MergesPointsInSameVoxelAndRoundTripsPcd)
{
  f1_mapping::VoxelMap m(0.5);
  m.insert({0.1f, 0.1f, 0.1f, 1.0f});
  m.insert({0.3f, 0.3f, 0.3f, 0.0f});   // même voxel : moyenne
  m.insert({-0.1f, 0.1f, 0.1f, 1.0f});  // voxel voisin (indice négatif)
  ASSERT_EQ(m.size(), 2u);
  const std::string path = "/tmp/f1_voxel_test.pcd";
  ASSERT_TRUE(m.save_pcd(path));
  const auto pts = f1_mapping::VoxelMap::load_pcd(path);
  ASSERT_EQ(pts.size(), 2u);
  bool found = false;
  for (const auto & p : pts) {
    if (std::abs(p.x - 0.2f) < 1e-6f) {found = true; EXPECT_NEAR(p.intensity, 0.5f, 1e-6f);}
  }
  EXPECT_TRUE(found);
  std::remove(path.c_str());
}
