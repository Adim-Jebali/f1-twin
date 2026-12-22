#pragma once
// Carte de points par grille de voxels (un point moyen par voxel), sans dépendance externe.
// Clé de hachage 64 bits sur les indices entiers (21 bits signés par axe, ±100 km à 0,1 m).
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace f1_mapping
{

struct Point
{
  float x, y, z, intensity;
};

class VoxelMap
{
public:
  explicit VoxelMap(double leaf) : leaf_(leaf) {}
  void insert(const Point & p);
  std::vector<Point> points() const;
  std::size_t size() const {return cells_.size();}
  double leaf() const {return leaf_;}
  // PCD binaire (x y z intensity, float32), lisible par PCL, CloudCompare, RViz (via pcl_ros)
  bool save_pcd(const std::string & path) const;
  static std::vector<Point> load_pcd(const std::string & path);

private:
  struct Acc
  {
    double x{0}, y{0}, z{0}, i{0};
    std::uint32_t n{0};
  };
  std::uint64_t key(const Point & p) const;
  double leaf_;
  std::unordered_map<std::uint64_t, Acc> cells_;
};

}  // namespace f1_mapping
