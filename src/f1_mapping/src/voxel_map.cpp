#include "f1_mapping/voxel_map.hpp"

#include <fstream>
#include <sstream>

namespace f1_mapping
{

std::uint64_t VoxelMap::key(const Point & p) const
{
  auto q = [this](float v) {
      return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / leaf_)) + (1 << 20)) & 0x1FFFFF;
    };
  return (q(p.x) << 42) | (q(p.y) << 21) | q(p.z);
}

void VoxelMap::insert(const Point & p)
{
  Acc & a = cells_[key(p)];
  a.x += p.x; a.y += p.y; a.z += p.z; a.i += p.intensity; ++a.n;
}

std::vector<Point> VoxelMap::points() const
{
  std::vector<Point> out;
  out.reserve(cells_.size());
  for (const auto & [k, a] : cells_) {
    const double n = a.n;
    out.push_back({float(a.x / n), float(a.y / n), float(a.z / n), float(a.i / n)});
  }
  return out;
}

bool VoxelMap::save_pcd(const std::string & path) const
{
  const auto pts = points();
  std::ofstream f(path, std::ios::binary);
  if (!f) {return false;}
  f << "# .PCD v0.7 - carte LiDAR F1 twin\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
    << "COUNT 1 1 1 1\nWIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << pts.size()
    << "\nDATA binary\n";
  f.write(reinterpret_cast<const char *>(pts.data()), static_cast<std::streamsize>(pts.size() * sizeof(Point)));
  return static_cast<bool>(f);
}

std::vector<Point> VoxelMap::load_pcd(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  std::string line;
  std::size_t n = 0;
  while (std::getline(f, line)) {
    if (line.rfind("POINTS", 0) == 0) {std::istringstream(line.substr(6)) >> n;}
    if (line.rfind("DATA", 0) == 0) {break;}
  }
  std::vector<Point> pts(n);
  f.read(reinterpret_cast<char *>(pts.data()), static_cast<std::streamsize>(n * sizeof(Point)));
  pts.resize(static_cast<std::size_t>(f.gcount()) / sizeof(Point));
  return pts;
}

}  // namespace f1_mapping
