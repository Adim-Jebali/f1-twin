#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <random>

#include "f1_localization/scan_matcher.hpp"

// Couloir de piste : deux murs parallèles avec des poteaux (structure le long de l'axe), comme une ligne droite
TEST(ScanMatcher, RecoversOffsetOnTrackLikeScene)
{
  std::vector<Eigen::Vector2f> map;
  for (float x = -100; x < 100; x += 0.2f) {
    map.emplace_back(x, 7.5f);
    map.emplace_back(x, -7.5f);
  }
  for (float x = -100; x < 100; x += 13.f) {
    for (float a = 0; a < 6.28f; a += 0.3f) {map.emplace_back(x + 0.3f * std::cos(a), 9.f + 0.3f * std::sin(a));}
  }
  f1_localization::ScanMatcher sm(map, 1.0);
  // vraie pose (2, -0.5, 0.03) ; scan = points de carte dans le repère véhicule, avec bruit 2 cm
  const double tx = 2.0, ty = -0.5, tp = 0.03;
  std::mt19937 rng(1);
  std::normal_distribution<float> nz(0.f, 0.02f);
  std::vector<Eigen::Vector2f> scan;
  for (std::size_t k = 0; k < map.size(); k += 3) {
    const double dx = map[k].x() - tx, dy = map[k].y() - ty;
    if (std::hypot(dx, dy) > 60) {continue;}
    scan.emplace_back(std::cos(tp) * dx + std::sin(tp) * dy + nz(rng), -std::sin(tp) * dx + std::cos(tp) * dy + nz(rng));
  }
  const auto r = sm.match(scan, tx + 0.4, ty - 0.3, tp - 0.01);  // a priori EKF décalé de 0,5 m et 0,6°
  std::printf("x %.3f y %.3f psi %.4f rmse %.3f inl %.2f it %d\n", r.x, r.y, r.psi, r.rmse, r.inlier_ratio, r.iterations);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.x, tx, 0.05);
  EXPECT_NEAR(r.y, ty, 0.05);
  EXPECT_NEAR(r.psi, tp, 0.002);
}
