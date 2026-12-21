#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "f1_track/track.hpp"

using f1_track::Track;
using f1_track::TrackPoint;

namespace
{
Track circle(double R = 100.0, int n = 400)
{
  std::vector<TrackPoint> pts;
  for (int i = 0; i < n; ++i) {
    const double th = 2.0 * M_PI * i / n;
    pts.push_back({R * th, R * std::cos(th), R * std::sin(th), 6.0, 5.0, 1.0 / R, 0.0});
  }
  return Track(pts);
}
}  // namespace

TEST(Track, CircleLength)
{
  const Track t = circle();
  EXPECT_NEAR(t.length(), 2.0 * M_PI * 100.0, 0.1);
}

TEST(Track, ProjectionSignAndAbscissa)
{
  const Track t = circle();
  // Sens trigonométrique : l'intérieur du cercle est à gauche (ey > 0).
  const auto in = t.project(95.0 * std::cos(1.0), 95.0 * std::sin(1.0), 1.0 + M_PI / 2);
  EXPECT_NEAR(in.ey, 5.0, 0.05);
  EXPECT_NEAR(in.s, 100.0, 0.5);
  EXPECT_NEAR(in.epsi, 0.0, 0.02);
  const auto out = t.project(105.0, 0.0, M_PI / 2);
  EXPECT_NEAR(out.ey, -5.0, 0.05);
}

TEST(Track, LocalSearchMatchesGlobal)
{
  const Track t = circle();
  const auto g = t.project(0.0, 99.0, M_PI);
  const auto l = t.project(0.0, 99.0, M_PI, static_cast<long>(g.idx) + 10, 30);
  EXPECT_NEAR(g.s, l.s, 1e-9);
}

TEST(Track, InterpolationWrapsAround)
{
  const Track t = circle();
  const auto p = t.at(t.length() + 50.0);
  EXPECT_NEAR(p.s, 50.0, 1e-9);
  EXPECT_NEAR(std::hypot(p.x, p.y), 100.0, 0.1);
}

TEST(Track, MonzaCsvIsConsistent)
{
  const Track t = Track::from_csv(std::string(TRACK_DATA_DIR) + "/monza.csv");
  EXPECT_NEAR(t.length(), 5793.0, 0.005 * 5793.0);  // longueur officielle à 0,5 % près
  for (const auto & p : t.points()) {
    EXPECT_GT(p.w_left, 2.0);
    EXPECT_GT(p.w_right, 2.0);
  }
}
