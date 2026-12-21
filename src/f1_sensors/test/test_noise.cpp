#include <gtest/gtest.h>
#include <cmath>
#include "f1_sensors/noise.hpp"

using f1_sensors::NoisyChannel;
using f1_sensors::LocalGeodetic;

TEST(Noise, WhiteNoiseStatistics)
{
  NoisyChannel c(0.01, 0.0, 0.0, 1);
  const double dt = 0.01;
  double s = 0, s2 = 0;
  const int n = 200000;
  for (int i = 0; i < n; ++i) {double e = c.measure(1.0, dt) - 1.0; s += e; s2 += e * e;}
  const double mean = s / n, sd = std::sqrt(s2 / n - mean * mean);
  EXPECT_NEAR(mean, 0.0, 1e-3);  // ~4.5 erreurs-types (0.1 / sqrt(2e5))
  EXPECT_NEAR(sd, 0.1, 2e-3);  // 0.01 / sqrt(0.01)
}

TEST(Noise, BiasRandomWalkGrowsAsSqrtTime)
{
  // variance du biais après T secondes = K^2 T (moyenne sur plusieurs graines)
  const double K = 0.01, dt = 0.01, T = 100.0;
  double v = 0;
  const int runs = 400;
  for (int r = 0; r < runs; ++r) {
    NoisyChannel c(0.0, K, 0.0, 100 + r);
    for (int i = 0; i < static_cast<int>(T / dt); ++i) {c.measure(0.0, dt);}
    v += c.bias() * c.bias();
  }
  EXPECT_NEAR(v / runs, K * K * T, 0.25 * K * K * T);
}

TEST(Geodesy, RoundTripCentimetric)
{
  LocalGeodetic g{45.6156, 9.2811, 162.0};
  double lat, lon, x, y;
  g.to_geodetic(1234.5, -2345.6, lat, lon);
  g.to_local(lat, lon, x, y);
  EXPECT_NEAR(x, 1234.5, 1e-6);
  EXPECT_NEAR(y, -2345.6, 1e-6);
  EXPECT_GT(lat, 45.59);
  EXPECT_LT(lat, 45.62);
}
