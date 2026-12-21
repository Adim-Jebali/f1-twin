#include <gtest/gtest.h>

#include <cmath>

#include "f1_dynamics/vehicle_model.hpp"

using f1_dynamics::Input;
using f1_dynamics::State;
using f1_dynamics::VehicleModel;
namespace idx = f1_dynamics;

namespace
{
State run(const VehicleModel & m, State s, const Input & u, double t, double dt = 1e-3)
{
  for (int i = 0; i < static_cast<int>(t / dt); ++i) {s = m.step_rk4(s, u, dt);}
  return s;
}
}  // namespace

TEST(VehicleModel, StraightLineAccelerationStaysStraight)
{
  VehicleModel m;
  const State s = run(m, State{0, 0, 0, 10.0, 0, 0, 0}, Input{0.0, 1.0}, 5.0);
  EXPECT_GT(s[idx::VX], 40.0);
  EXPECT_NEAR(s[idx::Y], 0.0, 1e-6);
  EXPECT_NEAR(s[idx::PSI], 0.0, 1e-9);
}

TEST(VehicleModel, TopSpeedIsPlausibleForMonzaTrim)
{
  // Vitesse de pointe : P = 0.5 rho CdA v^3 (+ roulement) -> autour de 340-370 km/h.
  VehicleModel m;
  const State s = run(m, State{0, 0, 0, 80.0, 0, 0, 0}, Input{0.0, 1.0}, 60.0, 2e-3);
  const double kmh = s[idx::VX] * 3.6;
  EXPECT_GT(kmh, 320.0);
  EXPECT_LT(kmh, 380.0);
}

TEST(VehicleModel, BrakingFrom300IsAeroAssisted)
{
  // Décélération initiale > 4 g grâce à l'appui.
  VehicleModel m;
  f1_dynamics::Forces f;
  m.derivatives(State{0, 0, 0, 300.0 / 3.6, 0, 0, 0}, Input{0.0, -1.0}, &f);
  EXPECT_LT(f.ax, -4.0 * 9.81);
}

TEST(VehicleModel, SteadyCorneringLateralAccelerationBounded)
{
  VehicleModel m;
  const auto & p = m.params();
  State s{0, 0, 0, 50.0, 0, 0, 0.05};
  s = run(m, s, Input{0.0, 0.25}, 3.0);
  f1_dynamics::Forces f;
  m.derivatives(s, Input{0.0, 0.25}, &f);
  const double v2 = s[idx::VX] * s[idx::VX];
  const double ay_max = p.mu * (9.81 + 0.5 * p.rho * p.cla * v2 / p.mass);
  EXPECT_LE(std::abs(f.ay), ay_max * 1.01);
  EXPECT_GT(s[idx::PSI], 0.1);  // braquage positif -> virage à gauche
}

TEST(VehicleModel, SteeringIsSaturated)
{
  VehicleModel m;
  const State s = run(m, State{0, 0, 0, 20.0, 0, 0, 0}, Input{10.0, 0.0}, 2.0);
  EXPECT_LE(s[idx::DELTA], m.params().max_steer + 1e-12);
}

TEST(VehicleModel, StandstillIsStable)
{
  VehicleModel m;
  const State s = run(m, State{0, 0, 0, 0, 0, 0, 0}, Input{0.0, 0.0}, 2.0);
  for (double v : s) {EXPECT_TRUE(std::isfinite(v));}
  EXPECT_NEAR(s[idx::VX], 0.0, 1e-3);
}

TEST(VehicleModel, BrakingAtStandstillDoesNotReverse)
{
  VehicleModel m;
  const State s = run(m, State{0, 0, 0, 5.0, 0, 0, 0}, Input{0.0, -1.0}, 3.0);
  EXPECT_GE(s[idx::VX], -1e-3);
  EXPECT_LT(s[idx::VX], 0.5);
  EXPECT_GT(s[idx::X], 0.0);
}
