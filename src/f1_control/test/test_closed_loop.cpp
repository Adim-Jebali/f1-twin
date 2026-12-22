// Test en boucle fermée, sans ROS : modèle F1 calibré + pure pursuit sur la raceline de Monza.
// Vérifie qu'un tour complet est bouclé sans sortie de la raceline, et affiche le temps au tour.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "f1_control/pure_pursuit.hpp"
#include "f1_dynamics/vehicle_model.hpp"

namespace
{
f1_dynamics::VehicleParams calibrated()
{
  // Valeurs de config/f1_monza_calibrated.yaml (VER Monza 2025 Q, OpenF1)
  f1_dynamics::VehicleParams p;
  p.mu = 2.2918;
  p.cla = 3.3641;
  p.cda = 1.3186;
  p.power_max = 709708.4;
  p.brake_scale = 0.5045;
  p.traction_scale = 1.4712;
  return p;
}

struct LapResult
{
  bool completed{false};
  double time{0.0}, max_dev{0.0}, mean_dev{0.0}, s_max_dev{0.0};
};

LapResult run_lap(double speed_scale)
{
  using f1_control::Raceline;
  const char * rl = std::getenv("RACELINE");  // surcharge : autre trajectoire (ex. temps minimal)
  const Raceline line = Raceline::from_csv(rl ? rl : RACELINE_CSV);
  f1_control::PurePursuitParams pp;
  pp.speed_scale = speed_scale;
  // Surcharges pour le réglage : PP_LA_MIN, PP_LA_GAIN, PP_STEER_GAIN
  if (const char * e = std::getenv("PP_LA_MIN")) {pp.lookahead_min = std::atof(e);}
  if (const char * e = std::getenv("PP_LA_GAIN")) {pp.lookahead_gain = std::atof(e);}
  if (const char * e = std::getenv("PP_STEER_GAIN")) {pp.steer_gain = std::atof(e);}
  f1_control::PurePursuit ctrl(line, pp);
  const f1_dynamics::VehicleModel model(calibrated());

  const auto & p0 = line.points().front();
  f1_dynamics::State s{p0.x, p0.y, p0.psi, speed_scale * p0.v, 0, 0, 0};
  const double dt_ctrl = 0.01, dt_sim = 0.001;
  LapResult r;
  std::size_t last = 0;
  double dev_sum = 0.0;
  long n_dev = 0;
  for (double t = 0.0; t < 150.0; t += dt_ctrl) {
    const auto c = ctrl.compute({s[0], s[1], s[2], s[3], s[6]}, dt_ctrl);
    const f1_dynamics::Input u{c.steer_rate, c.throttle_brake, false};
    for (int k = 0; k < 10; ++k) {s = model.step_rk4(s, u, dt_sim);}
    const auto & q = line.points()[c.idx];
    const double dev = std::hypot(s[0] - q.x, s[1] - q.y);
    if (dev > r.max_dev) {r.max_dev = dev; r.s_max_dev = q.s;}
    dev_sum += dev; ++n_dev;
    if (t > 5.0 && last > line.points().size() * 9 / 10 && c.idx < line.points().size() / 10) {
      r.completed = true;
      r.time = t;
      break;
    }
    last = c.idx;
    if (!std::isfinite(s[0]) || dev > 15.0) {break;}
  }
  r.mean_dev = dev_sum / std::max(1L, n_dev);
  return r;
}
}  // namespace

TEST(ClosedLoop, PurePursuitCompletesMonzaLap)
{
  const char * ss = std::getenv("SPEED_SCALE");
  const LapResult r = run_lap(ss ? std::atof(ss) : 0.9);
  std::printf("[pure pursuit 90 %%] tour %.3f s, écart raceline moyen %.2f m, max %.2f m à s = %.0f m\n",
    r.time, r.mean_dev, r.max_dev, r.s_max_dev);
  ASSERT_TRUE(r.completed);
  EXPECT_LT(r.max_dev, 4.0);  // reste sur la piste (demi-largeur ~5-6 m)
  EXPECT_LT(r.time, 95.0);
}
