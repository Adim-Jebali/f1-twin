// Test en boucle fermée, sans ROS : modèle F1 calibré + pure pursuit sur la raceline de Monza.
// Vérifie qu'un tour complet est bouclé sans sortie de la raceline, et affiche le temps au tour.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <type_traits>
#include <cstdio>
#include <cstdlib>

#include "f1_control/pure_pursuit.hpp"
#include "f1_control/mpc.hpp"
#ifdef F1_HAS_POLICY
#include "f1_control/policy.hpp"
#endif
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

void tune(f1_control::PurePursuitParams & pp)
{
  if (const char * e = std::getenv("PP_LA_MIN")) {pp.lookahead_min = std::atof(e);}
  if (const char * e = std::getenv("PP_LA_GAIN")) {pp.lookahead_gain = std::atof(e);}
  if (const char * e = std::getenv("PP_STEER_GAIN")) {pp.steer_gain = std::atof(e);}
}

void tune(f1_control::MpcParams & p)
{
  if (const char * e = std::getenv("MPC_QEY")) {p.q_ey = std::atof(e);}
  if (const char * e = std::getenv("MPC_QEPSI")) {p.q_epsi = std::atof(e);}
  if (const char * e = std::getenv("MPC_RU")) {p.r_u = std::atof(e);}
  if (const char * e = std::getenv("MPC_RD")) {p.r_delta = std::atof(e);}
  if (const char * e = std::getenv("MPC_QR")) {p.q_r = std::atof(e);}
  if (const char * e = std::getenv("MPC_KP")) {p.kp_speed = std::atof(e);}
  if (const char * e = std::getenv("MPC_BP")) {p.brake_preview = std::atof(e);}
  if (const char * e = std::getenv("MPC_AG")) {p.accel_gain = std::atof(e);}
  if (const char * e = std::getenv("MPC_INV")) {p.inverse_longitudinal = std::atoi(e) != 0;}
  if (const char * e = std::getenv("MPC_FM")) {p.friction_margin = std::atof(e);}
  if (const char * e = std::getenv("MPC_CS")) {p.stiffness_scale = std::atof(e);}
}

f1_dynamics::VehicleParams mintime()
{
  // Valeurs de f1_dynamics/config/f1_monza_mintime.yaml (calibrage OCP temps minimal, 22/12)
  f1_dynamics::VehicleParams p;
  p.mu = 2.1823;
  p.cla = 3.221;
  p.cda = 1.018;
  p.power_max = 674732.4;
  p.brake_scale = 0.55;
  p.traction_scale = 1.4932;
  return p;
}

struct LapResult
{
  bool completed{false};
  double time{0.0}, max_dev{0.0}, mean_dev{0.0}, s_max_dev{0.0};
};

template<class Ctrl, class Params>
LapResult run_lap_with(double speed_scale, const std::string & csv, const f1_dynamics::VehicleParams & vp)
{
  using f1_control::Raceline;
  const char * rl = std::getenv("RACELINE");  // surcharge : autre trajectoire (ex. temps minimal)
  const Raceline line = Raceline::from_csv(rl ? rl : csv);
  Params pp;
  pp.speed_scale = speed_scale;
  if constexpr (std::is_same_v<Params, f1_control::MpcParams>) {pp.mu = vp.mu; pp.cla = vp.cla;}
  // Surcharges pour le réglage : PP_LA_MIN, PP_LA_GAIN, PP_STEER_GAIN
  tune(pp);
  Ctrl ctrl(line, pp);
  const f1_dynamics::VehicleModel model(vp);

  const auto & p0 = line.points().front();
  f1_dynamics::State s{p0.x, p0.y, p0.psi, speed_scale * p0.v, 0, 0, 0};
  const double dt_ctrl = 0.01, dt_sim = 0.001;
  LapResult r;
  std::size_t last = 0;
  double dev_sum = 0.0;
  long n_dev = 0;
  for (double t = 0.0; t < 150.0; t += dt_ctrl) {
    const auto c = ctrl.compute({s[0], s[1], s[2], s[3], s[6], s[4], s[5]}, dt_ctrl);
    const f1_dynamics::Input u{c.steer_rate, c.throttle_brake, false};
    for (int k = 0; k < 10; ++k) {s = model.step_rk4(s, u, dt_sim);}
    const auto & q = line.points()[c.idx];
    // écart latéral (cross-track) : projection sur la normale de la référence, insensible au pas d'échantillonnage
    const double dev = std::abs(-std::sin(q.psi) * (s[0] - q.x) + std::cos(q.psi) * (s[1] - q.y));
    if (dev > r.max_dev) {r.max_dev = dev; r.s_max_dev = q.s;}
    dev_sum += dev; ++n_dev;
    if (std::getenv("CL_LOG") && std::fmod(t, 0.1) < dt_ctrl) {
      std::printf("LOG %.1f s=%.0f v=%.1f vref=%.1f vline=%.1f dev=%.2f delta=%.3f dref=%.3f thr=%.2f vy=%.2f r=%.3f\n",
        t, q.s, s[3], c.v_ref, q.v, dev, s[6], c.delta_ref, c.throttle_brake, s[4], s[5]);
    }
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
LapResult run_lap(double sc)
{
  return run_lap_with<f1_control::PurePursuit, f1_control::PurePursuitParams>(sc, RACELINE_CSV, calibrated());
}
}  // namespace

#ifdef F1_HAS_POLICY
// Politique apprise (clonage DAgger du MPC, ou SAC) inférée par ONNX Runtime, dans la même boucle que le MPC
TEST(ClosedLoop, LearnedPolicyCompletesMonzaLap)
{
  const char * path = std::getenv("POLICY_ONNX");
  const std::string onnx = path ? path : POLICY_ONNX_DEFAULT;
  if (FILE * f = std::fopen(onnx.c_str(), "rb")) {std::fclose(f);} else {GTEST_SKIP() << "pas de modèle " << onnx;}
  const f1_control::Raceline line = f1_control::Raceline::from_csv(RACELINE_MINTIME_CSV);
  f1_control::Policy pol(line, onnx);
  const f1_dynamics::VehicleModel model(mintime());
  const auto & p0 = line.points().front();
  f1_dynamics::State s{p0.x, p0.y, p0.psi, p0.v, 0, 0, 0};
  std::size_t last = 0;
  double t = 0.0, max_dev = 0.0;
  bool done = false;
  for (; t < 150.0; t += 0.01) {
    const auto c = pol.compute({s[0], s[1], s[2], s[3], s[6], s[4], s[5]}, 0.01);
    for (int k = 0; k < 10; ++k) {s = model.step_rk4(s, {c.steer_rate, c.throttle_brake, false}, 0.001);}
    const auto & q = line.points()[c.idx];
    max_dev = std::max(max_dev, std::abs(-std::sin(q.psi) * (s[0] - q.x) + std::cos(q.psi) * (s[1] - q.y)));
    if (t > 5.0 && last > line.points().size() * 9 / 10 && c.idx < line.points().size() / 10) {done = true; break;}
    last = c.idx;
    if (max_dev > 15.0) {break;}
  }
  std::printf("[politique ONNX] tour %.3f s, écart max %.2f m\n", t, max_dev);
  ASSERT_TRUE(done);
  EXPECT_LT(max_dev, 4.0);
}
#endif

TEST(ClosedLoop, MpcCompletesMonzaLapAtFullSpeed)
{
  const char * ss = std::getenv("SPEED_SCALE");
  const LapResult r = run_lap_with<f1_control::Mpc, f1_control::MpcParams>(
    ss ? std::atof(ss) : 1.0, RACELINE_MINTIME_CSV, mintime());
  std::printf("[MPC] tour %.3f s, écart raceline moyen %.2f m, max %.2f m à s = %.0f m\n",
    r.time, r.mean_dev, r.max_dev, r.s_max_dev);
  ASSERT_TRUE(r.completed);
  EXPECT_LT(r.max_dev, 3.0);
}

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
