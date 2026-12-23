// libf1_gym : environnement d'apprentissage en C (ctypes), construit sur le MÊME modèle dynamique (f1_dynamics)
// et le MÊME MPC que le jumeau. Sert à générer les démonstrations (clonage du MPC, bruit DART) et au SAC.
// Pas de contrôle : 10 ms (100 Hz, comme le nœud controller), 10 sous-pas RK4 de 1 ms.
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <random>

#include "f1_control/mpc.hpp"
#include "f1_control/policy_features.hpp"
#include "f1_dynamics/vehicle_model.hpp"

namespace
{
struct Env
{
  std::array<double, 4> noise{{0, 0, 0, 0}};
  f1_control::Raceline line;
  f1_dynamics::VehicleModel model;
  f1_dynamics::VehicleParams nominal;
  f1_control::MpcParams mp;
  std::unique_ptr<f1_control::Mpc> mpc;
  f1_dynamics::State s{};
  std::size_t idx{0}, start_idx{0};
  long hint{-1};
  double t{0}, progress{0}, lap_time{-1};
  bool passed_half{false};
  std::mt19937 rng{0};
  Env(const char * csv, const f1_dynamics::VehicleParams & vp)
  : line(f1_control::Raceline::from_csv(csv)), model(vp), nominal(vp) {}
};

f1_control::VehicleSnapshot snap(const f1_dynamics::State & s)
{
  return {s[0], s[1], s[2], s[3], s[6], s[4], s[5]};
}
}  // namespace

extern "C" {

// params : [mu, cla, cda, power_max, brake_scale, traction_scale]
void * f1g_create(const char * csv, const double * params)
{
  f1_dynamics::VehicleParams vp;
  vp.mu = params[0]; vp.cla = params[1]; vp.cda = params[2];
  vp.power_max = params[3]; vp.brake_scale = params[4]; vp.traction_scale = params[5];
  auto * e = new Env(csv, vp);
  e->mp.mu = vp.mu; e->mp.cla = vp.cla; e->mp.cda = vp.cda; e->mp.power_max = vp.power_max;
  e->mp.brake_scale = vp.brake_scale;
  e->mpc = std::make_unique<f1_control::Mpc>(e->line, e->mp);
  return e;
}

// réglages MPC : [friction_margin, q_ey, accel_gain, brake_preview, stiffness_scale, zone_scale x6]
void f1g_set_mpc(void * h, const double * p)
{
  auto * e = static_cast<Env *>(h);
  e->mp.friction_margin = p[0]; e->mp.q_ey = p[1]; e->mp.accel_gain = p[2]; e->mp.brake_preview = p[3];
  e->mp.stiffness_scale = p[4];
  for (int k = 0; k < 6; ++k) {e->mp.zone_scale[k] = p[5 + k];}
  e->mpc = std::make_unique<f1_control::Mpc>(e->line, e->mp);
}

// perturbation du véhicule simulé seulement (le MPC garde son modèle nominal) : robustesse
// p = [échelle mu, échelle masse, échelle CdA, échelle ClA, vent x, vent y]
void f1g_perturb(void * h, const double * p)
{
  auto * e = static_cast<Env *>(h);
  auto vp = e->nominal;  // toujours relatif au véhicule nominal (pas de cumul)
  vp.mu *= p[0]; vp.mass *= p[1]; vp.cda *= p[2]; vp.cla *= p[3]; vp.wind_x = p[4]; vp.wind_y = p[5];
  e->model = f1_dynamics::VehicleModel(vp);
}

// réglage de la voiture (choisi avant le tour) : [équilibre aéro avant, répartition de freinage avant] ;
// le MPC reçoit le même équilibre aéro (il connaît le réglage de sa voiture)
void f1g_set_setup(void * h, const double * p)
{
  auto * e = static_cast<Env *>(h);
  e->nominal.aero_balance_front = p[0]; e->nominal.brake_bias_front = p[1];
  e->model = f1_dynamics::VehicleModel(e->nominal);
  e->mp.balance_front = p[0];
  e->mpc = std::make_unique<f1_control::Mpc>(e->line, e->mp);
}

// état brut [x, y, psi, vx, vy, r, delta] (pour des contrôleurs externes, ex. prototype MPCC)
void f1g_state(void * h, double * out)
{
  auto * e = static_cast<Env *>(h);
  for (int k = 0; k < 7; ++k) {out[k] = e->s[k];}
}

// estimation d'adhérence en ligne : [actif, oubli, plancher, plafond] ; retourne mu_estimé/mu_modèle via f1g_mu_ratio
void f1g_set_adapt(void * h, const double * p)
{
  auto * e = static_cast<Env *>(h);
  e->mp.mu_est = p[0] > 0.5; e->mp.mu_est_forget = p[1]; e->mp.mu_est_floor = p[2]; e->mp.mu_est_ceil = p[3];
  e->mpc = std::make_unique<f1_control::Mpc>(e->line, e->mp);
}
// bruit d'état pour le contrôleur : [sigma vx, sigma vy, biais vx, sigma r]
void f1g_set_noise(void * h, const double * p) {auto * e = static_cast<Env *>(h); for (int k = 0; k < 4; ++k) {e->noise[k] = p[k];}}
double f1g_mu_ratio(void * h) {return static_cast<Env *>(h)->mpc->mu_ratio();}

void f1g_destroy(void * h) {delete static_cast<Env *>(h);}

int f1g_obs_dim() {return f1_control::kObsDim;}

// départ en un point aléatoire de la piste (ou s0 >= 0), à vitesse_ref * speed_scale, avec décalage latéral ey0
void f1g_reset(void * h, unsigned seed, double s0, double speed_scale, double ey0, double epsi0)
{
  auto * e = static_cast<Env *>(h);
  e->rng.seed(seed);
  const auto & pts = e->line.points();
  std::size_t i = 0;
  if (s0 < 0) {
    i = std::uniform_int_distribution<std::size_t>(0, pts.size() - 1)(e->rng);
  } else {
    while (i + 1 < pts.size() && pts[i].s < s0) {++i;}
  }
  const auto & p = pts[i];
  e->s = {p.x - std::sin(p.psi) * ey0, p.y + std::cos(p.psi) * ey0, p.psi + epsi0, speed_scale * p.v, 0, p.v * p.kappa * 0.0, 0};
  e->s[6] = 3.6 * p.kappa;  // braquage de régime établi approché
  e->idx = e->start_idx = i;
  e->hint = static_cast<long>(i);
  e->t = 0; e->progress = 0; e->lap_time = -1; e->passed_half = false;
  e->mpc->reset();
}

void f1g_obs(void * h, float * out)
{
  auto * e = static_cast<Env *>(h);
  const auto o = f1_control::policy_features(e->line, e->idx, snap(e->s));
  std::memcpy(out, o.data(), sizeof(float) * o.size());
}

// action de l'expert (MPC) à l'état courant, normalisée comme la politique
void f1g_expert(void * h, float * act)
{
  auto * e = static_cast<Env *>(h);
  auto sn = snap(e->s);
  if (e->noise[0] > 0.0 || e->noise[1] > 0.0) {   // état bruité comme celui de l'EKF (mesuré en direct)
    std::normal_distribution<double> n01(0.0, 1.0);
    sn.vx += e->noise[2] + e->noise[0] * n01(e->rng); sn.vy += e->noise[1] * n01(e->rng); sn.r += e->noise[3] * n01(e->rng);
  }
  const auto c = e->mpc->compute(sn, 0.01);
  act[0] = float(c.steer_rate / e->mp.max_steer_rate);
  act[1] = float(c.throttle_brake);
}

// applique l'action pendant 10 ms ; info = [s parcouru, ey, v, t, lap_time] ; retourne 1 si épisode terminé
int f1g_step(void * h, const float * act, float * reward, double * info)
{
  auto * e = static_cast<Env *>(h);
  const f1_dynamics::Input u{std::clamp(double(act[0]), -1.0, 1.0) * e->mp.max_steer_rate,
    std::clamp(double(act[1]), -1.0, 1.0), false};
  for (int k = 0; k < 10; ++k) {e->s = e->model.step_rk4(e->s, u, 0.001);}
  e->t += 0.01;
  const auto & pts = e->line.points();
  const std::size_t prev = e->idx;
  e->idx = e->line.nearest(e->s[0], e->s[1], e->hint);
  e->hint = static_cast<long>(e->idx);
  double ds = pts[e->idx].s - pts[prev].s;
  if (ds < -0.5 * e->line.length()) {ds += e->line.length();}
  e->progress += ds;
  const auto & q = pts[e->idx];
  const double ey = -std::sin(q.psi) * (e->s[0] - q.x) + std::cos(q.psi) * (e->s[1] - q.y);
  // récompense : progression (m) moins pénalités d'écart, de commande brusque ; sortie de piste = -100
  const bool off = std::abs(ey) > 6.0 || !std::isfinite(e->s[0]) || std::abs(e->s[4]) > 15.0;
  *reward = float(ds - 0.02 * ey * ey - 0.05 * act[0] * act[0] - (off ? 100.0 : 0.0));
  if (e->progress > 0.5 * e->line.length()) {e->passed_half = true;}
  if (e->passed_half && e->progress >= e->line.length() && e->lap_time < 0) {e->lap_time = e->t;}
  info[0] = e->progress; info[1] = ey; info[2] = e->s[3]; info[3] = e->t; info[4] = e->lap_time;
  return off ? 1 : 0;
}

}  // extern "C"
