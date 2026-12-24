// Prévision du dashboard : réutilise EN LECTURE SEULE le code du jumeau (MPC, politique ONNX, modèle dynamique).
// À partir de l'état courant, on simule en accéléré la boucle fermée « contrôleur + véhicule » sur 1,5 s.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

// Le mode hybride multiplie la vitesse visée par sqrt(adhérence estimée). Le contrôleur publie cette estimation ;
// on la recopie dans le MPC de prévision (membre privé grip_adapt_) au lieu de la réestimer à 5 Hz.
#include <Eigen/Dense>
#include <array>
#include <vector>
#include "f1_control/pure_pursuit.hpp"
#define private public
#include "f1_control/mpc.hpp"
#undef private
#include "f1_control/policy.hpp"
#include "f1_dynamics/vehicle_model.hpp"

using namespace f1_control;
struct Core
{
  Raceline line;
  Mpc mpc;
  f1_dynamics::VehicleModel model;
  std::unique_ptr<Policy> pol;
  std::string err;
  Core(const Raceline & l, const MpcParams & m, const f1_dynamics::VehicleParams & v) : line(l), mpc(l, m), model(v) {}
};

extern "C" {
// m : voir server.py (ordre identique) ; v : idem
void * dash_create(const char * csv, const double * m, const double * v, const char * onnx)
{
  try {
    MpcParams p;
    int i = 0;
    p.horizon = int(m[i++]); p.dt = m[i++]; p.mass = m[i++]; p.iz = m[i++]; p.lf = m[i++]; p.lr = m[i++];
    p.mu = m[i++]; p.cla = m[i++]; p.cda = m[i++]; p.power_max = m[i++]; p.brake_scale = m[i++];
    p.q_ey = m[i++]; p.q_epsi = m[i++]; p.q_r = m[i++]; p.r_u = m[i++]; p.r_delta = m[i++];
    p.stiffness_scale = m[i++]; p.friction_margin = m[i++]; p.max_steer = m[i++]; p.max_steer_rate = m[i++];
    p.speed_scale = m[i++]; p.ki_speed = m[i++]; p.brake_preview = m[i++]; p.accel_gain = m[i++];
    for (auto & z : p.zone_scale) {z = m[i++];}
    f1_dynamics::VehicleParams q;
    i = 0;
    q.mass = v[i++]; q.iz = v[i++]; q.lf = v[i++]; q.lr = v[i++]; q.h_cg = v[i++]; q.rho = v[i++];
    q.cla = v[i++]; q.cda = v[i++]; q.aero_balance_front = v[i++]; q.power_max = v[i++];
    q.brake_bias_front = v[i++]; q.c_roll = v[i++]; q.brake_scale = v[i++]; q.traction_scale = v[i++];
    q.mu = v[i++]; q.pac_b = v[i++]; q.pac_c = v[i++]; q.pac_e = v[i++];
    auto line = Raceline::from_csv(csv);
    auto c = std::make_unique<Core>(line, p, q);
    if (onnx && *onnx) {
      try {c->pol = std::make_unique<Policy>(line, onnx, p.max_steer_rate);} catch (const std::exception &) {}
    }
    return c.release();
  } catch (const std::exception &) {return nullptr;}
}
void dash_destroy(void * h) {delete static_cast<Core *>(h);}
void dash_set_grip(void * h, double ratio) {static_cast<Core *>(h)->mpc.grip_adapt_ = ratio;}
int dash_has_policy(void * h) {return static_cast<Core *>(h)->pol ? 1 : 0;}

// which 0 = MPC, 1 = politique ; st = x y psi vx vy r delta ; out = n x [x, y, v, commande, braquage]
// cmd = commande immédiate [vitesse de braquage, accélérateur-frein] ; retourne le nombre de points valides
int dash_rollout(void * h, int which, const double * st, double dt_live, int n, double every, double * out, double * cmd)
{
  auto * c = static_cast<Core *>(h);
  if (which == 1 && !c->pol) {return 0;}
  f1_dynamics::State s;
  std::copy(st, st + 7, s.begin());
  auto snap = [&] {return VehicleSnapshot{s[0], s[1], s[2], s[3], s[6], s[4], s[5]};};
  const double ts = 0.02;
  if (which == 0) {c->mpc.compute(snap(), dt_live);}   // entretient l'intégrale et le départ à chaud
  Mpc m = c->mpc;
  double t = 0;
  int k = 0;
  while (k < n) {
    const Command u = which == 0 ? m.compute(snap(), ts) : c->pol->compute(snap(), ts);
    if (t == 0) {cmd[0] = u.steer_rate; cmd[1] = u.throttle_brake;}
    const f1_dynamics::Input in{u.steer_rate, u.throttle_brake, false};
    for (int j = 0; j < 10; ++j) {s = c->model.step_rk4(s, in, ts / 10);}
    t += ts;
    if (!std::isfinite(s[0]) || !std::isfinite(s[3])) {return k;}
    if (t + 1e-9 >= every * (k + 1)) {
      double * o = out + 5 * k++;
      o[0] = s[0]; o[1] = s[1]; o[2] = s[3]; o[3] = u.throttle_brake; o[4] = s[6];
    }
  }
  return k;
}
}
