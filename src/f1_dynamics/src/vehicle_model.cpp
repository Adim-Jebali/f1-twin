#include "f1_dynamics/vehicle_model.hpp"

#include <algorithm>
#include <cmath>

namespace f1_dynamics
{
namespace
{
constexpr double kG = 9.81;
}

VehicleModel::VehicleModel(const VehicleParams & p)
: p_(p) {}

double VehicleModel::pacejka(double alpha) const
{
  const double ba = p_.pac_b * alpha;
  return std::sin(p_.pac_c * std::atan(ba - p_.pac_e * (ba - std::atan(ba))));
}

State VehicleModel::derivatives(const State & s, const Input & u, Forces * out) const
{
  const double vx = s[VX], vy = s[VY], r = s[R], delta = s[DELTA], psi = s[PSI];
  const double L = p_.lf + p_.lr;
  const double tb = std::clamp(u.throttle_brake, -1.0, 1.0);

  // Aéro
  // vitesse air longitudinale : le vent de face augmente traînée et appui, le vent arrière les réduit
  const double va = vx - (p_.wind_x * std::cos(psi) + p_.wind_y * std::sin(psi));
  const double v2a = va * va + vy * vy;
  const double downforce = 0.5 * p_.rho * p_.cla * v2a;
  const double cda = p_.cda * (u.drs ? (1.0 - p_.drs_cda_reduction) : 1.0);
  const double f_drag = 0.5 * p_.rho * cda * v2a * (va >= 0.0 ? 1.0 : -1.0);

  // Charges statiques + aéro ; le transfert longitudinal utilise ax de l'itération précédente
  // approximé ici par la commande (évite une boucle algébrique), borné à [-5g, 2g].
  const double w = p_.mass * kG;
  const double fz_total = w + downforce;
  double fz_f = w * p_.lr / L + downforce * p_.aero_balance_front;
  double fz_r = w * p_.lf / L + downforce * (1.0 - p_.aero_balance_front);

  // Forces longitudinales
  double fx_f = 0.0, fx_r = 0.0;
  if (tb >= 0.0) {
    const double v_eff = std::max(std::abs(vx), 5.0);
    fx_r = std::min(tb * p_.power_max / v_eff, p_.traction_scale * p_.mu * fz_r);
  } else {
    // Freinage max à la limite d'adhérence ; s'oppose à la vitesse et s'annule à l'arrêt
    // (tanh évite de faire reculer la voiture quand on freine à vx = 0).
    const double f_brake = -tb * p_.brake_scale * p_.mu * fz_total * std::tanh(vx / 0.5);
    fx_f = -f_brake * p_.brake_bias_front;
    fx_r = -f_brake * (1.0 - p_.brake_bias_front);
  }
  const double ax_est = std::clamp((fx_f + fx_r - f_drag) / p_.mass, -5.0 * kG, 2.0 * kG);
  const double dfz = p_.mass * ax_est * p_.h_cg / L;
  fz_f = std::max(fz_f - dfz, 0.0);
  fz_r = std::max(fz_r + dfz, 0.0);
  fx_f = std::clamp(fx_f, -p_.mu * fz_f, p_.mu * fz_f);
  fx_r = std::clamp(fx_r, -p_.traction_scale * p_.mu * fz_r, p_.traction_scale * p_.mu * fz_r);

  // Dérives et forces latérales, ellipse d'adhérence
  const double vx_s = std::max(std::abs(vx), p_.v_min_slip) * (vx >= 0.0 ? 1.0 : -1.0);
  const double alpha_f = delta - std::atan2(vy + p_.lf * r, vx_s);
  const double alpha_r = -std::atan2(vy - p_.lr * r, vx_s);
  auto lat_capacity = [this](double fx, double fz) {
      const double fmax = p_.mu * fz;
      if (fmax <= 1e-6) {return 0.0;}
      const double k = std::clamp(fx / (p_.traction_scale * fmax), -1.0, 1.0);
      return fmax * std::sqrt(1.0 - k * k);
    };
  const double fy_f = lat_capacity(fx_f, fz_f) * pacejka(alpha_f);
  const double fy_r = lat_capacity(fx_r, fz_r) * pacejka(alpha_r);

  const double f_roll = p_.c_roll * fz_total * std::tanh(vx);
  const double cd = std::cos(delta), sd = std::sin(delta);

  const double fx_body = fx_r + fx_f * cd - fy_f * sd - f_drag - f_roll;
  const double fy_body = fy_r + fy_f * cd + fx_f * sd;
  const double mz = p_.lf * (fy_f * cd + fx_f * sd) - p_.lr * fy_r;

  State d{};
  d[X] = vx * std::cos(psi) - vy * std::sin(psi);
  d[Y] = vx * std::sin(psi) + vy * std::cos(psi);
  d[PSI] = r;
  d[VX] = fx_body / p_.mass + vy * r;
  d[VY] = fy_body / p_.mass - vx * r;
  d[R] = mz / p_.iz;
  d[DELTA] = std::clamp(u.steer_rate, -p_.max_steer_rate, p_.max_steer_rate);

  // À très basse vitesse, le modèle dynamique est raide : on amortit vy et r.
  if (std::abs(vx) < p_.v_min_slip) {
    d[VY] = -vy / 0.1;
    d[R] = (vx * std::tan(delta) / L - r) / 0.1;
  }

  if (out) {
    *out = Forces{fz_f, fz_r, fx_f, fx_r, fy_f, fy_r, f_drag, fx_body / p_.mass, fy_body / p_.mass};
  }
  return d;
}

State VehicleModel::step_rk4(const State & s, const Input & u, double dt) const
{
  auto add = [](const State & a, const State & b, double h) {
      State o;
      for (int i = 0; i < NX; ++i) {o[i] = a[i] + h * b[i];}
      return o;
    };
  const State k1 = derivatives(s, u);
  const State k2 = derivatives(add(s, k1, 0.5 * dt), u);
  const State k3 = derivatives(add(s, k2, 0.5 * dt), u);
  const State k4 = derivatives(add(s, k3, dt), u);
  State n;
  for (int i = 0; i < NX; ++i) {
    n[i] = s[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
  }
  n[DELTA] = std::clamp(n[DELTA], -p_.max_steer, p_.max_steer);
  n[PSI] = std::atan2(std::sin(n[PSI]), std::cos(n[PSI]));
  return n;
}

}  // namespace f1_dynamics
