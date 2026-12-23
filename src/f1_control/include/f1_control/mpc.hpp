#pragma once
// MPC latéral linéaire à paramètres variants (LTV) + longitudinal anticipé.
// Modèle bicyclette dynamique en erreur (Rajamani, ch. 2.5), état x = [e_y, e_psi, v_y, r, delta], u = d(delta)/dt :
//   e_y'   = v_y + v e_psi
//   e_psi' = r - v kappa_ref
//   m v_y' = -(Cf + Cr)/v v_y - (m v + (Cf lf - Cr lr)/v) r + Cf delta
//   Iz r'  = -(Cf lf - Cr lr)/v v_y - (Cf lf^2 + Cr lr^2)/v r + Cf lf delta
//   delta' = u
// Rigidités de dérive linéarisées de Pacejka : C = B C mu Fz, Fz incluant l'appui aérodynamique à la vitesse v_k.
// Discrétisation exacte au premier ordre par sous-pas (le mode latéral est raide : (Cf+Cr)/(m v) ~ 15 1/s).
// v_k et kappa_k sont pris le long de la trajectoire sur l'horizon (LTV). QP condensé, contraintes de boîte
// sur u et delta, résolu par ADMM (forme OSQP) avec départ à chaud : aucune dépendance hors Eigen.
#include <Eigen/Dense>

#include <array>

#include "f1_control/pure_pursuit.hpp"

namespace f1_control
{

struct MpcParams
{
  int horizon{30};              // pas
  double dt{0.05};              // [s] -> horizon 1,5 s
  double mass{800.0}, iz{1100.0}, lf{1.98}, lr{1.62};
  double pac_b{11.0}, pac_c{1.45}, mu{2.29}, cla{3.93}, balance_front{0.42}, rho_air{1.2};
  // modèle longitudinal inverse (mêmes paramètres que f1_dynamics) : commande = force requise / force disponible
  double cda{1.018}, c_roll{0.012}, power_max{674732.4}, brake_scale{0.55}, accel_gain{4.0};
  bool inverse_longitudinal{true};
  // échelle de vitesse par zone de piste (hybride MPC + RL : réglée par recherche de politique sur libf1_gym)
  std::array<double, 6> zone_scale{{1, 1, 1, 1, 1, 1}};
  // gouverneur d'adhérence : si la dérive |beta| dépasse slip_beta_max, la vitesse visée baisse (adhérence
  // supposée plus faible), puis remonte lentement ; 0 = désactivé
  double slip_beta_max{0.0}, slip_k_down{4.0}, slip_k_up{0.02}, slip_floor{0.85};
  // estimation d'adhérence en ligne (moindres carrés récursifs sur la force latérale mesurée) : hybride
  // modèle + apprentissage ; la vitesse visée suit sqrt(mu_estimé / mu_modèle), bornée à [mu_est_floor, mu_est_ceil]
  bool mu_est{false};
  double mu_est_forget{0.995}, mu_est_floor{0.85}, mu_est_ceil{1.02}, mu_est_min_ay{12.0};
  double friction_margin{0.93};  // part de l'adhérence latérale au-delà de laquelle la traction est coupée
  double stiffness_scale{0.8};  // marge sur les rigidités (saturation des pneus en limite)
  double q_ey{3.0}, q_epsi{20.0}, q_r{10.0}, r_u{0.5}, r_delta{5.0}, q_ey_terminal{10.0};
  double max_steer{0.35}, max_steer_rate{2.0};
  int admm_iters{60};
  double rho{1.0}, sigma{1e-6};
  // longitudinal
  double speed_scale{1.0}, kp_speed{0.3}, ki_speed{0.02}, ax_ff_gain{1.0 / 40.0}, brake_preview{0.2};
};

class Mpc
{
public:
  Mpc(Raceline line, MpcParams p);
  Command compute(const VehicleSnapshot & s, double dt);
  void reset() {integral_ = 0.0; hint_ = -1; u_warm_.setZero(); y_warm_.setZero(); have_prev_ = false;}
  double mu_ratio() const {return grip_adapt_;}
  double last_ey() const {return ey_;}
  int last_iters() const {return iters_;}

private:
  Raceline line_;
  MpcParams p_;
  double grip_adapt_{1.0};
  double rls_num_{0.0}, rls_den_{0.0};
  bool have_prev_{false};
  VehicleSnapshot prev_{};
  double integral_{0.0}, ey_{0.0};
  long hint_{-1};
  int iters_{0};
  Eigen::VectorXd u_warm_, y_warm_;
};

}  // namespace f1_control
