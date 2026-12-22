// Modèle dynamique bicyclette F1 : Pacejka simplifié, appui/traînée aéro, puissance limitée,
// transfert de charge longitudinal, ellipse d'adhérence sur l'essieu arrière.
// Indépendant de ROS : testable seul et réutilisable (MPC, environnement RL via pybind plus tard).
#pragma once

#include <array>

namespace f1_dynamics
{

struct VehicleParams
{
  // Châssis
  double wind_x{0.0}, wind_y{0.0};  // vent dans le repère monde [m/s] (vitesse de l'air), 0 par défaut
  double mass{800.0};          // [kg], minimum réglementaire 2025 pilote compris
  double iz{1100.0};           // inertie de lacet [kg m^2] (à identifier)
  double lf{1.98};             // CG -> essieu avant [m]
  double lr{1.62};             // CG -> essieu arrière [m]
  double h_cg{0.30};           // hauteur CG [m]
  // Aéro (configuration basse charge Monza, à calibrer)
  double rho{1.20};            // [kg/m^3]
  double cla{3.0};             // coefficient d'appui x surface [m^2]
  double cda{1.20};            // coefficient de traînée x surface [m^2]
  double aero_balance_front{0.42};
  double drs_cda_reduction{0.10};  // part de CdA supprimée DRS ouvert
  // Groupe propulseur / freins
  double power_max{750e3};     // [W]
  double brake_bias_front{0.58};
  double c_roll{0.012};        // résistance au roulement
  double brake_scale{1.0};     // part de l'adhérence utilisable au freinage (calibrée)
  // Pneus (Pacejka simplifiée, même forme avant/arrière)
  double mu{1.7};
  double pac_b{11.0};
  double pac_c{1.45};
  double pac_e{0.2};
  double traction_scale{1.0};  // adhérence longitudinale en traction / mu (calibrée)
  // Actionneurs
  double max_steer{0.35};      // braquage roue max [rad]
  double max_steer_rate{2.0};  // [rad/s]
  double v_min_slip{2.0};      // vitesse min pour le calcul des dérives [m/s]
};

// Ordre des états : x, y, psi, vx, vy, r, delta
enum StateIdx { X = 0, Y, PSI, VX, VY, R, DELTA, NX };
using State = std::array<double, NX>;

struct Input
{
  double steer_rate{0.0};      // [rad/s]
  double throttle_brake{0.0};  // [-1, 1]
  bool drs{false};
};

struct Forces
{
  double fz_f{0.0}, fz_r{0.0};
  double fx_f{0.0}, fx_r{0.0};
  double fy_f{0.0}, fy_r{0.0};
  double f_drag{0.0};
  double ax{0.0}, ay{0.0};
};

class VehicleModel
{
public:
  explicit VehicleModel(const VehicleParams & p = VehicleParams{});

  const VehicleParams & params() const {return p_;}
  void set_params(const VehicleParams & p) {p_ = p;}

  // Dérivée de l'état ; remplit éventuellement les forces calculées.
  State derivatives(const State & s, const Input & u, Forces * f = nullptr) const;

  // Un pas Runge-Kutta 4 de durée dt, avec saturation du braquage.
  State step_rk4(const State & s, const Input & u, double dt) const;

  // Formule magique simplifiée : force latérale normalisée pour une dérive alpha.
  double pacejka(double alpha) const;

private:
  VehicleParams p_;
};

}  // namespace f1_dynamics
