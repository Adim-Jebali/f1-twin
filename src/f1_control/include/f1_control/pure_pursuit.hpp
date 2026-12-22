// Contrôleur de référence : pure pursuit (latéral) + suivi du profil de vitesse de la raceline
// (longitudinal, feedforward ax + PI). Sans dépendance ROS, testable seul.
#pragma once

#include <string>
#include <vector>

namespace f1_control
{

struct RacelinePoint
{
  double s, x, y, psi, kappa, v, ax;
};

class Raceline
{
public:
  static Raceline from_csv(const std::string & path);
  explicit Raceline(std::vector<RacelinePoint> pts);
  const std::vector<RacelinePoint> & points() const {return pts_;}
  double length() const {return length_;}
  // Indice du point le plus proche (recherche locale autour de hint si hint >= 0).
  std::size_t nearest(double x, double y, long hint = -1, long window = 60) const;
  // Indice du point situé à la distance d le long de la raceline à partir de i.
  std::size_t advance(std::size_t i, double d) const;

private:
  std::vector<RacelinePoint> pts_;
  double length_{0.0};
};

struct PurePursuitParams
{
  double wheelbase{3.6};
  double lookahead_min{5.0};     // [m]
  double lookahead_gain{0.15};   // [s] : Ld = min + gain * v
  double steer_gain{25.0};       // [1/s] : steer_rate = gain * (delta_ref - delta)
  double max_steer{0.35};
  double max_steer_rate{2.0};
  double speed_scale{0.9};       // fraction du profil de vitesse visé (montée progressive)
  double kp_speed{0.08};         // [1/(m/s)]
  double ki_speed{0.02};
  double ax_ff_gain{1.0 / 40.0}; // commande par m/s^2 de feedforward
  double brake_preview{0.6};     // [s] : anticipation du profil de vitesse
};

struct VehicleSnapshot
{
  double x, y, psi, vx, delta;
  double vy{0.0}, r{0.0};  // utilisés par le MPC dynamique
};

struct Command
{
  double steer_rate{0.0};
  double throttle_brake{0.0};
  double v_ref{0.0};
  double delta_ref{0.0};
  std::size_t idx{0};
};

class PurePursuit
{
public:
  PurePursuit(Raceline line, PurePursuitParams p);
  Command compute(const VehicleSnapshot & s, double dt);
  void reset() {integral_ = 0.0; hint_ = -1;}
  const Raceline & raceline() const {return line_;}

private:
  Raceline line_;
  PurePursuitParams p_;
  double integral_{0.0};
  long hint_{-1};
};

}  // namespace f1_control
