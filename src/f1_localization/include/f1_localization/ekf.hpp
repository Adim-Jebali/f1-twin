// EKF « IMU-driven » pour véhicule de course (cinématique plane, repère map ENU).
// État  : [x, y, psi, vx, vy, b_g]  (b_g : biais du gyroscope de lacet)
// Entrée de prédiction : gyro r_m, accéléromètres ax_m, ay_m (repère véhicule)
//   psi' = r_m - b_g ;  vx' = ax_m + r vy ;  vy' = ay_m - r vx ;  [x y]' = R(psi) [vx vy]
// Corrections : GNSS (x, y), vitesse roue (vx), cap AHRS (psi).
#pragma once
#include <Eigen/Dense>

namespace f1_localization
{

struct EkfNoise
{
  double gyro_sigma = 0.017;     // rad/s (bruit blanc à la cadence IMU)
  double accel_sigma = 0.2;      // m/s^2
  double bias_rw = 2e-5;         // rad/s^2/sqrt(Hz)
  double pos_rw = 0.01;          // m/sqrt(s) : dérive de modèle (dévers, déformations)
};

class Ekf
{
public:
  using Vec6 = Eigen::Matrix<double, 6, 1>;
  using Mat6 = Eigen::Matrix<double, 6, 6>;
  enum {X = 0, Y, PSI, VX, VY, BG};

  explicit Ekf(const EkfNoise & n = {});
  void reset(double x, double y, double psi, double vx);
  bool initialized() const {return init_;}

  void predict(double r_m, double ax_m, double ay_m, double dt);
  void update_position(double x, double y, double sigma);
  void update_speed(double vx, double sigma);
  void update_heading(double psi, double sigma);

  const Vec6 & state() const {return x_;}
  const Mat6 & cov() const {return P_;}
  double yaw_rate() const {return r_;}
  double last_nis() const {return nis_;}  // test de cohérence (NIS) de la dernière correction

private:
  template<int M>
  void update(const Eigen::Matrix<double, M, 1> & innov, const Eigen::Matrix<double, M, 6> & H,
    const Eigen::Matrix<double, M, M> & R);

  EkfNoise n_;
  Vec6 x_ = Vec6::Zero();
  Mat6 P_ = Mat6::Identity();
  double r_ = 0.0, nis_ = 0.0;
  bool init_ = false;
};

double wrap_angle(double a);

}  // namespace f1_localization
