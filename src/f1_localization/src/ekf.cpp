#include "f1_localization/ekf.hpp"

#include <cmath>

namespace f1_localization
{

double wrap_angle(double a) {return std::atan2(std::sin(a), std::cos(a));}

Ekf::Ekf(const EkfNoise & n)
: n_(n) {}

void Ekf::reset(double x, double y, double psi, double vx)
{
  x_ << x, y, psi, vx, 0.0, 0.0;
  P_ = Mat6::Zero();
  P_.diagonal() << 1.0, 1.0, 0.05, 1.0, 0.5, 1e-4;
  init_ = true;
}

void Ekf::predict(double r_m, double ax_m, double ay_m, double dt)
{
  if (!init_ || dt <= 0.0) {return;}
  const double psi = x_(PSI), vx = x_(VX), vy = x_(VY);
  const double r = r_m - x_(BG);
  const double c = std::cos(psi), s = std::sin(psi);
  r_ = r;

  Vec6 xn = x_;
  xn(X) += (vx * c - vy * s) * dt;
  xn(Y) += (vx * s + vy * c) * dt;
  xn(PSI) = wrap_angle(psi + r * dt);
  xn(VX) += (ax_m + r * vy) * dt;
  xn(VY) += (ay_m - r * vx) * dt;

  Mat6 F = Mat6::Identity();
  F(X, PSI) = (-vx * s - vy * c) * dt;  F(X, VX) = c * dt;  F(X, VY) = -s * dt;
  F(Y, PSI) = (vx * c - vy * s) * dt;   F(Y, VX) = s * dt;  F(Y, VY) = c * dt;
  F(PSI, BG) = -dt;
  F(VX, VY) = r * dt;  F(VX, BG) = -vy * dt;
  F(VY, VX) = -r * dt; F(VY, BG) = vx * dt;

  // bruit de processus : bruit des entrées propagé (G Qu G^T) + marches aléatoires
  Mat6 Q = Mat6::Zero();
  const double g2 = std::pow(n_.gyro_sigma * dt, 2), a2 = std::pow(n_.accel_sigma * dt, 2);
  Q(PSI, PSI) = g2;
  Q(VX, VX) = a2 + g2 * vy * vy;
  Q(VY, VY) = a2 + g2 * vx * vx;
  Q(VX, VY) = Q(VY, VX) = -g2 * vx * vy;
  Q(PSI, VX) = Q(VX, PSI) = g2 * vy;
  Q(PSI, VY) = Q(VY, PSI) = -g2 * vx;
  Q(X, X) = Q(Y, Y) = n_.pos_rw * n_.pos_rw * dt;
  Q(BG, BG) = n_.bias_rw * n_.bias_rw * dt;

  x_ = xn;
  P_ = F * P_ * F.transpose() + Q;
}

template<int M>
void Ekf::update(const Eigen::Matrix<double, M, 1> & innov, const Eigen::Matrix<double, M, 6> & H,
  const Eigen::Matrix<double, M, M> & R)
{
  const Eigen::Matrix<double, M, M> S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, 6, M> K = P_ * H.transpose() * S.inverse();
  nis_ = innov.dot(S.ldlt().solve(innov));
  x_ += K * innov;
  x_(PSI) = wrap_angle(x_(PSI));
  // forme de Joseph : covariance symétrique définie positive même avec arrondis
  const Mat6 IKH = Mat6::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
}

void Ekf::update_position(double x, double y, double sigma)
{
  if (!init_) {return;}
  Eigen::Matrix<double, 2, 6> H = Eigen::Matrix<double, 2, 6>::Zero();
  H(0, X) = 1; H(1, Y) = 1;
  Eigen::Vector2d z(x - x_(X), y - x_(Y));
  update<2>(z, H, Eigen::Matrix2d::Identity() * sigma * sigma);
}

void Ekf::update_speed(double vx, double sigma)
{
  if (!init_) {return;}
  Eigen::Matrix<double, 1, 6> H = Eigen::Matrix<double, 1, 6>::Zero();
  H(0, VX) = 1;
  Eigen::Matrix<double, 1, 1> z, R;
  z << vx - x_(VX);
  R << sigma * sigma;
  update<1>(z, H, R);
}

void Ekf::update_heading(double psi, double sigma)
{
  if (!init_) {return;}
  Eigen::Matrix<double, 1, 6> H = Eigen::Matrix<double, 1, 6>::Zero();
  H(0, PSI) = 1;
  Eigen::Matrix<double, 1, 1> z, R;
  z << wrap_angle(psi - x_(PSI));
  R << sigma * sigma;
  update<1>(z, H, R);
}

}  // namespace f1_localization
