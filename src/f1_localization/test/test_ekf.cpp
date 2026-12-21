// Validation de l'EKF sur trajectoire synthétique (virage à 60 m/s, R = 200 m, biais gyro 0,01 rad/s).
#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include "f1_localization/ekf.hpp"

using f1_localization::Ekf;

TEST(Ekf, ConvergesAndEstimatesGyroBias)
{
  std::mt19937 gen(3);
  std::normal_distribution<double> g(0.0, 1.0);
  const double v = 60.0, R = 200.0, r = v / R, dt = 0.01, bias = 0.01;
  Ekf ekf;
  ekf.reset(0.5, -0.5, 0.05, v - 2.0);  // initialisation volontairement fausse
  double x = 0, y = 0, psi = 0, se = 0;
  int n = 0;
  for (int k = 1; k <= 6000; ++k) {  // 60 s
    psi += r * dt;
    x += v * std::cos(psi) * dt;
    y += v * std::sin(psi) * dt;
    ekf.predict(r + bias + 0.017 * g(gen), 0.2 * g(gen), v * r + 0.2 * g(gen), dt);
    if (k % 10 == 0) {
      ekf.update_position(x + 0.02 * g(gen), y + 0.02 * g(gen), 0.02);
      ekf.update_heading(psi + 0.005 * g(gen), 0.005);
    }
    ekf.update_speed(v + 0.15 * g(gen), 0.15);
    if (k > 2000) {
      se += std::pow(ekf.state()(Ekf::X) - x, 2) + std::pow(ekf.state()(Ekf::Y) - y, 2);
      ++n;
    }
  }
  EXPECT_LT(std::sqrt(se / n), 0.05);                       // RMSE position < 5 cm
  EXPECT_NEAR(ekf.state()(Ekf::BG), bias, 2e-3);            // biais gyro estimé
  EXPECT_NEAR(ekf.state()(Ekf::VX), v, 0.1);
}

TEST(Ekf, CovarianceStaysSymmetricPositive)
{
  Ekf ekf;
  ekf.reset(0, 0, 0, 50);
  for (int k = 0; k < 1000; ++k) {
    ekf.predict(0.1, 1.0, 5.0, 0.01);
    if (k % 10 == 0) {ekf.update_position(0.5 * k * 0.01, 0, 0.02);}
  }
  const auto & P = ekf.cov();
  EXPECT_LT((P - P.transpose()).norm(), 1e-9);
  Eigen::SelfAdjointEigenSolver<Ekf::Mat6> es(P);
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
}
