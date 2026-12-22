#pragma once
// Observation commune à l'apprentissage (Python, via libf1_gym) et à l'inférence (nœud C++, ONNX Runtime) :
// une seule définition, pour que la politique voie exactement les mêmes entrées en entraînement et en course.
#include <array>
#include <cmath>

#include "f1_control/pure_pursuit.hpp"

namespace f1_control
{

constexpr int kPreview = 10;                 // points d'anticipation
constexpr double kPreviewDt = 0.15;          // [s] entre deux points (horizon 1,5 s)
constexpr int kObsDim = 6 + 3 * kPreview;    // état + (courbure, vitesse, décalage latéral) prévus
constexpr int kActDim = 2;                   // [vitesse de braquage / max, accélérateur-frein]

inline std::array<float, kObsDim> policy_features(const Raceline & line, std::size_t i, const VehicleSnapshot & s)
{
  std::array<float, kObsDim> o{};
  const auto & r0 = line.points()[i];
  const double dx = s.x - r0.x, dy = s.y - r0.y;
  const double ey = -std::sin(r0.psi) * dx + std::cos(r0.psi) * dy;
  const double epsi = std::atan2(std::sin(s.psi - r0.psi), std::cos(s.psi - r0.psi));
  o[0] = float(s.vx / 100.0);
  o[1] = float(s.vy / 10.0);
  o[2] = float(s.r);
  o[3] = float(s.delta / 0.35);
  o[4] = float(ey / 5.0);
  o[5] = float(epsi * 5.0);
  const double v = std::max(s.vx, 10.0);
  for (int k = 0; k < kPreview; ++k) {
    const auto & q = line.points()[line.advance(i, v * kPreviewDt * (k + 1))];
    // point prévu exprimé dans le repère véhicule (latéral) : la politique voit la forme de la trajectoire
    const double qx = q.x - s.x, qy = q.y - s.y;
    o[6 + 3 * k] = float(q.kappa * 50.0);
    o[7 + 3 * k] = float(q.v / 100.0);
    o[8 + 3 * k] = float((-std::sin(s.psi) * qx + std::cos(s.psi) * qy) / 20.0);
  }
  return o;
}

}  // namespace f1_control
