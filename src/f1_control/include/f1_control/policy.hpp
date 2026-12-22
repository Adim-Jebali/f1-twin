#pragma once
// Politique neuronale (clonée du MPC puis affinée par SAC) inférée en C++ par ONNX Runtime (CPU, 1 thread :
// réseau 36-256-256-256-2, environ 0,05 ms par appel, déterministe et sans latence GPU).
#include <memory>
#include <string>

#include "f1_control/policy_features.hpp"
#include "f1_control/pure_pursuit.hpp"

namespace f1_control
{

class Policy
{
public:
  Policy(Raceline line, const std::string & onnx_path, double max_steer_rate = 2.0);
  ~Policy();
  Command compute(const VehicleSnapshot & s, double dt);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  Raceline line_;
  double max_steer_rate_;
  long hint_{-1};
};

}  // namespace f1_control
