#include "f1_control/policy.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>

namespace f1_control
{

struct Policy::Impl
{
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "f1_policy"};
  Ort::SessionOptions opts;
  std::unique_ptr<Ort::Session> session;
  Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
};

Policy::Policy(Raceline line, const std::string & onnx_path, double max_steer_rate)
: impl_(std::make_unique<Impl>()), line_(std::move(line)), max_steer_rate_(max_steer_rate)
{
  impl_->opts.SetIntraOpNumThreads(1);
  impl_->opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  impl_->session = std::make_unique<Ort::Session>(impl_->env, onnx_path.c_str(), impl_->opts);
}

Policy::~Policy() = default;

Command Policy::compute(const VehicleSnapshot & s, double)
{
  Command cmd;
  const std::size_t i = line_.nearest(s.x, s.y, hint_);
  hint_ = static_cast<long>(i);
  cmd.idx = i;
  auto obs = policy_features(line_, i, s);
  std::array<float, kActDim> act{};
  const std::array<int64_t, 2> in_shape{1, kObsDim}, out_shape{1, kActDim};
  auto in = Ort::Value::CreateTensor<float>(impl_->mem, obs.data(), obs.size(), in_shape.data(), 2);
  auto out = Ort::Value::CreateTensor<float>(impl_->mem, act.data(), act.size(), out_shape.data(), 2);
  const char * in_names[] = {"obs"};
  const char * out_names[] = {"action"};
  impl_->session->Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, &out, 1);
  cmd.steer_rate = std::clamp(double(act[0]), -1.0, 1.0) * max_steer_rate_;
  cmd.throttle_brake = std::clamp(double(act[1]), -1.0, 1.0);
  cmd.v_ref = line_.points()[i].v;
  return cmd;
}

}  // namespace f1_control
