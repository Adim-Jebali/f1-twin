#include "f1_control/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace f1_control
{

Raceline Raceline::from_csv(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("impossible d'ouvrir " + path);}
  std::string line;
  std::getline(f, line);  // en-tête : s,x,y,psi,kappa,v,ax
  std::vector<RacelinePoint> pts;
  while (std::getline(f, line)) {
    if (line.empty()) {continue;}
    std::stringstream ss(line);
    RacelinePoint p{};
    char c;
    if (!(ss >> p.s >> c >> p.x >> c >> p.y >> c >> p.psi >> c >> p.kappa >> c >> p.v >> c >> p.ax)) {
      throw std::runtime_error("ligne invalide : " + line);
    }
    pts.push_back(p);
  }
  return Raceline(std::move(pts));
}

Raceline::Raceline(std::vector<RacelinePoint> pts)
: pts_(std::move(pts))
{
  if (pts_.size() < 3) {throw std::invalid_argument("raceline : au moins 3 points");}
  length_ = pts_.back().s + std::hypot(pts_.front().x - pts_.back().x, pts_.front().y - pts_.back().y);
}

std::size_t Raceline::nearest(double x, double y, long hint, long window) const
{
  const long n = static_cast<long>(pts_.size());
  long lo = 0, hi = n - 1;
  if (hint >= 0) {lo = hint - window; hi = hint + window;}
  double best = std::numeric_limits<double>::max();
  std::size_t bi = 0;
  for (long k = lo; k <= hi; ++k) {
    const std::size_t i = static_cast<std::size_t>(((k % n) + n) % n);
    const double d = std::hypot(pts_[i].x - x, pts_[i].y - y);
    if (d < best) {best = d; bi = i;}
  }
  return bi;
}

std::size_t Raceline::advance(std::size_t i, double d) const
{
  const double ds = length_ / static_cast<double>(pts_.size());
  const auto steps = static_cast<std::size_t>(std::max(0.0, std::round(d / ds)));
  return (i + steps) % pts_.size();
}

PurePursuit::PurePursuit(Raceline line, PurePursuitParams p)
: line_(std::move(line)), p_(p) {}

Command PurePursuit::compute(const VehicleSnapshot & s, double dt)
{
  Command cmd;
  const std::size_t i = line_.nearest(s.x, s.y, hint_);
  hint_ = static_cast<long>(i);
  cmd.idx = i;
  const double v = std::max(s.vx, 0.0);

  // Latéral : point visé à Ld, loi de pure pursuit sur le modèle bicyclette cinématique
  const double ld = p_.lookahead_min + p_.lookahead_gain * v;
  const auto & tgt = line_.points()[line_.advance(i, ld)];
  const double dx = tgt.x - s.x, dy = tgt.y - s.y;
  const double alpha = std::atan2(dy, dx) - s.psi;
  const double dist = std::max(std::hypot(dx, dy), 1e-3);
  cmd.delta_ref = std::clamp(std::atan2(2.0 * p_.wheelbase * std::sin(alpha), dist),
      -p_.max_steer, p_.max_steer);
  cmd.steer_rate = std::clamp(p_.steer_gain * (cmd.delta_ref - s.delta),
      -p_.max_steer_rate, p_.max_steer_rate);

  // Longitudinal : profil anticipé de brake_preview secondes, feedforward + PI
  const auto & ref = line_.points()[line_.advance(i, std::max(v, 5.0) * p_.brake_preview)];
  cmd.v_ref = p_.speed_scale * std::min(ref.v, line_.points()[i].v);
  const double ax_ff = p_.speed_scale * p_.speed_scale * ref.ax;
  const double err = cmd.v_ref - v;
  integral_ = std::clamp(integral_ + err * dt, -20.0, 20.0);
  cmd.throttle_brake = std::clamp(
    p_.ax_ff_gain * ax_ff + p_.kp_speed * err + p_.ki_speed * integral_, -1.0, 1.0);
  return cmd;
}

}  // namespace f1_control
