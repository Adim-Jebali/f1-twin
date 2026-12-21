#include "f1_track/track.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace f1_track
{

double Track::wrap_angle(double a) {return std::atan2(std::sin(a), std::cos(a));}

Track Track::from_csv(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("impossible d'ouvrir " + path);}
  std::string line;
  std::getline(f, line);  // en-tête
  std::vector<TrackPoint> pts;
  while (std::getline(f, line)) {
    if (line.empty()) {continue;}
    std::stringstream ss(line);
    TrackPoint p{};
    char c;
    if (!(ss >> p.s >> c >> p.x >> c >> p.y >> c >> p.w_left >> c >> p.w_right >> c >> p.kappa)) {
      throw std::runtime_error("ligne invalide dans " + path + " : " + line);
    }
    pts.push_back(p);
  }
  return Track(std::move(pts));
}

Track::Track(std::vector<TrackPoint> pts)
: pts_(std::move(pts))
{
  if (pts_.size() < 3) {throw std::invalid_argument("piste : au moins 3 points");}
  const std::size_t n = pts_.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto & a = pts_[i];
    const auto & b = pts_[(i + 1) % n];
    pts_[i].psi = std::atan2(b.y - a.y, b.x - a.x);
  }
  const auto & last = pts_.back();
  length_ = last.s + std::hypot(pts_.front().x - last.x, pts_.front().y - last.y);
}

double Track::wrap_s(double s) const
{
  s = std::fmod(s, length_);
  return s < 0.0 ? s + length_ : s;
}

FrenetPose Track::project(double x, double y, double psi, long hint, long window) const
{
  const long n = static_cast<long>(pts_.size());
  long lo = 0, hi = n - 1;
  if (hint >= 0) {lo = hint - window; hi = hint + window;}
  double best = std::numeric_limits<double>::max();
  FrenetPose out;
  for (long k = lo; k <= hi; ++k) {
    const std::size_t i = static_cast<std::size_t>(((k % n) + n) % n);
    const auto & a = pts_[i];
    const auto & b = pts_[(i + 1) % pts_.size()];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / l2, 0.0, 1.0);
    const double px = a.x + t * dx, py = a.y + t * dy;
    const double d2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (d2 < best) {
      best = d2;
      out.idx = i;
      out.s = wrap_s(a.s + t * std::sqrt(l2));
      const double cross = dx * (y - a.y) - dy * (x - a.x);
      out.ey = (cross >= 0.0 ? 1.0 : -1.0) * std::sqrt(d2);
      out.epsi = wrap_angle(psi - a.psi);
    }
  }
  return out;
}

TrackPoint Track::at(double s) const
{
  s = wrap_s(s);
  // recherche dichotomique du segment
  std::size_t lo = 0, hi = pts_.size() - 1;
  while (hi - lo > 1) {
    const std::size_t mid = (lo + hi) / 2;
    (pts_[mid].s <= s ? lo : hi) = mid;
  }
  if (pts_[hi].s <= s) {lo = hi;}
  const auto & a = pts_[lo];
  const auto & b = pts_[(lo + 1) % pts_.size()];
  const double seg = (lo + 1 == pts_.size()) ? length_ - a.s : b.s - a.s;
  const double t = seg > 0.0 ? (s - a.s) / seg : 0.0;
  TrackPoint p;
  p.s = s;
  p.x = a.x + t * (b.x - a.x);
  p.y = a.y + t * (b.y - a.y);
  p.w_left = a.w_left + t * (b.w_left - a.w_left);
  p.w_right = a.w_right + t * (b.w_right - a.w_right);
  p.kappa = a.kappa + t * (b.kappa - a.kappa);
  p.psi = wrap_angle(a.psi + t * wrap_angle(b.psi - a.psi));
  return p;
}

void Track::borders(std::size_t i, double & xl, double & yl, double & xr, double & yr) const
{
  const auto & p = pts_[i];
  const double nx = -std::sin(p.psi), ny = std::cos(p.psi);  // normale à gauche
  xl = p.x + p.w_left * nx;
  yl = p.y + p.w_left * ny;
  xr = p.x - p.w_right * nx;
  yr = p.y - p.w_right * ny;
}

}  // namespace f1_track
