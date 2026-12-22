#include "f1_localization/scan_matcher.hpp"

#include <cmath>

namespace f1_localization
{

ScanMatcher::ScanMatcher(const std::vector<Eigen::Vector2f> & map_pts, double cell)
: pts_(map_pts), cell_(cell)
{
  for (std::uint32_t k = 0; k < pts_.size(); ++k) {
    grid_[key(std::lround(std::floor(pts_[k].x() / cell_)), std::lround(std::floor(pts_[k].y() / cell_)))].push_back(k);
  }
  // Normales : ACP des voisins à moins de 0,8 m (vecteur propre de la plus petite valeur propre)
  normals_.resize(pts_.size());
  for (std::uint32_t k = 0; k < pts_.size(); ++k) {
    const Eigen::Vector2d q = pts_[k].cast<double>();
    const long ci = std::lround(std::floor(q.x() / cell_)), cj = std::lround(std::floor(q.y() / cell_));
    Eigen::Vector2d mu = Eigen::Vector2d::Zero();
    Eigen::Matrix2d S = Eigen::Matrix2d::Zero();
    int n = 0;
    for (long i = ci - 1; i <= ci + 1; ++i) {
      for (long j = cj - 1; j <= cj + 1; ++j) {
        const auto it = grid_.find(key(i, j));
        if (it == grid_.end()) {continue;}
        for (const auto m : it->second) {
          const Eigen::Vector2d d = pts_[m].cast<double>();
          if ((d - q).squaredNorm() > 0.64) {continue;}
          mu += d; S += d * d.transpose(); ++n;
        }
      }
    }
    if (n < 3) {normals_[k].setZero(); continue;}  // point isolé : repli sur le point-à-point
    mu /= n;
    S = S / n - mu * mu.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(S);
    // normale seulement si le voisinage est linéaire (mur, rail) ; sinon (poteau, arbre) point-à-point
    const double l0 = es.eigenvalues()(0), l1 = es.eigenvalues()(1);
    normals_[k] = l0 < 0.05 * l1 ? Eigen::Vector2f(es.eigenvectors().col(0).cast<float>()) : Eigen::Vector2f::Zero();
  }
}

bool ScanMatcher::nearest(const Eigen::Vector2d & q, double max_d, std::uint32_t & out) const
{
  const long ci = std::lround(std::floor(q.x() / cell_)), cj = std::lround(std::floor(q.y() / cell_));
  const long r = std::max(1L, std::lround(std::ceil(max_d / cell_)));
  double best = max_d * max_d;
  bool found = false;
  for (long i = ci - r; i <= ci + r; ++i) {
    for (long j = cj - r; j <= cj + r; ++j) {
      const auto it = grid_.find(key(i, j));
      if (it == grid_.end()) {continue;}
      for (const auto k : it->second) {
        const double d = (pts_[k].cast<double>() - q).squaredNorm();
        if (d < best) {best = d; out = k; found = true;}
      }
    }
  }
  return found;
}

MatchResult ScanMatcher::match(const std::vector<Eigen::Vector2f> & scan, double x0, double y0, double psi0,
  const MatchParams & p) const
{
  MatchResult r;
  r.x = x0; r.y = y0; r.psi = psi0;
  if (scan.size() < 50) {return r;}
  Eigen::Matrix3d JtJ;
  double sse = 0.0;
  int inl = 0;
  for (int it = 0; it < p.max_iterations; ++it) {
    const double dmax = std::max(p.min_corr_dist, p.max_corr_dist * std::pow(p.decay, it));
    const double c = std::cos(r.psi), s = std::sin(r.psi);
    JtJ.setZero();
    Eigen::Vector3d Jtr = Eigen::Vector3d::Zero();
    sse = 0.0; inl = 0;
    for (const auto & pf : scan) {
      const Eigen::Vector2d pl = pf.cast<double>();
      const Eigen::Vector2d pw(r.x + c * pl.x() - s * pl.y(), r.y + s * pl.x() + c * pl.y());
      std::uint32_t k;
      if (!nearest(pw, dmax, k)) {continue;}
      const Eigen::Vector2d e = pw - pts_[k].cast<double>();
      Eigen::Matrix<double, 2, 3> J;
      J << 1, 0, -s * pl.x() - c * pl.y(),
        0, 1, c * pl.x() - s * pl.y();
      const Eigen::Vector2d nk = normals_[k].cast<double>();
      if (nk.squaredNorm() > 0.5) {
        const double res = nk.dot(e);                      // distance à la ligne locale
        const double w = std::abs(res) <= p.huber ? 1.0 : p.huber / std::abs(res);   // Huber (IRLS)
        const Eigen::RowVector3d Jn = nk.transpose() * J;
        JtJ.noalias() += w * Jn.transpose() * Jn;
        Jtr.noalias() += w * Jn.transpose() * res;
        sse += res * res;
      } else {
        const double nn = e.norm();
        const double w = nn <= p.huber ? 1.0 : p.huber / nn;
        JtJ.noalias() += w * J.transpose() * J;
        Jtr.noalias() += w * J.transpose() * e;
        sse += nn * nn;
      }
      ++inl;
    }
    if (inl < 30) {return r;}
    JtJ.diagonal().array() += 1e-6;  // Levenberg léger : directions non observables (ligne droite)
    const Eigen::Vector3d dx = -JtJ.ldlt().solve(Jtr);
    r.x += dx(0); r.y += dx(1); r.psi += dx(2);
    r.iterations = it + 1;
    if (dx.head<2>().norm() < p.eps && std::abs(dx(2)) < p.eps * 0.1 && dmax <= p.min_corr_dist + 1e-9) {break;}
  }
  r.rmse = std::sqrt(sse / std::max(1, inl));
  r.inlier_ratio = static_cast<double>(inl) / scan.size();
  r.cov = JtJ.inverse() * r.rmse * r.rmse;
  r.ok = r.inlier_ratio >= p.min_inlier_ratio;
  return r;
}

}  // namespace f1_localization
