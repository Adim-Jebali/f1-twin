#pragma once
// Recalage scan -> carte 2D+ (x, y, cap) par ICP point-à-ligne robuste (normales de la carte par ACP locale ;
// le point-à-point « colle » le long des murs et ne glisse pas en ligne droite) (Gauss-Newton, noyau de Huber, rejet
// des appariements au-delà d'une distance décroissante). Le sol est exclu (z > z_min) : sur une piste plane il
// ne contraint pas (x, y, cap) et dominerait le nombre de points. Recherche du plus proche voisin par grille
// de hachage 2D (cellules de `cell` m, 9 cellules voisines), suffisante pour un a priori EKF à < 1 m près.
#include <Eigen/Dense>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace f1_localization
{

struct MatchResult
{
  double x{0}, y{0}, psi{0};
  double rmse{0};          // [m] sur les inliers
  double inlier_ratio{0};
  int iterations{0};
  bool ok{false};
  Eigen::Matrix3d cov{Eigen::Matrix3d::Identity()};  // covariance (x, y, psi) approchée par (J^T J)^-1 sigma^2
};

struct MatchParams
{
  int max_iterations{40};
  double max_corr_dist{3.0};       // [m] distance d'appariement initiale
  double min_corr_dist{1.0};       // [m] après décroissance
  double decay{0.9};               // décroissance géométrique de la distance d'appariement
  double huber{0.3};               // [m]
  double min_inlier_ratio{0.3};
  double eps{1e-4};
};

class ScanMatcher
{
public:
  ScanMatcher(const std::vector<Eigen::Vector2f> & map_pts, double cell = 1.0);
  MatchResult match(const std::vector<Eigen::Vector2f> & scan, double x0, double y0, double psi0,
    const MatchParams & p = MatchParams()) const;
  std::size_t size() const {return pts_.size();}

private:
  std::uint64_t key(long i, long j) const
  {
    return (static_cast<std::uint64_t>(i + (1L << 31)) << 32) | static_cast<std::uint32_t>(j + (1L << 31));
  }
  bool nearest(const Eigen::Vector2d & q, double max_d, std::uint32_t & out) const;
  std::vector<Eigen::Vector2f> pts_, normals_;
  double cell_;
  std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> grid_;
};

}  // namespace f1_localization
