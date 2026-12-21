// Piste fermée échantillonnée (s, x, y, largeurs, courbure) et projection en coordonnées de Frenet.
#pragma once

#include <string>
#include <vector>

namespace f1_track
{

struct TrackPoint
{
  double s, x, y, w_left, w_right, kappa, psi;
};

struct FrenetPose
{
  double s{0.0};      // abscisse curviligne [m]
  double ey{0.0};     // écart latéral, positif à gauche [m]
  double epsi{0.0};   // écart de cap [rad]
  std::size_t idx{0}; // segment de projection
};

class Track
{
public:
  // Lit un CSV avec en-tête : s,x,y,w_left,w_right,kappa
  static Track from_csv(const std::string & path);
  explicit Track(std::vector<TrackPoint> pts);

  double length() const {return length_;}
  std::size_t size() const {return pts_.size();}
  const std::vector<TrackPoint> & points() const {return pts_;}

  // Projection sur la ligne centrale. hint : indice précédent pour une recherche locale O(1)
  // (fenêtre de +-window points) ; hint < 0 -> recherche globale.
  FrenetPose project(double x, double y, double psi, long hint = -1, long window = 50) const;

  // Point interpolé à l'abscisse s (s est ramenée dans [0, L)).
  TrackPoint at(double s) const;

  // Bords de piste (gauche, droite) au point i.
  void borders(std::size_t i, double & xl, double & yl, double & xr, double & yr) const;

  static double wrap_angle(double a);

private:
  double wrap_s(double s) const;
  std::vector<TrackPoint> pts_;
  double length_{0.0};
};

}  // namespace f1_track
