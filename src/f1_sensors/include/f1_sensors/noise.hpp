// Modèles de bruit capteurs (convention IEEE Std 952 / Allan) :
//  - bruit blanc de densité N (unité/sqrt(Hz)) échantillonné à dt : sigma = N / sqrt(dt)
//  - biais en marche aléatoire de densité K : b_{k+1} = b_k + K sqrt(dt) w
//  - géodésie locale : projection équirectangulaire autour d'une origine (erreur < 1 cm sur 5 km)
#pragma once
#include <cmath>
#include <random>

namespace f1_sensors
{

class NoisyChannel
{
public:
  NoisyChannel(double white_density, double bias_rw_density, double bias0, unsigned seed)
  : n_(white_density), k_(bias_rw_density), bias_(bias0), gen_(seed), g_(0.0, 1.0) {}

  // mesure = vérité + biais + bruit blanc ; dt > 0
  double measure(double truth, double dt)
  {
    bias_ += k_ * std::sqrt(dt) * g_(gen_);
    return truth + bias_ + n_ / std::sqrt(dt) * g_(gen_);
  }
  double bias() const {return bias_;}
  double sigma(double dt) const {return n_ / std::sqrt(dt);}

private:
  double n_, k_, bias_;
  std::mt19937 gen_;
  std::normal_distribution<double> g_;
};

struct LocalGeodetic
{
  double lat0_deg, lon0_deg, alt0;
  static constexpr double kR = 6378137.0;  // rayon équatorial WGS84
  void to_geodetic(double x_east, double y_north, double & lat, double & lon) const
  {
    const double lat0 = lat0_deg * M_PI / 180.0;
    lat = lat0_deg + (y_north / kR) * 180.0 / M_PI;
    lon = lon0_deg + (x_east / (kR * std::cos(lat0))) * 180.0 / M_PI;
  }
  void to_local(double lat, double lon, double & x_east, double & y_north) const
  {
    const double lat0 = lat0_deg * M_PI / 180.0;
    y_north = (lat - lat0_deg) * M_PI / 180.0 * kR;
    x_east = (lon - lon0_deg) * M_PI / 180.0 * kR * std::cos(lat0);
  }
};

}  // namespace f1_sensors
