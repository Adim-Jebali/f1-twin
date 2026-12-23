#include "f1_control/mpc.hpp"

#include <algorithm>
#include <cmath>

namespace f1_control
{

namespace
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}

Mpc::Mpc(Raceline line, MpcParams p)
: line_(std::move(line)), p_(p),
  u_warm_(Eigen::VectorXd::Zero(p.horizon)), y_warm_(Eigen::VectorXd::Zero(2 * p.horizon)) {}

Command Mpc::compute(const VehicleSnapshot & s, double dt)
{
  using Eigen::MatrixXd;
  using Eigen::VectorXd;
  Command cmd;
  const std::size_t i = line_.nearest(s.x, s.y, hint_);
  hint_ = static_cast<long>(i);
  cmd.idx = i;
  const auto & r0 = line_.points()[i];
  const double v = std::max(s.vx, 5.0);

  // Erreurs dans le repère de Frenet de la référence (e_y > 0 à gauche)
  const double dx = s.x - r0.x, dy = s.y - r0.y;
  const double ey = -std::sin(r0.psi) * dx + std::cos(r0.psi) * dy;
  const double epsi = wrap(s.psi - r0.psi);
  ey_ = ey;

  // Paramètres variants sur l'horizon : vitesse prévue (référence mise à l'échelle) et courbure
  const int N = p_.horizon;
  const double h = p_.dt;
  std::vector<double> vk(N), kk(N);
  double sk = 0.0;
  for (int k = 0; k < N; ++k) {
    const auto & q = line_.points()[line_.advance(i, sk)];
    vk[k] = std::max(5.0, k == 0 ? v : std::min(p_.speed_scale * q.v, v + 15.0 * k * h));
    kk[k] = q.kappa;
    sk += vk[k] * h;
  }

  // Prédiction condensée : X_{k+1} = A_k X_k + B_k u_k + c_k ; on garde X_{k+1} = F x0 + G U + g
  constexpr int nx = 5;
  using Mat5 = Eigen::Matrix<double, nx, nx>;
  using Vec5 = Eigen::Matrix<double, nx, 1>;
  const double L = p_.lf + p_.lr, g0 = 9.81;
  Vec5 x0;
  x0 << ey, epsi, s.vy, s.r, s.delta;
  MatrixXd G = MatrixXd::Zero(nx, N);
  Mat5 F = Mat5::Identity();
  Vec5 g = Vec5::Zero();
  MatrixXd H = MatrixXd::Zero(N, N);
  VectorXd f = VectorXd::Zero(N);
  for (int k = 0; k < N; ++k) {
    const double vv = vk[k];
    const double aero = 0.5 * p_.rho_air * p_.cla * vv * vv;
    const double fzf = p_.mass * g0 * p_.lr / L + p_.balance_front * aero;
    const double fzr = p_.mass * g0 * p_.lf / L + (1.0 - p_.balance_front) * aero;
    const double cf = p_.stiffness_scale * p_.pac_b * p_.pac_c * p_.mu * fzf;
    const double cr = p_.stiffness_scale * p_.pac_b * p_.pac_c * p_.mu * fzr;
    Mat5 Ac = Mat5::Zero();
    Ac(0, 1) = vv; Ac(0, 2) = 1.0;
    Ac(1, 3) = 1.0;
    Ac(2, 2) = -(cf + cr) / (p_.mass * vv);
    Ac(2, 3) = -vv - (cf * p_.lf - cr * p_.lr) / (p_.mass * vv);
    Ac(2, 4) = cf / p_.mass;
    Ac(3, 2) = -(cf * p_.lf - cr * p_.lr) / (p_.iz * vv);
    Ac(3, 3) = -(cf * p_.lf * p_.lf + cr * p_.lr * p_.lr) / (p_.iz * vv);
    Ac(3, 4) = cf * p_.lf / p_.iz;
    Vec5 bc = Vec5::Zero(); bc(4) = 1.0;
    Vec5 cc = Vec5::Zero(); cc(1) = -vv * kk[k];
    // Discrétisation par 10 sous-pas d'Euler : A_d = (I + A h/10)^10, B_d et c_d cumulés
    const int m = 10;
    const Mat5 Ab = Mat5::Identity() + Ac * (h / m);
    Mat5 Ad = Mat5::Identity();
    Vec5 Bd = Vec5::Zero(), cd = Vec5::Zero();
    for (int j = 0; j < m; ++j) {
      Ad = Ab * Ad;
      Bd = Ab * Bd + bc * (h / m);
      cd = Ab * cd + cc * (h / m);
    }
    F = Ad * F;
    G = Ad * G;
    G.col(k) += Bd;
    g = Ad * g + cd;
    // Référence de régime établi : delta_ss = L kappa + m v^2 kappa / L (lr/Cf - lf/Cr), r_ss = v kappa
    const double delta_ss = L * kk[k] + p_.mass * vv * vv * kk[k] / L * (p_.lr / cf - p_.lf / cr);
    Vec5 w;
    w << (k == N - 1 ? p_.q_ey_terminal : p_.q_ey), p_.q_epsi, 0.0, p_.q_r, p_.r_delta;
    Vec5 ref = Vec5::Zero();
    ref(3) = vv * kk[k];
    ref(4) = delta_ss;
    const Vec5 off = F * x0 + g - ref;
    H.noalias() += G.transpose() * w.asDiagonal() * G;
    f.noalias() += G.transpose() * w.asDiagonal() * off;
  }
  H.diagonal().array() += p_.r_u;

  // Contraintes : l <= A U <= u avec A = [I ; T], T triangulaire (delta_k = delta0 + h sum u)
  MatrixXd Ac = MatrixXd::Zero(2 * N, N);
  Ac.topRows(N).setIdentity();
  for (int k = 0; k < N; ++k) {Ac.block(N + k, 0, 1, k + 1).setConstant(h);}
  VectorXd lo(2 * N), hi(2 * N);
  lo.head(N).setConstant(-p_.max_steer_rate);
  hi.head(N).setConstant(p_.max_steer_rate);
  lo.tail(N).setConstant(-p_.max_steer - s.delta);
  hi.tail(N).setConstant(p_.max_steer - s.delta);

  // ADMM (Stellato et al., OSQP) avec départ à chaud décalé d'un pas
  VectorXd U(N);
  U.head(N - 1) = u_warm_.tail(N - 1);
  U(N - 1) = u_warm_(N - 1);
  VectorXd z = (Ac * U).cwiseMax(lo).cwiseMin(hi), y = y_warm_;
  const double rho = p_.rho, sig = p_.sigma;
  const Eigen::LLT<MatrixXd> llt(H + sig * MatrixXd::Identity(N, N) + rho * Ac.transpose() * Ac);
  int it = 0;
  for (; it < p_.admm_iters; ++it) {
    const VectorXd Ut = llt.solve(sig * U - f + Ac.transpose() * (rho * z - y));
    const VectorXd AU = Ac * Ut;
    const VectorXd zn = (AU + y / rho).cwiseMax(lo).cwiseMin(hi);
    y += rho * (AU - zn);
    const double r_prim = (AU - zn).lpNorm<Eigen::Infinity>();
    const double r_dual = (rho * Ac.transpose() * (zn - z)).lpNorm<Eigen::Infinity>();
    U = Ut;
    z = zn;
    if (r_prim < 1e-4 && r_dual < 1e-4) {break;}
  }
  iters_ = it;
  u_warm_ = U;
  y_warm_ = y;

  cmd.steer_rate = std::clamp(U(0), -p_.max_steer_rate, p_.max_steer_rate);
  cmd.delta_ref = std::clamp(s.delta + h * U(0), -p_.max_steer, p_.max_steer);

  // Longitudinal : identique au pure pursuit (profil anticipé, feedforward ax + PI)
  const auto & ref = line_.points()[line_.advance(i, std::max(s.vx, 5.0) * p_.brake_preview)];
  const auto zone = [this](double sz) {
      const int z = std::clamp(static_cast<int>(6.0 * sz / line_.length()), 0, 5);
      return p_.zone_scale[z];
    };
  if (p_.slip_beta_max > 0.0) {
    const double beta = std::abs(std::atan2(s.vy, std::max(s.vx, 5.0)));
    const double ex = beta / p_.slip_beta_max - 1.0;
    grip_adapt_ += dt * (ex > 0.0 ? -p_.slip_k_down * ex : p_.slip_k_up);
    grip_adapt_ = std::clamp(grip_adapt_, p_.slip_floor, 1.0);
  }
  if (p_.mu_est) {
    // force latérale mesurée (repère véhicule) contre le modèle à adhérence unitaire : Fy = mu * phi
    if (have_prev_ && dt > 0.0) {
      const double ay = (s.vy - prev_.vy) / dt + s.vx * s.r;
      const double ax = (s.vx - prev_.vx) / dt - s.vy * s.r;
      const double vxs = std::max(s.vx, 5.0), L = p_.lf + p_.lr, g0 = 9.81;
      const double aero = 0.5 * p_.rho_air * p_.cla * (s.vx * s.vx + s.vy * s.vy);
      const double fzf = p_.mass * g0 * p_.lr / L + p_.balance_front * aero;
      const double fzr = p_.mass * g0 * p_.lf / L + (1.0 - p_.balance_front) * aero;
      auto pac = [this](double a) {
          const double ba = p_.pac_b * a;
          return std::sin(p_.pac_c * std::atan(ba - 0.2 * (ba - std::atan(ba))));
        };
      const double af = s.delta - std::atan2(s.vy + p_.lf * s.r, vxs), ar = -std::atan2(s.vy - p_.lr * s.r, vxs);
      const double phi = fzf * pac(af) * std::cos(s.delta) + fzr * pac(ar);
      // seulement en appui latéral franc et sans gros effort longitudinal (l'ellipse biaiserait l'estimation)
      if (std::abs(ay) > p_.mu_est_min_ay && std::abs(ax) < 8.0 && std::abs(phi) > 1e3) {
        rls_num_ = p_.mu_est_forget * rls_num_ + p_.mass * ay * phi;
        rls_den_ = p_.mu_est_forget * rls_den_ + phi * phi;
        if (rls_den_ > 0.0) {
          const double mu_hat = rls_num_ / rls_den_;
          grip_adapt_ = std::clamp(mu_hat / p_.mu, p_.mu_est_floor, p_.mu_est_ceil);
        }
      }
    }
    prev_ = s; have_prev_ = true;
  }
  const double zs = std::min(zone(ref.s), zone(r0.s)) * std::sqrt(grip_adapt_);
  cmd.v_ref = p_.speed_scale * zs * std::min(ref.v, r0.v);
  const double err = cmd.v_ref - s.vx;
  integral_ = std::clamp(integral_ + err * dt, -20.0, 20.0);
  double thr;
  if (p_.inverse_longitudinal) {
    // Inversion du modèle : force requise = m (a_ref + k e_v) + traînée + roulement
    const double vx = std::max(s.vx, 5.0);
    const double aero = 0.5 * p_.rho_air * vx * vx;
    const double fz = p_.mass * 9.81 + aero * p_.cla;
    const double a_cmd = p_.speed_scale * p_.speed_scale * zs * zs * ref.ax + p_.accel_gain * err + p_.ki_speed * integral_;
    const double f_req = p_.mass * a_cmd + aero * p_.cda + p_.c_roll * fz;
    thr = f_req >= 0.0 ? f_req * vx / p_.power_max : f_req / (p_.brake_scale * p_.mu * fz);
    thr = std::clamp(thr, -1.0, 1.0);
  } else {
    thr = std::clamp(
      p_.ax_ff_gain * p_.speed_scale * p_.speed_scale * ref.ax + p_.kp_speed * err + p_.ki_speed * integral_,
      -1.0, 1.0);
  }
  // Cercle d'adhérence (rôle du pied droit du pilote) : la traction n'utilise que la part d'adhérence
  // laissée libre par l'accélération latérale mesurée a_y = v r
  const double ay_lim = p_.mu * (9.81 + 0.5 * p_.rho_air * p_.cla * s.vx * s.vx / p_.mass);
  const double use = std::min(1.0, std::abs(s.vx * s.r) / (p_.friction_margin * ay_lim));
  if (thr > 0.0) {
    thr *= std::sqrt(std::max(0.0, 1.0 - use * use));
    if (thr < 1e-3) {integral_ -= err * dt;}  // anti-emballement de l'intégrale
  }
  cmd.throttle_brake = thr;
  return cmd;
}

}  // namespace f1_control
