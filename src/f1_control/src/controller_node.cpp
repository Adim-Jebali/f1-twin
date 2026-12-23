// Nœud controller : MPC LTV (par défaut) ou pure pursuit + profil de vitesse de la raceline. Chronomètre aussi les tours
// (passage de la ligne = retour de l'indice raceline vers 0) et compte les sorties de piste (|ey| > limite).
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "f1_control/pure_pursuit.hpp"
#include "f1_control/mpc.hpp"
#ifdef F1_HAS_POLICY
#include "f1_control/policy.hpp"
#endif
#include <functional>
#include <vector>
#include "f1_msgs/msg/control_cmd.hpp"
#include "f1_msgs/msg/vehicle_state.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include <map>
#include <algorithm>
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace f1_control
{

class ControllerNode : public rclcpp::Node
{
public:
  explicit ControllerNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("controller", opts)
  {
    PurePursuitParams p;
    p.wheelbase = declare_parameter("wheelbase", p.wheelbase);
    p.lookahead_min = declare_parameter("pure_pursuit.lookahead_min", p.lookahead_min);
    p.lookahead_gain = declare_parameter("pure_pursuit.lookahead_gain", p.lookahead_gain);
    p.steer_gain = declare_parameter("pure_pursuit.steer_gain", p.steer_gain);
    p.max_steer = declare_parameter("actuators.max_steer", p.max_steer);
    p.max_steer_rate = declare_parameter("actuators.max_steer_rate", p.max_steer_rate);
    p.speed_scale = declare_parameter("speed.scale", p.speed_scale);
    p.kp_speed = declare_parameter("speed.kp", p.kp_speed);
    p.ki_speed = declare_parameter("speed.ki", p.ki_speed);
    p.ax_ff_gain = declare_parameter("speed.ax_ff_gain", p.ax_ff_gain);
    p.brake_preview = declare_parameter("speed.brake_preview", p.brake_preview);
    off_track_ey_ = declare_parameter("monitor.off_track_ey", 7.0);
    rate_ = declare_parameter("rate", 100.0);

    std::string csv = declare_parameter("raceline_csv", std::string("raceline.csv"));
    if (csv.empty() || csv[0] != '/') {
      csv = ament_index_cpp::get_package_share_directory("f1_track") + "/data/" + csv;
    }
    const std::string type = declare_parameter("type", std::string("mpc"));
    Raceline line = Raceline::from_csv(csv);
    n_points_ = line.points().size();
    RCLCPP_INFO(get_logger(), "contrôleur %s, raceline %s : %zu points, %.1f m",
      type.c_str(), csv.c_str(), n_points_, line.length());
    if (type == "mpc") {
      MpcParams m;
      m.horizon = declare_parameter("mpc.horizon", m.horizon);
      m.dt = declare_parameter("mpc.dt", m.dt);
      m.mass = declare_parameter("vehicle.mass", m.mass);
      m.iz = declare_parameter("vehicle.iz", m.iz);
      m.lf = declare_parameter("vehicle.lf", m.lf);
      m.lr = declare_parameter("vehicle.lr", m.lr);
      m.mu = declare_parameter("vehicle.mu", m.mu);
      m.cla = declare_parameter("vehicle.cla", m.cla);
      m.q_ey = declare_parameter("mpc.q_ey", m.q_ey);
      m.q_epsi = declare_parameter("mpc.q_epsi", m.q_epsi);
      m.q_r = declare_parameter("mpc.q_r", m.q_r);
      m.r_u = declare_parameter("mpc.r_u", m.r_u);
      m.r_delta = declare_parameter("mpc.r_delta", m.r_delta);
      m.stiffness_scale = declare_parameter("mpc.stiffness_scale", m.stiffness_scale);
      m.friction_margin = declare_parameter("mpc.friction_margin", m.friction_margin);
      m.max_steer = p.max_steer;
      m.max_steer_rate = p.max_steer_rate;
      m.speed_scale = p.speed_scale;
      m.kp_speed = declare_parameter("mpc.kp_speed", m.kp_speed);
      m.ki_speed = p.ki_speed;
      m.ax_ff_gain = p.ax_ff_gain;
      m.brake_preview = declare_parameter("mpc.brake_preview", m.brake_preview);
      m.cda = declare_parameter("vehicle.cda", m.cda);
      m.power_max = declare_parameter("vehicle.power_max", m.power_max);
      m.brake_scale = declare_parameter("vehicle.brake_scale", m.brake_scale);
      m.accel_gain = declare_parameter("mpc.accel_gain", m.accel_gain);
      const auto zs = declare_parameter("mpc.zone_scale", std::vector<double>(m.zone_scale.begin(), m.zone_scale.end()));
      for (std::size_t k = 0; k < m.zone_scale.size() && k < zs.size(); ++k) {m.zone_scale[k] = zs[k];}
      base_ = m;
      line_ = std::make_shared<Raceline>(line);
      // modes de conduite : profils MPC réglés (fm, q_ey, accel_gain, brake_preview, stiffness_scale, zones x6)
      for (const auto & name : {"mpc_qualif", "mpc_robust", "mpc_safe"}) {
        const auto v = declare_parameter("modes." + std::string(name), std::vector<double>{});
        if (v.size() == 11) {profiles_[name] = v; available_.push_back(name);}
      }
      // hybride : profil robuste + adhérence estimée en ligne (la vitesse visée suit l'adhérence mesurée)
      if (profiles_.count("mpc_robust")) {profiles_["mpc_hybrid"] = profiles_["mpc_robust"]; available_.push_back("mpc_hybrid");}
      mu_pub_ = create_publisher<std_msgs::msg::Float64>("controller/mu_ratio", 10);
#ifdef F1_HAS_POLICY
      policy_onnx_ = declare_parameter("modes.imitation_onnx", std::string(""));
      if (!policy_onnx_.empty()) {available_.push_back("imitation");}
#endif
      auto mpc = std::make_shared<Mpc>(std::move(line), m);
      compute_ = [mpc](const VehicleSnapshot & v, double dt) {return mpc->compute(v, dt);};
      active_mode_ = declare_parameter("driving_mode", std::string("mpc_robust"));
      if (profiles_.count(active_mode_)) {apply_mode(active_mode_);}
      declare_parameter("driving_mode_active", active_mode_);
      declare_parameter("driving_modes_available", available_);
      mode_pub_ = create_publisher<std_msgs::msg::String>("controller/driving_mode_active",
          rclcpp::QoS(1).transient_local());
      param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
          rcl_interfaces::msg::SetParametersResult r; r.successful = true;
          for (const auto & q : ps) {
            if (q.get_name() == "driving_mode") {
              const auto want = q.as_string();
              if (std::find(available_.begin(), available_.end(), want) == available_.end()) {
                r.successful = false; r.reason = "mode inconnu : " + want;
              } else {
                pending_mode_ = want;
                stopped_ = false;   // un nouveau mode réarme après un arrêt de sécurité   // appliqué au prochain passage de la ligne (moment sûr)
                RCLCPP_INFO(get_logger(), "mode %s demandé : appliqué au passage de la ligne", want.c_str());
              }
            }
          }
          return r;
        });
#ifdef F1_HAS_POLICY
    } else if (type == "policy") {
      std::string onnx = declare_parameter("policy.onnx", std::string("policy_bc.onnx"));
      auto pol = std::make_shared<Policy>(std::move(line), onnx, p.max_steer_rate);
      compute_ = [pol](const VehicleSnapshot & v, double dt) {return pol->compute(v, dt);};
#endif
    } else {
      auto pp = std::make_shared<PurePursuit>(std::move(line), p);
      compute_ = [pp](const VehicleSnapshot & v, double dt) {return pp->compute(v, dt);};
    }

    cmd_pub_ = create_publisher<f1_msgs::msg::ControlCmd>("control_cmd", 10);
    lap_pub_ = create_publisher<std_msgs::msg::Float64>("lap_time", rclcpp::QoS(10).transient_local());
    // source d'état : "sim" = état exact du simulateur ; "ekf" = pose et vitesses estimées (localization/odom),
    // seul l'angle de braquage (capteur de direction) vient de vehicle_state
    use_ekf_ = declare_parameter("state_source", std::string("sim")) == "ekf";
    state_sub_ = create_subscription<f1_msgs::msg::VehicleState>(
      "vehicle_state", 10, [this](f1_msgs::msg::VehicleState::SharedPtr m) {
        if (!use_ekf_) {state_ = *m; return;}
        if (!have_ekf_ || !state_) {state_ = *m; return;}
        state_->delta = m->delta;   // tant que l'EKF n'est pas initialisé
      });
    if (use_ekf_) {
      ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "localization/odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr o) {
          if (!state_) {return;}
          const auto & q = o->pose.pose.orientation;
          state_->header.stamp = o->header.stamp;
          state_->x = o->pose.pose.position.x; state_->y = o->pose.pose.position.y;
          state_->psi = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          state_->vx = o->twist.twist.linear.x; state_->vy = o->twist.twist.linear.y; state_->r = o->twist.twist.angular.z;
          have_ekf_ = true;
        });
      RCLCPP_INFO(get_logger(), "Commande sur l'état estimé par l'EKF (localization/odom)");
      // surveillance de sécurité : âge du dernier recalage absolu et fraîcheur de l'EKF
      fix_sub_ = create_subscription<std_msgs::msg::Float64>("localization/fix_age", 10,
          [this](std_msgs::msg::Float64::SharedPtr f) {if (f->data < 1e5) {fix_age_ = f->data;} last_ekf_wall_ = now();});
      degrade_s_ = declare_parameter("safety.degrade_fix_age", 1.0);
      stop_s_ = declare_parameter("safety.stop_fix_age", 3.0);
      safety_pub_ = create_publisher<std_msgs::msg::String>("controller/safety_state", rclcpp::QoS(1).transient_local());
    }
    frenet_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "frenet_pose", 10, [this](geometry_msgs::msg::Vector3Stamped::SharedPtr m) {
        const bool off = std::abs(m->vector.y) > off_track_ey_;
        if (off && !off_track_) {
          ++off_track_count_;
          RCLCPP_WARN(get_logger(), "sortie de piste n°%d à s = %.0f m (ey = %.1f m)",
            off_track_count_, m->vector.x, m->vector.y);
        }
        off_track_ = off;
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});
  }

private:
  void tick()
  {
    if (!state_) {return;}
    const auto & s = *state_;
    const Command c = compute_({s.x, s.y, s.psi, s.vx, s.delta, s.vy, s.r}, 1.0 / rate_);
    f1_msgs::msg::ControlCmd m;
    m.header.stamp = now();
    m.steer_rate = c.steer_rate;
    m.throttle_brake = safety(c.throttle_brake);
    cmd_pub_->publish(m);
    lap_timing(c.idx, rclcpp::Time(s.header.stamp));
  }

  void lap_timing(std::size_t idx, const rclcpp::Time & t)
  {
    const std::size_t n = n_points_;
    if (last_idx_ && *last_idx_ > n * 9 / 10 && idx < n / 10) {  // passage de la ligne
      if (lap_start_) {
        const double lap = (t - *lap_start_).seconds();
        std_msgs::msg::Float64 msg;
        msg.data = lap;
        lap_pub_->publish(msg);
        RCLCPP_INFO(get_logger(), "TOUR %d : %d:%06.3f, %d sortie(s) de piste",
          ++laps_, static_cast<int>(lap / 60), std::fmod(lap, 60.0), off_track_count_);
      }
      lap_start_ = t;
      off_track_count_ = 0;
      if (pending_mode_ && *pending_mode_ != active_mode_) {apply_mode(*pending_mode_);}
      pending_mode_.reset();
    }
    last_idx_ = idx;
  }

  std::function<Command(const VehicleSnapshot &, double)> compute_;
  std::size_t n_points_{0};
  std::optional<f1_msgs::msg::VehicleState> state_;
  std::optional<std::size_t> last_idx_;
  std::optional<rclcpp::Time> lap_start_;
  double rate_{100.0}, off_track_ey_{7.0};
  bool off_track_{false};
  int off_track_count_{0}, laps_{0};
  rclcpp::Publisher<f1_msgs::msg::ControlCmd>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lap_pub_;
  rclcpp::Subscription<f1_msgs::msg::VehicleState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;

  // OK : commande normale ; DEGRADE : plus d'accélération (la voiture ralentit en gardant sa trajectoire) ;
  // ARRET : freinage contrôlé jusqu'à l'arrêt, verrouillé (réarmement : nouveau driving_mode)
  double safety(double tb)
  {
    if (!use_ekf_ || !have_ekf_ || !fix_sub_ || last_ekf_wall_.nanoseconds() == 0) {return tb;}
    const double ekf_age = (now() - last_ekf_wall_).seconds();
    std::string st = "OK";
    if (stopped_ || fix_age_ > stop_s_ || ekf_age > 0.5) {st = "ARRET"; stopped_ = true;}
    else if (fix_age_ > degrade_s_ || ekf_age > 0.1) {st = "DEGRADE";}
    if (st != safety_state_) {
      safety_state_ = st;
      std_msgs::msg::String msg; msg.data = st; safety_pub_->publish(msg);
      RCLCPP_WARN(get_logger(), "sécurité : %s (dernier recalage il y a %.1f s)", st.c_str(), fix_age_);
    }
    if (st == "ARRET") {return state_ && state_->vx > 1.0 ? -0.4 : -1.0;}
    if (st == "DEGRADE") {return std::min(tb, 0.0);}
    return tb;
  }

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr fix_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_pub_;
  double fix_age_{0.0}, degrade_s_{1.0}, stop_s_{3.0};
  rclcpp::Time last_ekf_wall_{0, 0, RCL_ROS_TIME};
  bool stopped_{false};
  std::string safety_state_{"OK"};

  void apply_mode(const std::string & name)
  {
    if (profiles_.count(name)) {
      const auto & v = profiles_.at(name);
      MpcParams m = base_;
      m.friction_margin = v[0]; m.q_ey = v[1]; m.accel_gain = v[2]; m.brake_preview = v[3]; m.stiffness_scale = v[4];
      for (int k = 0; k < 6; ++k) {m.zone_scale[k] = v[5 + k];}
      m.mu_est = (name == "mpc_hybrid");
      auto mpc = std::make_shared<Mpc>(*line_, m);
      auto pub = mu_pub_; auto n = std::make_shared<int>(0);
      compute_ = [mpc, pub, n](const VehicleSnapshot & s, double dt) {
          const auto c = mpc->compute(s, dt);
          if (pub && ++*n % 10 == 0) {std_msgs::msg::Float64 f; f.data = mpc->mu_ratio(); pub->publish(f);}
          return c;
        };
#ifdef F1_HAS_POLICY
    } else if (name == "imitation") {
      auto pol = std::make_shared<Policy>(*line_, policy_onnx_, base_.max_steer_rate);
      compute_ = [pol](const VehicleSnapshot & s, double dt) {return pol->compute(s, dt);};
#endif
    } else {
      return;
    }
    active_mode_ = name;
    if (has_parameter("driving_mode_active")) {set_parameter(rclcpp::Parameter("driving_mode_active", name));}
    if (mode_pub_) {std_msgs::msg::String msg; msg.data = name; mode_pub_->publish(msg);}
    RCLCPP_INFO(get_logger(), "mode de conduite actif : %s", name.c_str());
  }

  MpcParams base_;
  std::shared_ptr<Raceline> line_;
  std::map<std::string, std::vector<double>> profiles_;
  std::vector<std::string> available_;
  std::string active_mode_, policy_onnx_;
  std::optional<std::string> pending_mode_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr mu_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  bool use_ekf_{false}, have_ekf_{false};
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr frenet_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace f1_control

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_control::ControllerNode)
