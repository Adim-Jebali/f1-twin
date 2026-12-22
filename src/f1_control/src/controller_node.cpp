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
      auto mpc = std::make_shared<Mpc>(std::move(line), m);
      compute_ = [mpc](const VehicleSnapshot & v, double dt) {return mpc->compute(v, dt);};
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
    m.throttle_brake = c.throttle_brake;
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
  bool use_ekf_{false}, have_ekf_{false};
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr frenet_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace f1_control

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_control::ControllerNode)
