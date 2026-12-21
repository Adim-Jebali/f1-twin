// Nœud controller : pure pursuit + profil de vitesse de la raceline. Chronomètre aussi les tours
// (passage de la ligne = retour de l'indice raceline vers 0) et compte les sorties de piste (|ey| > limite).
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "f1_control/pure_pursuit.hpp"
#include "f1_msgs/msg/control_cmd.hpp"
#include "f1_msgs/msg/vehicle_state.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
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
    pp_ = std::make_unique<PurePursuit>(Raceline::from_csv(csv), p);
    RCLCPP_INFO(get_logger(), "raceline : %zu points, %.1f m, vitesse visée %.0f %%",
      pp_->raceline().points().size(), pp_->raceline().length(), 100.0 * p.speed_scale);

    cmd_pub_ = create_publisher<f1_msgs::msg::ControlCmd>("control_cmd", 10);
    lap_pub_ = create_publisher<std_msgs::msg::Float64>("lap_time", rclcpp::QoS(10).transient_local());
    state_sub_ = create_subscription<f1_msgs::msg::VehicleState>(
      "vehicle_state", 10, [this](f1_msgs::msg::VehicleState::SharedPtr m) {state_ = *m;});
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
    const Command c = pp_->compute({s.x, s.y, s.psi, s.vx, s.delta}, 1.0 / rate_);
    f1_msgs::msg::ControlCmd m;
    m.header.stamp = now();
    m.steer_rate = c.steer_rate;
    m.throttle_brake = c.throttle_brake;
    cmd_pub_->publish(m);
    lap_timing(c.idx, rclcpp::Time(s.header.stamp));
  }

  void lap_timing(std::size_t idx, const rclcpp::Time & t)
  {
    const std::size_t n = pp_->raceline().points().size();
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

  std::unique_ptr<PurePursuit> pp_;
  std::optional<f1_msgs::msg::VehicleState> state_;
  std::optional<std::size_t> last_idx_;
  std::optional<rclcpp::Time> lap_start_;
  double rate_{100.0}, off_track_ey_{7.0};
  bool off_track_{false};
  int off_track_count_{0}, laps_{0};
  rclcpp::Publisher<f1_msgs::msg::ControlCmd>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lap_pub_;
  rclcpp::Subscription<f1_msgs::msg::VehicleState>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr frenet_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace f1_control

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_control::ControllerNode)
