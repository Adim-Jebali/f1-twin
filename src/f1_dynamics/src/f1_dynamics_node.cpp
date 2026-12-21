// Nœud f1_dynamics : intègre le modèle « usine » à haute fréquence (substeps RK4),
// publie l'état, l'odométrie et la TF map -> base_link.
#include <chrono>
#include <memory>
#include <mutex>

#include "f1_dynamics/vehicle_model.hpp"
#include "f1_msgs/msg/control_cmd.hpp"
#include "f1_msgs/msg/vehicle_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace f1_dynamics
{

class F1DynamicsNode : public rclcpp::Node
{
public:
  explicit F1DynamicsNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("f1_dynamics", opts)
  {
    VehicleParams p;
    p.mass = declare_parameter("vehicle.mass", p.mass);
    p.iz = declare_parameter("vehicle.iz", p.iz);
    p.lf = declare_parameter("vehicle.lf", p.lf);
    p.lr = declare_parameter("vehicle.lr", p.lr);
    p.h_cg = declare_parameter("vehicle.h_cg", p.h_cg);
    p.rho = declare_parameter("aero.rho", p.rho);
    p.cla = declare_parameter("aero.cla", p.cla);
    p.cda = declare_parameter("aero.cda", p.cda);
    p.aero_balance_front = declare_parameter("aero.balance_front", p.aero_balance_front);
    p.drs_cda_reduction = declare_parameter("aero.drs_cda_reduction", p.drs_cda_reduction);
    p.power_max = declare_parameter("powertrain.power_max", p.power_max);
    p.brake_bias_front = declare_parameter("powertrain.brake_bias_front", p.brake_bias_front);
    p.c_roll = declare_parameter("powertrain.c_roll", p.c_roll);
    p.brake_scale = declare_parameter("powertrain.brake_scale", p.brake_scale);
    p.traction_scale = declare_parameter("tyre.traction_scale", p.traction_scale);
    p.mu = declare_parameter("tyre.mu", p.mu);
    p.pac_b = declare_parameter("tyre.B", p.pac_b);
    p.pac_c = declare_parameter("tyre.C", p.pac_c);
    p.pac_e = declare_parameter("tyre.E", p.pac_e);
    p.max_steer = declare_parameter("actuators.max_steer", p.max_steer);
    p.max_steer_rate = declare_parameter("actuators.max_steer_rate", p.max_steer_rate);
    model_.set_params(p);

    const double pub_rate = declare_parameter("sim.publish_rate", 100.0);
    substeps_ = declare_parameter("sim.substeps", 10);
    cmd_timeout_ = declare_parameter("sim.cmd_timeout", 0.2);
    frame_id_ = declare_parameter("frame_id", std::string("map"));
    child_frame_id_ = declare_parameter("child_frame_id", std::string("base_link"));
    init_ = {
      declare_parameter("initial.x", 0.0), declare_parameter("initial.y", 0.0),
      declare_parameter("initial.psi", 0.0), declare_parameter("initial.vx", 0.0),
      0.0, 0.0, 0.0};
    dt_ = 1.0 / (pub_rate * substeps_);
    state_ = init_;

    state_pub_ = create_publisher<f1_msgs::msg::VehicleState>("vehicle_state", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    cmd_sub_ = create_subscription<f1_msgs::msg::ControlCmd>(
      "control_cmd", 10, [this](f1_msgs::msg::ControlCmd::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        input_.steer_rate = m->steer_rate;
        input_.throttle_brake = m->throttle_brake;
        last_cmd_ = now();
      });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> lk(mtx_);
        state_ = init_;
        input_ = Input{};
        res->success = true;
        res->message = "état réinitialisé";
      });

    last_cmd_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / pub_rate), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "f1_dynamics : pas d'intégration %.4f s, %d substeps", dt_, substeps_);
  }

private:
  void tick()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if ((now() - last_cmd_).seconds() > cmd_timeout_) {
      input_ = Input{0.0, -0.3, false};  // sécurité : pas de commande récente -> freinage doux
    }
    for (int i = 0; i < substeps_; ++i) {
      state_ = model_.step_rk4(state_, input_, dt_);
    }
    Forces f;
    model_.derivatives(state_, input_, &f);
    publish(f);
  }

  void publish(const Forces & f)
  {
    const auto stamp = now();
    f1_msgs::msg::VehicleState s;
    s.header.stamp = stamp;
    s.header.frame_id = frame_id_;
    s.x = state_[X]; s.y = state_[Y]; s.psi = state_[PSI];
    s.vx = state_[VX]; s.vy = state_[VY]; s.r = state_[R]; s.delta = state_[DELTA];
    s.ax = f.ax; s.ay = f.ay; s.throttle_brake = input_.throttle_brake;
    s.fz_front = f.fz_f; s.fz_rear = f.fz_r;
    state_pub_->publish(s);

    nav_msgs::msg::Odometry o;
    o.header = s.header;
    o.child_frame_id = child_frame_id_;
    o.pose.pose.position.x = s.x;
    o.pose.pose.position.y = s.y;
    o.pose.pose.orientation.z = std::sin(0.5 * s.psi);
    o.pose.pose.orientation.w = std::cos(0.5 * s.psi);
    o.twist.twist.linear.x = s.vx;
    o.twist.twist.linear.y = s.vy;
    o.twist.twist.angular.z = s.r;
    odom_pub_->publish(o);

    geometry_msgs::msg::TransformStamped t;
    t.header = s.header;
    t.child_frame_id = child_frame_id_;
    t.transform.translation.x = s.x;
    t.transform.translation.y = s.y;
    t.transform.rotation = o.pose.pose.orientation;
    tf_->sendTransform(t);
  }

  VehicleModel model_;
  State state_{}, init_{};
  Input input_{};
  double dt_{0.001}, cmd_timeout_{0.2};
  int substeps_{10};
  std::string frame_id_, child_frame_id_;
  rclcpp::Time last_cmd_;
  std::mutex mtx_;
  rclcpp::Publisher<f1_msgs::msg::VehicleState>::SharedPtr state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<f1_msgs::msg::ControlCmd>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace f1_dynamics

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_dynamics::F1DynamicsNode)
