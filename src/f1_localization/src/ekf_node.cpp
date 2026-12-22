// Nœud de localisation : fusionne /sensors/imu (prédiction 100 Hz + cap AHRS), /sensors/gnss/odom (10 Hz,
// latence compensée), /sensors/wheel_speed. Publie /localization/odom et, si la vérité terrain /odom est
// disponible, l'erreur de position /localization/error_m (validation du jumeau).
#include <cmath>
#include <memory>

#include "f1_localization/ekf.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float64.hpp"

namespace f1_localization
{

static double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class EkfNode : public rclcpp::Node
{
public:
  explicit EkfNode(const rclcpp::NodeOptions & opt)
  : Node("ekf_localization", opt)
  {
    EkfNoise n;
    n.gyro_sigma = declare_parameter("noise.gyro_sigma", 0.017);
    n.accel_sigma = declare_parameter("noise.accel_sigma", 0.2);
    n.bias_rw = declare_parameter("noise.bias_rw", 2e-5);
    n.pos_rw = declare_parameter("noise.pos_rw", 0.01);
    ekf_ = Ekf(n);
    gnss_sigma_ = declare_parameter("gnss_sigma", 0.02);
    wheel_sigma_ = declare_parameter("wheel_sigma", 0.15);
    heading_sigma_ = declare_parameter("heading_sigma", 0.005);
    heading_every_ = declare_parameter("heading_update_every", 10);
    use_gnss_ = declare_parameter("use_gnss", true);
    use_lidar_ = declare_parameter("use_lidar", true);

    pub_ = create_publisher<nav_msgs::msg::Odometry>("localization/odom", 10);
    pub_err_ = create_publisher<std_msgs::msg::Float64>("localization/error_m", 10);
    pub_fix_ = create_publisher<std_msgs::msg::Float64>("localization/fix_age", 10);
    pub_rej_ = create_publisher<std_msgs::msg::Float64>("localization/lidar_rejects", 10);
    lidar_gate_m_ = declare_parameter("lidar_gate_m", 3.0);
    auto qos = rclcpp::SensorDataQoS();
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>("sensors/imu", qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    sub_gnss_ = create_subscription<nav_msgs::msg::Odometry>("sensors/gnss/odom", qos,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_gnss(*m);});
    sub_lidar_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("localization/lidar_pose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {on_lidar(*m);});
    sub_wheel_ = create_subscription<std_msgs::msg::Float64>("sensors/wheel_speed", qos,
        [this](std_msgs::msg::Float64::ConstSharedPtr m) {
          wheel_ = m->data;
          if (ekf_.initialized()) {ekf_.update_speed(m->data, wheel_sigma_);}
        });
    sub_truth_ = create_subscription<nav_msgs::msg::Odometry>("odom", 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {truth_ = *m; has_truth_ = true;});
  }

private:
  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    const rclcpp::Time t(m.header.stamp);
    yaw_ = yaw_of(m.orientation);
    if (ekf_.initialized()) {
      const double dt = std::clamp((t - last_imu_).seconds(), 0.0, 0.05);
      ekf_.predict(m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, dt);
      if (++imu_count_ % heading_every_ == 0) {ekf_.update_heading(yaw_, heading_sigma_);}
      publish(m.header.stamp);
    }
    last_imu_ = t;
  }

  // Pose LiDAR (recalage sur carte) : position + cap, covariance de l'ICP, latence compensée comme le GNSS
  void on_lidar(const geometry_msgs::msg::PoseWithCovarianceStamped & m)
  {
    use_lidar_ = get_parameter("use_lidar").as_bool();
    if (!use_lidar_ || !ekf_.initialized()) {return;}
    double x = m.pose.pose.position.x, y = m.pose.pose.position.y;
    const auto & q = m.pose.pose.orientation;
    double psi = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const double lat = std::clamp((last_imu_ - rclcpp::Time(m.header.stamp)).seconds(), 0.0, 0.3);
    const auto & s = ekf_.state();
    const double c = std::cos(s(Ekf::PSI)), sn = std::sin(s(Ekf::PSI));
    x += (s(Ekf::VX) * c - s(Ekf::VY) * sn) * lat;
    y += (s(Ekf::VX) * sn + s(Ekf::VY) * c) * lat;
    psi += ekf_.yaw_rate() * lat;
    const double sig = std::sqrt(std::max(m.pose.covariance[0], m.pose.covariance[7]));
    // porte de validation : un recalage à plus de lidar_gate_m de l'estimation est rejeté (prior faux, carte
    // ambiguë) ; le nombre de rejets consécutifs est publié pour la surveillance de sécurité
    const double d = std::hypot(x - s(Ekf::X), y - s(Ekf::Y));
    if (d > lidar_gate_m_) {
      ++lidar_rejects_;
      std_msgs::msg::Float64 r; r.data = lidar_rejects_; pub_rej_->publish(r);
      return;
    }
    lidar_rejects_ = 0;
    ekf_.update_position(x, y, sig);
    last_fix_ = last_imu_;
    ekf_.update_heading(psi, std::sqrt(m.pose.covariance[35]));
  }

  void on_gnss(const nav_msgs::msg::Odometry & m)
  {
    double x = m.pose.pose.position.x, y = m.pose.pose.position.y;
    if (!ekf_.initialized()) {
      last_fix_ = rclcpp::Time(m.header.stamp);
      ekf_.reset(x, y, yaw_, wheel_);  // initialisation toujours par le GNSS (comme au départ des stands)
      return;
    }
    use_gnss_ = get_parameter("use_gnss").as_bool();   // modifiable en roulant (coupure GPS : ros2 param set)
    if (!use_gnss_) {return;}
    // latence : la mesure date de m.stamp ; on la transporte à l'instant courant avec la vitesse estimée
    const double lat = std::clamp((last_imu_ - rclcpp::Time(m.header.stamp)).seconds(), 0.0, 0.3);
    const auto & s = ekf_.state();
    const double c = std::cos(s(Ekf::PSI)), sn = std::sin(s(Ekf::PSI));
    x += (s(Ekf::VX) * c - s(Ekf::VY) * sn) * lat;
    y += (s(Ekf::VX) * sn + s(Ekf::VY) * c) * lat;
    ekf_.update_position(x, y, gnss_sigma_);
    last_fix_ = last_imu_;
  }

  void publish(const builtin_interfaces::msg::Time & stamp)
  {
    const auto & s = ekf_.state();
    const auto & P = ekf_.cov();
    nav_msgs::msg::Odometry o;
    o.header.stamp = stamp;
    o.header.frame_id = "map";
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = s(Ekf::X);
    o.pose.pose.position.y = s(Ekf::Y);
    o.pose.pose.orientation.z = std::sin(0.5 * s(Ekf::PSI));
    o.pose.pose.orientation.w = std::cos(0.5 * s(Ekf::PSI));
    o.pose.covariance[0] = P(0, 0); o.pose.covariance[1] = P(0, 1);
    o.pose.covariance[6] = P(1, 0); o.pose.covariance[7] = P(1, 1);
    o.pose.covariance[35] = P(2, 2);
    o.twist.twist.linear.x = s(Ekf::VX);
    o.twist.twist.linear.y = s(Ekf::VY);
    o.twist.twist.angular.z = ekf_.yaw_rate();
    o.twist.covariance[0] = P(3, 3); o.twist.covariance[7] = P(4, 4);
    pub_->publish(o);
    // âge du dernier recalage absolu (GNSS ou LiDAR) : au-delà, l'EKF ne fait plus que de l'estime
    std_msgs::msg::Float64 fa; fa.data = (last_imu_ - last_fix_).seconds(); pub_fix_->publish(fa);
    if (has_truth_) {
      std_msgs::msg::Float64 e;
      e.data = std::hypot(s(Ekf::X) - truth_.pose.pose.position.x, s(Ekf::Y) - truth_.pose.pose.position.y);
      pub_err_->publish(e);
    }
  }

  Ekf ekf_;
  double gnss_sigma_, wheel_sigma_, heading_sigma_, yaw_ = 0.0, wheel_ = 0.0;
  int heading_every_;
  long imu_count_ = 0;
  rclcpp::Time last_imu_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Odometry truth_;
  bool has_truth_ = false;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_err_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_lidar_;
  bool use_gnss_{true}, use_lidar_{true};
  double lidar_gate_m_{3.0};
  int lidar_rejects_{0};
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rej_, pub_fix_;
  rclcpp::Time last_fix_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_gnss_, sub_truth_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_wheel_;
};

}  // namespace f1_localization

RCLCPP_COMPONENTS_REGISTER_NODE(f1_localization::EkfNode)
