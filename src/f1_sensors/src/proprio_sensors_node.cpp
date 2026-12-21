// Capteurs proprioceptifs simulés à partir de la vérité terrain /vehicle_state :
//  - IMU 6 axes (sensor_msgs/Imu, 100 Hz) : gyro + accéléromètre avec biais en marche aléatoire,
//    orientation type AHRS (cap bruité) ; gravité incluse sur z.
//  - GNSS (sensor_msgs/NavSatFix, 10 Hz) : bruit horizontal (RTK ~2 cm par défaut) + latence,
//    et la même mesure en repère map (nav_msgs/Odometry) pour la fusion.
//  - Vitesse roue (std_msgs/Float64, 100 Hz) : vitesse longitudinale bruitée + facteur d'échelle
//    (usure / rayon dynamique du pneu).
// Les capteurs extéroceptifs (LiDAR 3D, caméra RGB, segmentation) sont rendus dans Unity.
#include <deque>
#include <memory>

#include "f1_msgs/msg/vehicle_state.hpp"
#include "f1_sensors/noise.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/float64.hpp"

namespace f1_sensors
{

class ProprioSensorsNode : public rclcpp::Node
{
public:
  explicit ProprioSensorsNode(const rclcpp::NodeOptions & opt)
  : Node("proprio_sensors", opt),
    geo_{declare_parameter("gnss.lat0", 45.6156), declare_parameter("gnss.lon0", 9.2811),
         declare_parameter("gnss.alt0", 162.0)}
  {
    const auto seed = static_cast<unsigned>(declare_parameter("seed", 42));
    const double gN = declare_parameter("imu.gyro_noise_density", 1.7e-4);     // rad/s/sqrt(Hz)
    const double gK = declare_parameter("imu.gyro_bias_rw", 2.0e-5);           // rad/s^2/sqrt(Hz)
    const double aN = declare_parameter("imu.accel_noise_density", 2.0e-3);    // m/s^2/sqrt(Hz)
    const double aK = declare_parameter("imu.accel_bias_rw", 3.0e-4);          // m/s^3/sqrt(Hz)
    heading_sigma_ = declare_parameter("imu.heading_sigma", 0.005);            // rad (AHRS)
    gnss_sigma_ = declare_parameter("gnss.sigma_h", 0.02);                     // m (RTK)
    gnss_period_ = 1.0 / declare_parameter("gnss.rate", 10.0);
    gnss_latency_ = declare_parameter("gnss.latency", 0.05);                   // s
    wheel_scale_ = declare_parameter("wheel.scale_error", 0.003);              // 0.3 %
    const double wN = declare_parameter("wheel.noise_density", 0.01);

    gx_ = std::make_unique<NoisyChannel>(gN, gK, 0.0, seed + 1);
    ax_ = std::make_unique<NoisyChannel>(aN, aK, 0.02, seed + 2);
    ay_ = std::make_unique<NoisyChannel>(aN, aK, -0.015, seed + 3);
    az_ = std::make_unique<NoisyChannel>(aN, aK, 0.0, seed + 4);
    hd_ = std::make_unique<NoisyChannel>(heading_sigma_ * std::sqrt(0.01), 0.0, 0.0, seed + 5);
    ge_ = std::make_unique<NoisyChannel>(gnss_sigma_ * std::sqrt(gnss_period_), 0.0, 0.0, seed + 6);
    gn_ = std::make_unique<NoisyChannel>(gnss_sigma_ * std::sqrt(gnss_period_), 0.0, 0.0, seed + 7);
    wv_ = std::make_unique<NoisyChannel>(wN, 0.0, 0.0, seed + 8);

    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("sensors/imu", rclcpp::SensorDataQoS());
    pub_fix_ = create_publisher<sensor_msgs::msg::NavSatFix>("sensors/gnss/fix", rclcpp::SensorDataQoS());
    pub_godom_ = create_publisher<nav_msgs::msg::Odometry>("sensors/gnss/odom", rclcpp::SensorDataQoS());
    pub_wheel_ = create_publisher<std_msgs::msg::Float64>("sensors/wheel_speed", rclcpp::SensorDataQoS());
    sub_ = create_subscription<f1_msgs::msg::VehicleState>(
      "vehicle_state", rclcpp::SensorDataQoS(),
      [this](f1_msgs::msg::VehicleState::ConstSharedPtr m) {on_state(*m);});
  }

private:
  void on_state(const f1_msgs::msg::VehicleState & s)
  {
    const rclcpp::Time t(s.header.stamp);
    const double dt = last_.nanoseconds() > 0 ? std::clamp((t - last_).seconds(), 1e-4, 0.1) : 0.01;
    last_ = t;

    // --- IMU (repère base_link : x avant, y gauche, z haut)
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = s.header.stamp;
    imu.header.frame_id = "imu_link";
    const double yaw = s.psi + hd_->measure(0.0, dt);
    imu.orientation.z = std::sin(0.5 * yaw);
    imu.orientation.w = std::cos(0.5 * yaw);
    imu.orientation_covariance = {1e-4, 0, 0, 0, 1e-4, 0, 0, 0, heading_sigma_ * heading_sigma_};
    imu.angular_velocity.z = gx_->measure(s.r, dt);
    const double gs = gx_->sigma(dt) * gx_->sigma(dt);
    imu.angular_velocity_covariance = {gs, 0, 0, 0, gs, 0, 0, 0, gs};
    imu.linear_acceleration.x = ax_->measure(s.ax, dt);
    imu.linear_acceleration.y = ay_->measure(s.ay, dt);
    imu.linear_acceleration.z = az_->measure(9.80665, dt);
    const double as = ax_->sigma(dt) * ax_->sigma(dt);
    imu.linear_acceleration_covariance = {as, 0, 0, 0, as, 0, 0, 0, as};
    pub_imu_->publish(imu);

    // --- vitesse roue
    std_msgs::msg::Float64 w;
    w.data = wv_->measure(s.vx * (1.0 + wheel_scale_), dt);
    pub_wheel_->publish(w);

    // --- GNSS : échantillonné à gnss.rate, publié après gnss.latency
    if ((t - last_gnss_).seconds() >= gnss_period_ - 1e-6) {
      last_gnss_ = t;
      pending_.push_back({t, ge_->measure(s.x, gnss_period_), gn_->measure(s.y, gnss_period_)});
    }
    while (!pending_.empty() && (t - pending_.front().stamp).seconds() >= gnss_latency_) {
      publish_gnss(pending_.front());
      pending_.pop_front();
    }
  }

  struct Fix {rclcpp::Time stamp; double x, y;};

  void publish_gnss(const Fix & f)
  {
    // map : x vers l'est, y vers le nord (convention ENU, REP-103)
    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp = f.stamp;
    fix.header.frame_id = "gnss_link";
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS | sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO;
    geo_.to_geodetic(f.x, f.y, fix.latitude, fix.longitude);
    fix.altitude = geo_.alt0;
    const double v = gnss_sigma_ * gnss_sigma_;
    fix.position_covariance = {v, 0, 0, 0, v, 0, 0, 0, 4 * v};
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    pub_fix_->publish(fix);

    nav_msgs::msg::Odometry o;
    o.header = fix.header;
    o.header.frame_id = "map";
    o.child_frame_id = "gnss_link";
    o.pose.pose.position.x = f.x;
    o.pose.pose.position.y = f.y;
    o.pose.covariance[0] = v;
    o.pose.covariance[7] = v;
    pub_godom_->publish(o);
  }

  LocalGeodetic geo_;
  double heading_sigma_, gnss_sigma_, gnss_period_, gnss_latency_, wheel_scale_;
  std::unique_ptr<NoisyChannel> gx_, ax_, ay_, az_, hd_, ge_, gn_, wv_;
  rclcpp::Time last_{0, 0, RCL_ROS_TIME}, last_gnss_{0, 0, RCL_ROS_TIME};
  std::deque<Fix> pending_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_fix_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_godom_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_wheel_;
  rclcpp::Subscription<f1_msgs::msg::VehicleState>::SharedPtr sub_;
};

}  // namespace f1_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(f1_sensors::ProprioSensorsNode)
