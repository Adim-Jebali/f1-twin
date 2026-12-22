// Localisation LiDAR sur carte : chaque balayage est recalé (ICP point-à-ligne, scan_matcher) sur la carte PCD de
// Monza, à partir de l'a priori de l'EKF interpolé à l'horodatage du balayage. Publie la pose mesurée avec sa
// covariance (localization/lidar_pose), consommée par l'EKF, et des diagnostics (erreur vs vérité, temps de calcul).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "f1_localization/scan_matcher.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace f1_localization
{

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

// sous-échantillonnage 2D : un point par cellule
std::vector<Eigen::Vector2f> grid_downsample(const std::vector<Eigen::Vector2f> & in, double leaf)
{
  std::unordered_map<std::uint64_t, Eigen::Vector2f> cells;
  for (const auto & p : in) {
    const auto i = static_cast<std::uint64_t>(std::floor(p.x() / leaf) + (1 << 30));
    const auto j = static_cast<std::uint64_t>(std::floor(p.y() / leaf) + (1 << 30));
    cells.emplace((i << 32) | j, p);
  }
  std::vector<Eigen::Vector2f> out;
  out.reserve(cells.size());
  for (const auto & [k, p] : cells) {out.push_back(p);}
  return out;
}
}  // namespace

class LidarLocalizerNode : public rclcpp::Node
{
public:
  explicit LidarLocalizerNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("lidar_localizer", opts)
  {
    const auto pcd = declare_parameter("map_pcd", std::string("monza_lidar_map.pcd"));
    z_min_ = declare_parameter("z_min", 0.5);
    z_max_ = declare_parameter("z_max", 6.0);
    mount_x_ = declare_parameter("mount.x", -0.25);
    mount_z_ = declare_parameter("mount.z", 1.25);
    scan_leaf_ = declare_parameter("scan_leaf", 0.5);
    max_range_ = declare_parameter("max_range", 60.0);
    sigma_floor_ = declare_parameter("sigma_floor", 0.03);
    load_map(pcd, declare_parameter("map_leaf", 0.3));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("localization/lidar_pose", 10);
    diag_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("localization/lidar_diag", 10);
    auto keep = [](std::deque<nav_msgs::msg::Odometry> & q, const nav_msgs::msg::Odometry & m) {
        // redémarrage de la simulation (temps qui recule) : l'historique est périmé
        if (!q.empty()) {
          const double gap = (rclcpp::Time(m.header.stamp) - rclcpp::Time(q.back().header.stamp)).seconds();
          if (gap < 0.0 || gap > 1.0) {q.clear();}   // ou trou de plus d'1 s (simulation relancée)
        }
        q.push_back(m);
        while (q.size() > 400) {q.pop_front();}
      };
    prior_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("prior_topic", std::string("localization/odom")), rclcpp::SensorDataQoS(),
      [this, keep](nav_msgs::msg::Odometry::SharedPtr m) {keep(prior_, *m);});
    truth_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS(),
        [this, keep](nav_msgs::msg::Odometry::SharedPtr m) {keep(truth_, *m);});
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("sensors/lidar/points", 2,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) {on_scan(*m);});
  }

private:
  void load_map(const std::string & path, double leaf)
  {
    std::ifstream f(path, std::ios::binary);
    std::string line;
    std::size_t n = 0;
    while (std::getline(f, line)) {
      if (line.rfind("POINTS", 0) == 0) {std::istringstream(line.substr(6)) >> n;}
      if (line.rfind("DATA", 0) == 0) {break;}
    }
    std::vector<float> buf(n * 4);
    f.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(buf.size() * sizeof(float)));
    std::vector<Eigen::Vector2f> pts;
    for (std::size_t k = 0; k < n; ++k) {
      const float z = buf[4 * k + 2];
      if (z > z_min_ && z < z_max_) {pts.emplace_back(buf[4 * k], buf[4 * k + 1]);}
    }
    pts = grid_downsample(pts, leaf);
    matcher_ = std::make_unique<ScanMatcher>(pts, 1.0);
    RCLCPP_INFO(get_logger(), "carte %s : %zu points 3D -> %zu points 2D (structures z in [%.1f, %.1f] m)",
      path.c_str(), n, pts.size(), z_min_, z_max_);
  }

  // pose interpolée (x, y, psi, v) ; extrapolation à vitesse constante jusqu'à 100 ms
  static bool interp(const std::deque<nav_msgs::msg::Odometry> & q, const rclcpp::Time & t, double out[4])
  {
    if (q.size() < 2) {return false;}
    std::size_t k = 1;
    while (k < q.size() && rclcpp::Time(q[k].header.stamp) < t) {++k;}
    if (k == q.size()) {k = q.size() - 1;}
    const auto & a = q[k - 1];
    const auto & b = q[k];
    const rclcpp::Time ta(a.header.stamp), tb(b.header.stamp);
    const double w = (t - ta).seconds() / std::max(1e-6, (tb - ta).seconds());
    if (w < -1.0 || (t - tb).seconds() > 0.1) {return false;}
    const double ya = yaw_of(a.pose.pose.orientation), yb = yaw_of(b.pose.pose.orientation);
    out[0] = a.pose.pose.position.x + w * (b.pose.pose.position.x - a.pose.pose.position.x);
    out[1] = a.pose.pose.position.y + w * (b.pose.pose.position.y - a.pose.pose.position.y);
    out[2] = ya + w * std::atan2(std::sin(yb - ya), std::cos(yb - ya));
    out[3] = b.twist.twist.linear.x;
    return true;
  }

  void on_scan(const sensor_msgs::msg::PointCloud2 & c)
  {
    const rclcpp::Time t(c.header.stamp);
    double pr[4];
    if (!interp(prior_, t, pr)) {return;}
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Eigen::Vector2f> scan;
    sensor_msgs::PointCloud2ConstIterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      const double z = *iz + mount_z_;
      if (z < z_min_ || z > z_max_ || std::hypot(*ix, *iy) > max_range_) {continue;}
      scan.emplace_back(*ix + mount_x_, *iy);
    }
    scan = grid_downsample(scan, scan_leaf_);
    const MatchResult r = matcher_->match(scan, pr[0], pr[1], pr[2]);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    double tr[4];
    const bool has_truth = interp(truth_, t, tr);
    const double err = has_truth ? std::hypot(r.x - tr[0], r.y - tr[1]) : -1.0;
    const double err_prior = has_truth ? std::hypot(pr[0] - tr[0], pr[1] - tr[1]) : -1.0;
    std_msgs::msg::Float64MultiArray d;
    d.data = {has_truth ? tr[3] : pr[3], err, err_prior, r.rmse, r.inlier_ratio, ms, r.ok ? 1.0 : 0.0,
      static_cast<double>(scan.size())};
    diag_pub_->publish(d);
    if (!r.ok) {return;}

    geometry_msgs::msg::PoseWithCovarianceStamped p;
    p.header = c.header;
    p.header.frame_id = "map";
    p.pose.pose.position.x = r.x;
    p.pose.pose.position.y = r.y;
    p.pose.pose.orientation.z = std::sin(0.5 * r.psi);
    p.pose.pose.orientation.w = std::cos(0.5 * r.psi);
    const double f2 = sigma_floor_ * sigma_floor_;
    p.pose.covariance[0] = r.cov(0, 0) + f2;
    p.pose.covariance[1] = r.cov(0, 1);
    p.pose.covariance[6] = r.cov(1, 0);
    p.pose.covariance[7] = r.cov(1, 1) + f2;
    p.pose.covariance[35] = r.cov(2, 2) + 1e-6;
    pose_pub_->publish(p);
  }

  std::unique_ptr<ScanMatcher> matcher_;
  double z_min_, z_max_, mount_x_, mount_z_, scan_leaf_, max_range_, sigma_floor_;
  std::deque<nav_msgs::msg::Odometry> prior_, truth_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr prior_sub_, truth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
};

}  // namespace f1_localization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_localization::LidarLocalizerNode)
