// Cartographie LiDAR : chaque balayage (repère lidar_link) est placé dans le repère map avec la pose du véhicule
// interpolée à l'horodatage du balayage (odométrie /odom, ou /localization/odom de l'EKF), puis fusionné dans une
// grille de voxels. Comme les équipes de l'Indy Autonomous Challenge, on cartographie lors d'un tour lent avec une
// pose GNSS-RTK/INS de qualité, et la carte sert ensuite à la localisation à pleine vitesse.
// Publie la carte en PointCloud2 (latched) sur map/cloud et l'enregistre en PCD à l'arrêt.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <string>

#include "f1_mapping/voxel_map.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace f1_mapping
{

class LidarMapperNode : public rclcpp::Node
{
public:
  explicit LidarMapperNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("lidar_mapper", opts), map_(declare_parameter("voxel_leaf", 0.25))
  {
    pcd_path_ = declare_parameter("pcd_path", std::string("monza_lidar_map.pcd"));
    mount_x_ = declare_parameter("mount.x", -0.25);
    mount_z_ = declare_parameter("mount.z", 1.25);
    max_range_ = declare_parameter("max_range", 120.0);
    min_range_ = declare_parameter("min_range", 2.0);
    const auto odom_topic = declare_parameter("odom_topic", std::string("odom"));
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("map/cloud", rclcpp::QoS(1).transient_local());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          poses_.push_back(*m);
          while (poses_.size() > 500) {poses_.pop_front();}
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("sensors/lidar/points", 5,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) {integrate(*m);});
    timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {publish();});
  }

  ~LidarMapperNode() override
  {
    if (map_.size() > 0 && map_.save_pcd(pcd_path_)) {
      RCLCPP_INFO(get_logger(), "carte enregistrée : %s (%zu points)", pcd_path_.c_str(), map_.size());
    }
  }

private:
  bool pose_at(const rclcpp::Time & t, double & x, double & y, double & psi) const
  {
    if (poses_.size() < 2) {return false;}
    for (std::size_t k = 1; k < poses_.size(); ++k) {
      const rclcpp::Time t1(poses_[k].header.stamp);
      if (t1 < t) {continue;}
      const rclcpp::Time t0(poses_[k - 1].header.stamp);
      const double w = std::clamp((t - t0).seconds() / std::max(1e-6, (t1 - t0).seconds()), 0.0, 1.0);
      const auto & a = poses_[k - 1].pose.pose;
      const auto & b = poses_[k].pose.pose;
      auto yaw = [](const auto & q) {return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));};
      x = a.position.x + w * (b.position.x - a.position.x);
      y = a.position.y + w * (b.position.y - a.position.y);
      const double ya = yaw(a.orientation), yb = yaw(b.orientation);
      psi = ya + w * std::atan2(std::sin(yb - ya), std::cos(yb - ya));
      return true;
    }
    // balayage plus récent que la dernière pose : extrapolation interdite au-delà de 50 ms
    const auto & last = poses_.back();
    if ((t - rclcpp::Time(last.header.stamp)).seconds() > 0.05) {return false;}
    const auto & q = last.pose.pose.orientation;
    x = last.pose.pose.position.x;
    y = last.pose.pose.position.y;
    psi = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    return true;
  }

  void integrate(const sensor_msgs::msg::PointCloud2 & c)
  {
    double x, y, psi;
    if (!pose_at(rclcpp::Time(c.header.stamp), x, y, psi)) {++dropped_; return;}
    const double cp = std::cos(psi), sp = std::sin(psi);
    sensor_msgs::PointCloud2ConstIterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z"), ii(c, "intensity");
    for (; ix != ix.end(); ++ix, ++iy, ++iz, ++ii) {
      const double r = std::hypot(*ix, *iy);
      if (r < min_range_ || r > max_range_) {continue;}
      const double lx = *ix + mount_x_, ly = *iy;
      map_.insert({float(x + cp * lx - sp * ly), float(y + sp * lx + cp * ly), float(*iz + mount_z_), *ii});
    }
    ++scans_;
  }

  void publish()
  {
    if (map_.size() == 0) {return;}
    const auto pts = map_.points();
    sensor_msgs::msg::PointCloud2 m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    sensor_msgs::PointCloud2Modifier mod(m);
    mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(pts.size());
    std::memcpy(m.data.data(), pts.data(), pts.size() * sizeof(Point));
    map_pub_->publish(m);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "carte : %zu voxels, %d balayages (%d sans pose)",
      map_.size(), scans_, dropped_);
  }

  VoxelMap map_;
  std::string pcd_path_;
  double mount_x_, mount_z_, max_range_, min_range_;
  int scans_{0}, dropped_{0};
  std::deque<nav_msgs::msg::Odometry> poses_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace f1_mapping

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_mapping::LidarMapperNode)
