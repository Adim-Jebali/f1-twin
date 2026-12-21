// Nœud track_server : charge monza.csv, publie ligne centrale et bords (QoS latched pour RViz),
// et la pose de Frenet du véhicule (s, ey, epsi) à chaque état reçu.
#include <memory>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "f1_msgs/msg/vehicle_state.hpp"
#include "f1_track/track.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace f1_track
{

class TrackServerNode : public rclcpp::Node
{
public:
  explicit TrackServerNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("track_server", opts),
    track_(Track::from_csv(resolve(declare_parameter("track_csv", std::string("monza.csv")))))
  {
    frame_id_ = declare_parameter("frame_id", std::string("map"));
    RCLCPP_INFO(get_logger(), "piste chargée : %zu points, %.1f m", track_.size(), track_.length());

    auto latched = rclcpp::QoS(1).transient_local().reliable();
    center_pub_ = create_publisher<nav_msgs::msg::Path>("track/centerline", latched);
    left_pub_ = create_publisher<nav_msgs::msg::Path>("track/left_border", latched);
    right_pub_ = create_publisher<nav_msgs::msg::Path>("track/right_border", latched);
    frenet_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("frenet_pose", 10);
    publish_track();

    state_sub_ = create_subscription<f1_msgs::msg::VehicleState>(
      "vehicle_state", 10, [this](f1_msgs::msg::VehicleState::SharedPtr m) {
        const auto fp = track_.project(m->x, m->y, m->psi, hint_);
        hint_ = static_cast<long>(fp.idx);
        geometry_msgs::msg::Vector3Stamped v;
        v.header = m->header;
        v.vector.x = fp.s;
        v.vector.y = fp.ey;
        v.vector.z = fp.epsi;
        frenet_pub_->publish(v);
      });
  }

private:
  static std::string resolve(const std::string & p)
  {
    if (!p.empty() && p[0] == '/') {return p;}
    return ament_index_cpp::get_package_share_directory("f1_track") + "/data/" + p;
  }

  void publish_track()
  {
    nav_msgs::msg::Path c, l, r;
    c.header.frame_id = l.header.frame_id = r.header.frame_id = frame_id_;
    c.header.stamp = l.header.stamp = r.header.stamp = now();
    for (std::size_t i = 0; i <= track_.size(); ++i) {  // fermeture de la boucle
      const std::size_t k = i % track_.size();
      geometry_msgs::msg::PoseStamped ps;
      ps.header = c.header;
      ps.pose.position.x = track_.points()[k].x;
      ps.pose.position.y = track_.points()[k].y;
      c.poses.push_back(ps);
      double xl, yl, xr, yr;
      track_.borders(k, xl, yl, xr, yr);
      ps.pose.position.x = xl; ps.pose.position.y = yl; l.poses.push_back(ps);
      ps.pose.position.x = xr; ps.pose.position.y = yr; r.poses.push_back(ps);
    }
    center_pub_->publish(c);
    left_pub_->publish(l);
    right_pub_->publish(r);
  }

  Track track_;
  std::string frame_id_;
  long hint_{-1};
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr center_pub_, left_pub_, right_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr frenet_pub_;
  rclcpp::Subscription<f1_msgs::msg::VehicleState>::SharedPtr state_sub_;
};

}  // namespace f1_track

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(f1_track::TrackServerNode)
