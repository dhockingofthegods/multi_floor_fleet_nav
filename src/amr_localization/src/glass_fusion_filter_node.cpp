#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace amr_localization
{

class GlassFusionFilterNode : public rclcpp::Node
{
public:
  GlassFusionFilterNode()
  : Node("glass_fusion_filter_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    base_frame_ = this->declare_parameter<std::string>("base_frame", robot_ns_ + "/base_footprint");
    lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", robot_ns_ + "/lidar_link");
    num_ultrasonics_ = this->declare_parameter<int>("num_ultrasonics", 5);
    max_glass_range_ = this->declare_parameter<double>("max_glass_range", 1.85);
    min_glass_range_ = this->declare_parameter<double>("min_glass_range", 0.08);
    discrepancy_threshold_ = this->declare_parameter<double>("discrepancy_threshold", 0.30);
    arc_half_angle_ = this->declare_parameter<double>("arc_half_angle", 0.13);
    arc_points_ = this->declare_parameter<int>("arc_points", 7);
    ultrasonic_timeout_sec_ = this->declare_parameter<double>("ultrasonic_timeout_sec", 0.5);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto sensor_qos = rclcpp::SensorDataQoS();
    filtered_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      "/" + robot_ns_ + "/scan_filtered", sensor_qos);
    glass_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/" + robot_ns_ + "/glass_obstacles", rclcpp::QoS(10).reliable());

    for (int i = 0; i < num_ultrasonics_; ++i) {
      std::string topic = "/" + robot_ns_ + "/ultrasonic/range_" + std::to_string(i);
      auto sub = this->create_subscription<sensor_msgs::msg::Range>(
        topic, sensor_qos,
        [this, i](const sensor_msgs::msg::Range::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(us_mutex_);
          latest_ranges_[i] = msg;
          latest_rx_time_[i] = this->now();
        });
      us_subs_.push_back(sub);
    }

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/" + robot_ns_ + "/scan", sensor_qos,
      std::bind(&GlassFusionFilterNode::onScan, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "GlassFusionFilterNode ready for '%s' (max_glass=%.2fm, discrepancy=%.2fm)",
      robot_ns_.c_str(), max_glass_range_, discrepancy_threshold_);
  }

private:
  static double normalizeAngle(double a)
  {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    sensor_msgs::msg::LaserScan filtered = *scan;
    const std::string scan_frame =
      scan->header.frame_id.empty() ? lidar_frame_ : scan->header.frame_id;

    std::vector<std::array<float, 3>> glass_pts_base;
    const rclcpp::Time now_t = this->now();

    std::vector<sensor_msgs::msg::Range::SharedPtr> snapshot;
    std::vector<rclcpp::Time> rx_snapshot;
    {
      std::lock_guard<std::mutex> lock(us_mutex_);
      snapshot.resize(num_ultrasonics_);
      rx_snapshot.resize(num_ultrasonics_);
      for (int i = 0; i < num_ultrasonics_; ++i) {
        snapshot[i] = latest_ranges_[i];
        rx_snapshot[i] = latest_rx_time_[i];
      }
    }

    for (int i = 0; i < num_ultrasonics_; ++i) {
      const auto & rmsg = snapshot[i];
      if (!rmsg) {
        continue;
      }
      if ((now_t - rx_snapshot[i]).seconds() > ultrasonic_timeout_sec_) {
        continue;
      }
      const double r_val = static_cast<double>(rmsg->range);
      if (!std::isfinite(r_val) || r_val < min_glass_range_ ||
        r_val > max_glass_range_ || r_val >= static_cast<double>(rmsg->max_range) - 0.05)
      {
        continue;
      }

      const std::string us_frame = rmsg->header.frame_id.empty()
        ? (robot_ns_ + "/ultrasonic_" + std::to_string(i) + "_link")
        : rmsg->header.frame_id;

      geometry_msgs::msg::PointStamped pt_us;
      pt_us.header.frame_id = us_frame;
      pt_us.point.x = r_val;
      pt_us.point.y = 0.0;
      pt_us.point.z = 0.0;

      geometry_msgs::msg::PointStamped pt_lidar;
      try {
        auto tf_us_to_lidar = tf_buffer_->lookupTransform(
          scan_frame, us_frame, tf2::TimePointZero);
        tf2::doTransform(pt_us, pt_lidar, tf_us_to_lidar);
      } catch (const tf2::TransformException &) {
        continue;
      }

      const double d_us_lidar = std::hypot(pt_lidar.point.x, pt_lidar.point.y);
      const double theta_us = std::atan2(pt_lidar.point.y, pt_lidar.point.x);
      if (d_us_lidar <= static_cast<double>(scan->range_min)) {
        continue;
      }

      // Compare near-closest LiDAR rays in a slightly wider cone [theta_us +/- (arc_half_angle_ + 0.05)]
      // to absorb ultrasonic-to-LiDAR parallax and reject opaque pedestrians clipping cone edges.
      // Keep clamping indices limited to [theta_us +/- arc_half_angle_].
      std::vector<double> cone_ranges;
      std::vector<size_t> cone_indices;
      const size_t n_rays = scan->ranges.size();
      const double compare_half_angle = arc_half_angle_ + 0.05;
      cone_indices.reserve(64);
      cone_ranges.reserve(96);

      for (size_t idx = 0; idx < n_rays; ++idx) {
        const double angle =
          static_cast<double>(scan->angle_min) + static_cast<double>(idx) * scan->angle_increment;
        const double diff = std::abs(normalizeAngle(angle - theta_us));
        if (diff <= compare_half_angle) {
          if (diff <= arc_half_angle_) {
            cone_indices.push_back(idx);
          }
          const float lr = scan->ranges[idx];
          if (std::isfinite(lr) && lr >= scan->range_min) {
            cone_ranges.push_back(static_cast<double>(lr));
          } else {
            cone_ranges.push_back(static_cast<double>(scan->range_max));
          }
        }
      }

      if (cone_ranges.empty()) {
        continue;
      }
      std::sort(cone_ranges.begin(), cone_ranges.end());
      const size_t near_idx = std::min(
        cone_ranges.size() - 1,
        std::max<size_t>(2, cone_ranges.size() / 10));
      const double near_min_lidar = cone_ranges[near_idx];

      if (near_min_lidar > d_us_lidar + discrepancy_threshold_) {
        // Clamp LiDAR rays so transparent glass is not marked clear or used as long wall
        for (size_t idx : cone_indices) {
          const float cur = filtered.ranges[idx];
          if (!std::isfinite(cur) || cur > static_cast<float>(d_us_lidar)) {
            filtered.ranges[idx] = static_cast<float>(d_us_lidar);
          }
        }

        // Transform synthetic glass arc into base_frame for GlassHazardLayer & collision_monitor
        geometry_msgs::msg::TransformStamped tf_lidar_to_base;
        try {
          tf_lidar_to_base = tf_buffer_->lookupTransform(
            base_frame_, scan_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException &) {
          continue;
        }

        const int half_n = std::max(1, arc_points_ / 2);
        for (int k = -half_n; k <= half_n; ++k) {
          const double a =
            theta_us + (static_cast<double>(k) / static_cast<double>(half_n)) * arc_half_angle_;
          geometry_msgs::msg::PointStamped arc_lidar, arc_base;
          arc_lidar.header.frame_id = scan_frame;
          arc_lidar.point.x = d_us_lidar * std::cos(a);
          arc_lidar.point.y = d_us_lidar * std::sin(a);
          arc_lidar.point.z = 0.0;
          tf2::doTransform(arc_lidar, arc_base, tf_lidar_to_base);
          glass_pts_base.push_back({
            static_cast<float>(arc_base.point.x),
            static_cast<float>(arc_base.point.y),
            0.25f
          });
        }
      }
    }

    filtered_scan_pub_->publish(filtered);
    publishGlassCloud(scan->header.stamp, glass_pts_base);
  }

  void publishGlassCloud(
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<std::array<float, 3>> & pts)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = base_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(pts.size());
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(pts.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    for (const auto & p : pts) {
      *iter_x = p[0];
      *iter_y = p[1];
      *iter_z = p[2];
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    glass_cloud_pub_->publish(cloud);
  }

  std::string robot_ns_;
  std::string base_frame_;
  std::string lidar_frame_;
  int num_ultrasonics_{5};
  double max_glass_range_{1.85};
  double min_glass_range_{0.08};
  double discrepancy_threshold_{0.30};
  double arc_half_angle_{0.13};
  int arc_points_{7};
  double ultrasonic_timeout_sec_{0.5};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr filtered_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr glass_cloud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> us_subs_;

  std::mutex us_mutex_;
  std::unordered_map<int, sensor_msgs::msg::Range::SharedPtr> latest_ranges_;
  std::unordered_map<int, rclcpp::Time> latest_rx_time_;
};

}  // namespace amr_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_localization::GlassFusionFilterNode>());
  rclcpp::shutdown();
  return 0;
}
