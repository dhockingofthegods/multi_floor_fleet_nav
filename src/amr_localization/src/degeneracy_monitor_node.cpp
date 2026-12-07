#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_msgs/msg/localization_health.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace amr_localization
{

class DegeneracyMonitorNode : public rclcpp::Node
{
public:
  DegeneracyMonitorNode()
  : Node("degeneracy_monitor_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", robot_ns_ + "/base_footprint");
    current_floor_ = static_cast<uint8_t>(this->declare_parameter<int>("current_floor", 1));
    degeneracy_ratio_threshold_ =
      this->declare_parameter<double>("degeneracy_ratio_threshold", 0.12);
    lambda_min_threshold_ = this->declare_parameter<double>("lambda_min_threshold", 0.08);
    inlier_occ_threshold_ = this->declare_parameter<int>("inlier_occ_threshold", 50);
    inlier_search_radius_cells_ =
      this->declare_parameter<int>("inlier_search_radius_cells", 2);
    publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 10.0);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    health_pub_ = this->create_publisher<amr_msgs::msg::LocalizationHealth>(
      "/" + robot_ns_ + "/localization_health", 10);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/" + robot_ns_ + "/scan", sensor_qos,
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_scan_ = msg;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/" + robot_ns_ + "/odometry/filtered", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_odom_ = msg;
      });

    amcl_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        prev_amcl_ = latest_amcl_;
        prev_odom_at_amcl_ = latest_odom_at_amcl_;
        latest_amcl_ = msg;
        latest_odom_at_amcl_ = latest_odom_;
      });

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", map_qos,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_map_ = msg;
      });

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&DegeneracyMonitorNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "DegeneracyMonitorNode ready for '%s' (ratio_thresh=%.2f, lambda_thresh=%.2f)",
      robot_ns_.c_str(), degeneracy_ratio_threshold_, lambda_min_threshold_);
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

  double computeMapInlierRatio(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan,
    const nav_msgs::msg::OccupancyGrid::SharedPtr & map)
  {
    if (!scan || !map || map->data.empty()) {
      return 1.0;
    }
    const std::string scan_frame =
      scan->header.frame_id.empty() ? (robot_ns_ + "/lidar_link") : scan->header.frame_id;
    geometry_msgs::msg::TransformStamped tf_scan_to_map;
    try {
      tf_scan_to_map = tf_buffer_->lookupTransform(
        global_frame_, scan_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return 1.0;
    }

    const double res = map->info.resolution;
    const double ox = map->info.origin.position.x;
    const double oy = map->info.origin.position.y;
    const int width = static_cast<int>(map->info.width);
    const int height = static_cast<int>(map->info.height);

    int total = 0;
    int inliers = 0;
    const size_t n = scan->ranges.size();
    for (size_t i = 0; i < n; i += 2) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r >= scan->range_max - 0.05f) {
        continue;
      }
      const double a =
        static_cast<double>(scan->angle_min) + static_cast<double>(i) * scan->angle_increment;
      geometry_msgs::msg::PointStamped p_scan, p_map;
      p_scan.point.x = r * std::cos(a);
      p_scan.point.y = r * std::sin(a);
      p_scan.point.z = 0.0;
      tf2::doTransform(p_scan, p_map, tf_scan_to_map);

      const int cx = static_cast<int>(std::floor((p_map.point.x - ox) / res));
      const int cy = static_cast<int>(std::floor((p_map.point.y - oy) / res));
      if (cx < 0 || cx >= width || cy < 0 || cy >= height) {
        continue;
      }
      ++total;
      bool matched = false;
      for (int dy = -inlier_search_radius_cells_; dy <= inlier_search_radius_cells_ && !matched; ++dy) {
        for (int dx = -inlier_search_radius_cells_; dx <= inlier_search_radius_cells_; ++dx) {
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
            if (map->data[static_cast<size_t>(ny) * width + nx] >= inlier_occ_threshold_) {
              matched = true;
              break;
            }
          }
        }
      }
      if (matched) {
        ++inliers;
      }
    }
    return (total > 0) ? (static_cast<double>(inliers) / static_cast<double>(total)) : 1.0;
  }

  double computeNis(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr & prev_amcl,
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr & cur_amcl,
    const nav_msgs::msg::Odometry::SharedPtr & prev_odom,
    const nav_msgs::msg::Odometry::SharedPtr & cur_odom)
  {
    if (!prev_amcl || !cur_amcl || !prev_odom || !cur_odom) {
      return 0.0;
    }
    const double dx_a = cur_amcl->pose.pose.position.x - prev_amcl->pose.pose.position.x;
    const double dy_a = cur_amcl->pose.pose.position.y - prev_amcl->pose.pose.position.y;
    const double dyaw_a = normalizeAngle(
      tf2::getYaw(cur_amcl->pose.pose.orientation) - tf2::getYaw(prev_amcl->pose.pose.orientation));

    const double dx_o = cur_odom->pose.pose.position.x - prev_odom->pose.pose.position.x;
    const double dy_o = cur_odom->pose.pose.position.y - prev_odom->pose.pose.position.y;
    const double dyaw_o = normalizeAngle(
      tf2::getYaw(cur_odom->pose.pose.orientation) - tf2::getYaw(prev_odom->pose.pose.orientation));

    // Compare displacement norms (frame-invariant SE(2) innovation magnitude)
    const double ds_a = std::hypot(dx_a, dy_a);
    const double ds_o = std::hypot(dx_o, dy_o);
    const double e_pos = ds_a - ds_o;
    const double e_yaw = normalizeAngle(dyaw_a - dyaw_o);

    const double var_pos = std::max(
      0.01, cur_amcl->pose.covariance[0] + cur_amcl->pose.covariance[7]);
    const double var_yaw = std::max(0.005, cur_amcl->pose.covariance[35]);
    const double nis = (e_pos * e_pos) / var_pos + (e_yaw * e_yaw) / var_yaw;
    return std::min(100.0, nis);
  }

  void onTimer()
  {
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr prev_amcl, cur_amcl;
    nav_msgs::msg::Odometry::SharedPtr prev_odom, cur_odom;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      scan = latest_scan_;
      map = latest_map_;
      prev_amcl = prev_amcl_;
      cur_amcl = latest_amcl_;
      prev_odom = prev_odom_at_amcl_;
      cur_odom = latest_odom_at_amcl_;
    }

    if (!scan || scan->ranges.empty()) {
      return;
    }

    const size_t n = scan->ranges.size();
    size_t occluded = 0;
    std::vector<std::array<double, 2>> pts;
    pts.reserve(n);

    for (size_t i = 0; i < n; ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r >= scan->range_max - 0.01f) {
        ++occluded;
        continue;
      }
      const double a =
        static_cast<double>(scan->angle_min) + static_cast<double>(i) * scan->angle_increment;
      pts.push_back({r * std::cos(a), r * std::sin(a)});
    }

    // Build normalized 2x2 translational Hessian H = (1/M) * sum(n_k n_k^T)
    double h00 = 0.0;
    double h01 = 0.0;
    double h11 = 0.0;
    int norm_count = 0;
    for (size_t i = 1; i < pts.size(); ++i) {
      const double dx = pts[i][0] - pts[i - 1][0];
      const double dy = pts[i][1] - pts[i - 1][1];
      const double seg_len = std::hypot(dx, dy);
      if (seg_len < 0.005 || seg_len > 0.35) {
        continue;
      }
      const double nx = -dy / seg_len;
      const double ny = dx / seg_len;
      h00 += nx * nx;
      h01 += nx * ny;
      h11 += ny * ny;
      ++norm_count;
    }

    double lambda_1 = 0.5;
    double lambda_2 = 0.5;
    double v1x = 1.0;
    double v1y = 0.0;
    double v2x = 0.0;
    double v2y = 1.0;

    if (norm_count > 10) {
      h00 /= static_cast<double>(norm_count);
      h01 /= static_cast<double>(norm_count);
      h11 /= static_cast<double>(norm_count);

      const double trace = h00 + h11;
      const double diff = h00 - h11;
      const double disc = std::sqrt(std::max(0.0, diff * diff + 4.0 * h01 * h01));
      lambda_1 = 0.5 * (trace + disc);
      lambda_2 = std::max(0.0, 0.5 * (trace - disc));

      if (std::abs(h01) > 1e-8 || std::abs(h00 - lambda_1) > 1e-8) {
        v1x = h01;
        v1y = lambda_1 - h00;
        const double vn = std::hypot(v1x, v1y);
        if (vn > 1e-9) {
          v1x /= vn;
          v1y /= vn;
        } else {
          v1x = 1.0;
          v1y = 0.0;
        }
        v2x = -v1y;
        v2y = v1x;
      }
    } else if (pts.size() < 20) {
      lambda_1 = 0.0;
      lambda_2 = 0.0;
    }

    const double ratio = lambda_2 / (lambda_1 + 1e-6);
    const bool is_deg =
      (ratio < degeneracy_ratio_threshold_) || (lambda_2 < lambda_min_threshold_);

    // Anisotropic 3x3 covariance rotated into scan principal axes
    const double sigma_perp_sq = 0.02 * 0.02;
    const double deg_scale = is_deg ? (1.0 / std::max(0.02, ratio)) : 1.0;
    const double sigma_deg_sq = std::min(1.5, sigma_perp_sq * deg_scale);

    const double c00 = sigma_perp_sq * v1x * v1x + sigma_deg_sq * v2x * v2x;
    const double c01 = sigma_perp_sq * v1x * v1y + sigma_deg_sq * v2x * v2y;
    const double c11 = sigma_perp_sq * v1y * v1y + sigma_deg_sq * v2y * v2y;

    amr_msgs::msg::LocalizationHealth msg;
    msg.header.stamp = scan->header.stamp;
    msg.header.frame_id = base_frame_;
    msg.current_floor = current_floor_;
    msg.lambda_min = static_cast<float>(lambda_2);
    msg.degeneracy_ratio = static_cast<float>(ratio);
    msg.is_degenerate = is_deg;
    msg.scan_inlier_ratio = static_cast<float>(computeMapInlierRatio(scan, map));
    msg.nis_odom_loc = static_cast<float>(computeNis(prev_amcl, cur_amcl, prev_odom, cur_odom));
    msg.lidar_occlusion_ratio =
      static_cast<float>(occluded) / static_cast<float>(std::max<size_t>(1, n));
    msg.adaptive_cov_2d = {
      c00, c01, 0.0,
      c01, c11, 0.0,
      0.0, 0.0, 0.01
    };

    health_pub_->publish(msg);
  }

  std::string robot_ns_;
  std::string global_frame_;
  std::string base_frame_;
  uint8_t current_floor_{1};
  double degeneracy_ratio_threshold_{0.12};
  double lambda_min_threshold_{0.08};
  int inlier_occ_threshold_{50};
  int inlier_search_radius_cells_{2};
  double publish_rate_hz_{10.0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<amr_msgs::msg::LocalizationHealth>::SharedPtr health_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex data_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr latest_amcl_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr prev_amcl_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_at_amcl_;
  nav_msgs::msg::Odometry::SharedPtr prev_odom_at_amcl_;
};

}  // namespace amr_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_localization::DegeneracyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
