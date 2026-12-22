#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace amr_navigation
{

namespace
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double c{1.0};
  double s{0.0};
};

Pose2D pose2DFromTf(const geometry_msgs::msg::TransformStamped & tf)
{
  Pose2D p;
  p.x = tf.transform.translation.x;
  p.y = tf.transform.translation.y;
  const auto & q = tf.transform.rotation;
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  double r = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(tq).getRPY(r, pitch, yaw);
  p.yaw = yaw;
  p.c = std::cos(yaw);
  p.s = std::sin(yaw);
  return p;
}

struct Track
{
  int id{0};
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  int hits{0};
  rclcpp::Time last_stamp;
};

struct Cluster
{
  double cx{0.0};
  double cy{0.0};
  double diam{0.0};
  size_t count{0};
};

}  // namespace

/**
 * @brief Onboard LiDAR-only dynamic obstacle velocity tracker.
 * Subtracts the static floor map in map frame, clusters foreground returns in odom frame,
 * estimates pedestrian velocities with an EMA tracker, and publishes short-horizon
 * predicted obstacle positions for local_costmap / MPPI. Zero ground-truth inputs.
 */
class DynamicObstacleTrackerNode : public rclcpp::Node
{
public:
  DynamicObstacleTrackerNode()
  : Node("dynamic_obstacle_tracker_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/" + robot_ns_ + "/scan_filtered");
    map_topic_ = this->declare_parameter<std::string>("map_topic", "/map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", robot_ns_ + "/odom");
    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", robot_ns_ + "/base_footprint");

    max_range_m_ = this->declare_parameter<double>("max_range_m", 8.0);
    static_match_radius_m_ = this->declare_parameter<double>("static_match_radius_m", 0.22);
    cluster_jump_m_ = this->declare_parameter<double>("cluster_jump_m", 0.35);
    min_cluster_pts_ = this->declare_parameter<int>("min_cluster_pts", 4);
    max_cluster_diam_m_ = this->declare_parameter<double>("max_cluster_diam_m", 1.05);
    assoc_gate_m_ = this->declare_parameter<double>("assoc_gate_m", 0.75);
    min_moving_speed_mps_ = this->declare_parameter<double>("min_moving_speed_mps", 0.22);
    max_track_speed_mps_ = this->declare_parameter<double>("max_track_speed_mps", 1.80);
    min_confirm_hits_ = this->declare_parameter<int>("min_confirm_hits", 3);
    track_timeout_sec_ = this->declare_parameter<double>("track_timeout_sec", 0.55);
    robot_self_keepout_m_ = this->declare_parameter<double>("robot_self_keepout_m", 0.75);
    prediction_horizons_ = this->declare_parameter<std::vector<double>>(
      "prediction_horizons", std::vector<double>{0.30, 0.60, 0.90});

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, map_qos,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        latest_map_ = msg;
      });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, sensor_qos,
      std::bind(&DynamicObstacleTrackerNode::onScan, this, std::placeholders::_1));

    pred_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/" + robot_ns_ + "/dynamic_obstacle_predictions", sensor_qos);
    track_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/" + robot_ns_ + "/dynamic_tracks", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "DynamicObstacleTrackerNode ready for '%s' (scan=%s, map=%s, odom=%s)",
      robot_ns_.c_str(), scan_topic_.c_str(), map_topic_.c_str(), odom_frame_.c_str());
  }

private:
  bool isStaticMapHit(
    const nav_msgs::msg::OccupancyGrid & map,
    double wx, double wy, int rad_cells) const
  {
    const double res = map.info.resolution;
    if (res <= 0.0 || map.data.empty()) {
      return false;
    }
    const int cx = static_cast<int>(std::floor((wx - map.info.origin.position.x) / res));
    const int cy = static_cast<int>(std::floor((wy - map.info.origin.position.y) / res));
    const int w = static_cast<int>(map.info.width);
    const int h = static_cast<int>(map.info.height);
    const int r2 = rad_cells * rad_cells;

    for (int dy = -rad_cells; dy <= rad_cells; ++dy) {
      const int gy = cy + dy;
      if (gy < 0 || gy >= h) {
        continue;
      }
      for (int dx = -rad_cells; dx <= rad_cells; ++dx) {
        if (dx * dx + dy * dy > r2) {
          continue;
        }
        const int gx = cx + dx;
        if (gx < 0 || gx >= w) {
          continue;
        }
        if (map.data[static_cast<size_t>(gy * w + gx)] >= 65) {
          return true;
        }
      }
    }
    return false;
  }

  Cluster buildCluster(const std::vector<std::array<double, 2>> & pts) const
  {
    Cluster cl;
    cl.count = pts.size();
    double sx = 0.0, sy = 0.0;
    double min_x = pts[0][0], max_x = pts[0][0];
    double min_y = pts[0][1], max_y = pts[0][1];
    for (const auto & p : pts) {
      sx += p[0];
      sy += p[1];
      min_x = std::min(min_x, p[0]);
      max_x = std::max(max_x, p[0]);
      min_y = std::min(min_y, p[1]);
      max_y = std::max(max_y, p[1]);
    }
    cl.cx = sx / static_cast<double>(pts.size());
    cl.cy = sy / static_cast<double>(pts.size());
    cl.diam = std::hypot(max_x - min_x, max_y - min_y);
    return cl;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map = latest_map_;
    }
    if (!map || map->data.empty() || map->info.resolution <= 0.0) {
      return;
    }

    const rclcpp::Time now = this->get_clock()->now();
    if (now.nanoseconds() == 0) {
      return;
    }

    const std::string scan_frame =
      scan->header.frame_id.empty() ? (robot_ns_ + "/lidar_link") : scan->header.frame_id;

    Pose2D tf_map_scan, tf_odom_scan, tf_odom_base;
    try {
      tf_map_scan = pose2DFromTf(
        tf_buffer_->lookupTransform(global_frame_, scan_frame, tf2::TimePointZero));
      tf_odom_scan = pose2DFromTf(
        tf_buffer_->lookupTransform(odom_frame_, scan_frame, tf2::TimePointZero));
      tf_odom_base = pose2DFromTf(
        tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero));
    } catch (const tf2::TransformException &) {
      return;
    }

    // 1. Static background subtraction in map frame, retain foreground points in odom frame
    const int rad_cells = std::max(
      1, static_cast<int>(std::ceil(static_match_radius_m_ / map->info.resolution)));
    std::vector<std::array<double, 2>> fg_pts;
    fg_pts.reserve(scan->ranges.size() / 4);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const double r = static_cast<double>(scan->ranges[i]);
      if (!std::isfinite(r) || r <= static_cast<double>(scan->range_min) || r > max_range_m_) {
        continue;
      }
      const double a = static_cast<double>(scan->angle_min) +
        static_cast<double>(i) * static_cast<double>(scan->angle_increment);
      const double lx = r * std::cos(a);
      const double ly = r * std::sin(a);

      const double mx = tf_map_scan.x + tf_map_scan.c * lx - tf_map_scan.s * ly;
      const double my = tf_map_scan.y + tf_map_scan.s * lx + tf_map_scan.c * ly;
      if (isStaticMapHit(*map, mx, my, rad_cells)) {
        continue;
      }

      const double ox = tf_odom_scan.x + tf_odom_scan.c * lx - tf_odom_scan.s * ly;
      const double oy = tf_odom_scan.y + tf_odom_scan.s * lx + tf_odom_scan.c * ly;
      fg_pts.push_back({ox, oy});
    }

    // 2. Ordered jump-distance clustering (with wrap-around merge)
    std::vector<std::vector<std::array<double, 2>>> raw_clusters;
    if (!fg_pts.empty()) {
      raw_clusters.push_back({fg_pts[0]});
      for (size_t i = 1; i < fg_pts.size(); ++i) {
        const auto & prev = raw_clusters.back().back();
        const double d = std::hypot(fg_pts[i][0] - prev[0], fg_pts[i][1] - prev[1]);
        if (d <= cluster_jump_m_) {
          raw_clusters.back().push_back(fg_pts[i]);
        } else {
          raw_clusters.push_back({fg_pts[i]});
        }
      }
      if (raw_clusters.size() >= 2) {
        const auto & first_pt = raw_clusters.front().front();
        const auto & last_pt = raw_clusters.back().back();
        if (std::hypot(first_pt[0] - last_pt[0], first_pt[1] - last_pt[1]) <= cluster_jump_m_) {
          raw_clusters.front().insert(
            raw_clusters.front().end(), raw_clusters.back().begin(), raw_clusters.back().end());
          raw_clusters.pop_back();
        }
      }
    }

    std::vector<Cluster> detections;
    detections.reserve(raw_clusters.size());
    for (const auto & pts : raw_clusters) {
      if (static_cast<int>(pts.size()) < min_cluster_pts_) {
        continue;
      }
      const Cluster cl = buildCluster(pts);
      if (cl.diam >= 0.10 && cl.diam <= max_cluster_diam_m_) {
        detections.push_back(cl);
      }
    }

    // 3. Nearest-neighbor association + EMA velocity tracking
    if (has_last_scan_) {
      const double dt_scan = (now - last_scan_time_).seconds();
      if (dt_scan < 0.0 || dt_scan > 0.5) {
        tracks_.clear();
      } else if (dt_scan < 0.01) {
        return;
      }
    }
    has_last_scan_ = true;
    last_scan_time_ = now;

    // Purge timed-out tracks first
    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [&](const Track & t) {return (now - t.last_stamp).seconds() > track_timeout_sec_;}),
      tracks_.end());

    // Compute predicted positions for matching
    std::vector<std::array<double, 2>> pred_pos(tracks_.size());
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      const double dt = std::clamp((now - tracks_[ti].last_stamp).seconds(), 0.0, 0.5);
      pred_pos[ti] = {tracks_[ti].x + tracks_[ti].vx * dt, tracks_[ti].y + tracks_[ti].vy * dt};
    }

    struct MatchCand
    {
      double dist;
      size_t ti;
      size_t di;
    };
    std::vector<MatchCand> cands;
    cands.reserve(tracks_.size() * detections.size());
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      for (size_t di = 0; di < detections.size(); ++di) {
        const double d = std::hypot(
          detections[di].cx - pred_pos[ti][0],
          detections[di].cy - pred_pos[ti][1]);
        if (d <= assoc_gate_m_) {
          cands.push_back({d, ti, di});
        }
      }
    }
    std::sort(
      cands.begin(), cands.end(),
      [](const MatchCand & a, const MatchCand & b) {return a.dist < b.dist;});

    std::vector<bool> track_used(tracks_.size(), false);
    std::vector<bool> det_used(detections.size(), false);

    for (const auto & mc : cands) {
      if (track_used[mc.ti] || det_used[mc.di]) {
        continue;
      }
      track_used[mc.ti] = true;
      det_used[mc.di] = true;

      Track & tr = tracks_[mc.ti];
      const Cluster & det = detections[mc.di];
      const double dt = (now - tr.last_stamp).seconds();
      if (dt >= 0.01 && dt <= 0.5) {
        double vx_meas = (det.cx - tr.x) / dt;
        double vy_meas = (det.cy - tr.y) / dt;
        const double spd_m = std::hypot(vx_meas, vy_meas);
        if (spd_m > max_track_speed_mps_ * 1.5) {
          const double scale = (max_track_speed_mps_ * 1.5) / spd_m;
          vx_meas *= scale;
          vy_meas *= scale;
        }
        tr.vx = 0.65 * tr.vx + 0.35 * vx_meas;
        tr.vy = 0.65 * tr.vy + 0.35 * vy_meas;
        const double spd = std::hypot(tr.vx, tr.vy);
        if (spd > max_track_speed_mps_) {
          const double scale = max_track_speed_mps_ / spd;
          tr.vx *= scale;
          tr.vy *= scale;
        }
      }
      tr.x = det.cx;
      tr.y = det.cy;
      ++tr.hits;
      tr.last_stamp = now;
    }

    for (size_t di = 0; di < detections.size(); ++di) {
      if (det_used[di]) {
        continue;
      }
      Track nt;
      nt.id = next_track_id_++;
      nt.x = detections[di].cx;
      nt.y = detections[di].cy;
      nt.hits = 1;
      nt.last_stamp = now;
      tracks_.push_back(nt);
    }

    // 4. Publish predicted future obstacle points and visualization arrows
    std::vector<std::array<float, 3>> pred_pts;
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clr;
    clr.header.frame_id = odom_frame_;
    clr.header.stamp = scan->header.stamp;
    clr.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clr);

    for (const auto & tr : tracks_) {
      const double spd = std::hypot(tr.vx, tr.vy);
      if (tr.hits < min_confirm_hits_ || spd < min_moving_speed_mps_) {
        continue;
      }
      for (double h : prediction_horizons_) {
        const double px = tr.x + tr.vx * h;
        const double py = tr.y + tr.vy * h;
        if (std::hypot(px - tf_odom_base.x, py - tf_odom_base.y) < robot_self_keepout_m_) {
          continue;
        }
        pred_pts.push_back({static_cast<float>(px), static_cast<float>(py), 0.30f});
      }

      visualization_msgs::msg::Marker arr;
      arr.header.frame_id = odom_frame_;
      arr.header.stamp = scan->header.stamp;
      arr.ns = "dynamic_tracks";
      arr.id = tr.id;
      arr.type = visualization_msgs::msg::Marker::ARROW;
      arr.action = visualization_msgs::msg::Marker::ADD;
      arr.pose.position.x = tr.x;
      arr.pose.position.y = tr.y;
      arr.pose.position.z = 0.55;
      const double yaw = std::atan2(tr.vy, tr.vx);
      arr.pose.orientation.z = std::sin(0.5 * yaw);
      arr.pose.orientation.w = std::cos(0.5 * yaw);
      arr.scale.x = std::max(0.35, spd * 1.0);
      arr.scale.y = 0.08;
      arr.scale.z = 0.08;
      arr.color.r = 1.0f;
      arr.color.g = 0.45f;
      arr.color.b = 0.05f;
      arr.color.a = 0.95f;
      ma.markers.push_back(arr);
    }

    publishPredictionCloud(scan->header.stamp, pred_pts);
    track_marker_pub_->publish(ma);
  }

  void publishPredictionCloud(
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<std::array<float, 3>> & pts)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = odom_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(pts.size());
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(pts.size());

    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
    for (const auto & p : pts) {
      *ix = p[0];
      *iy = p[1];
      *iz = p[2];
      ++ix;
      ++iy;
      ++iz;
    }
    pred_pub_->publish(cloud);
  }

  std::string robot_ns_;
  std::string scan_topic_;
  std::string map_topic_;
  std::string odom_frame_;
  std::string global_frame_;
  std::string base_frame_;

  double max_range_m_{8.0};
  double static_match_radius_m_{0.22};
  double cluster_jump_m_{0.35};
  int min_cluster_pts_{4};
  double max_cluster_diam_m_{1.05};
  double assoc_gate_m_{0.75};
  double min_moving_speed_mps_{0.22};
  double max_track_speed_mps_{1.80};
  int min_confirm_hits_{3};
  double track_timeout_sec_{0.55};
  double robot_self_keepout_m_{0.58};
  std::vector<double> prediction_horizons_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pred_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr track_marker_pub_;

  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;

  bool has_last_scan_{false};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  std::vector<Track> tracks_;
  int next_track_id_{1};
};

}  // namespace amr_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_navigation::DynamicObstacleTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
