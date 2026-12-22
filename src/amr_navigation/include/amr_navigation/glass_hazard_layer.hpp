#ifndef AMR_NAVIGATION__GLASS_HAZARD_LAYER_HPP_
#define AMR_NAVIGATION__GLASS_HAZARD_LAYER_HPP_

#include <deque>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace amr_navigation
{

struct PersistentGlassPoint
{
  double wx{0.0};
  double wy{0.0};
  rclcpp::Time stamp;
};

/**
 * @brief Persistent costmap layer marking unmapped transparent glass detections
 * from ultrasonic-LiDAR discrepancy clouds without being cleared by LiDAR raytracing.
 */
class GlassHazardLayer : public nav2_costmap_2d::Layer
{
public:
  GlassHazardLayer() = default;
  ~GlassHazardLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override {return true;}

private:
  void onGlassCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void purgeExpiredLocked(const rclcpp::Time & now);

  std::string topic_{"/amr_1/glass_obstacles"};
  double persistence_sec_{30.0};
  double glass_padding_m_{0.08};
  int max_points_{4000};
  unsigned char cost_value_{254};

  bool has_last_bounds_{false};
  double last_min_x_{0.0};
  double last_min_y_{0.0};
  double last_max_x_{0.0};
  double last_max_y_{0.0};

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  std::mutex points_mutex_;
  std::deque<PersistentGlassPoint> points_;
};

}  // namespace amr_navigation

#endif  // AMR_NAVIGATION__GLASS_HAZARD_LAYER_HPP_
