#include "amr_navigation/glass_hazard_layer.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace amr_navigation
{

void GlassHazardLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GlassHazardLayer failed to lock parent node");
  }
  clock_ = node->get_clock();

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/amr_1/glass_obstacles")));
  declareParameter("persistence_sec", rclcpp::ParameterValue(30.0));
  declareParameter("glass_padding_m", rclcpp::ParameterValue(0.08));
  declareParameter("max_points", rclcpp::ParameterValue(4000));
  declareParameter("cost_value", rclcpp::ParameterValue(static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE)));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic_);
  node->get_parameter(name_ + ".persistence_sec", persistence_sec_);
  node->get_parameter(name_ + ".glass_padding_m", glass_padding_m_);
  node->get_parameter(name_ + ".max_points", max_points_);
  int cost_val_tmp = static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE);
  node->get_parameter(name_ + ".cost_value", cost_val_tmp);
  cost_value_ = static_cast<unsigned char>(std::clamp(cost_val_tmp, 0, 254));

  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic_, rclcpp::SensorDataQoS(),
    std::bind(&GlassHazardLayer::onGlassCloud, this, std::placeholders::_1));

  current_ = true;
  RCLCPP_INFO(
    node->get_logger(),
    "GlassHazardLayer '%s' initialized (topic=%s, persistence=%.1fs, pad=%.2fm, cost=%u)",
    name_.c_str(), topic_.c_str(), persistence_sec_, glass_padding_m_,
    static_cast<unsigned int>(cost_value_));
}

void GlassHazardLayer::onGlassCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!enabled_ || msg->width * msg->height == 0) {
    return;
  }

  const std::string global_frame = layered_costmap_->getGlobalFrameID();
  sensor_msgs::msg::PointCloud2 transformed;
  const sensor_msgs::msg::PointCloud2 * cloud_ptr = msg.get();

  if (!msg->header.frame_id.empty() && msg->header.frame_id != global_frame) {
    try {
      auto tf_stamped = tf_->lookupTransform(
        global_frame, msg->header.frame_id, tf2::TimePointZero);
      tf2::doTransform(*msg, transformed, tf_stamped);
      cloud_ptr = &transformed;
    } catch (const tf2::TransformException &) {
      return;
    }
  }

  const rclcpp::Time now = clock_->now();
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud_ptr, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*cloud_ptr, "y");

  std::lock_guard<std::mutex> lock(points_mutex_);
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
    const float wx = *iter_x;
    const float wy = *iter_y;
    if (!std::isfinite(wx) || !std::isfinite(wy)) {
      continue;
    }
    points_.push_back({static_cast<double>(wx), static_cast<double>(wy), now});
  }
  purgeExpiredLocked(now);
}

void GlassHazardLayer::purgeExpiredLocked(const rclcpp::Time & now)
{
  while (!points_.empty()) {
    const double age = (now - points_.front().stamp).seconds();
    if (age > persistence_sec_ || static_cast<int>(points_.size()) > max_points_) {
      points_.pop_front();
    } else {
      break;
    }
  }
}

void GlassHazardLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(points_mutex_);
  purgeExpiredLocked(clock_->now());

  if (has_last_bounds_) {
    *min_x = std::min(*min_x, last_min_x_);
    *min_y = std::min(*min_y, last_min_y_);
    *max_x = std::max(*max_x, last_max_x_);
    *max_y = std::max(*max_y, last_max_y_);
  }

  if (points_.empty()) {
    has_last_bounds_ = false;
    return;
  }

  double p_min_x = points_.front().wx;
  double p_max_x = points_.front().wx;
  double p_min_y = points_.front().wy;
  double p_max_y = points_.front().wy;

  for (const auto & pt : points_) {
    p_min_x = std::min(p_min_x, pt.wx);
    p_max_x = std::max(p_max_x, pt.wx);
    p_min_y = std::min(p_min_y, pt.wy);
    p_max_y = std::max(p_max_y, pt.wy);
  }

  const double pad = glass_padding_m_ + 0.05;
  last_min_x_ = p_min_x - pad;
  last_min_y_ = p_min_y - pad;
  last_max_x_ = p_max_x + pad;
  last_max_y_ = p_max_y + pad;
  has_last_bounds_ = true;

  *min_x = std::min(*min_x, last_min_x_);
  *min_y = std::min(*min_y, last_min_y_);
  *max_x = std::max(*max_x, last_max_x_);
  *max_y = std::max(*max_y, last_max_y_);
}

void GlassHazardLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(points_mutex_);
  if (points_.empty()) {
    return;
  }

  const double res = master_grid.getResolution();
  const int pad_cells = std::max(0, static_cast<int>(std::ceil(glass_padding_m_ / res)));

  for (const auto & pt : points_) {
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!master_grid.worldToMap(pt.wx, pt.wy, mx, my)) {
      continue;
    }

    const int cx = static_cast<int>(mx);
    const int cy = static_cast<int>(my);
    for (int dy = -pad_cells; dy <= pad_cells; ++dy) {
      for (int dx = -pad_cells; dx <= pad_cells; ++dx) {
        if (dx * dx + dy * dy > pad_cells * pad_cells) {
          continue;
        }
        const int nx = cx + dx;
        const int ny = cy + dy;
        if (nx >= min_i && nx < max_i && ny >= min_j && ny < max_j) {
          const unsigned int ux = static_cast<unsigned int>(nx);
          const unsigned int uy = static_cast<unsigned int>(ny);
          const unsigned char prev = master_grid.getCost(ux, uy);
          const unsigned char base = (prev == nav2_costmap_2d::NO_INFORMATION) ? 0 : prev;
          master_grid.setCost(ux, uy, std::max(base, cost_value_));
        }
      }
    }
  }
}

void GlassHazardLayer::reset()
{
  std::lock_guard<std::mutex> lock(points_mutex_);
  points_.clear();
  has_last_bounds_ = false;
  current_ = true;
}

}  // namespace amr_navigation

PLUGINLIB_EXPORT_CLASS(amr_navigation::GlassHazardLayer, nav2_costmap_2d::Layer)
