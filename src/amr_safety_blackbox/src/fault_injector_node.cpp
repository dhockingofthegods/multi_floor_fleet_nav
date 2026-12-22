#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_msgs/srv/inject_fault.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_safety_blackbox
{

/**
 * @brief Upstream sensor fault injector proxy for validating intrinsic safety monitoring
 *        and MRM recovery. Applies LIDAR_OCCLUSION to /scan_raw -> /scan and WHEEL_SLIP
 *        to /odom_raw -> /odom, and POSE_JUMP via AMCL /initialpose, with zero side-channel
 *        to SafetyGuardianNode.
 */
class FaultInjectorNode : public rclcpp::Node
{
public:
  FaultInjectorNode()
  : Node("fault_injector_node"),
    expiry_time_(0, 0, this->get_clock()->get_clock_type())
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    use_fault_proxy_ = this->declare_parameter<bool>("use_fault_proxy", true);
    amcl_pose_topic_ = this->declare_parameter<std::string>("amcl_pose_topic", "/amcl_pose");
    initialpose_topic_ = this->declare_parameter<std::string>("initialpose_topic", "/initialpose");

    initialpose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initialpose_topic_, 10);

    if (use_fault_proxy_) {
      auto sensor_qos = rclcpp::SensorDataQoS();
      // Publish /scan as RELIABLE (matching ros_gz_bridge) so both BEST_EFFORT and RELIABLE subscribers connect.
      scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
        "/" + robot_ns_ + "/scan", rclcpp::QoS(10).reliable());
      odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/" + robot_ns_ + "/odom", 10);

      scan_raw_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/" + robot_ns_ + "/scan_raw", sensor_qos,
        std::bind(&FaultInjectorNode::onScanRaw, this, std::placeholders::_1));
      odom_raw_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/" + robot_ns_ + "/odom_raw", 10,
        std::bind(&FaultInjectorNode::onOdomRaw, this, std::placeholders::_1));
    }

    amcl_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      amcl_pose_topic_, 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_amcl_ = msg;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/" + robot_ns_ + "/odometry/filtered", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_odom_ = msg;
      });

    inject_srv_ = this->create_service<amr_msgs::srv::InjectFault>(
      "/" + robot_ns_ + "/inject_fault",
      std::bind(
        &FaultInjectorNode::onInjectFault, this,
        std::placeholders::_1, std::placeholders::_2));

    timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(100),
      std::bind(&FaultInjectorNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "FaultInjectorNode ready for '%s' on /%s/inject_fault (upstream_proxy=%s)",
      robot_ns_.c_str(), robot_ns_.c_str(), use_fault_proxy_ ? "true" : "false");
  }

private:
  void onScanRaw(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    float occ = 0.0f;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      occ = occlusion_severity_;
    }
    if (occ <= 0.0f) {
      scan_pub_->publish(*msg);
      return;
    }

    sensor_msgs::msg::LaserScan out = *msg;
    const size_t n = out.ranges.size();
    const size_t mask_count = static_cast<size_t>(std::round(
      std::clamp(occ, 0.0f, 1.0f) * static_cast<float>(n)));
    for (size_t i = 0; i < std::min(mask_count, n); ++i) {
      out.ranges[i] = std::numeric_limits<float>::quiet_NaN();
    }
    scan_pub_->publish(out);
  }

  void onOdomRaw(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    float slip = 0.0f;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      slip = slip_severity_;
    }

    nav_msgs::msg::Odometry out = *msg;
    if (!has_prev_raw_odom_) {
      prev_raw_x_ = msg->pose.pose.position.x;
      prev_raw_y_ = msg->pose.pose.position.y;
      has_prev_raw_odom_ = true;
    } else {
      const double dx = msg->pose.pose.position.x - prev_raw_x_;
      const double dy = msg->pose.pose.position.y - prev_raw_y_;
      prev_raw_x_ = msg->pose.pose.position.x;
      prev_raw_y_ = msg->pose.pose.position.y;
      if (slip > 0.0f) {
        const double clamped = std::clamp(static_cast<double>(slip), 0.0, 0.95);
        slip_offset_x_ -= clamped * dx;
        slip_offset_y_ -= clamped * dy;
        out.twist.twist.linear.x *= (1.0 - clamped);
        out.twist.twist.angular.z += clamped * 0.6;
        out.twist.covariance[0] = std::max(out.twist.covariance[0], 0.25 * clamped);
      }
      out.pose.pose.position.x += slip_offset_x_;
      out.pose.pose.position.y += slip_offset_y_;
    }
    odom_pub_->publish(out);
  }

  void clearActiveLocked()
  {
    occlusion_severity_ = 0.0f;
    slip_severity_ = 0.0f;
    pose_jump_active_ = false;
    has_expiry_ = false;
  }

  void publishCorruptedInitialPose(double jump_m)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr amcl_copy;
    nav_msgs::msg::Odometry::SharedPtr odom_copy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      amcl_copy = latest_amcl_;
      odom_copy = latest_odom_;
    }

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";

    if (amcl_copy) {
      msg.pose.pose = amcl_copy->pose.pose;
    } else if (odom_copy) {
      msg.pose.pose = odom_copy->pose.pose;
    } else {
      msg.pose.pose.orientation.w = 1.0;
    }

    const double shift = std::max(0.5, jump_m) / std::sqrt(2.0);
    msg.pose.pose.position.x += shift;
    msg.pose.pose.position.y += shift;
    msg.pose.covariance[0] = 0.05;
    msg.pose.covariance[7] = 0.05;
    msg.pose.covariance[35] = 0.03;

    initialpose_pub_->publish(msg);
  }

  void onInjectFault(
    const amr_msgs::srv::InjectFault::Request::SharedPtr req,
    amr_msgs::srv::InjectFault::Response::SharedPtr resp)
  {
    if (!req->robot_id.empty() && req->robot_id != robot_ns_) {
      resp->applied = false;
      return;
    }

    const std::string & ftype = req->fault_type;
    const float sev = std::max(0.0f, req->severity);
    const double dur = static_cast<double>(req->duration_sec);

    if (ftype == "CLEAR") {
      std::lock_guard<std::mutex> lock(mutex_);
      clearActiveLocked();
      resp->applied = true;
      RCLCPP_INFO(this->get_logger(), "Cleared all injected faults for '%s'", robot_ns_.c_str());
      return;
    }

    if (ftype != "LIDAR_OCCLUSION" && ftype != "WHEEL_SLIP" && ftype != "POSE_JUMP") {
      RCLCPP_WARN(this->get_logger(), "Unsupported fault_type '%s'", ftype.c_str());
      resp->applied = false;
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      clearActiveLocked();
      if (ftype == "LIDAR_OCCLUSION") {
        occlusion_severity_ = std::clamp(sev, 0.0f, 1.0f);
      } else if (ftype == "WHEEL_SLIP") {
        slip_severity_ = std::clamp(sev, 0.0f, 1.0f);
      } else if (ftype == "POSE_JUMP") {
        pose_jump_active_ = true;
      }

      if (dur > 0.0) {
        has_expiry_ = true;
        expiry_time_ = this->get_clock()->now() + rclcpp::Duration::from_seconds(dur);
      }
    }

    if (ftype == "POSE_JUMP") {
      publishCorruptedInitialPose(static_cast<double>(sev));
    }

    resp->applied = true;
    RCLCPP_WARN(
      this->get_logger(),
      "Injected fault '%s' on '%s' (severity=%.2f, duration=%.1fs)",
      ftype.c_str(), robot_ns_.c_str(), sev, dur);
  }

  void onTimer()
  {
    const rclcpp::Time now_t = this->get_clock()->now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_expiry_ && now_t.nanoseconds() > 0 && now_t >= expiry_time_) {
      RCLCPP_INFO(this->get_logger(), "Injected fault auto-expired for '%s'", robot_ns_.c_str());
      clearActiveLocked();
    }
  }

  std::string robot_ns_;
  bool use_fault_proxy_{true};
  std::string amcl_pose_topic_;
  std::string initialpose_topic_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_raw_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_raw_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<amr_msgs::srv::InjectFault>::SharedPtr inject_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr latest_amcl_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  bool has_prev_raw_odom_{false};
  double prev_raw_x_{0.0};
  double prev_raw_y_{0.0};
  double slip_offset_x_{0.0};
  double slip_offset_y_{0.0};
  float occlusion_severity_{0.0f};
  float slip_severity_{0.0f};
  bool pose_jump_active_{false};
  bool has_expiry_{false};
  rclcpp::Time expiry_time_;
};

}  // namespace amr_safety_blackbox

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_safety_blackbox::FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
