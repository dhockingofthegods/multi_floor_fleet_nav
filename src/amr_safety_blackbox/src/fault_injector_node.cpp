#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_msgs/srv/inject_fault.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace amr_safety_blackbox
{

/**
 * @brief Injects controllable faults (LIDAR_OCCLUSION, WHEEL_SLIP, POSE_JUMP, CLEAR)
 *        to validate intrinsic safety monitoring and MRM recovery in live simulation.
 */
class FaultInjectorNode : public rclcpp::Node
{
public:
  FaultInjectorNode()
  : Node("fault_injector_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");

    params_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
      "/" + robot_ns_ + "/safety/injected_fault_params", 10);
    initialpose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10);

    amcl_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", 10,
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

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&FaultInjectorNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(), "FaultInjectorNode ready for '%s' on /%s/inject_fault",
      robot_ns_.c_str(), robot_ns_.c_str());
  }

private:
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
        expiry_time_ = std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(dur));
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
    float occ = 0.0f;
    float slip = 0.0f;
    float jump = 0.0f;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_expiry_ && std::chrono::steady_clock::now() >= expiry_time_) {
        RCLCPP_INFO(this->get_logger(), "Injected fault auto-expired for '%s'", robot_ns_.c_str());
        clearActiveLocked();
      }
      occ = occlusion_severity_;
      slip = slip_severity_;
      jump = pose_jump_active_ ? 1.0f : 0.0f;
    }

    std_msgs::msg::Float32MultiArray msg;
    msg.data = {occ, slip, jump};
    params_pub_->publish(msg);
  }

  std::string robot_ns_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr params_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<amr_msgs::srv::InjectFault>::SharedPtr inject_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr latest_amcl_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  float occlusion_severity_{0.0f};
  float slip_severity_{0.0f};
  bool pose_jump_active_{false};
  bool has_expiry_{false};
  std::chrono::steady_clock::time_point expiry_time_;
};

}  // namespace amr_safety_blackbox

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_safety_blackbox::FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
