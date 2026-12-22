#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "amr_msgs/msg/fleet_directive.hpp"
#include "amr_msgs/msg/localization_health.hpp"
#include "amr_msgs/msg/safety_state.hpp"
#include "amr_msgs/srv/dump_blackbox.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace amr_safety_blackbox
{

/**
 * @brief Autoware/Apollo-inspired CommandGate & Minimum Risk Maneuver (MRM) Guardian.
 *        Computes smoothed intrinsic localization confidence and asserts priority-100 E-Stop
 *        plus rolling MCAP blackbox dump on critical sensor/localization faults.
 */
class SafetyGuardianNode : public rclcpp::Node
{
public:
  SafetyGuardianNode()
  : Node("safety_guardian_node"),
    last_scan_time_(0, 0, this->get_clock()->get_clock_type()),
    last_health_time_(0, 0, this->get_clock()->get_clock_type()),
    low_inlier_since_(0, 0, this->get_clock()->get_clock_type()),
    recovery_since_(0, 0, this->get_clock()->get_clock_type())
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    ema_alpha_ = this->declare_parameter<double>("ema_alpha", 0.35);
    nominal_threshold_ = this->declare_parameter<double>("nominal_threshold", 0.65);
    critical_threshold_ = this->declare_parameter<double>("critical_threshold", 0.35);
    recovery_threshold_ = this->declare_parameter<double>("recovery_threshold", 0.70);
    recovery_hold_sec_ = this->declare_parameter<double>("recovery_hold_sec", 2.0);
    inlier_hold_sec_ = this->declare_parameter<double>("inlier_hold_sec", 0.8);
    occlusion_critical_ratio_ = this->declare_parameter<double>("occlusion_critical_ratio", 0.60);
    nis_critical_threshold_ = this->declare_parameter<double>("nis_critical_threshold", 20.0);
    sensor_timeout_sec_ = this->declare_parameter<double>("sensor_timeout_sec", 2.0);
    pre_trigger_sec_ = this->declare_parameter<double>("pre_trigger_sec", 20.0);
    post_trigger_sec_ = this->declare_parameter<double>("post_trigger_sec", 2.5);

    auto sensor_qos = rclcpp::SensorDataQoS();

    safety_pub_ = this->create_publisher<amr_msgs::msg::SafetyState>(
      "/" + robot_ns_ + "/safety_state", 10);
    estop_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/" + robot_ns_ + "/cmd_vel_estop", 10);

    health_sub_ = this->create_subscription<amr_msgs::msg::LocalizationHealth>(
      "/" + robot_ns_ + "/localization_health", 10,
      [this](const amr_msgs::msg::LocalizationHealth::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_health_ = msg;
        last_health_time_ = this->get_clock()->now();
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/" + robot_ns_ + "/odometry/filtered", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_odom_ = msg;
      });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/" + robot_ns_ + "/scan", sensor_qos,
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        onScan(msg);
      });

    directive_sub_ = this->create_subscription<amr_msgs::msg::FleetDirective>(
      "/" + robot_ns_ + "/fleet_directive", 10,
      [this](const amr_msgs::msg::FleetDirective::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        fleet_hold_ = (msg->directive == "HOLD");
      });

    dump_cli_ = this->create_client<amr_msgs::srv::DumpBlackbox>(
      "/" + robot_ns_ + "/dump_blackbox");

    // 10 Hz health evaluation & SafetyState publication (sim-clock aware)
    eval_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(100),
      std::bind(&SafetyGuardianNode::onEvaluate, this));

    // 20 Hz priority-100 E-Stop pulse ONLY while estop_active_ is true (sim-clock aware)
    estop_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(50),
      std::bind(&SafetyGuardianNode::onEstopTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "SafetyGuardianNode ready for '%s' (intrinsic-only, sim-clock)", robot_ns_.c_str());
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr & msg)
  {
    const size_t n = msg->ranges.size();
    size_t occluded = 0;
    for (size_t i = 0; i < n; ++i) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r) || r < msg->range_min || r >= msg->range_max - 0.01f) {
        ++occluded;
      }
    }
    const double occ_ratio = (n > 0) ? (static_cast<double>(occluded) / static_cast<double>(n)) : 0.0;

    std::lock_guard<std::mutex> lock(mutex_);
    last_scan_time_ = this->get_clock()->now();
    has_scan_ = true;
    measured_occ_ratio_ = occ_ratio;
  }

  void triggerBlackboxAsync(const std::string & reason_code)
  {
    if (!dump_cli_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(), "DumpBlackbox service not ready for reason '%s'", reason_code.c_str());
      return;
    }
    auto req = std::make_shared<amr_msgs::srv::DumpBlackbox::Request>();
    req->reason_code = reason_code;
    req->pre_trigger_sec = static_cast<float>(pre_trigger_sec_);
    req->post_trigger_sec = static_cast<float>(post_trigger_sec_);

    dump_cli_->async_send_request(
      req,
      [this, reason_code](rclcpp::Client<amr_msgs::srv::DumpBlackbox>::SharedFuture fut) {
        try {
          auto res = fut.get();
          if (res && res->success) {
            std::lock_guard<std::mutex> lock(mutex_);
            last_blackbox_path_ = res->mcap_file_path;
            RCLCPP_WARN(
              this->get_logger(),
              "MCAP incident saved (%s, %lu bytes): %s",
              reason_code.c_str(), static_cast<unsigned long>(res->file_size_bytes),
              res->mcap_file_path.c_str());
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR(this->get_logger(), "DumpBlackbox callback failed: %s", e.what());
        }
      });
  }

  void onEstopTimer()
  {
    bool active = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active = estop_active_;
    }
    if (active) {
      // Zero Twist on priority-100 /cmd_vel_estop preempts Nav2 & teleop in twist_mux
      geometry_msgs::msg::Twist stop_msg;
      estop_pub_->publish(stop_msg);
    }
  }

  void onEvaluate()
  {
    amr_msgs::msg::LocalizationHealth::SharedPtr health;
    bool scan_seen = false;
    double occ_ratio = 0.0;
    rclcpp::Time last_scan_t(0, 0, this->get_clock()->get_clock_type());
    rclcpp::Time last_health_t(0, 0, this->get_clock()->get_clock_type());
    uint8_t prev_state = amr_msgs::msg::SafetyState::NOMINAL;
    bool prev_estop = false;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      health = latest_health_;
      scan_seen = has_scan_;
      occ_ratio = measured_occ_ratio_;
      last_scan_t = last_scan_time_;
      last_health_t = last_health_time_;
      prev_state = state_;
      prev_estop = estop_active_;
    }

    const rclcpp::Time now_t = this->get_clock()->now();

    // Startup grace: remain NOMINAL until sim clock ticks and both scan and health arrive
    if (now_t.nanoseconds() == 0 || !scan_seen || !health) {
      amr_msgs::msg::SafetyState msg;
      msg.header.stamp = now_t;
      msg.header.frame_id = robot_ns_ + "/base_footprint";
      msg.state = amr_msgs::msg::SafetyState::NOMINAL;
      msg.confidence_score = 1.0f;
      msg.fault_code = "NONE";
      msg.estop_active = false;
      safety_pub_->publish(msg);
      return;
    }

    const double scan_age = (now_t - last_scan_t).seconds();
    const double health_age = (now_t - last_health_t).seconds();
    const bool sensor_stale = (scan_age > sensor_timeout_sec_) || (health_age > sensor_timeout_sec_);

    const double inlier = std::clamp(static_cast<double>(health->scan_inlier_ratio), 0.0, 1.0);
    const double nis = std::max(0.0, static_cast<double>(health->nis_odom_loc));
    const double occ_effective = std::max(occ_ratio, static_cast<double>(health->lidar_occlusion_ratio));

    const double nis_term = std::exp(-0.08 * std::max(0.0, nis - 4.0));
    const double occ_term = std::max(0.0, 1.0 - occ_effective);
    const double deg_term = health->is_degenerate ? 0.72 : 1.0;

    double q_raw = 0.45 * inlier + 0.30 * occ_term + 0.25 * nis_term;
    q_raw *= deg_term;
    if (sensor_stale) {
      q_raw = 0.0;
    }
    q_raw = std::clamp(q_raw, 0.0, 1.0);

    if (!ema_initialized_) {
      q_bar_ = q_raw;
      inlier_ema_ = inlier;
      ema_initialized_ = true;
    } else {
      q_bar_ = ema_alpha_ * q_raw + (1.0 - ema_alpha_) * q_bar_;
      inlier_ema_ = 0.25 * inlier + 0.75 * inlier_ema_;
    }

    if (inlier_ema_ < 0.20) {
      if (!low_inlier_started_) {
        low_inlier_since_ = now_t;
        low_inlier_started_ = true;
      }
    } else {
      low_inlier_started_ = false;
    }
    const bool sustained_low_inlier =
      low_inlier_started_ && ((now_t - low_inlier_since_).seconds() >= inlier_hold_sec_);

    const bool crit_occ = (occ_effective >= occlusion_critical_ratio_);
    const bool crit_nis = (nis >= nis_critical_threshold_);
    const bool crit_inlier = (inlier < 0.25 && nis >= 6.0) || sustained_low_inlier;
    const bool crit_conf = (q_bar_ < critical_threshold_);
    const bool any_critical = sensor_stale || crit_occ || crit_nis || crit_inlier || crit_conf;

    std::string fault_code = "NONE";
    if (sensor_stale) {
      fault_code = "SENSOR_TIMEOUT";
    } else if (crit_occ) {
      fault_code = "LIDAR_OCCLUSION";
    } else if (crit_nis || crit_inlier) {
      fault_code = "POSE_JUMP";
    } else if (health->is_degenerate) {
      fault_code = "DEGENERATE";
    } else if (q_bar_ < nominal_threshold_) {
      fault_code = "DEGRADED_CONFIDENCE";
    }

    uint8_t next_state = prev_state;
    bool next_estop = prev_estop;

    if (any_critical) {
      next_state = amr_msgs::msg::SafetyState::CRITICAL_LOST;
      next_estop = true;
      recovery_started_ = false;
    } else if (prev_state == amr_msgs::msg::SafetyState::CRITICAL_LOST) {
      // Hysteresis hold before releasing MRM E-Stop (strictly intrinsic sensor recovery)
      if (q_bar_ >= recovery_threshold_ && occ_effective < 0.25 && !crit_nis && !crit_inlier) {
        if (!recovery_started_) {
          recovery_since_ = now_t;
          recovery_started_ = true;
        }
        const double held = (now_t - recovery_since_).seconds();
        if (held >= recovery_hold_sec_) {
          next_state = amr_msgs::msg::SafetyState::NOMINAL;
          next_estop = false;
          recovery_started_ = false;
        }
      } else {
        recovery_started_ = false;
      }
    } else if (q_bar_ < nominal_threshold_ || health->is_degenerate) {
      next_state = amr_msgs::msg::SafetyState::DEGRADED;
      next_estop = false;
    } else {
      next_state = amr_msgs::msg::SafetyState::NOMINAL;
      next_estop = false;
    }

    bool trigger_dump = false;
    std::string bb_path;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = next_state;
      estop_active_ = next_estop;
      if (prev_state != amr_msgs::msg::SafetyState::CRITICAL_LOST &&
        next_state == amr_msgs::msg::SafetyState::CRITICAL_LOST)
      {
        trigger_dump = true;
      }
      bb_path = last_blackbox_path_;
    }

    if (trigger_dump) {
      RCLCPP_ERROR(
        this->get_logger(),
        "MRM E-STOP asserted! fault=%s q_bar=%.3f occ=%.3f inlier=%.3f inlier_ema=%.3f nis=%.2f",
        fault_code.c_str(), q_bar_, occ_ratio, inlier, inlier_ema_, nis);
      triggerBlackboxAsync(fault_code);
    } else if (prev_estop && !next_estop) {
      RCLCPP_INFO(
        this->get_logger(), "MRM E-STOP released -> NOMINAL (q_bar=%.3f)", q_bar_);
    }

    amr_msgs::msg::SafetyState out;
    out.header.stamp = this->now();
    out.header.frame_id = robot_ns_ + "/base_footprint";
    out.state = next_state;
    out.confidence_score = static_cast<float>(q_bar_);
    out.fault_code = fault_code;
    out.estop_active = next_estop;
    out.last_blackbox_path = bb_path;
    safety_pub_->publish(out);
  }

  std::string robot_ns_;
  double ema_alpha_{0.35};
  double nominal_threshold_{0.65};
  double critical_threshold_{0.35};
  double recovery_threshold_{0.70};
  double recovery_hold_sec_{2.0};
  double inlier_hold_sec_{0.8};
  double occlusion_critical_ratio_{0.60};
  double nis_critical_threshold_{20.0};
  double sensor_timeout_sec_{2.0};
  double pre_trigger_sec_{20.0};
  double post_trigger_sec_{2.5};

  rclcpp::Publisher<amr_msgs::msg::SafetyState>::SharedPtr safety_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr estop_pub_;

  rclcpp::Subscription<amr_msgs::msg::LocalizationHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<amr_msgs::msg::FleetDirective>::SharedPtr directive_sub_;
  rclcpp::Client<amr_msgs::srv::DumpBlackbox>::SharedPtr dump_cli_;
  rclcpp::TimerBase::SharedPtr eval_timer_;
  rclcpp::TimerBase::SharedPtr estop_timer_;

  std::mutex mutex_;
  amr_msgs::msg::LocalizationHealth::SharedPtr latest_health_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  bool has_scan_{false};
  rclcpp::Time last_scan_time_;
  rclcpp::Time last_health_time_;
  double measured_occ_ratio_{0.0};
  bool fleet_hold_{false};

  double q_bar_{1.0};
  double inlier_ema_{1.0};
  bool ema_initialized_{false};
  bool low_inlier_started_{false};
  rclcpp::Time low_inlier_since_;
  uint8_t state_{amr_msgs::msg::SafetyState::NOMINAL};
  bool estop_active_{false};
  bool recovery_started_{false};
  rclcpp::Time recovery_since_;
  std::string last_blackbox_path_;
};

}  // namespace amr_safety_blackbox

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_safety_blackbox::SafetyGuardianNode>());
  rclcpp::shutdown();
  return 0;
}
