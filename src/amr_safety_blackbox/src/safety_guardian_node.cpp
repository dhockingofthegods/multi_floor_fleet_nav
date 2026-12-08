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
#include "std_msgs/msg/float32_multi_array.hpp"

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
  : Node("safety_guardian_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    ema_alpha_ = this->declare_parameter<double>("ema_alpha", 0.35);
    nominal_threshold_ = this->declare_parameter<double>("nominal_threshold", 0.65);
    critical_threshold_ = this->declare_parameter<double>("critical_threshold", 0.35);
    recovery_threshold_ = this->declare_parameter<double>("recovery_threshold", 0.70);
    recovery_hold_sec_ = this->declare_parameter<double>("recovery_hold_sec", 2.0);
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
    monitored_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      "/" + robot_ns_ + "/scan_monitored", sensor_qos);

    health_sub_ = this->create_subscription<amr_msgs::msg::LocalizationHealth>(
      "/" + robot_ns_ + "/localization_health", 10,
      [this](const amr_msgs::msg::LocalizationHealth::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_health_ = msg;
        last_health_mono_ = std::chrono::steady_clock::now();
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

    fault_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "/" + robot_ns_ + "/safety/injected_fault_params", 10,
      [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg->data.size() >= 3) {
          inj_occ_ = std::clamp(static_cast<double>(msg->data[0]), 0.0, 1.0);
          inj_slip_ = std::clamp(static_cast<double>(msg->data[1]), 0.0, 1.0);
          inj_jump_ = (msg->data[2] > 0.5f);
        }
      });

    directive_sub_ = this->create_subscription<amr_msgs::msg::FleetDirective>(
      "/" + robot_ns_ + "/fleet_directive", 10,
      [this](const amr_msgs::msg::FleetDirective::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        fleet_hold_ = (msg->directive == "HOLD");
      });

    dump_cli_ = this->create_client<amr_msgs::srv::DumpBlackbox>(
      "/" + robot_ns_ + "/dump_blackbox");

    // 10 Hz health evaluation & SafetyState publication
    eval_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SafetyGuardianNode::onEvaluate, this));

    // 20 Hz priority-100 E-Stop pulse ONLY while estop_active_ is true
    estop_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&SafetyGuardianNode::onEstopTimer, this));

    RCLCPP_INFO(
      this->get_logger(), "SafetyGuardianNode ready for '%s'", robot_ns_.c_str());
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr & msg)
  {
    double occ_sev = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_scan_mono_ = std::chrono::steady_clock::now();
      has_scan_ = true;
      occ_sev = inj_occ_;
    }

    sensor_msgs::msg::LaserScan monitored = *msg;
    const size_t n = monitored.ranges.size();
    const size_t mask_count = static_cast<size_t>(std::round(occ_sev * static_cast<double>(n)));
    for (size_t i = 0; i < std::min(mask_count, n); ++i) {
      monitored.ranges[i] = std::numeric_limits<float>::quiet_NaN();
    }

    size_t occluded = 0;
    for (size_t i = 0; i < n; ++i) {
      const float r = monitored.ranges[i];
      if (!std::isfinite(r) || r < monitored.range_min || r >= monitored.range_max - 0.01f) {
        ++occluded;
      }
    }
    const double occ_ratio = (n > 0) ? (static_cast<double>(occluded) / static_cast<double>(n)) : 0.0;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      measured_occ_ratio_ = occ_ratio;
    }
    monitored_scan_pub_->publish(monitored);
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
    double inj_occ = 0.0;
    double inj_slip = 0.0;
    bool inj_jump = false;
    std::chrono::steady_clock::time_point last_scan_t;
    std::chrono::steady_clock::time_point last_health_t;
    uint8_t prev_state = amr_msgs::msg::SafetyState::NOMINAL;
    bool prev_estop = false;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      health = latest_health_;
      scan_seen = has_scan_;
      occ_ratio = measured_occ_ratio_;
      inj_occ = inj_occ_;
      inj_slip = inj_slip_;
      inj_jump = inj_jump_;
      last_scan_t = last_scan_mono_;
      last_health_t = last_health_mono_;
      prev_state = state_;
      prev_estop = estop_active_;
    }

    // Startup grace: remain NOMINAL until both scan and localization_health arrive
    if (!scan_seen || !health) {
      amr_msgs::msg::SafetyState msg;
      msg.header.stamp = this->now();
      msg.header.frame_id = robot_ns_ + "/base_footprint";
      msg.state = amr_msgs::msg::SafetyState::NOMINAL;
      msg.confidence_score = 1.0f;
      msg.fault_code = "NONE";
      msg.estop_active = false;
      safety_pub_->publish(msg);
      return;
    }

    const auto now_mono = std::chrono::steady_clock::now();
    const double scan_age = std::chrono::duration<double>(now_mono - last_scan_t).count();
    const double health_age = std::chrono::duration<double>(now_mono - last_health_t).count();
    const bool sensor_stale = (scan_age > sensor_timeout_sec_) || (health_age > sensor_timeout_sec_);

    const double inlier = std::clamp(static_cast<double>(health->scan_inlier_ratio), 0.0, 1.0);
    const double nis = std::max(0.0, static_cast<double>(health->nis_odom_loc));
    const double occ_effective = std::max(occ_ratio, static_cast<double>(health->lidar_occlusion_ratio));

    const double nis_term = std::exp(-0.08 * std::max(0.0, nis - 4.0));
    const double occ_term = std::max(0.0, 1.0 - occ_effective);
    const double slip_term = std::max(0.0, 1.0 - 0.8 * inj_slip);
    const double deg_term = health->is_degenerate ? 0.72 : 1.0;

    double q_raw = 0.45 * inlier + 0.30 * occ_term + 0.25 * nis_term;
    q_raw *= slip_term * deg_term;
    if (sensor_stale) {
      q_raw = 0.0;
    }
    q_raw = std::clamp(q_raw, 0.0, 1.0);

    if (!ema_initialized_) {
      q_bar_ = q_raw;
      ema_initialized_ = true;
    } else {
      q_bar_ = ema_alpha_ * q_raw + (1.0 - ema_alpha_) * q_bar_;
    }

    const bool crit_occ = (occ_ratio >= occlusion_critical_ratio_) || (inj_occ >= occlusion_critical_ratio_);
    const bool crit_nis = (nis >= nis_critical_threshold_);
    const bool crit_inlier = (inlier < 0.25);
    const bool crit_conf = (q_bar_ < critical_threshold_);
    const bool any_critical = sensor_stale || crit_occ || crit_nis || crit_inlier || crit_conf;

    std::string fault_code = "NONE";
    if (sensor_stale) {
      fault_code = "SENSOR_TIMEOUT";
    } else if (crit_occ) {
      fault_code = "LIDAR_OCCLUSION";
    } else if (inj_jump && (crit_inlier || crit_nis || crit_conf)) {
      fault_code = "POSE_JUMP";
    } else if (crit_nis || crit_inlier) {
      fault_code = "POSE_JUMP";
    } else if (inj_slip > 0.25) {
      fault_code = "WHEEL_SLIP";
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
      // Hysteresis hold before releasing MRM E-Stop
      if (q_bar_ >= recovery_threshold_ && inj_occ < 0.2 && !inj_jump) {
        if (!recovery_started_) {
          recovery_since_ = now_mono;
          recovery_started_ = true;
        }
        const double held = std::chrono::duration<double>(now_mono - recovery_since_).count();
        if (held >= recovery_hold_sec_) {
          next_state = amr_msgs::msg::SafetyState::NOMINAL;
          next_estop = false;
          recovery_started_ = false;
        }
      } else {
        recovery_started_ = false;
      }
    } else if (q_bar_ < nominal_threshold_ || health->is_degenerate || inj_slip > 0.25) {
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
        "MRM E-STOP asserted! fault=%s q_bar=%.3f occ=%.3f inlier=%.3f nis=%.2f",
        fault_code.c_str(), q_bar_, occ_ratio, inlier, nis);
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
  double occlusion_critical_ratio_{0.60};
  double nis_critical_threshold_{20.0};
  double sensor_timeout_sec_{2.0};
  double pre_trigger_sec_{20.0};
  double post_trigger_sec_{2.5};

  rclcpp::Publisher<amr_msgs::msg::SafetyState>::SharedPtr safety_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr estop_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr monitored_scan_pub_;

  rclcpp::Subscription<amr_msgs::msg::LocalizationHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr fault_sub_;
  rclcpp::Subscription<amr_msgs::msg::FleetDirective>::SharedPtr directive_sub_;
  rclcpp::Client<amr_msgs::srv::DumpBlackbox>::SharedPtr dump_cli_;
  rclcpp::TimerBase::SharedPtr eval_timer_;
  rclcpp::TimerBase::SharedPtr estop_timer_;

  std::mutex mutex_;
  amr_msgs::msg::LocalizationHealth::SharedPtr latest_health_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  bool has_scan_{false};
  std::chrono::steady_clock::time_point last_scan_mono_;
  std::chrono::steady_clock::time_point last_health_mono_;
  double measured_occ_ratio_{0.0};
  double inj_occ_{0.0};
  double inj_slip_{0.0};
  bool inj_jump_{false};
  bool fleet_hold_{false};

  double q_bar_{1.0};
  bool ema_initialized_{false};
  uint8_t state_{amr_msgs::msg::SafetyState::NOMINAL};
  bool estop_active_{false};
  bool recovery_started_{false};
  std::chrono::steady_clock::time_point recovery_since_;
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
