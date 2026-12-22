#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_msgs/msg/fleet_directive.hpp"
#include "amr_msgs/srv/request_passage.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_fleet_coordinator
{

struct MutexZone
{
  std::string id;
  double x_min{0.0};
  double x_max{0.0};
  std::string holder_id;
  uint8_t holder_priority{0};
};

struct PassingBay
{
  std::string id;
  double x{0.0};
  double y{0.0};
  std::string occupant_id;
};

struct RobotTrack
{
  std::string id;
  bool has_pose{false};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double prev_x{0.0};
  int travel_dir{0};  // +1 East, -1 West, 0 unknown
  uint8_t priority{1};
  std::vector<std::string> requested_horizon;
  bool yielding{false};
  std::string assigned_bay;
  std::string yielding_to;
  rclcpp::Time last_pose_time{0, 0, RCL_ROS_TIME};
};

/**
 * @brief VDA 5050 Base/Horizon Anti-Deadlock Fleet Coordinator.
 *        Arbitrates mutually exclusive narrow-corridor zones by priority, issues YIELD_TO_BAY
 *        directives to lower-priority/losing AMRs, and releases holds once conflict clears.
 */
class FleetCoordinatorNode : public rclcpp::Node
{
public:
  FleetCoordinatorNode()
  : Node("fleet_coordinator_node")
  {
    auto robot_ids = this->declare_parameter<std::vector<std::string>>(
      "robot_ids", {"amr_1", "amr_2"});
    bay_clear_y_threshold_ = this->declare_parameter<double>("bay_clear_y_threshold", 0.85);
    passing_clearance_m_ = this->declare_parameter<double>("passing_clearance_m", 2.00);

    auto zone_ids = this->declare_parameter<std::vector<std::string>>(
      "zone_ids", {"ZONE_WEST", "ZONE_MID", "ZONE_EAST"});
    auto zone_xmin = this->declare_parameter<std::vector<double>>(
      "zone_x_min", {-30.0, -22.5, -12.5});
    auto zone_xmax = this->declare_parameter<std::vector<double>>(
      "zone_x_max", {-25.5, -15.5, -6.0});

    const size_t nz = std::min({zone_ids.size(), zone_xmin.size(), zone_xmax.size()});
    for (size_t i = 0; i < nz; ++i) {
      zones_.push_back(MutexZone{zone_ids[i], zone_xmin[i], zone_xmax[i], "", 0});
    }

    auto bay_ids = this->declare_parameter<std::vector<std::string>>(
      "bay_ids", {"BAY_A", "BAY_B"});
    auto bay_xs = this->declare_parameter<std::vector<double>>("bay_x", {-14.0, -24.0});
    auto bay_ys = this->declare_parameter<std::vector<double>>("bay_y", {1.30, -1.30});
    const size_t nb = std::min({bay_ids.size(), bay_xs.size(), bay_ys.size()});
    for (size_t i = 0; i < nb; ++i) {
      bays_.push_back(PassingBay{bay_ids[i], bay_xs[i], bay_ys[i], ""});
    }

    for (const auto & rid : robot_ids) {
      robots_[rid].id = rid;
      directive_pubs_[rid] = this->create_publisher<amr_msgs::msg::FleetDirective>(
        "/" + rid + "/fleet_directive", 10);
      pose_subs_.push_back(
        this->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/" + rid + "/fleet_pose", 10,
          [this, rid](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            onRobotPose(rid, msg);
          }));
    }

    passage_srv_ = this->create_service<amr_msgs::srv::RequestPassage>(
      "/fleet/request_passage",
      std::bind(
        &FleetCoordinatorNode::onRequestPassage, this,
        std::placeholders::_1, std::placeholders::_2));

    watchdog_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(200),
      std::bind(&FleetCoordinatorNode::onWatchdog, this));

    RCLCPP_INFO(
      this->get_logger(),
      "FleetCoordinatorNode ready (%zu robots, %zu mutex zones, %zu passing bays)",
      robots_.size(), zones_.size(), bays_.size());
  }

private:
  static double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
  {
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
  }

  void onRobotPose(const std::string & rid, const geometry_msgs::msg::PoseStamped::SharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & rt = robots_[rid];
    if (rt.has_pose) {
      const double dx = msg->pose.position.x - rt.prev_x;
      if (std::abs(dx) > 0.02) {
        rt.travel_dir = (dx > 0.0) ? 1 : -1;
        rt.prev_x = msg->pose.position.x;
      }
    } else {
      rt.prev_x = msg->pose.position.x;
      const double yaw = yawFromQuat(msg->pose.orientation);
      rt.travel_dir = (std::cos(yaw) >= 0.0) ? 1 : -1;
    }
    rt.x = msg->pose.position.x;
    rt.y = msg->pose.position.y;
    rt.yaw = yawFromQuat(msg->pose.orientation);
    rt.has_pose = true;
    rt.last_pose_time = this->get_clock()->now();
  }

  MutexZone * findZone(const std::string & zid)
  {
    for (auto & z : zones_) {
      if (z.id == zid) {
        return &z;
      }
    }
    return nullptr;
  }

  const PassingBay * findBay(const std::string & bid) const
  {
    for (const auto & b : bays_) {
      if (b.id == bid) {
        return &b;
      }
    }
    return nullptr;
  }

  bool isInsideBay(const RobotTrack & rt) const
  {
    return rt.has_pose && std::abs(rt.y) >= bay_clear_y_threshold_;
  }

  bool isRobotPhysicallyInZone(const RobotTrack & rt, const MutexZone & z) const
  {
    if (!rt.has_pose || isInsideBay(rt)) {
      return false;
    }
    return (rt.x >= z.x_min - 0.50) && (rt.x <= z.x_max + 0.50);
  }

  std::string selectBestYieldBay(const std::string & loser_id)
  {
    const auto & loser = robots_[loser_id];
    double best_score = std::numeric_limits<double>::max();
    std::string best_bay = bays_.empty() ? "" : bays_.front().id;

    for (const auto & bay : bays_) {
      if (!bay.occupant_id.empty() && bay.occupant_id != loser_id) {
        continue;
      }
      const double dist = loser.has_pose ? std::abs(loser.x - bay.x) : 0.0;
      if (dist < best_score) {
        best_score = dist;
        best_bay = bay.id;
      }
    }

    for (auto & bay : bays_) {
      if (bay.id == best_bay) {
        bay.occupant_id = loser_id;
      }
    }
    return best_bay;
  }

  void publishDirective(
    const std::string & robot_id,
    const std::string & directive,
    const std::string & target_node,
    const std::string & reason)
  {
    auto it = directive_pubs_.find(robot_id);
    if (it == directive_pubs_.end()) {
      return;
    }
    amr_msgs::msg::FleetDirective msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";
    msg.robot_id = robot_id;
    msg.directive = directive;
    msg.target_node_id = target_node;
    msg.reason = reason;
    it->second->publish(msg);
  }

  void releaseClearedZonesLocked()
  {
    for (auto & kv : robots_) {
      auto & rt = kv.second;
      if (!rt.has_pose || rt.requested_horizon.empty()) {
        continue;
      }
      rt.requested_horizon.erase(
        std::remove_if(
          rt.requested_horizon.begin(), rt.requested_horizon.end(),
          [this, &rt](const std::string & zid) {
            MutexZone * z = findZone(zid);
            if (!z) {
              return false;
            }
            if (rt.travel_dir > 0 && rt.x > z->x_max + 0.65) {
              return true;
            }
            if (rt.travel_dir < 0 && rt.x < z->x_min - 0.65) {
              return true;
            }
            return false;
          }),
        rt.requested_horizon.end());
    }

    for (auto & z : zones_) {
      if (z.holder_id.empty()) {
        continue;
      }
      auto it = robots_.find(z.holder_id);
      if (it == robots_.end() || !it->second.has_pose) {
        continue;
      }
      const auto & rt = it->second;
      if (isInsideBay(rt)) {
        RCLCPP_INFO(
          this->get_logger(),
          "Auto-released %s from %s (parked inside passing bay y=%.2f)",
          z.id.c_str(), z.holder_id.c_str(), rt.y);
        z.holder_id.clear();
        z.holder_priority = 0;
        continue;
      }
      if (rt.travel_dir > 0 && rt.x > z.x_max + 0.65) {
        RCLCPP_INFO(
          this->get_logger(),
          "Released %s from %s (cleared East x=%.2f > %.2f)",
          z.id.c_str(), z.holder_id.c_str(), rt.x, z.x_max);
        z.holder_id.clear();
        z.holder_priority = 0;
      } else if (rt.travel_dir < 0 && rt.x < z.x_min - 0.65) {
        RCLCPP_INFO(
          this->get_logger(),
          "Released %s from %s (cleared West x=%.2f < %.2f)",
          z.id.c_str(), z.holder_id.c_str(), rt.x, z.x_min);
        z.holder_id.clear();
        z.holder_priority = 0;
      }
    }
  }

  static bool winsArbitration(
    uint8_t p_a, const std::string & id_a,
    uint8_t p_b, const std::string & id_b)
  {
    if (p_a != p_b) {
      return p_a > p_b;
    }
    return id_a < id_b;
  }

  bool isOppositeApproaching(const RobotTrack & req_rt, const RobotTrack & other) const
  {
    if (req_rt.travel_dir == 0 || other.travel_dir == 0 || req_rt.travel_dir == other.travel_dir) {
      return false;
    }
    if (!req_rt.has_pose || !other.has_pose) {
      return true;
    }
    // Opposing robots only conflict if approaching along X (not already past each other and diverging)
    return static_cast<double>(req_rt.travel_dir) * (other.x - req_rt.x) > -0.8;
  }

  void onRequestPassage(
    const amr_msgs::srv::RequestPassage::Request::SharedPtr req,
    amr_msgs::srv::RequestPassage::Response::SharedPtr resp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    releaseClearedZonesLocked();

    auto & requester = robots_[req->robot_id];
    requester.id = req->robot_id;
    requester.priority = req->priority;
    requester.requested_horizon = req->mutex_zone_ids;

    // If already instructed to yield, keep YIELD_TO_BAY until watchdog releases hold
    if (requester.yielding) {
      resp->granted = false;
      resp->directive = "YIELD_TO_BAY";
      resp->assigned_bay_node_id = requester.assigned_bay;
      resp->blocking_robot_id = requester.yielding_to;
      return;
    }

    // Check head-on or active occupancy conflicts across requested Base/Horizon zones
    std::string conflict_id;
    bool requester_wins = true;

    for (const auto & zid : req->mutex_zone_ids) {
      MutexZone * z = findZone(zid);
      if (!z) {
        continue;
      }
      // Check current zone holder
      if (!z->holder_id.empty() && z->holder_id != req->robot_id) {
        const auto & other = robots_[z->holder_id];
        if (!isInsideBay(other)) {
          conflict_id = z->holder_id;
          requester_wins = winsArbitration(
            req->priority, req->robot_id, other.priority, other.id);
          break;
        }
      }
      // Check other robots' Horizon reservations or physical presence for head-on avoidance
      for (const auto & kv : robots_) {
        if (kv.first == req->robot_id) {
          continue;
        }
        const auto & other = kv.second;
        if (isInsideBay(other)) {
          continue;
        }
        const bool other_requests_zone =
          std::find(other.requested_horizon.begin(), other.requested_horizon.end(), zid) !=
          other.requested_horizon.end();
        const bool other_inside_zone = isRobotPhysicallyInZone(other, *z);
        if ((other_requests_zone && isOppositeApproaching(requester, other)) || other_inside_zone) {
          conflict_id = kv.first;
          requester_wins = winsArbitration(
            req->priority, req->robot_id, other.priority, other.id);
          break;
        }
      }
      if (!conflict_id.empty()) {
        break;
      }
    }

    if (!conflict_id.empty() && !requester_wins) {
      // Requester lost arbitration -> preempt to passing bay
      const std::string bay = requester.assigned_bay.empty() ?
        selectBestYieldBay(req->robot_id) : requester.assigned_bay;
      requester.yielding = true;
      requester.assigned_bay = bay;
      requester.yielding_to = conflict_id;
      for (auto & z : zones_) {
        if (z.holder_id == req->robot_id) {
          z.holder_id.clear();
          z.holder_priority = 0;
        }
      }
      publishDirective(req->robot_id, "YIELD_TO_BAY", bay, "YIELD_TO_" + conflict_id);

      resp->granted = false;
      resp->directive = "YIELD_TO_BAY";
      resp->assigned_bay_node_id = bay;
      resp->blocking_robot_id = conflict_id;

      RCLCPP_WARN(
        this->get_logger(),
        "VDA5050 Yield: '%s' (prio=%u) -> %s yielding to '%s'",
        req->robot_id.c_str(), req->priority, bay.c_str(), conflict_id.c_str());
      return;
    }

    if (!conflict_id.empty() && requester_wins) {
      // Requester won arbitration -> preempt loser to passing bay if not already yielding
      auto & loser = robots_[conflict_id];
      if (!loser.yielding) {
        const std::string bay = selectBestYieldBay(conflict_id);
        loser.yielding = true;
        loser.assigned_bay = bay;
        loser.yielding_to = req->robot_id;
        for (auto & z : zones_) {
          if (z.holder_id == conflict_id) {
            z.holder_id.clear();
            z.holder_priority = 0;
          }
        }
        publishDirective(conflict_id, "YIELD_TO_BAY", bay, "PREEMPTED_BY_" + req->robot_id);
        RCLCPP_WARN(
          this->get_logger(),
          "VDA5050 Preempt: '%s' (prio=%u) forces '%s' (prio=%u) -> %s",
          req->robot_id.c_str(), req->priority, conflict_id.c_str(), loser.priority, bay.c_str());
      }

      // If loser is physically inside any requested zone ahead of winner, briefly HOLD winner
      for (const auto & zid : req->mutex_zone_ids) {
        MutexZone * z = findZone(zid);
        if (z && isRobotPhysicallyInZone(loser, *z)) {
          resp->granted = false;
          resp->directive = "HOLD";
          resp->assigned_bay_node_id = "";
          resp->blocking_robot_id = conflict_id;
          return;
        }
      }
    }

    // Grant requested Base zones to requester
    for (const auto & zid : req->mutex_zone_ids) {
      MutexZone * z = findZone(zid);
      if (z && (z->holder_id.empty() || z->holder_id == req->robot_id)) {
        z->holder_id = req->robot_id;
        z->holder_priority = req->priority;
      }
    }

    resp->granted = true;
    resp->directive = "PROCEED";
    resp->assigned_bay_node_id = "";
    resp->blocking_robot_id = "";
  }

  void onWatchdog()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    releaseClearedZonesLocked();

    for (auto & kv : robots_) {
      auto & rt = kv.second;
      if (!rt.yielding || rt.yielding_to.empty()) {
        continue;
      }
      auto blocker_it = robots_.find(rt.yielding_to);
      const PassingBay * bay = findBay(rt.assigned_bay);
      if (blocker_it == robots_.end() || !blocker_it->second.has_pose || !bay) {
        continue;
      }
      const auto & blk = blocker_it->second;

      // Blocker has safely passed the bay in its travel direction (or exited corridor)
      bool cleared_past_bay = false;
      if (blk.travel_dir > 0) {
        cleared_past_bay = (blk.x >= bay->x + passing_clearance_m_);
      } else if (blk.travel_dir < 0) {
        cleared_past_bay = (blk.x <= bay->x - passing_clearance_m_);
      }

      if (cleared_past_bay && isInsideBay(rt)) {
        RCLCPP_INFO(
          this->get_logger(),
          "VDA5050 Release: '%s' cleared %s (x=%.2f), releasing '%s' from %s",
          blk.id.c_str(), bay->id.c_str(), blk.x, rt.id.c_str(), rt.assigned_bay.c_str());
        for (auto & b : bays_) {
          if (b.occupant_id == rt.id) {
            b.occupant_id.clear();
          }
        }
        publishDirective(rt.id, "RELEASE_HOLD", "", "CORRIDOR_CLEAR");
        rt.yielding = false;
        rt.assigned_bay.clear();
        rt.yielding_to.clear();
      }
    }
  }

  double bay_clear_y_threshold_{0.85};
  double passing_clearance_m_{2.00};
  std::vector<MutexZone> zones_;
  std::vector<PassingBay> bays_;

  std::mutex mutex_;
  std::map<std::string, RobotTrack> robots_;
  std::map<std::string, rclcpp::Publisher<amr_msgs::msg::FleetDirective>::SharedPtr> directive_pubs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_subs_;
  rclcpp::Service<amr_msgs::srv::RequestPassage>::SharedPtr passage_srv_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace amr_fleet_coordinator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_fleet_coordinator::FleetCoordinatorNode>());
  rclcpp::shutdown();
  return 0;
}
