#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "amr_fleet_coordinator/fleet_transport.hpp"
#include "amr_msgs/msg/fleet_order_status.hpp"
#include "amr_msgs/msg/fleet_snapshot.hpp"
#include "amr_msgs/msg/vda_instant_action.hpp"
#include "amr_msgs/msg/vda_order.hpp"
#include "amr_msgs/msg/vda_robot_state.hpp"
#include "amr_msgs/srv/acquire_elevator.hpp"
#include "amr_msgs/srv/cancel_order.hpp"
#include "amr_msgs/srv/submit_delivery_order.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rmf_lift_msgs/msg/lift_request.hpp"
#include "rmf_lift_msgs/msg/lift_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace amr_fleet_coordinator
{

namespace
{

std::string jsonEscape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out.push_back(c); break;
    }
  }
  return out;
}

uint8_t parseFloorNumber(const std::string & s)
{
  if (s.size() >= 2 && (s[0] == 'L' || s[0] == 'l')) {
    try {
      return static_cast<uint8_t>(std::stoi(s.substr(1)));
    } catch (...) {
      return 1;
    }
  }
  try {
    return static_cast<uint8_t>(std::stoi(s));
  } catch (...) {
    return 1;
  }
}

std::string doorStateLabel(uint8_t state)
{
  switch (state) {
    case rmf_lift_msgs::msg::LiftState::DOOR_OPEN: return "OPEN";
    case rmf_lift_msgs::msg::LiftState::DOOR_CLOSED: return "CLOSED";
    case rmf_lift_msgs::msg::LiftState::DOOR_MOVING: return "MOVING";
    default: return "UNKNOWN";
  }
}

}  // namespace

struct StationDef
{
  std::string id;
  std::string label;
  uint8_t floor{1};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  std::string kind;
};

struct RobotEntry
{
  std::string id;
  std::string charger_station;
  bool seen{false};
  rclcpp::Time last_heartbeat{0, 0, RCL_ROS_TIME};
  amr_msgs::msg::VdaRobotState state;
};

struct OrderEntry
{
  amr_msgs::msg::FleetOrderStatus status;
  std::string preferred_robot_id;
  uint32_t update_id{1};
  uint32_t reassign_count{0};
};

enum class LiftSupervisorState
{
  IDLE,
  CALLING_PICKUP,
  BOARDING,
  RIDING_TO_DEST,
  ARRIVED_DEST,
  RELEASING
};

class FleetDispatcherNode : public rclcpp::Node
{
public:
  FleetDispatcherNode()
  : Node("fleet_dispatcher_node"),
    lift_holder_fault_since_(0, 0, this->get_clock()->get_clock_type()),
    lift_ready_since_(0, 0, this->get_clock()->get_clock_type()),
    last_bms_pub_time_(0, 0, this->get_clock()->get_clock_type()),
    lift_release_started_(0, 0, this->get_clock()->get_clock_type())
  {
    std::string default_yaml;
    try {
      default_yaml = ament_index_cpp::get_package_share_directory("amr_fleet_coordinator") +
        "/config/hospital_fms_stations.yaml";
    } catch (const std::exception &) {
      default_yaml = "";
    }
    config_yaml_ = this->declare_parameter<std::string>("config_yaml", default_yaml);
    heartbeat_timeout_sec_ = this->declare_parameter<double>("heartbeat_timeout_sec", 4.0);
    elevator_fault_release_sec_ = this->declare_parameter<double>("elevator_fault_release_sec", 10.0);
    floor_transfer_penalty_m_ = this->declare_parameter<double>("floor_transfer_penalty_m", 25.0);

    transport_ = std::make_unique<Ros2FleetTransport>(this);
    if (!loadTopology(config_yaml_)) {
      throw std::runtime_error("Failed to load FMS station YAML: " + config_yaml_);
    }

    snapshot_pub_ = this->create_publisher<amr_msgs::msg::FleetSnapshot>("/fleet/snapshot", 10);
    event_pub_ = this->create_publisher<std_msgs::msg::String>("/fleet/events", 20);
    lift_req_pub_ = this->create_publisher<rmf_lift_msgs::msg::LiftRequest>("/lift_requests", 10);

    lift_sub_ = this->create_subscription<rmf_lift_msgs::msg::LiftState>(
      "/lift_states", 10,
      [this](const rmf_lift_msgs::msg::LiftState::SharedPtr msg) {
        if (msg->lift_name != lift_name_) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        lift_state_seen_ = true;
        lift_current_floor_ = parseFloorNumber(msg->current_floor);
        lift_current_floor_name_ = msg->current_floor;
        lift_door_state_raw_ = msg->door_state;
        lift_door_state_ = doorStateLabel(msg->door_state);
        lift_motion_state_ = msg->motion_state;
        lift_bms_session_ = msg->session_id;
      });

    instant_action_sub_ = this->create_subscription<amr_msgs::msg::VdaInstantAction>(
      "/fleet/instant_actions", 10,
      std::bind(&FleetDispatcherNode::onGlobalInstantAction, this, std::placeholders::_1));

    submit_srv_ = this->create_service<amr_msgs::srv::SubmitDeliveryOrder>(
      "/fleet/submit_delivery_order",
      std::bind(
        &FleetDispatcherNode::onSubmitOrder, this,
        std::placeholders::_1, std::placeholders::_2));

    cancel_srv_ = this->create_service<amr_msgs::srv::CancelOrder>(
      "/fleet/cancel_order",
      std::bind(
        &FleetDispatcherNode::onCancelOrder, this,
        std::placeholders::_1, std::placeholders::_2));

    elev_srv_ = this->create_service<amr_msgs::srv::AcquireElevator>(
      "/fleet/acquire_elevator",
      std::bind(
        &FleetDispatcherNode::onAcquireElevator, this,
        std::placeholders::_1, std::placeholders::_2));

    tick_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(200),
      std::bind(&FleetDispatcherNode::onTick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "FleetDispatcherNode ready: %zu robots, %zu stations, lift='%s' (sim-clock, IFleetTransport=ROS2)",
      robots_.size(), stations_.size(), lift_name_.c_str());
    emitEvent("INFO", "SYSTEM", "FMS Dispatcher online with VDA 5050 ROS 2 transport");
  }

private:
  double simNowSec() const
  {
    return static_cast<double>(this->get_clock()->now().nanoseconds()) * 1e-9;
  }

  bool loadTopology(const std::string & path)
  {
    if (path.empty()) {
      return false;
    }
    YAML::Node root = YAML::LoadFile(path);
    if (root["lift"]) {
      lift_name_ = root["lift"]["name"] ? root["lift"]["name"].as<std::string>() : "Lift1";
      lift_wait_x_ = root["lift"]["wait_x"].as<double>();
      lift_wait_y_ = root["lift"]["wait_y"].as<double>();
    }
    if (root["stations"]) {
      for (const auto & sn : root["stations"]) {
        StationDef s;
        s.id = sn["id"].as<std::string>();
        s.label = sn["label"] ? sn["label"].as<std::string>() : s.id;
        s.floor = static_cast<uint8_t>(sn["floor"].as<int>());
        s.x = sn["x"].as<double>();
        s.y = sn["y"].as<double>();
        s.yaw = sn["yaw"] ? sn["yaw"].as<double>() : 0.0;
        s.kind = sn["kind"] ? sn["kind"].as<std::string>() : "station";
        stations_[s.id] = s;
      }
    }
    if (root["robots"]) {
      for (const auto & rn : root["robots"]) {
        const std::string rid = rn["id"].as<std::string>();
        RobotEntry entry;
        entry.id = rid;
        entry.charger_station = rn["charger_station"] ? rn["charger_station"].as<std::string>() : "";
        entry.state.robot_id = rid;
        entry.state.current_floor = static_cast<uint8_t>(rn["start_floor"] ? rn["start_floor"].as<int>() : 1);
        entry.state.pose.position.x = rn["x"] ? rn["x"].as<double>() : 0.0;
        entry.state.pose.position.y = rn["y"] ? rn["y"].as<double>() : 0.0;
        entry.state.pose.orientation.w = 1.0;
        entry.state.battery_pct = 100.0f;
        entry.state.connected = false;
        entry.state.operating_mode = amr_msgs::msg::VdaRobotState::MODE_OFFLINE;
        entry.state.status_text = "Waiting for heartbeat...";
        robots_[rid] = entry;

        transport_->registerRobot(
          rid,
          [this, rid](const amr_msgs::msg::VdaRobotState::SharedPtr & msg) {
            onRobotState(rid, msg);
          });
      }
    }
    return !robots_.empty();
  }

  void emitEvent(const std::string & level, const std::string & source, const std::string & msg)
  {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2)
       << "{\"t\":" << simNowSec()
       << ",\"level\":\"" << jsonEscape(level)
       << "\",\"source\":\"" << jsonEscape(source)
       << "\",\"msg\":\"" << jsonEscape(msg) << "\"}";
    std_msgs::msg::String out;
    out.data = ss.str();
    event_pub_->publish(out);
  }

  void onRobotState(const std::string & rid, const amr_msgs::msg::VdaRobotState::SharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & entry = robots_[rid];
    const bool was_offline = !entry.state.connected;
    entry.state = *msg;
    entry.state.robot_id = rid;
    entry.state.connected = true;
    entry.seen = true;
    entry.last_heartbeat = this->get_clock()->now();

    if (was_offline) {
      emitEvent("INFO", rid, "Connected on L" + std::to_string(msg->current_floor));
    }

    // Sync active order status from robot telemetry
    if (!msg->current_order_id.empty()) {
      auto oit = findOrderLocked(msg->current_order_id);
      if (oit != nullptr && oit->status.assigned_robot_id == rid) {
        using RS = amr_msgs::msg::VdaRobotState;
        using OS = amr_msgs::msg::FleetOrderStatus;
        if (oit->status.status != OS::STATUS_CANCELLED &&
          oit->status.status != OS::STATUS_COMPLETED &&
          oit->status.status != OS::STATUS_FAILED)
        {
          if (msg->operating_mode == RS::MODE_NAV_PICKUP) {
            oit->status.status = OS::STATUS_PICKING_UP;
            oit->status.progress_pct = 20.0f;
            oit->status.detail = msg->status_text;
          } else if (msg->operating_mode == RS::MODE_LOADING) {
            oit->status.status = OS::STATUS_PICKING_UP;
            oit->status.progress_pct = 45.0f;
            oit->status.detail = msg->status_text;
          } else if (msg->operating_mode == RS::MODE_NAV_DROPOFF) {
            oit->status.status = OS::STATUS_DELIVERING;
            oit->status.progress_pct = 70.0f;
            oit->status.detail = msg->status_text;
          } else if (msg->operating_mode == RS::MODE_UNLOADING) {
            oit->status.status = OS::STATUS_DELIVERING;
            oit->status.progress_pct = 90.0f;
            oit->status.detail = msg->status_text;
          } else if (msg->operating_mode == RS::MODE_ELEVATOR_WAIT ||
            msg->operating_mode == RS::MODE_ELEVATOR_RIDE)
          {
            oit->status.detail = msg->status_text;
            oit->status.progress_pct = std::max(oit->status.progress_pct, 55.0f);
          } else if (msg->operating_mode == RS::MODE_PAUSED) {
            oit->status.detail = "Paused by operator";
          }
          oit->status.updated_sec = simNowSec();
        }
      }
    } else {
      // Robot finished its order and returned to IDLE
      for (auto & ord : orders_) {
        using RS = amr_msgs::msg::VdaRobotState;
        using OS = amr_msgs::msg::FleetOrderStatus;
        if (ord.status.assigned_robot_id == rid &&
          (ord.status.status == OS::STATUS_ASSIGNED ||
          ord.status.status == OS::STATUS_PICKING_UP ||
          ord.status.status == OS::STATUS_DELIVERING) &&
          msg->operating_mode == RS::MODE_IDLE &&
          !msg->estop_active)
        {
          if (msg->status_text.rfind("DONE:", 0) == 0 &&
            msg->status_text.substr(5) == ord.status.order_id)
          {
            ord.status.status = OS::STATUS_COMPLETED;
            ord.status.progress_pct = 100.0f;
            ord.status.detail = "Delivered successfully";
            ord.status.updated_sec = simNowSec();
            ++completed_orders_;
            emitEvent("INFO", rid, "Completed " + ord.status.order_id + " (" + ord.status.item_name + ")");
          } else if (msg->status_text.rfind("FAILED:", 0) == 0 &&
            msg->status_text.substr(7) == ord.status.order_id)
          {
            ord.status.status = OS::STATUS_FAILED;
            ord.status.detail = "Robot reported execution failure";
            ord.status.updated_sec = simNowSec();
            emitEvent("ERROR", rid, "Failed " + ord.status.order_id);
          }
        }
      }
    }
  }

  OrderEntry * findOrderLocked(const std::string & order_id)
  {
    for (auto & o : orders_) {
      if (o.status.order_id == order_id) {
        return &o;
      }
    }
    return nullptr;
  }

  bool isRobotEligibleLocked(const RobotEntry & entry) const
  {
    using RS = amr_msgs::msg::VdaRobotState;
    if (!entry.state.connected || entry.state.estop_active) {
      return false;
    }
    if (!entry.state.current_order_id.empty()) {
      return false;
    }
    const bool idle_or_charge =
      (entry.state.operating_mode == RS::MODE_IDLE) ||
      (entry.state.operating_mode == RS::MODE_CHARGING && entry.state.battery_pct >= 20.0f);
    if (!idle_or_charge) {
      return false;
    }
    const auto & fc = entry.state.safety_fault_code;
    if (!fc.empty() && fc != "NONE" && fc != "DEGRADED_CONFIDENCE" && fc != "DEGENERATE") {
      return false;
    }
    return true;
  }

  double computeAllocationCost(const RobotEntry & entry, const OrderEntry & ord) const
  {
    const double rx = entry.state.pose.position.x;
    const double ry = entry.state.pose.position.y;
    const uint8_t rf = entry.state.current_floor;
    const double px = ord.status.pickup_pose.position.x;
    const double py = ord.status.pickup_pose.position.y;
    const uint8_t pf = ord.status.pickup_floor;

    double dist = 0.0;
    if (rf == pf) {
      dist = std::hypot(rx - px, ry - py);
    } else {
      dist = std::hypot(rx - lift_wait_x_, ry - lift_wait_y_) +
        floor_transfer_penalty_m_ * std::abs(static_cast<int>(rf) - static_cast<int>(pf)) +
        std::hypot(lift_wait_x_ - px, lift_wait_y_ - py);
    }
    return dist - 0.02 * static_cast<double>(entry.state.battery_pct);
  }

  std::string selectBestRobotLocked(const OrderEntry & ord) const
  {
    if (!ord.preferred_robot_id.empty()) {
      auto it = robots_.find(ord.preferred_robot_id);
      if (it != robots_.end() && isRobotEligibleLocked(it->second)) {
        return it->first;
      }
      // If explicitly preferred robot is busy or unhealthy, keep waiting if it exists and is healthy-but-busy
      if (it != robots_.end() && it->second.state.connected && !it->second.state.estop_active &&
        it->second.state.operating_mode != amr_msgs::msg::VdaRobotState::MODE_FAULT)
      {
        return "";
      }
    }

    std::string best_id;
    double best_cost = std::numeric_limits<double>::max();
    for (const auto & kv : robots_) {
      if (!isRobotEligibleLocked(kv.second)) {
        continue;
      }
      const double cost = computeAllocationCost(kv.second, ord);
      if (cost < best_cost) {
        best_cost = cost;
        best_id = kv.first;
      }
    }
    return best_id;
  }

  void dispatchOrderToRobotLocked(OrderEntry & ord, const std::string & rid)
  {
    ord.status.assigned_robot_id = rid;
    ord.status.status = amr_msgs::msg::FleetOrderStatus::STATUS_ASSIGNED;
    ord.status.progress_pct = 5.0f;
    ord.status.detail = "Dispatched to " + rid;
    ord.status.updated_sec = simNowSec();

    amr_msgs::msg::VdaOrder msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "map";
    msg.order_id = ord.status.order_id;
    msg.order_update_id = ord.update_id++;
    msg.robot_id = rid;
    msg.task_type = ord.status.task_type;
    msg.priority = ord.status.priority;
    msg.item_name = ord.status.item_name;
    msg.pickup_station = ord.status.pickup_station;
    msg.pickup_floor = ord.status.pickup_floor;
    msg.pickup_pose = ord.status.pickup_pose;
    msg.dropoff_station = ord.status.dropoff_station;
    msg.dropoff_floor = ord.status.dropoff_floor;
    msg.dropoff_pose = ord.status.dropoff_pose;

    msg.base_node_ids.push_back(ord.status.pickup_station);
    if (ord.status.pickup_floor != ord.status.dropoff_floor) {
      msg.horizon_node_ids.push_back(lift_name_);
    }
    msg.horizon_node_ids.push_back(ord.status.dropoff_station);

    // Reserve robot optimistically so two queued orders never double-assign on the same tick
    robots_[rid].state.current_order_id = ord.status.order_id;
    transport_->publishOrder(msg);

    emitEvent(
      "INFO", "DISPATCH",
      ord.status.order_id + " [" + ord.status.item_name + "] L" +
      std::to_string(ord.status.pickup_floor) + "->L" +
      std::to_string(ord.status.dropoff_floor) + " assigned to " + rid);
  }

  void tryDispatchQueuedLocked()
  {
    // Sort candidate indices by priority desc, then creation time asc
    std::vector<size_t> queued;
    for (size_t i = 0; i < orders_.size(); ++i) {
      const auto st = orders_[i].status.status;
      if (st == amr_msgs::msg::FleetOrderStatus::STATUS_QUEUED ||
        st == amr_msgs::msg::FleetOrderStatus::STATUS_REASSIGNED)
      {
        queued.push_back(i);
      }
    }
    std::sort(
      queued.begin(), queued.end(),
      [this](size_t a, size_t b) {
        if (orders_[a].status.priority != orders_[b].status.priority) {
          return orders_[a].status.priority > orders_[b].status.priority;
        }
        return orders_[a].status.created_sec < orders_[b].status.created_sec;
      });

    for (size_t idx : queued) {
      const std::string rid = selectBestRobotLocked(orders_[idx]);
      if (!rid.empty()) {
        dispatchOrderToRobotLocked(orders_[idx], rid);
      }
    }
  }

  void resolvePoseFromStation(
    const std::string & station_id, uint8_t & floor_io, geometry_msgs::msg::Pose & pose_io) const
  {
    if (station_id.empty() || station_id == "MAP_POINT") {
      if (pose_io.orientation.w == 0.0 && pose_io.orientation.z == 0.0) {
        pose_io.orientation.w = 1.0;
      }
      return;
    }
    auto it = stations_.find(station_id);
    if (it == stations_.end()) {
      return;
    }
    floor_io = it->second.floor;
    pose_io.position.x = it->second.x;
    pose_io.position.y = it->second.y;
    pose_io.position.z = 0.0;
    pose_io.orientation.x = 0.0;
    pose_io.orientation.y = 0.0;
    pose_io.orientation.z = std::sin(0.5 * it->second.yaw);
    pose_io.orientation.w = std::cos(0.5 * it->second.yaw);
  }

  void onSubmitOrder(
    const amr_msgs::srv::SubmitDeliveryOrder::Request::SharedPtr req,
    amr_msgs::srv::SubmitDeliveryOrder::Response::SharedPtr resp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (req->pickup_floor < 1 || req->pickup_floor > 3 ||
      req->dropoff_floor < 1 || req->dropoff_floor > 3)
    {
      resp->accepted = false;
      resp->message = "Invalid floor (must be 1..3)";
      return;
    }

    OrderEntry entry;
    std::ostringstream id_ss;
    id_ss << "ORD-" << std::setw(4) << std::setfill('0') << next_order_num_++;
    entry.status.order_id = id_ss.str();
    entry.status.item_name = req->item_name.empty() ? "Medical Supply" : req->item_name;
    entry.status.task_type = req->task_type;
    entry.status.priority = req->priority > 0 ? req->priority : amr_msgs::msg::VdaOrder::PRIORITY_NORMAL;
    entry.status.pickup_station = req->pickup_station.empty() ? "MAP_POINT" : req->pickup_station;
    entry.status.pickup_floor = req->pickup_floor;
    entry.status.pickup_pose = req->pickup_pose;
    entry.status.dropoff_station = req->dropoff_station.empty() ? "MAP_POINT" : req->dropoff_station;
    entry.status.dropoff_floor = req->dropoff_floor;
    entry.status.dropoff_pose = req->dropoff_pose;
    entry.status.status = amr_msgs::msg::FleetOrderStatus::STATUS_QUEUED;
    entry.status.progress_pct = 0.0f;
    entry.status.detail = "Queued for nearest healthy AMR";
    entry.status.created_sec = simNowSec();
    entry.status.updated_sec = entry.status.created_sec;
    entry.preferred_robot_id = req->preferred_robot_id;

    resolvePoseFromStation(
      entry.status.pickup_station, entry.status.pickup_floor, entry.status.pickup_pose);
    resolvePoseFromStation(
      entry.status.dropoff_station, entry.status.dropoff_floor, entry.status.dropoff_pose);

    orders_.push_back(entry);
    tryDispatchQueuedLocked();

    OrderEntry * stored = findOrderLocked(entry.status.order_id);
    resp->accepted = true;
    resp->order_id = entry.status.order_id;
    resp->assigned_robot_id = stored ? stored->status.assigned_robot_id : "";
    resp->message = resp->assigned_robot_id.empty() ?
      "Queued (no idle healthy AMR available yet)" :
      ("Assigned to nearest AMR: " + resp->assigned_robot_id);
  }

  void onCancelOrder(
    const amr_msgs::srv::CancelOrder::Request::SharedPtr req,
    amr_msgs::srv::CancelOrder::Response::SharedPtr resp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    OrderEntry * ord = findOrderLocked(req->order_id);
    if (!ord) {
      resp->cancelled = false;
      resp->message = "Order not found";
      return;
    }
    using OS = amr_msgs::msg::FleetOrderStatus;
    if (ord->status.status == OS::STATUS_COMPLETED || ord->status.status == OS::STATUS_CANCELLED) {
      resp->cancelled = false;
      resp->message = "Order already terminal";
      return;
    }
    const std::string rid = ord->status.assigned_robot_id;
    ord->status.status = OS::STATUS_CANCELLED;
    ord->status.detail = req->reason.empty() ? "Cancelled by operator" : req->reason;
    ord->status.updated_sec = simNowSec();

    if (!rid.empty()) {
      amr_msgs::msg::VdaInstantAction act;
      act.header.stamp = this->get_clock()->now();
      act.action_id = "cancel_" + ord->status.order_id;
      act.robot_id = rid;
      act.action_type = "CANCEL_ORDER";
      transport_->publishInstantAction(act);
    }
    emitEvent("WARN", "CANCEL", ord->status.order_id + " cancelled");
    resp->cancelled = true;
    resp->message = "Cancelled " + ord->status.order_id;
  }

  std::string liftPhaseStringLocked() const
  {
    switch (lift_sup_state_) {
      case LiftSupervisorState::IDLE:
        return "IDLE";
      case LiftSupervisorState::CALLING_PICKUP:
        return "CALLING_L" + std::to_string(lift_from_floor_);
      case LiftSupervisorState::BOARDING:
        return "BOARDING_L" + std::to_string(lift_from_floor_);
      case LiftSupervisorState::RIDING_TO_DEST:
        return "RIDING_L" + std::to_string(lift_from_floor_) +
               "->L" + std::to_string(lift_to_floor_);
      case LiftSupervisorState::ARRIVED_DEST:
        return "ARRIVED_L" + std::to_string(lift_to_floor_);
      case LiftSupervisorState::RELEASING:
        return "RELEASING";
    }
    return "IDLE";
  }

  std::string bmsStatusSummaryLocked() const
  {
    if (!lift_state_seen_) {
      return "BMS state unavailable";
    }
    std::ostringstream ss;
    ss << "floor=" << (lift_current_floor_name_.empty()
      ? ("L" + std::to_string(lift_current_floor_)) : lift_current_floor_name_)
       << ", door=" << lift_door_state_
       << ", motion=" << static_cast<int>(lift_motion_state_)
       << ", session='" << lift_bms_session_ << "'";
    return ss.str();
  }

  void publishLiftRequestLocked(
    uint8_t req_type,
    const std::string & session_id,
    uint8_t floor,
    uint8_t door_state,
    const rclcpp::Time & now_t)
  {
    rmf_lift_msgs::msg::LiftRequest req;
    req.lift_name = lift_name_;
    req.request_time = now_t;
    req.session_id = session_id;
    req.request_type = req_type;
    req.destination_floor = "L" + std::to_string(floor);
    req.door_state = door_state;
    lift_req_pub_->publish(req);
    last_bms_pub_time_ = now_t;
    lift_pub_started_ = true;
  }

  void beginLiftReleaseLocked(const std::string & reason, const rclcpp::Time & now_t)
  {
    lift_release_session_id_ = lift_bms_session_id_;
    lift_release_floor_ = lift_current_floor_;
    lift_release_pulses_ = 3;
    lift_release_started_ = now_t;

    lift_holder_.clear();
    lift_bms_session_id_.clear();
    lift_holder_fault_started_ = false;
    lift_ready_started_ = false;
    last_cleared_zombie_session_.clear();

    lift_sup_state_ = LiftSupervisorState::RELEASING;
    if (!lift_release_session_id_.empty()) {
      publishLiftRequestLocked(
        rmf_lift_msgs::msg::LiftRequest::REQUEST_END_SESSION,
        lift_release_session_id_,
        lift_release_floor_,
        rmf_lift_msgs::msg::LiftRequest::DOOR_CLOSED,
        now_t);
      --lift_release_pulses_;
    } else {
      lift_release_pulses_ = 0;
    }
    emitEvent("INFO", "LIFT_SUPERVISOR", reason);
  }

  void onAcquireElevator(
    const amr_msgs::srv::AcquireElevator::Request::SharedPtr req,
    amr_msgs::srv::AcquireElevator::Response::SharedPtr resp)
  {
    using Req = amr_msgs::srv::AcquireElevator::Request;
    using LiftReq = rmf_lift_msgs::msg::LiftRequest;
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time now_t = this->get_clock()->now();
    const uint8_t phase = req->release ? Req::PHASE_RELEASE : req->phase;

    if (phase == Req::PHASE_RELEASE) {
      if (lift_holder_ == req->robot_id) {
        beginLiftReleaseLocked("Released by " + req->robot_id, now_t);
      }
      resp->granted = true;
      resp->ready = true;
      resp->holder_robot_id = lift_holder_;
      resp->lift_phase = liftPhaseStringLocked();
      resp->message = "Released";
      return;
    }

    if (phase == Req::PHASE_RESERVE) {
      if (lift_sup_state_ == LiftSupervisorState::RELEASING) {
        resp->granted = false;
        resp->ready = false;
        resp->holder_robot_id = lift_holder_;
        resp->lift_phase = liftPhaseStringLocked();
        resp->message = "Lift releasing previous session";
        return;
      }
      if (lift_holder_.empty()) {
        lift_holder_ = req->robot_id;
        lift_from_floor_ = req->from_floor;
        lift_to_floor_ = req->to_floor;
        lift_bms_session_id_ = "fms_" + req->robot_id;
        lift_sup_state_ = LiftSupervisorState::CALLING_PICKUP;
        lift_holder_fault_started_ = false;
        lift_ready_started_ = false;
        last_cleared_zombie_session_.clear();

        publishLiftRequestLocked(
          LiftReq::REQUEST_AGV_MODE,
          lift_bms_session_id_,
          lift_from_floor_,
          LiftReq::DOOR_OPEN,
          now_t);
        emitEvent(
          "INFO", "LIFT_SUPERVISOR",
          "Reserved by " + req->robot_id + " -> calling L" +
          std::to_string(lift_from_floor_) + " (dest L" +
          std::to_string(lift_to_floor_) + ")");

        resp->granted = true;
        resp->ready = false;
        resp->holder_robot_id = lift_holder_;
        resp->lift_phase = liftPhaseStringLocked();
        resp->message = "Reserved; calling " + lift_name_ + " to L" +
          std::to_string(lift_from_floor_);
        return;
      }
      if (lift_holder_ == req->robot_id) {
        resp->granted = true;
        resp->ready = (lift_sup_state_ == LiftSupervisorState::BOARDING);
        resp->holder_robot_id = lift_holder_;
        resp->lift_phase = liftPhaseStringLocked();
        resp->message = bmsStatusSummaryLocked();
        return;
      }
      resp->granted = false;
      resp->ready = false;
      resp->holder_robot_id = lift_holder_;
      resp->lift_phase = liftPhaseStringLocked();
      resp->message = "Held by " + lift_holder_;
      return;
    }

    if (phase == Req::PHASE_WAIT_BOARDING) {
      if (lift_holder_ != req->robot_id) {
        resp->granted = false;
        resp->ready = false;
        resp->holder_robot_id = lift_holder_;
        resp->lift_phase = liftPhaseStringLocked();
        resp->message = lift_holder_.empty() ? "No active reservation" : ("Held by " + lift_holder_);
        return;
      }
      resp->granted = true;
      resp->ready = (lift_sup_state_ == LiftSupervisorState::BOARDING);
      resp->holder_robot_id = lift_holder_;
      resp->lift_phase = liftPhaseStringLocked();
      resp->message = resp->ready
        ? ("Ready for boarding at L" + std::to_string(lift_from_floor_))
        : bmsStatusSummaryLocked();
      return;
    }

    if (phase == Req::PHASE_BOARDED_RIDE) {
      if (lift_holder_ != req->robot_id) {
        resp->granted = false;
        resp->ready = false;
        resp->holder_robot_id = lift_holder_;
        resp->lift_phase = liftPhaseStringLocked();
        resp->message = lift_holder_.empty() ? "No active reservation" : ("Held by " + lift_holder_);
        return;
      }
      if (lift_sup_state_ == LiftSupervisorState::CALLING_PICKUP ||
        lift_sup_state_ == LiftSupervisorState::BOARDING)
      {
        lift_sup_state_ = LiftSupervisorState::RIDING_TO_DEST;
        lift_ready_started_ = false;
        publishLiftRequestLocked(
          LiftReq::REQUEST_AGV_MODE,
          lift_bms_session_id_,
          lift_to_floor_,
          LiftReq::DOOR_OPEN,
          now_t);
        emitEvent(
          "INFO", "LIFT_SUPERVISOR",
          req->robot_id + " boarded -> commanding " + lift_name_ + " L" +
          std::to_string(lift_from_floor_) + "->L" + std::to_string(lift_to_floor_));
      }
      resp->granted = true;
      resp->ready = (lift_sup_state_ == LiftSupervisorState::ARRIVED_DEST);
      resp->holder_robot_id = lift_holder_;
      resp->lift_phase = liftPhaseStringLocked();
      resp->message = resp->ready
        ? ("Arrived at L" + std::to_string(lift_to_floor_))
        : bmsStatusSummaryLocked();
      return;
    }

    resp->granted = false;
    resp->ready = false;
    resp->holder_robot_id = lift_holder_;
    resp->lift_phase = liftPhaseStringLocked();
    resp->message = "Unknown elevator phase";
  }

  void onGlobalInstantAction(const amr_msgs::msg::VdaInstantAction::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    transport_->publishInstantAction(*msg);
    emitEvent("WARN", msg->robot_id, "InstantAction: " + msg->action_type);
  }

  void onTick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time now_t = this->get_clock()->now();
    if (now_t.nanoseconds() == 0) {
      return;
    }

    uint32_t active_faults = 0;

    // 1. Heartbeat timeout detection (sim-clock aware)
    for (auto & kv : robots_) {
      auto & entry = kv.second;
      if (entry.seen) {
        const double age = (now_t - entry.last_heartbeat).seconds();
        if (age > heartbeat_timeout_sec_ && entry.state.connected) {
          entry.state.connected = false;
          entry.state.operating_mode = amr_msgs::msg::VdaRobotState::MODE_OFFLINE;
          entry.state.status_text = "Heartbeat timeout";
          emitEvent("ERROR", entry.id, "Robot OFFLINE (heartbeat timeout)");
        }
      }
      if (!entry.state.connected ||
        entry.state.estop_active ||
        entry.state.operating_mode == amr_msgs::msg::VdaRobotState::MODE_FAULT)
      {
        ++active_faults;
      }
    }

    // 2. Elevator deadlock protection: release if holder stays faulted/offline
    if (!lift_holder_.empty()) {
      auto hit = robots_.find(lift_holder_);
      const bool bad = (hit == robots_.end()) || !hit->second.state.connected ||
        hit->second.state.estop_active ||
        hit->second.state.operating_mode == amr_msgs::msg::VdaRobotState::MODE_FAULT;
      if (bad) {
        if (!lift_holder_fault_started_) {
          lift_holder_fault_since_ = now_t;
          lift_holder_fault_started_ = true;
        } else if ((now_t - lift_holder_fault_since_).seconds() >= elevator_fault_release_sec_) {
          beginLiftReleaseLocked("Auto-released from faulted holder " + lift_holder_, now_t);
        }
      } else {
        lift_holder_fault_started_ = false;
      }
    }

    // 2b. FMS Lift Supervisor BMS state machine (single authority for /lift_requests)
    {
      using LiftReq = rmf_lift_msgs::msg::LiftRequest;
      using LiftSt = rmf_lift_msgs::msg::LiftState;
      const double since_pub = lift_pub_started_ ? (now_t - last_bms_pub_time_).seconds() : 999.0;

      if (lift_sup_state_ == LiftSupervisorState::CALLING_PICKUP) {
        if (lift_state_seen_ &&
          !lift_bms_session_.empty() &&
          lift_bms_session_ != lift_bms_session_id_ &&
          lift_bms_session_ != last_cleared_zombie_session_)
        {
          const std::string zombie = lift_bms_session_;
          publishLiftRequestLocked(
            LiftReq::REQUEST_END_SESSION,
            zombie,
            lift_current_floor_,
            LiftReq::DOOR_CLOSED,
            now_t);
          last_cleared_zombie_session_ = zombie;
          emitEvent(
            "WARN", "LIFT_SUPERVISOR",
            "Clearing foreign BMS session '" + zombie + "' before claiming as '" +
            lift_bms_session_id_ + "'");
        } else {
          if (since_pub >= 0.5) {
            publishLiftRequestLocked(
              LiftReq::REQUEST_AGV_MODE,
              lift_bms_session_id_,
              lift_from_floor_,
              LiftReq::DOOR_OPEN,
              now_t);
          }
          const bool ready_now = lift_state_seen_ &&
            lift_current_floor_ == lift_from_floor_ &&
            lift_motion_state_ == LiftSt::MOTION_STOPPED &&
            lift_door_state_raw_ == LiftSt::DOOR_OPEN &&
            lift_bms_session_ == lift_bms_session_id_;
          if (ready_now) {
            if (!lift_ready_started_) {
              lift_ready_since_ = now_t;
              lift_ready_started_ = true;
            } else if ((now_t - lift_ready_since_).seconds() >= 1.5) {
              lift_sup_state_ = LiftSupervisorState::BOARDING;
              lift_ready_started_ = false;
              emitEvent(
                "INFO", "LIFT_SUPERVISOR",
                lift_name_ + " ready for boarding at L" + std::to_string(lift_from_floor_) +
                " (" + lift_holder_ + ")");
            }
          } else {
            lift_ready_started_ = false;
          }
        }
      } else if (lift_sup_state_ == LiftSupervisorState::BOARDING) {
        const bool hold_ok = lift_state_seen_ &&
          lift_current_floor_ == lift_from_floor_ &&
          lift_motion_state_ == LiftSt::MOTION_STOPPED &&
          lift_door_state_raw_ == LiftSt::DOOR_OPEN &&
          lift_bms_session_ == lift_bms_session_id_;
        if (!hold_ok && since_pub >= 0.5) {
          publishLiftRequestLocked(
            LiftReq::REQUEST_AGV_MODE,
            lift_bms_session_id_,
            lift_from_floor_,
            LiftReq::DOOR_OPEN,
            now_t);
        }
      } else if (lift_sup_state_ == LiftSupervisorState::RIDING_TO_DEST) {
        if (since_pub >= 0.5) {
          publishLiftRequestLocked(
            LiftReq::REQUEST_AGV_MODE,
            lift_bms_session_id_,
            lift_to_floor_,
            LiftReq::DOOR_OPEN,
            now_t);
        }
        const bool ready_now = lift_state_seen_ &&
          lift_current_floor_ == lift_to_floor_ &&
          lift_motion_state_ == LiftSt::MOTION_STOPPED &&
          lift_door_state_raw_ == LiftSt::DOOR_OPEN &&
          lift_bms_session_ == lift_bms_session_id_;
        if (ready_now) {
          if (!lift_ready_started_) {
            lift_ready_since_ = now_t;
            lift_ready_started_ = true;
          } else if ((now_t - lift_ready_since_).seconds() >= 1.5) {
            lift_sup_state_ = LiftSupervisorState::ARRIVED_DEST;
            lift_ready_started_ = false;
            emitEvent(
              "INFO", "LIFT_SUPERVISOR",
              lift_name_ + " arrived at L" + std::to_string(lift_to_floor_) +
              " (" + lift_holder_ + ")");
          }
        } else {
          lift_ready_started_ = false;
        }
      } else if (lift_sup_state_ == LiftSupervisorState::ARRIVED_DEST) {
        const bool hold_ok = lift_state_seen_ &&
          lift_current_floor_ == lift_to_floor_ &&
          lift_motion_state_ == LiftSt::MOTION_STOPPED &&
          lift_door_state_raw_ == LiftSt::DOOR_OPEN &&
          lift_bms_session_ == lift_bms_session_id_;
        if (!hold_ok && since_pub >= 0.5) {
          publishLiftRequestLocked(
            LiftReq::REQUEST_AGV_MODE,
            lift_bms_session_id_,
            lift_to_floor_,
            LiftReq::DOOR_OPEN,
            now_t);
        }
      } else if (lift_sup_state_ == LiftSupervisorState::RELEASING) {
        if (lift_release_pulses_ > 0 && since_pub >= 0.2) {
          publishLiftRequestLocked(
            LiftReq::REQUEST_END_SESSION,
            lift_release_session_id_,
            lift_release_floor_,
            LiftReq::DOOR_CLOSED,
            now_t);
          --lift_release_pulses_;
        }
        if (lift_release_pulses_ <= 0 &&
          (!lift_state_seen_ || lift_bms_session_.empty() ||
          (now_t - lift_release_started_).seconds() >= 2.0))
        {
          lift_sup_state_ = LiftSupervisorState::IDLE;
          lift_release_session_id_.clear();
          emitEvent("INFO", "LIFT_SUPERVISOR", lift_name_ + " IDLE (BMS session closed)");
        }
      }
    }

    // 3. Automatic order re-assignment on robot FAULT / E_STOP / OFFLINE
    for (auto & ord : orders_) {
      using OS = amr_msgs::msg::FleetOrderStatus;
      using RS = amr_msgs::msg::VdaRobotState;
      if (ord.status.assigned_robot_id.empty()) {
        continue;
      }
      if (ord.status.status != OS::STATUS_ASSIGNED &&
        ord.status.status != OS::STATUS_PICKING_UP &&
        ord.status.status != OS::STATUS_DELIVERING)
      {
        continue;
      }
      auto rit = robots_.find(ord.status.assigned_robot_id);
      if (rit == robots_.end()) {
        continue;
      }
      const auto & rs = rit->second.state;
      const bool faulted = !rs.connected || rs.estop_active || rs.operating_mode == RS::MODE_FAULT;
      if (!faulted) {
        continue;
      }

      if (ord.status.status == OS::STATUS_ASSIGNED || ord.status.status == OS::STATUS_PICKING_UP) {
        const std::string old_rid = ord.status.assigned_robot_id;
        // Cancel stale order on faulted robot so it won't double-execute after recovery
        amr_msgs::msg::VdaInstantAction cancel_act;
        cancel_act.header.stamp = now_t;
        cancel_act.action_id = "reassign_cancel_" + ord.status.order_id;
        cancel_act.robot_id = old_rid;
        cancel_act.action_type = "CANCEL_ORDER";
        transport_->publishInstantAction(cancel_act);

        ord.status.assigned_robot_id.clear();
        ord.status.status = OS::STATUS_REASSIGNED;
        ord.status.detail = "Re-assigning from faulted " + old_rid;
        ord.status.updated_sec = simNowSec();
        ord.preferred_robot_id.clear();
        ++ord.reassign_count;
        ++reassigned_orders_;
        emitEvent("WARN", "FAILOVER", ord.status.order_id + " detached from faulted " + old_rid + " for re-assignment");
      } else {
        ord.status.status = OS::STATUS_FAILED;
        ord.status.detail = "Robot faulted with cargo onboard; operator action required";
        ord.status.updated_sec = simNowSec();
        emitEvent("ERROR", "FAILOVER", ord.status.order_id + " cargo held on faulted " + ord.status.assigned_robot_id);
      }
    }

    // 4. Dispatch queued / re-assigned orders
    tryDispatchQueuedLocked();

    // 5. Publish FleetSnapshot
    amr_msgs::msg::FleetSnapshot snap;
    snap.header.stamp = now_t;
    snap.header.frame_id = "map";
    for (const auto & kv : robots_) {
      snap.robots.push_back(kv.second.state);
    }
    for (const auto & ord : orders_) {
      snap.orders.push_back(ord.status);
    }
    snap.lift_holder_robot_id = lift_holder_;
    snap.lift_current_floor = lift_current_floor_;
    snap.lift_door_state = lift_door_state_;
    snap.lift_phase = liftPhaseStringLocked();
    snap.lift_bms_session = lift_bms_session_;
    snap.completed_orders = completed_orders_;
    snap.reassigned_orders = reassigned_orders_;
    snap.active_faults = active_faults;
    snapshot_pub_->publish(snap);
  }

  std::string config_yaml_;
  std::string lift_name_{"Lift1"};
  double lift_wait_x_{19.77};
  double lift_wait_y_{-21.80};
  double heartbeat_timeout_sec_{4.0};
  double elevator_fault_release_sec_{10.0};
  double floor_transfer_penalty_m_{25.0};

  std::unique_ptr<IFleetTransport> transport_;
  rclcpp::Publisher<amr_msgs::msg::FleetSnapshot>::SharedPtr snapshot_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Publisher<rmf_lift_msgs::msg::LiftRequest>::SharedPtr lift_req_pub_;
  rclcpp::Subscription<rmf_lift_msgs::msg::LiftState>::SharedPtr lift_sub_;
  rclcpp::Subscription<amr_msgs::msg::VdaInstantAction>::SharedPtr instant_action_sub_;
  rclcpp::Service<amr_msgs::srv::SubmitDeliveryOrder>::SharedPtr submit_srv_;
  rclcpp::Service<amr_msgs::srv::CancelOrder>::SharedPtr cancel_srv_;
  rclcpp::Service<amr_msgs::srv::AcquireElevator>::SharedPtr elev_srv_;
  rclcpp::TimerBase::SharedPtr tick_timer_;

  std::mutex mutex_;
  std::map<std::string, StationDef> stations_;
  std::map<std::string, RobotEntry> robots_;
  std::vector<OrderEntry> orders_;
  uint32_t next_order_num_{1};
  uint32_t completed_orders_{0};
  uint32_t reassigned_orders_{0};
  std::string lift_holder_;
  bool lift_holder_fault_started_{false};
  rclcpp::Time lift_holder_fault_since_;
  bool lift_state_seen_{false};
  uint8_t lift_current_floor_{1};
  std::string lift_current_floor_name_;
  uint8_t lift_door_state_raw_{0};
  std::string lift_door_state_{"UNKNOWN"};
  uint8_t lift_motion_state_{0};
  std::string lift_bms_session_;

  LiftSupervisorState lift_sup_state_{LiftSupervisorState::IDLE};
  uint8_t lift_from_floor_{1};
  uint8_t lift_to_floor_{1};
  std::string lift_bms_session_id_;
  std::string lift_release_session_id_;
  uint8_t lift_release_floor_{1};
  int lift_release_pulses_{0};
  bool lift_ready_started_{false};
  rclcpp::Time lift_ready_since_;
  bool lift_pub_started_{false};
  rclcpp::Time last_bms_pub_time_;
  rclcpp::Time lift_release_started_;
  std::string last_cleared_zombie_session_;
};

}  // namespace amr_fleet_coordinator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_fleet_coordinator::FleetDispatcherNode>());
  rclcpp::shutdown();
  return 0;
}
