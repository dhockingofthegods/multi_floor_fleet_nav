#include "amr_fms_qt/ros_bridge.hpp"

#include <cmath>

#include <QJsonDocument>
#include <QJsonObject>

namespace amr_fms_qt
{

namespace
{

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}

}  // namespace

RosBridge::RosBridge(const std::vector<std::string> & robot_ids, QObject * parent)
: QObject(parent), robot_ids_(robot_ids)
{
  qRegisterMetaType<FleetViewSnapshot>("amr_fms_qt::FleetViewSnapshot");
  qRegisterMetaType<PathPoints>("amr_fms_qt::PathPoints");

  node_ = std::make_shared<rclcpp::Node>("amr_fms_qt_node");
  action_pub_ = node_->create_publisher<amr_msgs::msg::VdaInstantAction>(
    "/fleet/instant_actions", 10);
  submit_cli_ = node_->create_client<amr_msgs::srv::SubmitDeliveryOrder>(
    "/fleet/submit_delivery_order");
  cancel_cli_ = node_->create_client<amr_msgs::srv::CancelOrder>("/fleet/cancel_order");

  snapshot_sub_ = node_->create_subscription<amr_msgs::msg::FleetSnapshot>(
    "/fleet/snapshot", 10,
    std::bind(&RosBridge::onSnapshot, this, std::placeholders::_1));
  event_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/fleet/events", 20,
    std::bind(&RosBridge::onEvent, this, std::placeholders::_1));

  for (const auto & rid : robot_ids_) {
    fault_clis_[rid] = node_->create_client<amr_msgs::srv::InjectFault>(
      "/" + rid + "/inject_fault");
    plan_subs_.push_back(
      node_->create_subscription<nav_msgs::msg::Path>(
        "/" + rid + "/plan", 5,
        [this, rid](const nav_msgs::msg::Path::SharedPtr msg) {
          PathPoints pts;
          pts.reserve(msg->poses.size());
          for (const auto & ps : msg->poses) {
            pts.emplace_back(ps.pose.position.x, ps.pose.position.y);
          }
          emit planUpdated(QString::fromStdString(rid), pts);
        }));
  }
}

RosBridge::~RosBridge()
{
  stop();
}

void RosBridge::start()
{
  if (running_.exchange(true)) {
    return;
  }
  executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
    rclcpp::ExecutorOptions(), 2);
  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {
      executor_->spin();
    });
}

void RosBridge::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  executor_.reset();
}

void RosBridge::onSnapshot(const amr_msgs::msg::FleetSnapshot::SharedPtr msg)
{
  FleetViewSnapshot snap;
  snap.sim_time_sec = static_cast<double>(msg->header.stamp.sec) +
    static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
  snap.lift_holder = QString::fromStdString(msg->lift_holder_robot_id);
  snap.lift_floor = static_cast<int>(msg->lift_current_floor);
  snap.lift_door = QString::fromStdString(msg->lift_door_state);
  snap.lift_phase = QString::fromStdString(msg->lift_phase);
  snap.lift_bms_session = QString::fromStdString(msg->lift_bms_session);
  snap.completed_orders = msg->completed_orders;
  snap.reassigned_orders = msg->reassigned_orders;
  snap.active_faults = msg->active_faults;

  snap.robots.reserve(msg->robots.size());
  for (const auto & r : msg->robots) {
    RobotInfo ri;
    ri.id = QString::fromStdString(r.robot_id);
    ri.order_id = QString::fromStdString(r.current_order_id);
    ri.mode = r.operating_mode;
    ri.floor = static_cast<int>(r.current_floor);
    ri.x = r.pose.position.x;
    ri.y = r.pose.position.y;
    ri.yaw = yawFromQuat(r.pose.orientation);
    ri.linear_vel = r.linear_vel;
    ri.battery_pct = r.battery_pct;
    ri.driving = r.driving;
    ri.estop_active = r.estop_active;
    ri.connected = r.connected;
    ri.confidence = r.localization_confidence;
    ri.fault_code = QString::fromStdString(r.safety_fault_code);
    ri.status_text = QString::fromStdString(r.status_text);
    snap.robots.push_back(ri);
  }

  snap.orders.reserve(msg->orders.size());
  for (const auto & o : msg->orders) {
    OrderInfo oi;
    oi.order_id = QString::fromStdString(o.order_id);
    oi.item_name = QString::fromStdString(o.item_name);
    oi.task_type = o.task_type;
    oi.priority = o.priority;
    oi.pickup_station = QString::fromStdString(o.pickup_station);
    oi.pickup_floor = static_cast<int>(o.pickup_floor);
    oi.pickup_x = o.pickup_pose.position.x;
    oi.pickup_y = o.pickup_pose.position.y;
    oi.dropoff_station = QString::fromStdString(o.dropoff_station);
    oi.dropoff_floor = static_cast<int>(o.dropoff_floor);
    oi.dropoff_x = o.dropoff_pose.position.x;
    oi.dropoff_y = o.dropoff_pose.position.y;
    oi.assigned_robot_id = QString::fromStdString(o.assigned_robot_id);
    oi.status = o.status;
    oi.progress_pct = o.progress_pct;
    oi.detail = QString::fromStdString(o.detail);
    snap.orders.push_back(oi);
  }

  emit snapshotUpdated(snap);
}

void RosBridge::onEvent(const std_msgs::msg::String::SharedPtr msg)
{
  const QByteArray raw = QByteArray::fromStdString(msg->data);
  const QJsonDocument doc = QJsonDocument::fromJson(raw);
  if (doc.isObject()) {
    const QJsonObject obj = doc.object();
    const QString line = QString("[%1s] [%2] [%3] %4")
      .arg(obj.value("t").toDouble(), 0, 'f', 1)
      .arg(obj.value("level").toString("INFO"))
      .arg(obj.value("source").toString("SYS"))
      .arg(obj.value("msg").toString());
    emit eventLogged(line);
  } else {
    emit eventLogged(QString::fromStdString(msg->data));
  }
}

void RosBridge::submitDeliveryOrder(
  const QString & item_name,
  int priority,
  const QString & pickup_station,
  int pickup_floor,
  double pickup_x,
  double pickup_y,
  const QString & dropoff_station,
  int dropoff_floor,
  double dropoff_x,
  double dropoff_y,
  const QString & preferred_robot_id)
{
  if (!submit_cli_->service_is_ready()) {
    emit serviceReply(false, "Dispatcher service /fleet/submit_delivery_order not ready");
    return;
  }
  auto req = std::make_shared<amr_msgs::srv::SubmitDeliveryOrder::Request>();
  req->item_name = item_name.toStdString();
  req->task_type = 0;  // TASK_DELIVERY
  req->priority = static_cast<uint8_t>(priority);
  req->pickup_station = pickup_station.toStdString();
  req->pickup_floor = static_cast<uint8_t>(pickup_floor);
  req->pickup_pose.position.x = pickup_x;
  req->pickup_pose.position.y = pickup_y;
  req->pickup_pose.orientation.w = 1.0;
  req->dropoff_station = dropoff_station.toStdString();
  req->dropoff_floor = static_cast<uint8_t>(dropoff_floor);
  req->dropoff_pose.position.x = dropoff_x;
  req->dropoff_pose.position.y = dropoff_y;
  req->dropoff_pose.orientation.w = 1.0;
  req->preferred_robot_id = preferred_robot_id.toStdString();

  submit_cli_->async_send_request(
    req,
    [this](rclcpp::Client<amr_msgs::srv::SubmitDeliveryOrder>::SharedFuture fut) {
      try {
        auto r = fut.get();
        emit serviceReply(
          r->accepted,
          QString("%1 -> %2 (%3)")
          .arg(QString::fromStdString(r->order_id))
          .arg(r->assigned_robot_id.empty() ? "QUEUED" : QString::fromStdString(r->assigned_robot_id))
          .arg(QString::fromStdString(r->message)));
      } catch (const std::exception & e) {
        emit serviceReply(false, QString("Submit failed: %1").arg(e.what()));
      }
    });
}

void RosBridge::cancelOrder(const QString & order_id, const QString & reason)
{
  if (!cancel_cli_->service_is_ready()) {
    emit serviceReply(false, "Cancel service not ready");
    return;
  }
  auto req = std::make_shared<amr_msgs::srv::CancelOrder::Request>();
  req->order_id = order_id.toStdString();
  req->reason = reason.toStdString();
  cancel_cli_->async_send_request(
    req,
    [this](rclcpp::Client<amr_msgs::srv::CancelOrder>::SharedFuture fut) {
      try {
        auto r = fut.get();
        emit serviceReply(r->cancelled, QString::fromStdString(r->message));
      } catch (const std::exception & e) {
        emit serviceReply(false, QString("Cancel failed: %1").arg(e.what()));
      }
    });
}

void RosBridge::sendInstantAction(const QString & robot_id, const QString & action_type)
{
  amr_msgs::msg::VdaInstantAction msg;
  msg.header.stamp = node_->get_clock()->now();
  msg.action_id = "qt_" + std::to_string(action_seq_.fetch_add(1));
  msg.robot_id = robot_id.toStdString();
  msg.action_type = action_type.toStdString();
  action_pub_->publish(msg);
  emit eventLogged(QString("[QT] Sent InstantAction %1 -> %2").arg(action_type, robot_id));
}

void RosBridge::injectFault(
  const QString & robot_id,
  const QString & fault_type,
  float severity,
  float duration_sec)
{
  auto it = fault_clis_.find(robot_id.toStdString());
  if (it == fault_clis_.end() || !it->second->service_is_ready()) {
    emit serviceReply(false, QString("Fault service not ready for %1").arg(robot_id));
    return;
  }
  auto req = std::make_shared<amr_msgs::srv::InjectFault::Request>();
  req->robot_id = robot_id.toStdString();
  req->fault_type = fault_type.toStdString();
  req->severity = severity;
  req->duration_sec = duration_sec;
  it->second->async_send_request(
    req,
    [this, robot_id, fault_type](rclcpp::Client<amr_msgs::srv::InjectFault>::SharedFuture fut) {
      try {
        auto r = fut.get();
        emit serviceReply(
          r->applied,
          QString("InjectFault %1 on %2 -> %3").arg(fault_type, robot_id, r->applied ? "APPLIED" : "REJECTED"));
      } catch (const std::exception & e) {
        emit serviceReply(false, QString("InjectFault failed: %1").arg(e.what()));
      }
    });
}

}  // namespace amr_fms_qt
