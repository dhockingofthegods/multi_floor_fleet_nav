#ifndef AMR_FMS_QT__ROS_BRIDGE_HPP_
#define AMR_FMS_QT__ROS_BRIDGE_HPP_

#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <QObject>
#include <QString>

#include "amr_fms_qt/fms_types.hpp"
#include "amr_msgs/msg/fleet_snapshot.hpp"
#include "amr_msgs/msg/vda_instant_action.hpp"
#include "amr_msgs/srv/cancel_order.hpp"
#include "amr_msgs/srv/inject_fault.hpp"
#include "amr_msgs/srv/submit_delivery_order.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace amr_fms_qt
{

class RosBridge : public QObject
{
  Q_OBJECT

public:
  explicit RosBridge(const std::vector<std::string> & robot_ids, QObject * parent = nullptr);
  ~RosBridge() override;

  void start();
  void stop();

public slots:
  void submitDeliveryOrder(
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
    const QString & preferred_robot_id);

  void cancelOrder(const QString & order_id, const QString & reason);
  void sendInstantAction(const QString & robot_id, const QString & action_type);
  void injectFault(
    const QString & robot_id,
    const QString & fault_type,
    float severity,
    float duration_sec);

signals:
  void snapshotUpdated(const amr_fms_qt::FleetViewSnapshot & snapshot);
  void eventLogged(const QString & line);
  void planUpdated(const QString & robot_id, const amr_fms_qt::PathPoints & points);
  void serviceReply(bool ok, const QString & message);

private:
  void onSnapshot(const amr_msgs::msg::FleetSnapshot::SharedPtr msg);
  void onEvent(const std_msgs::msg::String::SharedPtr msg);

  std::vector<std::string> robot_ids_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> action_seq_{1};

  rclcpp::Subscription<amr_msgs::msg::FleetSnapshot>::SharedPtr snapshot_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_sub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr> plan_subs_;
  rclcpp::Publisher<amr_msgs::msg::VdaInstantAction>::SharedPtr action_pub_;
  rclcpp::Client<amr_msgs::srv::SubmitDeliveryOrder>::SharedPtr submit_cli_;
  rclcpp::Client<amr_msgs::srv::CancelOrder>::SharedPtr cancel_cli_;
  std::map<std::string, rclcpp::Client<amr_msgs::srv::InjectFault>::SharedPtr> fault_clis_;
};

}  // namespace amr_fms_qt

#endif  // AMR_FMS_QT__ROS_BRIDGE_HPP_
