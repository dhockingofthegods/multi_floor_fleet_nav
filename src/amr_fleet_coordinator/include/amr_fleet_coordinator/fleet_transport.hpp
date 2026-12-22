#ifndef AMR_FLEET_COORDINATOR__FLEET_TRANSPORT_HPP_
#define AMR_FLEET_COORDINATOR__FLEET_TRANSPORT_HPP_

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "amr_msgs/msg/vda_instant_action.hpp"
#include "amr_msgs/msg/vda_order.hpp"
#include "amr_msgs/msg/vda_robot_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_fleet_coordinator
{

/**
 * @brief Transport abstraction decoupling VDA 5050 FleetDispatcherNode business logic
 *        from the wire layer. Currently backed by Ros2FleetTransport; can be swapped
 *        with an MQTT/WebSocket JSON VDA 5050 adapter for real Wi-Fi/5G hospital fleets.
 */
class IFleetTransport
{
public:
  using StateCallback = std::function<void(const amr_msgs::msg::VdaRobotState::SharedPtr &)>;

  virtual ~IFleetTransport() = default;
  virtual void registerRobot(const std::string & robot_id, StateCallback cb) = 0;
  virtual void publishOrder(const amr_msgs::msg::VdaOrder & order) = 0;
  virtual void publishInstantAction(const amr_msgs::msg::VdaInstantAction & action) = 0;
};

class Ros2FleetTransport final : public IFleetTransport
{
public:
  explicit Ros2FleetTransport(rclcpp::Node * node)
  : node_(node)
  {
  }

  void registerRobot(const std::string & robot_id, StateCallback cb) override
  {
    const std::string prefix = "/fleet/vda/" + robot_id;
    order_pubs_[robot_id] = node_->create_publisher<amr_msgs::msg::VdaOrder>(
      prefix + "/order", 10);
    action_pubs_[robot_id] = node_->create_publisher<amr_msgs::msg::VdaInstantAction>(
      prefix + "/instant_actions", 10);
    state_subs_.push_back(
      node_->create_subscription<amr_msgs::msg::VdaRobotState>(
        prefix + "/state", 10,
        [cb](const amr_msgs::msg::VdaRobotState::SharedPtr msg) {
          cb(msg);
        }));
  }

  void publishOrder(const amr_msgs::msg::VdaOrder & order) override
  {
    auto it = order_pubs_.find(order.robot_id);
    if (it != order_pubs_.end()) {
      it->second->publish(order);
    }
  }

  void publishInstantAction(const amr_msgs::msg::VdaInstantAction & action) override
  {
    if (action.robot_id == "ALL") {
      for (auto & kv : action_pubs_) {
        amr_msgs::msg::VdaInstantAction copy = action;
        copy.robot_id = kv.first;
        kv.second->publish(copy);
      }
      return;
    }
    auto it = action_pubs_.find(action.robot_id);
    if (it != action_pubs_.end()) {
      it->second->publish(action);
    }
  }

private:
  rclcpp::Node * node_;
  std::map<std::string, rclcpp::Publisher<amr_msgs::msg::VdaOrder>::SharedPtr> order_pubs_;
  std::map<std::string, rclcpp::Publisher<amr_msgs::msg::VdaInstantAction>::SharedPtr> action_pubs_;
  std::vector<rclcpp::Subscription<amr_msgs::msg::VdaRobotState>::SharedPtr> state_subs_;
};

}  // namespace amr_fleet_coordinator

#endif  // AMR_FLEET_COORDINATOR__FLEET_TRANSPORT_HPP_
