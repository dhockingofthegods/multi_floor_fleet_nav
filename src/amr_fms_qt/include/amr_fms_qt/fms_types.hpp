#ifndef AMR_FMS_QT__FMS_TYPES_HPP_
#define AMR_FMS_QT__FMS_TYPES_HPP_

#include <cstdint>
#include <vector>

#include <QMetaType>
#include <QPointF>
#include <QString>

namespace amr_fms_qt
{

struct StationInfo
{
  QString id;
  QString label;
  int floor{1};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  QString kind;
};

struct LiftInfo
{
  QString name{"Lift1"};
  double cabin_x{19.77};
  double cabin_y{-18.93};
  double wait_x{19.77};
  double wait_y{-21.80};
};

struct RobotInfo
{
  QString id;
  QString order_id;
  uint8_t mode{10};
  int floor{1};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double linear_vel{0.0};
  double battery_pct{0.0};
  bool driving{false};
  bool estop_active{false};
  bool connected{false};
  double confidence{0.0};
  QString fault_code;
  QString status_text;
};

struct OrderInfo
{
  QString order_id;
  QString item_name;
  uint8_t task_type{0};
  uint8_t priority{1};
  QString pickup_station;
  int pickup_floor{1};
  double pickup_x{0.0};
  double pickup_y{0.0};
  QString dropoff_station;
  int dropoff_floor{1};
  double dropoff_x{0.0};
  double dropoff_y{0.0};
  QString assigned_robot_id;
  uint8_t status{0};
  double progress_pct{0.0};
  QString detail;
};

struct FleetViewSnapshot
{
  double sim_time_sec{0.0};
  std::vector<RobotInfo> robots;
  std::vector<OrderInfo> orders;
  QString lift_holder;
  int lift_floor{1};
  QString lift_door{"UNKNOWN"};
  QString lift_phase{"IDLE"};
  QString lift_bms_session;
  uint32_t completed_orders{0};
  uint32_t reassigned_orders{0};
  uint32_t active_faults{0};
};

using PathPoints = std::vector<QPointF>;

inline QString robotModeLabel(uint8_t m)
{
  switch (m) {
    case 0: return "IDLE";
    case 1: return "TO_PICKUP";
    case 2: return "LOADING";
    case 3: return "DELIVERING";
    case 4: return "UNLOADING";
    case 5: return "LIFT_WAIT";
    case 6: return "LIFT_RIDE";
    case 7: return "CHARGING";
    case 8: return "PAUSED";
    case 9: return "FAULT";
    default: return "OFFLINE";
  }
}

inline QString orderStatusLabel(uint8_t s)
{
  switch (s) {
    case 0: return "QUEUED";
    case 1: return "ASSIGNED";
    case 2: return "PICKING_UP";
    case 3: return "DELIVERING";
    case 4: return "COMPLETED";
    case 5: return "CANCELLED";
    case 6: return "FAILED";
    case 7: return "REASSIGNED";
    default: return "UNKNOWN";
  }
}

}  // namespace amr_fms_qt

Q_DECLARE_METATYPE(amr_fms_qt::FleetViewSnapshot)
Q_DECLARE_METATYPE(amr_fms_qt::PathPoints)

#endif  // AMR_FMS_QT__FMS_TYPES_HPP_
