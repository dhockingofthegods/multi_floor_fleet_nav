#ifndef AMR_FMS_QT__MAIN_WINDOW_HPP_
#define AMR_FMS_QT__MAIN_WINDOW_HPP_

#include <vector>

#include <QComboBox>
#include <QLabel>
#include <QMainWindow>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTabBar>
#include <QTableWidget>

#include "amr_fms_qt/fms_types.hpp"
#include "amr_fms_qt/map_canvas.hpp"
#include "amr_fms_qt/ros_bridge.hpp"

namespace amr_fms_qt
{

class MainWindow : public QMainWindow
{
  Q_OBJECT

public:
  MainWindow(
    RosBridge * bridge,
    const std::vector<StationInfo> & stations,
    const LiftInfo & lift,
    const std::vector<QString> & robot_ids,
    QWidget * parent = nullptr);

private slots:
  void onSnapshot(const amr_fms_qt::FleetViewSnapshot & snap);
  void onEvent(const QString & line);
  void onServiceReply(bool ok, const QString & message);
  void onFloorTabChanged(int idx);
  void onPickupFloorChanged(int idx);
  void onDropoffFloorChanged(int idx);
  void onPickupStationChanged(int idx);
  void onDropoffStationChanged(int idx);
  void onMapPointPicked(int floor, double wx, double wy);
  void onSubmitOrder();
  void onCancelSelectedOrder();
  void sendSelectedRobotAction(const QString & action_type);

private:
  void setupUi();
  void applyTheme();
  void populateStationCombo(QComboBox * combo, int floor);
  QString selectedRobotId() const;
  void syncPickedMarkers();
  void appendLog(const QString & line);

  RosBridge * bridge_{nullptr};
  std::vector<StationInfo> stations_;
  LiftInfo lift_;
  std::vector<QString> robot_ids_;
  bool fitted_once_{false};

  // Header widgets
  QLabel * sim_time_lbl_{nullptr};
  QLabel * lift_status_lbl_{nullptr};
  QLabel * kpi_lbl_{nullptr};

  // Left: Fleet Monitor & Controls
  QTableWidget * fleet_table_{nullptr};
  QComboBox * fault_robot_cb_{nullptr};

  // Center: Floor Tabs & Interactive Map
  QTabBar * floor_tabs_{nullptr};
  QLabel * map_mode_lbl_{nullptr};
  MapCanvas * map_canvas_{nullptr};

  // Right: Call Delivery ("Gọi Đem Đồ"), Order Queue, Event Log
  QComboBox * item_cb_{nullptr};
  QComboBox * prio_cb_{nullptr};
  QComboBox * pickup_floor_cb_{nullptr};
  QComboBox * pickup_station_cb_{nullptr};
  QLabel * pickup_coord_lbl_{nullptr};
  QComboBox * dropoff_floor_cb_{nullptr};
  QComboBox * dropoff_station_cb_{nullptr};
  QLabel * dropoff_coord_lbl_{nullptr};
  QComboBox * robot_pref_cb_{nullptr};
  QTableWidget * order_table_{nullptr};
  QPlainTextEdit * event_log_{nullptr};

  // Selected custom/station delivery endpoints
  QString pickup_station_{"L1_PHARMACY"};
  int pickup_floor_{1};
  double pickup_x_{15.50};
  double pickup_y_{-29.50};

  QString dropoff_station_{"L3_ICU_WEST"};
  int dropoff_floor_{3};
  double dropoff_x_{14.00};
  double dropoff_y_{-21.00};
};

}  // namespace amr_fms_qt

#endif  // AMR_FMS_QT__MAIN_WINDOW_HPP_
