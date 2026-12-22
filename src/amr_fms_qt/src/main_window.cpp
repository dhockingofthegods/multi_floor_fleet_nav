#include "amr_fms_qt/main_window.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <QAbstractItemView>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QSplitter>
#include <QVBoxLayout>

namespace amr_fms_qt
{

MainWindow::MainWindow(
  RosBridge * bridge,
  const std::vector<StationInfo> & stations,
  const LiftInfo & lift,
  const std::vector<QString> & robot_ids,
  QWidget * parent)
: QMainWindow(parent),
  bridge_(bridge),
  stations_(stations),
  lift_(lift),
  robot_ids_(robot_ids)
{
  setWindowTitle("Hospital AMR Fleet Management System (VDA 5050 • Qt5)");
  resize(1520, 920);
  applyTheme();
  setupUi();

  // Load L1/L2/L3 static occupancy grids from amr_localization
  try {
    const std::string loc_share = ament_index_cpp::get_package_share_directory("amr_localization");
    for (int fl = 1; fl <= 3; ++fl) {
      map_canvas_->loadFloorMap(
        fl, QString::fromStdString(loc_share + "/maps/rmf_hotel_L" + std::to_string(fl) + ".yaml"));
    }
  } catch (const std::exception & e) {
    appendLog(QString("[ERROR] Failed locating amr_localization maps: %1").arg(e.what()));
  }

  map_canvas_->setTopology(stations_, lift_);
  map_canvas_->setActiveFloor(1);
  syncPickedMarkers();
  map_canvas_->fitMapToView();

  connect(bridge_, &RosBridge::snapshotUpdated, this, &MainWindow::onSnapshot);
  connect(bridge_, &RosBridge::eventLogged, this, &MainWindow::onEvent);
  connect(bridge_, &RosBridge::serviceReply, this, &MainWindow::onServiceReply);
  connect(bridge_, &RosBridge::planUpdated, map_canvas_, &MapCanvas::updateRobotPath);
  connect(map_canvas_, &MapCanvas::mapPointPicked, this, &MainWindow::onMapPointPicked);

  appendLog("[READY] Hospital AMR FMS Qt5 Control Center initialized.");
}

void MainWindow::applyTheme()
{
  setStyleSheet(R"(
    QMainWindow, QWidget {
      background-color: #0f141b;
      color: #e2e8f0;
      font-family: "DejaVu Sans", sans-serif;
      font-size: 12px;
    }
    QGroupBox {
      background-color: #161d27;
      border: 1px solid #263244;
      border-radius: 6px;
      margin-top: 10px;
      padding: 10px 8px 8px 8px;
      font-weight: bold;
      color: #93c5fd;
    }
    QGroupBox::title {
      subcontrol-origin: margin;
      left: 10px;
      padding: 0 5px;
    }
    QTableWidget {
      background-color: #111822;
      alternate-background-color: #151e2b;
      gridline-color: #243041;
      border: 1px solid #263244;
      border-radius: 4px;
      selection-background-color: #1d4ed8;
    }
    QHeaderView::section {
      background-color: #1e293b;
      color: #cbd5e1;
      padding: 5px;
      border: none;
      border-right: 1px solid #334155;
      font-weight: bold;
    }
    QComboBox, QLineEdit, QPlainTextEdit {
      background-color: #0f172a;
      border: 1px solid #334155;
      border-radius: 4px;
      padding: 4px 6px;
      color: #f8fafc;
    }
    QPushButton {
      background-color: #1e293b;
      border: 1px solid #334155;
      border-radius: 5px;
      padding: 6px 10px;
      color: #f1f5f9;
      font-weight: bold;
    }
    QPushButton:hover { background-color: #334155; }
    QPushButton#primaryBtn {
      background-color: #0284c7;
      border: 1px solid #38bdf8;
      padding: 9px 12px;
      font-size: 13px;
    }
    QPushButton#primaryBtn:hover { background-color: #0369a1; }
    QPushButton#estopBtn {
      background-color: #b91c1c;
      border: 1px solid #ef4444;
      padding: 7px 14px;
    }
    QPushButton#estopBtn:hover { background-color: #991b1b; }
    QPushButton#okBtn {
      background-color: #047857;
      border: 1px solid #10b981;
      padding: 7px 12px;
    }
    QPushButton#okBtn:hover { background-color: #065f46; }
    QTabBar::tab {
      background-color: #161d27;
      color: #94a3b8;
      padding: 7px 16px;
      margin-right: 4px;
      border-top-left-radius: 5px;
      border-top-right-radius: 5px;
      border: 1px solid #263244;
      font-weight: bold;
    }
    QTabBar::tab:selected {
      background-color: #0284c7;
      color: #ffffff;
    }
    QLabel#pill {
      background-color: #1e293b;
      border: 1px solid #334155;
      border-radius: 10px;
      padding: 4px 10px;
      font-weight: bold;
    }
  )");
}

void MainWindow::setupUi()
{
  auto * central = new QWidget(this);
  auto * root = new QVBoxLayout(central);
  root->setContentsMargins(10, 8, 10, 10);
  root->setSpacing(8);

  // --- Header Bar ---
  auto * header = new QHBoxLayout();
  auto * title = new QLabel("HOSPITAL AMR FLEET COMMAND CENTER");
  title->setStyleSheet("font-size: 16px; font-weight: bold; color: #f8fafc;");
  header->addWidget(title);

  header->addSpacing(12);
  sim_time_lbl_ = new QLabel("Sim: 0.0 s");
  sim_time_lbl_->setObjectName("pill");
  header->addWidget(sim_time_lbl_);

  lift_status_lbl_ = new QLabel("Lift1: L1 | UNKNOWN | Free [IDLE]");
  lift_status_lbl_->setObjectName("pill");
  header->addWidget(lift_status_lbl_);

  kpi_lbl_ = new QLabel("Done: 0 | Reassigned: 0 | Faults: 0");
  kpi_lbl_->setObjectName("pill");
  header->addWidget(kpi_lbl_);

  header->addStretch();

  auto * resume_all_btn = new QPushButton("CLEAR ALL E-STOP");
  resume_all_btn->setObjectName("okBtn");
  connect(resume_all_btn, &QPushButton::clicked, this, [this]() {
      bridge_->sendInstantAction("ALL", "CLEAR_ESTOP");
    });
  header->addWidget(resume_all_btn);

  auto * fleet_estop_btn = new QPushButton("FLEET E-STOP");
  fleet_estop_btn->setObjectName("estopBtn");
  connect(fleet_estop_btn, &QPushButton::clicked, this, [this]() {
      bridge_->sendInstantAction("ALL", "E_STOP");
    });
  header->addWidget(fleet_estop_btn);

  root->addLayout(header);

  // --- Main 3-Column Splitter ---
  auto * splitter = new QSplitter(Qt::Horizontal, this);

  // Left Panel: Fleet Monitor + Robot Controls + Fault Simulator
  auto * left = new QWidget();
  auto * left_lay = new QVBoxLayout(left);
  left_lay->setContentsMargins(0, 0, 0, 0);

  auto * fleet_box = new QGroupBox("Đội xe AMR (Fleet Monitor)");
  auto * fleet_lay = new QVBoxLayout(fleet_box);
  fleet_table_ = new QTableWidget(0, 6);
  fleet_table_->setHorizontalHeaderLabels({"Robot", "Tầng", "Trạng thái", "Pin", "Conf", "Đơn"});
  fleet_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  fleet_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  fleet_table_->setSelectionMode(QAbstractItemView::SingleSelection);
  fleet_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  fleet_table_->setAlternatingRowColors(true);
  fleet_lay->addWidget(fleet_table_);
  left_lay->addWidget(fleet_box, 2);

  auto * ctrl_box = new QGroupBox("Điều khiển tức thì (VDA 5050 InstantActions)");
  auto * ctrl_grid = new QGridLayout(ctrl_box);
  auto * pause_btn = new QPushButton("Pause");
  auto * resume_btn = new QPushButton("Resume");
  auto * cancel_btn = new QPushButton("Cancel Order");
  auto * charge_btn = new QPushButton("Send Charge");
  auto * estop_btn = new QPushButton("E-STOP");
  estop_btn->setObjectName("estopBtn");
  auto * clear_estop_btn = new QPushButton("Clear E-Stop");
  clear_estop_btn->setObjectName("okBtn");
  connect(pause_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("PAUSE");});
  connect(resume_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("RESUME");});
  connect(cancel_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("CANCEL_ORDER");});
  connect(charge_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("START_CHARGING");});
  connect(estop_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("E_STOP");});
  connect(clear_estop_btn, &QPushButton::clicked, this, [this]() {sendSelectedRobotAction("CLEAR_ESTOP");});
  ctrl_grid->addWidget(pause_btn, 0, 0);
  ctrl_grid->addWidget(resume_btn, 0, 1);
  ctrl_grid->addWidget(cancel_btn, 1, 0);
  ctrl_grid->addWidget(charge_btn, 1, 1);
  ctrl_grid->addWidget(estop_btn, 2, 0);
  ctrl_grid->addWidget(clear_estop_btn, 2, 1);
  left_lay->addWidget(ctrl_box);

  auto * fault_box = new QGroupBox("Giả lập sự cố (Failover Test)");
  auto * fault_lay = new QVBoxLayout(fault_box);
  fault_robot_cb_ = new QComboBox();
  for (const auto & rid : robot_ids_) {
    fault_robot_cb_->addItem(rid);
  }
  fault_lay->addWidget(fault_robot_cb_);
  auto * f_btn_row = new QHBoxLayout();
  auto * occ_btn = new QPushButton("Che LiDAR");
  auto * jump_btn = new QPushButton("Pose Jump");
  auto * clr_btn = new QPushButton("Clear Fault");
  connect(occ_btn, &QPushButton::clicked, this, [this]() {
      bridge_->injectFault(fault_robot_cb_->currentText(), "LIDAR_OCCLUSION", 0.75f, 8.0f);
    });
  connect(jump_btn, &QPushButton::clicked, this, [this]() {
      bridge_->injectFault(fault_robot_cb_->currentText(), "POSE_JUMP", 2.5f, 6.0f);
    });
  connect(clr_btn, &QPushButton::clicked, this, [this]() {
      bridge_->injectFault(fault_robot_cb_->currentText(), "CLEAR", 0.0f, 0.0f);
    });
  f_btn_row->addWidget(occ_btn);
  f_btn_row->addWidget(jump_btn);
  f_btn_row->addWidget(clr_btn);
  fault_lay->addLayout(f_btn_row);
  left_lay->addWidget(fault_box);

  splitter->addWidget(left);

  // Center Panel: Floor Tabs + Interactive MapCanvas
  auto * center = new QWidget();
  auto * center_lay = new QVBoxLayout(center);
  center_lay->setContentsMargins(0, 0, 0, 0);
  auto * tab_row = new QHBoxLayout();
  floor_tabs_ = new QTabBar();
  floor_tabs_->addTab("L1: Lobby & Pharmacy");
  floor_tabs_->addTab("L2: Medical Wards");
  floor_tabs_->addTab("L3: ICU & Surgery");
  connect(floor_tabs_, &QTabBar::currentChanged, this, &MainWindow::onFloorTabChanged);
  tab_row->addWidget(floor_tabs_);
  tab_row->addStretch();
  auto * fit_btn = new QPushButton("Fit View");
  connect(fit_btn, &QPushButton::clicked, this, [this]() {map_canvas_->fitMapToView();});
  tab_row->addWidget(fit_btn);
  center_lay->addLayout(tab_row);

  map_mode_lbl_ = new QLabel("Chế độ bản đồ: Xem / Kéo thả / Cuộn chuột để Zoom");
  map_mode_lbl_->setStyleSheet("color: #94a3b8; padding: 2px 4px;");
  center_lay->addWidget(map_mode_lbl_);

  map_canvas_ = new MapCanvas(this);
  center_lay->addWidget(map_canvas_, 1);
  splitter->addWidget(center);

  // Right Panel: Call Delivery Form + Order Queue + Event Log
  auto * right = new QWidget();
  auto * right_lay = new QVBoxLayout(right);
  right_lay->setContentsMargins(0, 0, 0, 0);

  auto * call_box = new QGroupBox("Gọi đem đồ (Multi-Floor Delivery)");
  auto * form = new QFormLayout(call_box);

  item_cb_ = new QComboBox();
  item_cb_->setEditable(true);
  item_cb_->addItems({"Thuốc cấp cứu (STAT)", "Hộp thuốc nội trú", "Mẫu xét nghiệm", "Dịch truyền"});
  form->addRow("Vật phẩm:", item_cb_);

  prio_cb_ = new QComboBox();
  prio_cb_->addItem("NORMAL (Thường)", 1);
  prio_cb_->addItem("URGENT / STAT (Khẩn)", 10);
  form->addRow("Ưu tiên:", prio_cb_);

  auto * p_row = new QHBoxLayout();
  pickup_floor_cb_ = new QComboBox();
  pickup_floor_cb_->addItems({"L1", "L2", "L3"});
  pickup_station_cb_ = new QComboBox();
  auto * pick_p_btn = new QPushButton("Chọn map");
  p_row->addWidget(pickup_floor_cb_);
  p_row->addWidget(pickup_station_cb_, 1);
  p_row->addWidget(pick_p_btn);
  form->addRow("Điểm lấy:", p_row);
  pickup_coord_lbl_ = new QLabel("(15.50, -29.50)");
  pickup_coord_lbl_->setStyleSheet("color: #34d399; font-size: 11px;");
  form->addRow("", pickup_coord_lbl_);

  auto * d_row = new QHBoxLayout();
  dropoff_floor_cb_ = new QComboBox();
  dropoff_floor_cb_->addItems({"L1", "L2", "L3"});
  dropoff_floor_cb_->setCurrentIndex(2);
  dropoff_station_cb_ = new QComboBox();
  auto * pick_d_btn = new QPushButton("Chọn map");
  d_row->addWidget(dropoff_floor_cb_);
  d_row->addWidget(dropoff_station_cb_, 1);
  d_row->addWidget(pick_d_btn);
  form->addRow("Điểm giao:", d_row);
  dropoff_coord_lbl_ = new QLabel("(14.00, -21.00)");
  dropoff_coord_lbl_->setStyleSheet("color: #e879f9; font-size: 11px;");
  form->addRow("", dropoff_coord_lbl_);

  robot_pref_cb_ = new QComboBox();
  robot_pref_cb_->addItem("Tự động (Gần nhất)", "");
  for (const auto & rid : robot_ids_) {
    robot_pref_cb_->addItem(rid, rid);
  }
  form->addRow("Chọn xe:", robot_pref_cb_);

  auto * submit_btn = new QPushButton("GỌI ROBOT ĐEM ĐỒ");
  submit_btn->setObjectName("primaryBtn");
  connect(submit_btn, &QPushButton::clicked, this, &MainWindow::onSubmitOrder);
  form->addRow(submit_btn);

  populateStationCombo(pickup_station_cb_, 1);
  populateStationCombo(dropoff_station_cb_, 3);

  connect(pickup_floor_cb_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onPickupFloorChanged);
  connect(dropoff_floor_cb_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onDropoffFloorChanged);
  connect(pickup_station_cb_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onPickupStationChanged);
  connect(dropoff_station_cb_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onDropoffStationChanged);

  connect(pick_p_btn, &QPushButton::clicked, this, [this]() {
      map_canvas_->setPickMode(MapPickMode::PickPickup);
      map_mode_lbl_->setText("CLICK TRÊN BẢN ĐỒ để chọn ĐIỂM LẤY ĐỒ (Pickup)");
      map_mode_lbl_->setStyleSheet("color: #34d399; font-weight: bold; padding: 2px 4px;");
    });
  connect(pick_d_btn, &QPushButton::clicked, this, [this]() {
      map_canvas_->setPickMode(MapPickMode::PickDropoff);
      map_mode_lbl_->setText("CLICK TRÊN BẢN ĐỒ để chọn ĐIỂM GIAO ĐỒ (Dropoff)");
      map_mode_lbl_->setStyleSheet("color: #e879f9; font-weight: bold; padding: 2px 4px;");
    });

  right_lay->addWidget(call_box);

  auto * ord_box = new QGroupBox("Hàng đợi đơn hàng (Order Queue)");
  auto * ord_lay = new QVBoxLayout(ord_box);
  order_table_ = new QTableWidget(0, 6);
  order_table_->setHorizontalHeaderLabels({"ID", "Vật phẩm", "Tuyến", "Xe", "Trạng thái", "%"});
  order_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  order_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  order_table_->setSelectionMode(QAbstractItemView::SingleSelection);
  order_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  order_table_->setAlternatingRowColors(true);
  ord_lay->addWidget(order_table_);
  auto * cancel_ord_btn = new QPushButton("Hủy đơn đã chọn");
  connect(cancel_ord_btn, &QPushButton::clicked, this, &MainWindow::onCancelSelectedOrder);
  ord_lay->addWidget(cancel_ord_btn);
  right_lay->addWidget(ord_box, 2);

  auto * log_box = new QGroupBox("Nhật ký sự kiện (Live Events)");
  auto * log_lay = new QVBoxLayout(log_box);
  event_log_ = new QPlainTextEdit();
  event_log_->setReadOnly(true);
  event_log_->setMaximumBlockCount(400);
  event_log_->setStyleSheet("font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;");
  log_lay->addWidget(event_log_);
  right_lay->addWidget(log_box, 1);

  splitter->addWidget(right);
  splitter->setSizes({340, 740, 440});
  root->addWidget(splitter, 1);
  setCentralWidget(central);
}

void MainWindow::populateStationCombo(QComboBox * combo, int floor)
{
  combo->blockSignals(true);
  combo->clear();
  for (const auto & st : stations_) {
    if (st.floor == floor) {
      combo->addItem(st.label, st.id);
    }
  }
  combo->blockSignals(false);
  if (combo->count() > 0) {
    if (combo == pickup_station_cb_) {
      onPickupStationChanged(0);
    } else {
      onDropoffStationChanged(0);
    }
  }
}

void MainWindow::onFloorTabChanged(int idx)
{
  map_canvas_->setActiveFloor(idx + 1);
}

void MainWindow::onPickupFloorChanged(int idx)
{
  pickup_floor_ = idx + 1;
  populateStationCombo(pickup_station_cb_, pickup_floor_);
}

void MainWindow::onDropoffFloorChanged(int idx)
{
  dropoff_floor_ = idx + 1;
  populateStationCombo(dropoff_station_cb_, dropoff_floor_);
}

void MainWindow::onPickupStationChanged(int idx)
{
  const QString sid = pickup_station_cb_->itemData(idx).toString();
  for (const auto & st : stations_) {
    if (st.id == sid) {
      pickup_station_ = st.id;
      pickup_floor_ = st.floor;
      pickup_x_ = st.x;
      pickup_y_ = st.y;
      pickup_coord_lbl_->setText(QString("L%1 (%2, %3)").arg(st.floor).arg(st.x, 0, 'f', 2).arg(st.y, 0, 'f', 2));
      syncPickedMarkers();
      return;
    }
  }
}

void MainWindow::onDropoffStationChanged(int idx)
{
  const QString sid = dropoff_station_cb_->itemData(idx).toString();
  for (const auto & st : stations_) {
    if (st.id == sid) {
      dropoff_station_ = st.id;
      dropoff_floor_ = st.floor;
      dropoff_x_ = st.x;
      dropoff_y_ = st.y;
      dropoff_coord_lbl_->setText(QString("L%1 (%2, %3)").arg(st.floor).arg(st.x, 0, 'f', 2).arg(st.y, 0, 'f', 2));
      syncPickedMarkers();
      return;
    }
  }
}

void MainWindow::onMapPointPicked(int floor, double wx, double wy)
{
  if (map_mode_lbl_->text().contains("LẤY ĐỒ")) {
    pickup_station_ = "MAP_POINT";
    pickup_floor_ = floor;
    pickup_x_ = wx;
    pickup_y_ = wy;
    pickup_floor_cb_->blockSignals(true);
    pickup_floor_cb_->setCurrentIndex(floor - 1);
    pickup_floor_cb_->blockSignals(false);
    pickup_coord_lbl_->setText(QString("MAP L%1 (%2, %3)").arg(floor).arg(wx, 0, 'f', 2).arg(wy, 0, 'f', 2));
    appendLog(QString("[MAP] Picked Pickup: L%1 (%2, %3)").arg(floor).arg(wx, 0, 'f', 2).arg(wy, 0, 'f', 2));
  } else {
    dropoff_station_ = "MAP_POINT";
    dropoff_floor_ = floor;
    dropoff_x_ = wx;
    dropoff_y_ = wy;
    dropoff_floor_cb_->blockSignals(true);
    dropoff_floor_cb_->setCurrentIndex(floor - 1);
    dropoff_floor_cb_->blockSignals(false);
    dropoff_coord_lbl_->setText(QString("MAP L%1 (%2, %3)").arg(floor).arg(wx, 0, 'f', 2).arg(wy, 0, 'f', 2));
    appendLog(QString("[MAP] Picked Dropoff: L%1 (%2, %3)").arg(floor).arg(wx, 0, 'f', 2).arg(wy, 0, 'f', 2));
  }
  map_canvas_->setPickMode(MapPickMode::None);
  map_mode_lbl_->setText("Chế độ bản đồ: Xem / Kéo thả / Cuộn chuột để Zoom");
  map_mode_lbl_->setStyleSheet("color: #94a3b8; padding: 2px 4px;");
  syncPickedMarkers();
}

void MainWindow::syncPickedMarkers()
{
  if (map_canvas_) {
    map_canvas_->setPickedMarkers(
      true, pickup_floor_, pickup_x_, pickup_y_,
      true, dropoff_floor_, dropoff_x_, dropoff_y_);
  }
}

void MainWindow::onSubmitOrder()
{
  bridge_->submitDeliveryOrder(
    item_cb_->currentText(),
    prio_cb_->currentData().toInt(),
    pickup_station_, pickup_floor_, pickup_x_, pickup_y_,
    dropoff_station_, dropoff_floor_, dropoff_x_, dropoff_y_,
    robot_pref_cb_->currentData().toString());
}

void MainWindow::onCancelSelectedOrder()
{
  const int row = order_table_->currentRow();
  if (row < 0 || !order_table_->item(row, 0)) {
    return;
  }
  bridge_->cancelOrder(order_table_->item(row, 0)->text(), "Cancelled from Qt FMS");
}

QString MainWindow::selectedRobotId() const
{
  const int row = fleet_table_->currentRow();
  if (row >= 0 && fleet_table_->item(row, 0)) {
    return fleet_table_->item(row, 0)->text();
  }
  return robot_ids_.empty() ? "amr_1" : robot_ids_.front();
}

void MainWindow::sendSelectedRobotAction(const QString & action_type)
{
  bridge_->sendInstantAction(selectedRobotId(), action_type);
}

void MainWindow::onSnapshot(const FleetViewSnapshot & snap)
{
  if (!fitted_once_) {
    map_canvas_->fitMapToView();
    fitted_once_ = true;
  }
  sim_time_lbl_->setText(QString("Sim: %1 s").arg(snap.sim_time_sec, 0, 'f', 1));
  lift_status_lbl_->setText(
    QString("Lift1: L%1 | %2 | %3 [%4]")
    .arg(snap.lift_floor)
    .arg(snap.lift_door)
    .arg(snap.lift_holder.isEmpty() ? "Free" : ("Lock: " + snap.lift_holder))
    .arg(snap.lift_phase.isEmpty() ? "IDLE" : snap.lift_phase));
  kpi_lbl_->setText(
    QString("Done: %1 | Reassigned: %2 | Faults: %3")
    .arg(snap.completed_orders)
    .arg(snap.reassigned_orders)
    .arg(snap.active_faults));

  const int prev_r = fleet_table_->currentRow();
  fleet_table_->setRowCount(static_cast<int>(snap.robots.size()));
  for (int i = 0; i < static_cast<int>(snap.robots.size()); ++i) {
    const auto & r = snap.robots[i];
    fleet_table_->setItem(i, 0, new QTableWidgetItem(r.id));
    fleet_table_->setItem(i, 1, new QTableWidgetItem(QString("L%1").arg(r.floor)));
    auto * mode_item = new QTableWidgetItem(robotModeLabel(r.mode));
    if (!r.connected || r.estop_active || r.mode == 9) {
      mode_item->setForeground(QColor(248, 113, 113));
    } else if (r.mode == 0) {
      mode_item->setForeground(QColor(52, 211, 153));
    } else {
      mode_item->setForeground(QColor(56, 189, 248));
    }
    fleet_table_->setItem(i, 2, mode_item);
    fleet_table_->setItem(i, 3, new QTableWidgetItem(QString("%1%").arg(r.battery_pct, 0, 'f', 0)));
    fleet_table_->setItem(i, 4, new QTableWidgetItem(QString("%1").arg(r.confidence, 0, 'f', 2)));
    fleet_table_->setItem(i, 5, new QTableWidgetItem(r.order_id.isEmpty() ? "-" : r.order_id));
  }
  if (prev_r >= 0 && prev_r < fleet_table_->rowCount()) {
    fleet_table_->selectRow(prev_r);
  }

  const int prev_o = order_table_->currentRow();
  order_table_->setRowCount(static_cast<int>(snap.orders.size()));
  for (int i = 0; i < static_cast<int>(snap.orders.size()); ++i) {
    const auto & o = snap.orders[snap.orders.size() - 1 - i];
    order_table_->setItem(i, 0, new QTableWidgetItem(o.order_id));
    order_table_->setItem(i, 1, new QTableWidgetItem(o.item_name));
    order_table_->setItem(i, 2, new QTableWidgetItem(QString("L%1→L%2").arg(o.pickup_floor).arg(o.dropoff_floor)));
    order_table_->setItem(i, 3, new QTableWidgetItem(o.assigned_robot_id.isEmpty() ? "—" : o.assigned_robot_id));
    order_table_->setItem(i, 4, new QTableWidgetItem(orderStatusLabel(o.status)));
    order_table_->setItem(i, 5, new QTableWidgetItem(QString("%1%").arg(o.progress_pct, 0, 'f', 0)));
  }
  if (prev_o >= 0 && prev_o < order_table_->rowCount()) {
    order_table_->selectRow(prev_o);
  }

  map_canvas_->updateSnapshot(snap);
}

void MainWindow::onEvent(const QString & line)
{
  appendLog(line);
}

void MainWindow::onServiceReply(bool ok, const QString & message)
{
  appendLog(QString("[%1] %2").arg(ok ? "OK" : "ERR", message));
}

void MainWindow::appendLog(const QString & line)
{
  event_log_->appendPlainText(line);
}

}  // namespace amr_fms_qt
