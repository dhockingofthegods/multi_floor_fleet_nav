#include <iostream>
#include <string>
#include <vector>

#include <QApplication>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "amr_fms_qt/main_window.hpp"
#include "amr_fms_qt/ros_bridge.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);

  std::string cfg_path;
  try {
    cfg_path = ament_index_cpp::get_package_share_directory("amr_fleet_coordinator") +
      "/config/hospital_fms_stations.yaml";
  } catch (const std::exception & e) {
    std::cerr << "Failed finding hospital_fms_stations.yaml: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }

  YAML::Node root = YAML::LoadFile(cfg_path);
  amr_fms_qt::LiftInfo lift;
  if (root["lift"]) {
    lift.name = QString::fromStdString(root["lift"]["name"].as<std::string>());
    lift.cabin_x = root["lift"]["cabin_x"].as<double>();
    lift.cabin_y = root["lift"]["cabin_y"].as<double>();
    lift.wait_x = root["lift"]["wait_x"].as<double>();
    lift.wait_y = root["lift"]["wait_y"].as<double>();
  }

  std::vector<amr_fms_qt::StationInfo> stations;
  if (root["stations"]) {
    for (const auto & sn : root["stations"]) {
      amr_fms_qt::StationInfo s;
      s.id = QString::fromStdString(sn["id"].as<std::string>());
      s.label = QString::fromStdString(sn["label"] ? sn["label"].as<std::string>() : sn["id"].as<std::string>());
      s.floor = sn["floor"].as<int>();
      s.x = sn["x"].as<double>();
      s.y = sn["y"].as<double>();
      s.yaw = sn["yaw"] ? sn["yaw"].as<double>() : 0.0;
      s.kind = QString::fromStdString(sn["kind"] ? sn["kind"].as<std::string>() : "station");
      stations.push_back(s);
    }
  }

  std::vector<std::string> robot_ids_std;
  std::vector<QString> robot_ids_qt;
  if (root["robots"]) {
    for (const auto & rn : root["robots"]) {
      const std::string rid = rn["id"].as<std::string>();
      robot_ids_std.push_back(rid);
      robot_ids_qt.push_back(QString::fromStdString(rid));
    }
  }

  amr_fms_qt::RosBridge bridge(robot_ids_std);
  amr_fms_qt::MainWindow window(&bridge, stations, lift, robot_ids_qt);
  window.show();
  bridge.start();

  const int rc = app.exec();
  bridge.stop();
  rclcpp::shutdown();
  return rc;
}
