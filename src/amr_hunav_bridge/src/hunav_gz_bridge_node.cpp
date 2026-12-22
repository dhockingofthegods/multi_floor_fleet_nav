#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "hunav_msgs/msg/agent.hpp"
#include "hunav_msgs/msg/agent_behavior.hpp"
#include "hunav_msgs/msg/agents.hpp"
#include "hunav_msgs/srv/compute_agents.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace amr_hunav_bridge
{

namespace
{

uint8_t behaviorStringToType(const std::string & s)
{
  if (s == "Regular") {return hunav_msgs::msg::AgentBehavior::BEH_REGULAR;}
  if (s == "Impassive") {return hunav_msgs::msg::AgentBehavior::BEH_IMPASSIVE;}
  if (s == "Surprised") {return hunav_msgs::msg::AgentBehavior::BEH_SURPRISED;}
  if (s == "Scared") {return hunav_msgs::msg::AgentBehavior::BEH_SCARED;}
  if (s == "Curious") {return hunav_msgs::msg::AgentBehavior::BEH_CURIOUS;}
  if (s == "Threatening") {return hunav_msgs::msg::AgentBehavior::BEH_THREATENING;}
  return hunav_msgs::msg::AgentBehavior::BEH_REGULAR;
}

std::string behaviorTypeToLabel(uint8_t t)
{
  switch (t) {
    case hunav_msgs::msg::AgentBehavior::BEH_IMPASSIVE: return "IMPASSIVE";
    case hunav_msgs::msg::AgentBehavior::BEH_SURPRISED: return "SURPRISED";
    case hunav_msgs::msg::AgentBehavior::BEH_SCARED: return "SCARED";
    case hunav_msgs::msg::AgentBehavior::BEH_CURIOUS: return "CURIOUS";
    case hunav_msgs::msg::AgentBehavior::BEH_THREATENING: return "THREATENING";
    default: return "REGULAR";
  }
}

std::array<double, 3> skinRgb(int skin)
{
  switch (skin) {
    case 0: return {0.06, 0.58, 0.65};  // Nurse teal scrubs
    case 1: return {0.93, 0.95, 0.97};  // Doctor white coat
    case 2: return {0.88, 0.58, 0.16};  // Visitor amber jacket
    case 3: return {0.35, 0.62, 0.90};  // Patient sky blue gown
    case 4: return {0.78, 0.22, 0.24};  // Impatient crimson vest
    default: return {0.30, 0.50, 0.70};
  }
}

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  double r = 0.0, p = 0.0, y = 0.0;
  tf2::Matrix3x3(tq).getRPY(r, p, y);
  return y;
}

void setQuatFromYaw(geometry_msgs::msg::Quaternion & q, double yaw)
{
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
}

std::string gzModelName(const hunav_msgs::msg::Agent & a)
{
  return "hunav_agent_" + std::to_string(a.id);
}

std::string buildHumanSdf(const hunav_msgs::msg::Agent & a, double floor_z)
{
  const auto c = skinRgb(a.skin);
  std::ostringstream ss;
  ss << "<?xml version='1.0'?>"
     << "<sdf version='1.8'>"
     << "<model name='" << gzModelName(a) << "'>"
     << "<static>true</static>"
     << "<pose>" << a.position.position.x << " " << a.position.position.y
     << " " << floor_z << " 0 0 " << a.yaw << "</pose>"
     << "<link name='body'>"
     // Full-height cylinder collider so Gazebo 2D gpu_lidar, Ultrasonics & Depth Camera see humans
     << "<collision name='body_col'>"
     << "<pose>0 0 0.85 0 0 0</pose>"
     << "<geometry><cylinder><radius>0.22</radius><length>1.70</length></cylinder></geometry>"
     << "</collision>"
     // Legs (dark trousers/shoes so height starts cleanly at z=0 and LiDAR at z=0.385m hits legs)
     << "<visual name='leg_l'>"
     << "<pose>0 0.08 0.37 0 0 0</pose>"
     << "<geometry><cylinder><radius>0.065</radius><length>0.74</length></cylinder></geometry>"
     << "<material><ambient>0.16 0.19 0.24 1</ambient><diffuse>0.16 0.19 0.24 1</diffuse></material>"
     << "</visual>"
     << "<visual name='leg_r'>"
     << "<pose>0 -0.08 0.37 0 0 0</pose>"
     << "<geometry><cylinder><radius>0.065</radius><length>0.74</length></cylinder></geometry>"
     << "<material><ambient>0.16 0.19 0.24 1</ambient><diffuse>0.16 0.19 0.24 1</diffuse></material>"
     << "</visual>"
     // Torso (role-colored medical scrubs / coat)
     << "<visual name='torso'>"
     << "<pose>0 0 1.04 0 0 0</pose>"
     << "<geometry><cylinder><radius>0.18</radius><length>0.62</length></cylinder></geometry>"
     << "<material><ambient>" << c[0] << " " << c[1] << " " << c[2] << " 1</ambient>"
     << "<diffuse>" << c[0] << " " << c[1] << " " << c[2] << " 1</diffuse></material>"
     << "</visual>"
     // Head
     << "<visual name='head'>"
     << "<pose>0 0 1.50 0 0 0</pose>"
     << "<geometry><sphere><radius>0.13</radius></sphere></geometry>"
     << "<material><ambient>0.90 0.76 0.65 1</ambient><diffuse>0.90 0.76 0.65 1</diffuse></material>"
     << "</visual>"
     // Dark visor indicating walking facing direction (+X)
     << "<visual name='visor'>"
     << "<pose>0.105 0 1.51 0 0 0</pose>"
     << "<geometry><box><size>0.05 0.14 0.06</size></box></geometry>"
     << "<material><ambient>0.10 0.12 0.15 1</ambient><diffuse>0.10 0.12 0.15 1</diffuse></material>"
     << "</visual>"
     << "</link></model></sdf>";
  return ss.str();
}

}  // namespace

class HunavGzBridgeNode : public rclcpp::Node
{
public:
  HunavGzBridgeNode()
  : Node("hunav_gz_bridge_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    robot_namespaces_ = this->declare_parameter<std::vector<std::string>>(
      "robot_namespaces", std::vector<std::string>{});
    if (robot_namespaces_.empty()) {
      robot_namespaces_.push_back(robot_ns_);
    }
    floor_z_ = this->declare_parameter<double>("floor_z", 0.0);
    floor_z_tolerance_ = this->declare_parameter<double>("floor_z_tolerance", 2.0);
    map_yaml_path_ = this->declare_parameter<std::string>("map_yaml_path", "");
    world_name_ = this->declare_parameter<std::string>("world_name", "sim_world");
    update_rate_hz_ = this->declare_parameter<double>("update_rate_hz", 20.0);
    spawn_humans_ = this->declare_parameter<bool>("spawn_humans", true);
    wait_for_gui_ready_ = this->declare_parameter<bool>("wait_for_gui_ready", false);

    std::string default_yaml;
    try {
      default_yaml = ament_index_cpp::get_package_share_directory("amr_hunav_bridge") +
        "/config/hospital_l1_agents.yaml";
    } catch (const std::exception &) {
      default_yaml = "";
    }
    agents_yaml_path_ = this->declare_parameter<std::string>("agents_yaml_path", default_yaml);

    if (!loadAgentsFromYaml(agents_yaml_path_)) {
      throw std::runtime_error("Failed to load HuNav agents YAML: " + agents_yaml_path_);
    }

    if (!map_yaml_path_.empty()) {
      latest_map_ = loadStaticMapFromYaml(map_yaml_path_);
      if (!latest_map_) {
        throw std::runtime_error("Failed to load static map YAML: " + map_yaml_path_);
      }
      RCLCPP_INFO(
        this->get_logger(),
        "Loaded static floor map '%s' (%ux%u, res=%.3f, floor_z=%.2f)",
        map_yaml_path_.c_str(),
        latest_map_->info.width,
        latest_map_->info.height,
        latest_map_->info.resolution,
        floor_z_);
    } else {
      auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(data_mutex_);
          latest_map_ = msg;
        });
    }

    // World-side perception for pedestrians only; robots NEVER read from HuNav or ground_truth.
    for (const auto & ns : robot_namespaces_) {
      const std::string topic = "/" + ns + "/ground_truth/odom";
      robot_odom_subs_.push_back(
        this->create_subscription<nav_msgs::msg::Odometry>(
          topic, 10,
          [this, ns](const nav_msgs::msg::Odometry::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            robot_odoms_[ns] = msg;
          }));
    }

    markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/hunav/markers", 10);
    compute_cli_ = this->create_client<hunav_msgs::srv::ComputeAgents>("/compute_agents");

    const auto period = std::chrono::duration<double>(1.0 / std::max(5.0, update_rate_hz_));
    step_timer_ = rclcpp::create_timer(
      this, this->get_clock(),
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&HunavGzBridgeNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "HunavGzBridgeNode ready: %zu agents, world='%s', robots=%zu, floor_z=%.2f, static_map=%s, wait_for_gui=%s",
      agents_.agents.size(), world_name_.c_str(), robot_namespaces_.size(), floor_z_,
      map_yaml_path_.empty() ? "false" : "true",
      wait_for_gui_ready_ ? "true" : "false");
  }

private:
  nav_msgs::msg::OccupancyGrid::SharedPtr loadStaticMapFromYaml(const std::string & yaml_path)
  {
    YAML::Node meta = YAML::LoadFile(yaml_path);
    if (!meta["image"] || !meta["resolution"] || !meta["origin"]) {
      RCLCPP_ERROR(this->get_logger(), "Map YAML missing required keys: %s", yaml_path.c_str());
      return nullptr;
    }
    std::string image_path = meta["image"].as<std::string>();
    if (!image_path.empty() && image_path[0] != '/') {
      const auto pos = yaml_path.find_last_of('/');
      const std::string dir = (pos == std::string::npos) ? "." : yaml_path.substr(0, pos);
      image_path = dir + "/" + image_path;
    }
    const double res = meta["resolution"].as<double>();
    const auto origin = meta["origin"];
    const double ox = origin[0].as<double>();
    const double oy = origin[1].as<double>();
    const double occ_thresh = meta["occupied_thresh"] ? meta["occupied_thresh"].as<double>() : 0.65;
    const double free_thresh = meta["free_thresh"] ? meta["free_thresh"].as<double>() : 0.196;
    const int negate = meta["negate"] ? meta["negate"].as<int>() : 0;

    std::ifstream ifs(image_path, std::ios::binary);
    if (!ifs.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Cannot open PGM image: %s", image_path.c_str());
      return nullptr;
    }
    auto nextToken = [&ifs]() -> std::string {
      int c = ifs.get();
      while (c != EOF) {
        if (c == '#') {
          while (c != EOF && c != '\n') {
            c = ifs.get();
          }
          c = ifs.get();
          continue;
        }
        if (std::isspace(static_cast<unsigned char>(c))) {
          c = ifs.get();
          continue;
        }
        break;
      }
      std::string tok;
      while (c != EOF && !std::isspace(static_cast<unsigned char>(c)) && c != '#') {
        tok.push_back(static_cast<char>(c));
        c = ifs.get();
      }
      if (c == '#') {
        while (c != EOF && c != '\n') {
          c = ifs.get();
        }
      }
      return tok;
    };

    const std::string magic = nextToken();
    if (magic != "P5") {
      RCLCPP_ERROR(this->get_logger(), "Unsupported PGM format '%s' in %s (expected P5)", magic.c_str(), image_path.c_str());
      return nullptr;
    }
    const int width = std::stoi(nextToken());
    const int height = std::stoi(nextToken());
    const int maxval = std::stoi(nextToken());
    if (width <= 0 || height <= 0 || maxval <= 0 || maxval > 255) {
      RCLCPP_ERROR(this->get_logger(), "Invalid PGM dimensions/maxval in %s", image_path.c_str());
      return nullptr;
    }

    const size_t nbytes = static_cast<size_t>(width) * static_cast<size_t>(height);
    std::vector<unsigned char> raw(nbytes);
    ifs.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(nbytes));
    if (static_cast<size_t>(ifs.gcount()) != nbytes) {
      RCLCPP_ERROR(this->get_logger(), "Truncated PGM data in %s", image_path.c_str());
      return nullptr;
    }

    auto grid = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    grid->header.frame_id = "map";
    grid->info.resolution = static_cast<float>(res);
    grid->info.width = static_cast<uint32_t>(width);
    grid->info.height = static_cast<uint32_t>(height);
    grid->info.origin.position.x = ox;
    grid->info.origin.position.y = oy;
    grid->info.origin.position.z = floor_z_;
    grid->info.origin.orientation.w = 1.0;
    grid->data.resize(nbytes, -1);

    for (int py = 0; py < height; ++py) {
      const int gy = height - 1 - py;
      for (int px = 0; px < width; ++px) {
        const double p = static_cast<double>(raw[static_cast<size_t>(py * width + px)]);
        const double occ = negate ? (p / 255.0) : ((255.0 - p) / 255.0);
        int8_t val = -1;
        if (occ > occ_thresh) {
          val = 100;
        } else if (occ < free_thresh) {
          val = 0;
        }
        grid->data[static_cast<size_t>(gy * width + px)] = val;
      }
    }
    return grid;
  }
  bool loadAgentsFromYaml(const std::string & path)
  {
    if (path.empty()) {
      return false;
    }
    YAML::Node root = YAML::LoadFile(path);
    YAML::Node params = root["hunav_loader"]["ros__parameters"];
    if (!params || !params["agents"]) {
      return false;
    }

    std::unordered_map<int, geometry_msgs::msg::Pose> global_goals;
    if (params["global_goals"]) {
      for (const auto & kv : params["global_goals"]) {
        int gid = kv.first.as<int>();
        geometry_msgs::msg::Pose p;
        p.position.x = kv.second["x"].as<double>();
        p.position.y = kv.second["y"].as<double>();
        p.position.z = 0.0;
        p.orientation.w = 1.0;
        global_goals[gid] = p;
      }
    }

    agents_.agents.clear();
    for (const auto & name_node : params["agents"]) {
      const std::string name = name_node.as<std::string>();
      YAML::Node an = params[name];
      if (!an) {
        continue;
      }

      hunav_msgs::msg::Agent a;
      a.id = an["id"].as<int>();
      a.type = hunav_msgs::msg::Agent::PERSON;
      a.skin = static_cast<uint8_t>(an["skin"] ? an["skin"].as<int>() : 0);
      a.name = name;
      a.group_id = static_cast<int8_t>(an["group_id"] ? an["group_id"].as<int>() : -1);
      a.desired_velocity = an["max_vel"] ? an["max_vel"].as<float>() : 1.0f;
      a.radius = an["radius"] ? an["radius"].as<float>() : 0.32f;

      if (an["init_pose"]) {
        a.position.position.x = an["init_pose"]["x"].as<double>();
        a.position.position.y = an["init_pose"]["y"].as<double>();
        a.position.position.z = an["init_pose"]["z"] ? an["init_pose"]["z"].as<double>() : 0.0;
        a.yaw = an["init_pose"]["h"] ? an["init_pose"]["h"].as<float>() : 0.0f;
      }
      setQuatFromYaw(a.position.orientation, a.yaw);

      a.goal_radius = an["goal_radius"] ? an["goal_radius"].as<float>() : 0.35f;
      a.cyclic_goals = an["cyclic_goals"] ? an["cyclic_goals"].as<bool>() : true;
      if (an["goals"]) {
        for (const auto & g_id_node : an["goals"]) {
          int gid = g_id_node.as<int>();
          auto it = global_goals.find(gid);
          if (it != global_goals.end()) {
            a.goals.push_back(it->second);
          }
        }
      }

      YAML::Node bn = an["behavior"];
      if (bn) {
        a.behavior.type = behaviorStringToType(bn["type"] ? bn["type"].as<std::string>() : "Regular");
        a.behavior.state = hunav_msgs::msg::AgentBehavior::BEH_NO_ACTIVE;
        a.behavior.configuration = static_cast<uint8_t>(
          bn["configuration"] ? bn["configuration"].as<int>() : 1);
        a.behavior.duration = bn["duration"] ? bn["duration"].as<float>() : 40.0f;
        a.behavior.once = bn["once"] ? bn["once"].as<bool>() : true;
        a.behavior.vel = bn["vel"] ? bn["vel"].as<float>() : a.desired_velocity;
        a.behavior.dist = bn["dist"] ? bn["dist"].as<float>() : 4.0f;
        a.behavior.social_force_factor =
          bn["social_force_factor"] ? bn["social_force_factor"].as<float>() : 5.0f;
        a.behavior.goal_force_factor =
          bn["goal_force_factor"] ? bn["goal_force_factor"].as<float>() : 2.0f;
        a.behavior.obstacle_force_factor =
          bn["obstacle_force_factor"] ? bn["obstacle_force_factor"].as<float>() : 10.0f;
        a.behavior.other_force_factor =
          bn["other_force_factor"] ? bn["other_force_factor"].as<float>() : 20.0f;
      }

      agents_.agents.push_back(a);
    }
    return !agents_.agents.empty();
  }

  void fillClosestObstacles(hunav_msgs::msg::Agent & agent, const nav_msgs::msg::OccupancyGrid::SharedPtr & map)
  {
    agent.closest_obs.clear();
    if (!map || map->data.empty() || map->info.resolution <= 0.0f) {
      return;
    }

    const double res = map->info.resolution;
    const double ox = map->info.origin.position.x;
    const double oy = map->info.origin.position.y;
    const int w = static_cast<int>(map->info.width);
    const int h = static_cast<int>(map->info.height);
    const int cx = static_cast<int>((agent.position.position.x - ox) / res);
    const int cy = static_cast<int>((agent.position.position.y - oy) / res);
    const int r_cells = static_cast<int>(std::ceil(3.0 / res));

    std::vector<std::pair<double, geometry_msgs::msg::Point>> hits;
    const int y0 = std::max(0, cy - r_cells);
    const int y1 = std::min(h - 1, cy + r_cells);
    const int x0 = std::max(0, cx - r_cells);
    const int x1 = std::min(w - 1, cx + r_cells);

    // Sample every 2nd cell (0.10 m) for fast LightSFM obstacle repulsion
    for (int gy = y0; gy <= y1; gy += 2) {
      for (int gx = x0; gx <= x1; gx += 2) {
        const int8_t val = map->data[static_cast<size_t>(gy * w + gx)];
        if (val >= 65) {
          const double px = ox + (gx + 0.5) * res;
          const double py = oy + (gy + 0.5) * res;
          const double dx = px - agent.position.position.x;
          const double dy = py - agent.position.position.y;
          const double d2 = dx * dx + dy * dy;
          if (d2 <= 9.0) {
            geometry_msgs::msg::Point pt;
            pt.x = px;
            pt.y = py;
            pt.z = 0.0;
            hits.emplace_back(d2, pt);
          }
        }
      }
    }

    if (hits.size() > 8) {
      std::partial_sort(
        hits.begin(), hits.begin() + 8, hits.end(),
        [](const auto & a, const auto & b) {return a.first < b.first;});
      hits.resize(8);
    }
    for (const auto & item : hits) {
      agent.closest_obs.push_back(item.second);
    }
  }

  bool gazeboServiceExists(const std::string & srv_name)
  {
    std::vector<std::string> services;
    gz_node_.ServiceList(services);
    return std::find(services.begin(), services.end(), srv_name) != services.end();
  }

  bool trySpawnHumans()
  {
    if (!spawn_humans_) {
      return true;
    }

    bool have_any_odom = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      have_any_odom = !robot_odoms_.empty();
    }

    // Always spawn humans after at least one robot model is live in Gazebo.
    if (!have_any_odom) {
      return false;
    }
    if (wait_for_gui_ready_ && !gazeboServiceExists("/gui/follow")) {
      return false;
    }

    const std::string create_srv = "/world/" + world_name_ + "/create";
    if (!gazeboServiceExists(create_srv)) {
      return false;
    }

    // Small settle delay right after GUI opens
    if (wait_for_gui_ready_ && !gui_ready_seen_) {
      gui_ready_seen_ = true;
      gui_ready_since_ = std::chrono::steady_clock::now();
      return false;
    }
    if (wait_for_gui_ready_) {
      const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - gui_ready_since_).count();
      if (elapsed < 1.5) {
        return false;
      }
    }

    for (const auto & a : agents_.agents) {
      gz::msgs::EntityFactory req;
      req.set_name(gzModelName(a));
      req.set_sdf(buildHumanSdf(a, floor_z_));
      req.set_allow_renaming(false);

      gz::msgs::Boolean rep;
      bool result = false;
      const bool ok = gz_node_.Request(create_srv, req, 2000, rep, result);
      if (!ok || !result || !rep.data()) {
        RCLCPP_WARN(
          this->get_logger(),
          "Gazebo create for '%s' returned ok=%d result=%d data=%d (retrying next tick)",
          gzModelName(a).c_str(), ok, result, rep.data());
        return false;
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Spawned %zu HuNavSim 2.0 human models into Gazebo world '%s'",
      agents_.agents.size(), world_name_.c_str());
    return true;
  }

  void pushPosesToGazebo(const hunav_msgs::msg::Agents & updated)
  {
    if (!spawn_humans_) {
      return;
    }
    gz::msgs::Pose_V pv;
    for (const auto & a : updated.agents) {
      gz::msgs::Pose * p = pv.add_pose();
      p->set_name(gzModelName(a));
      p->mutable_position()->set_x(a.position.position.x);
      p->mutable_position()->set_y(a.position.position.y);
      p->mutable_position()->set_z(floor_z_);
      p->mutable_orientation()->set_x(0.0);
      p->mutable_orientation()->set_y(0.0);
      p->mutable_orientation()->set_z(std::sin(0.5 * a.yaw));
      p->mutable_orientation()->set_w(std::cos(0.5 * a.yaw));
    }
    const std::string pose_vec_srv = "/world/" + world_name_ + "/set_pose_vector";
    gz::msgs::Boolean rep;
    bool result = false;
    const bool ok = gz_node_.Request(pose_vec_srv, pv, 150, rep, result);
    if (!ok || !result || !rep.data()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Gazebo set_pose_vector returned ok=%d result=%d data=%d",
        ok, result, rep.data());
    }
  }

  void publishMarkers(const hunav_msgs::msg::Agents & updated, const rclcpp::Time & stamp)
  {
    visualization_msgs::msg::MarkerArray ma;
    for (const auto & a : updated.agents) {
      const auto c = skinRgb(a.skin);

      visualization_msgs::msg::Marker body;
      body.header.frame_id = "map";
      body.header.stamp = stamp;
      body.ns = "hunav_bodies";
      body.id = a.id;
      body.type = visualization_msgs::msg::Marker::CYLINDER;
      body.action = visualization_msgs::msg::Marker::ADD;
      body.pose.position.x = a.position.position.x;
      body.pose.position.y = a.position.position.y;
      body.pose.position.z = 0.85;
      body.pose.orientation.w = 1.0;
      body.scale.x = 0.44;
      body.scale.y = 0.44;
      body.scale.z = 1.70;
      body.color.r = static_cast<float>(c[0]);
      body.color.g = static_cast<float>(c[1]);
      body.color.b = static_cast<float>(c[2]);
      body.color.a = 0.92f;
      ma.markers.push_back(body);

      visualization_msgs::msg::Marker ring;
      ring.header.frame_id = "map";
      ring.header.stamp = stamp;
      ring.ns = "hunav_personal_space";
      ring.id = a.id;
      ring.type = visualization_msgs::msg::Marker::CYLINDER;
      ring.action = visualization_msgs::msg::Marker::ADD;
      ring.pose.position.x = a.position.position.x;
      ring.pose.position.y = a.position.position.y;
      ring.pose.position.z = 0.02;
      ring.pose.orientation.w = 1.0;
      ring.scale.x = 1.60;
      ring.scale.y = 1.60;
      ring.scale.z = 0.02;
      ring.color.r = static_cast<float>(c[0]);
      ring.color.g = static_cast<float>(c[1]);
      ring.color.b = static_cast<float>(c[2]);
      ring.color.a = 0.20f;
      ma.markers.push_back(ring);

      visualization_msgs::msg::Marker arrow;
      arrow.header.frame_id = "map";
      arrow.header.stamp = stamp;
      arrow.ns = "hunav_headings";
      arrow.id = a.id;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      arrow.pose.position.x = a.position.position.x;
      arrow.pose.position.y = a.position.position.y;
      arrow.pose.position.z = 0.90;
      setQuatFromYaw(arrow.pose.orientation, a.yaw);
      arrow.scale.x = 0.45 + 0.50 * std::max(0.0f, a.linear_vel);
      arrow.scale.y = 0.08;
      arrow.scale.z = 0.08;
      arrow.color.r = 1.0f;
      arrow.color.g = 0.95f;
      arrow.color.b = 0.25f;
      arrow.color.a = 0.95f;
      ma.markers.push_back(arrow);

      visualization_msgs::msg::Marker text;
      text.header.frame_id = "map";
      text.header.stamp = stamp;
      text.ns = "hunav_labels";
      text.id = a.id;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = a.position.position.x;
      text.pose.position.y = a.position.position.y;
      text.pose.position.z = 2.05;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.28;
      text.color.r = 1.0f;
      text.color.g = 1.0f;
      text.color.b = 1.0f;
      text.color.a = 0.95f;
      text.text = a.name + " [" + behaviorTypeToLabel(a.behavior.type) + "]";
      ma.markers.push_back(text);
    }
    markers_pub_->publish(ma);
  }

  void onTimer()
  {
    if (!humans_spawned_) {
      humans_spawned_ = trySpawnHumans();
      if (!humans_spawned_) {
        return;
      }
    }

    if (req_in_flight_ || !compute_cli_->service_is_ready()) {
      return;
    }

    std::unordered_map<std::string, nav_msgs::msg::Odometry::SharedPtr> odoms_copy;
    nav_msgs::msg::OccupancyGrid::SharedPtr map_copy;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      odoms_copy = robot_odoms_;
      map_copy = latest_map_;
    }

    if (odoms_copy.empty()) {
      return;
    }

    const rclcpp::Time sim_now = this->get_clock()->now();
    if (sim_now.nanoseconds() == 0) {
      return;
    }

    auto req = std::make_shared<hunav_msgs::srv::ComputeAgents::Request>();
    agents_.header.stamp = sim_now;
    agents_.header.frame_id = "map";
    for (auto & a : agents_.agents) {
      fillClosestObstacles(a, map_copy);
    }
    req->current_agents = agents_;

    // Select the closest tracked robot physically on this floor (|z - floor_z_| <= tol)
    std::string chosen_ns;
    nav_msgs::msg::Odometry::SharedPtr chosen_odom;
    double best_dist = std::numeric_limits<double>::max();
    for (const auto & kv : odoms_copy) {
      const auto & odom = kv.second;
      if (!odom) {
        continue;
      }
      if (std::abs(odom->pose.pose.position.z - floor_z_) > floor_z_tolerance_) {
        continue;
      }
      const double rx = odom->pose.pose.position.x;
      const double ry = odom->pose.pose.position.y;
      double min_d = std::numeric_limits<double>::max();
      for (const auto & a : agents_.agents) {
        min_d = std::min(min_d, std::hypot(rx - a.position.position.x, ry - a.position.position.y));
      }
      if (min_d < best_dist) {
        best_dist = min_d;
        chosen_ns = kv.first;
        chosen_odom = odom;
      }
    }

    req->robot.id = 0;
    req->robot.type = hunav_msgs::msg::Agent::ROBOT;
    req->robot.radius = 0.38f;
    if (chosen_odom) {
      req->robot.name = chosen_ns;
      req->robot.position = chosen_odom->pose.pose;
      req->robot.yaw = static_cast<float>(yawFromQuat(chosen_odom->pose.pose.orientation));
      req->robot.velocity = chosen_odom->twist.twist;
      req->robot.desired_velocity = 0.75f;
      req->robot.linear_vel = static_cast<float>(
        std::hypot(chosen_odom->twist.twist.linear.x, chosen_odom->twist.twist.linear.y));
      req->robot.angular_vel = static_cast<float>(chosen_odom->twist.twist.angular.z);
    } else {
      // No robot on this floor: place virtual query far away so crowd continues unaffected.
      req->robot.name = "off_floor";
      req->robot.position.position.x = 1000.0;
      req->robot.position.position.y = 1000.0;
      req->robot.position.position.z = 0.0;
      req->robot.position.orientation.w = 1.0;
      req->robot.yaw = 0.0f;
      req->robot.desired_velocity = 0.0f;
      req->robot.linear_vel = 0.0f;
      req->robot.angular_vel = 0.0f;
    }

    req_in_flight_ = true;
    compute_cli_->async_send_request(
      req,
      [this](rclcpp::Client<hunav_msgs::srv::ComputeAgents>::SharedFuture fut) {
        req_in_flight_ = false;
        try {
          auto res = fut.get();
          if (res && !res->updated_agents.agents.empty()) {
            agents_ = res->updated_agents;
            pushPosesToGazebo(agents_);
            publishMarkers(agents_, this->get_clock()->now());
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "ComputeAgents failed: %s", e.what());
        }
      });
  }

  std::string robot_ns_;
  std::vector<std::string> robot_namespaces_;
  double floor_z_{0.0};
  double floor_z_tolerance_{2.0};
  std::string map_yaml_path_;
  std::string world_name_;
  double update_rate_hz_{20.0};
  bool spawn_humans_{true};
  bool wait_for_gui_ready_{false};
  std::string agents_yaml_path_;

  gz::transport::Node gz_node_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> robot_odom_subs_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Client<hunav_msgs::srv::ComputeAgents>::SharedPtr compute_cli_;
  rclcpp::TimerBase::SharedPtr step_timer_;

  std::mutex data_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  std::unordered_map<std::string, nav_msgs::msg::Odometry::SharedPtr> robot_odoms_;

  hunav_msgs::msg::Agents agents_;
  bool humans_spawned_{false};
  bool gui_ready_seen_{false};
  std::chrono::steady_clock::time_point gui_ready_since_;
  bool req_in_flight_{false};
};

}  // namespace amr_hunav_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_hunav_bridge::HunavGzBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
