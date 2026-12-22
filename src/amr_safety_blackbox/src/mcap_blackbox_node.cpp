#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "amr_msgs/srv/dump_blackbox.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"

namespace fs = std::filesystem;

namespace amr_safety_blackbox
{

struct BufferedRecord
{
  std::string topic;
  std::string type;
  std::shared_ptr<rclcpp::SerializedMessage> msg;
  int64_t ros_stamp_ns;
  std::chrono::steady_clock::time_point mono_stamp;
  size_t byte_size;
};

/**
 * @brief Maintains a bounded rolling in-memory ring buffer of critical ROS 2 telemetry
 *        and flushes pre+post trigger windows into standard .mcap incident bags on demand.
 */
class McapBlackboxNode : public rclcpp::Node
{
public:
  McapBlackboxNode()
  : Node("mcap_blackbox_node")
  {
    robot_ns_ = this->declare_parameter<std::string>("robot_ns", "amr_1");
    buffer_duration_sec_ = this->declare_parameter<double>("buffer_duration_sec", 30.0);
    max_buffer_bytes_ = static_cast<size_t>(
      this->declare_parameter<int64_t>("max_buffer_bytes", 67108864));
    output_dir_ = this->declare_parameter<std::string>(
      "output_dir", "/ws/src/amr_benchmarks/results/blackbox");

    cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = cb_group_;

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto reliable_qos = rclcpp::QoS(10).reliable();

    addTopicSub("/" + robot_ns_ + "/scan", "sensor_msgs/msg/LaserScan", sensor_qos, sub_opts);
    addTopicSub("/" + robot_ns_ + "/imu/data", "sensor_msgs/msg/Imu", sensor_qos, sub_opts);
    addTopicSub("/" + robot_ns_ + "/odometry/filtered", "nav_msgs/msg/Odometry", reliable_qos, sub_opts);
    addTopicSub("/" + robot_ns_ + "/localization_health", "amr_msgs/msg/LocalizationHealth", reliable_qos, sub_opts);
    addTopicSub("/" + robot_ns_ + "/safety_state", "amr_msgs/msg/SafetyState", reliable_qos, sub_opts);
    addTopicSub("/" + robot_ns_ + "/cmd_vel", "geometry_msgs/msg/Twist", reliable_qos, sub_opts);

    dump_srv_ = this->create_service<amr_msgs::srv::DumpBlackbox>(
      "/" + robot_ns_ + "/dump_blackbox",
      std::bind(
        &McapBlackboxNode::onDumpBlackbox, this,
        std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), cb_group_);

    RCLCPP_INFO(
      this->get_logger(),
      "McapBlackboxNode ready for '%s' (window=%.1fs, cap=%zu MB, dir=%s)",
      robot_ns_.c_str(), buffer_duration_sec_, max_buffer_bytes_ / (1024 * 1024),
      output_dir_.c_str());
  }

private:
  void addTopicSub(
    const std::string & topic,
    const std::string & type,
    const rclcpp::QoS & qos,
    const rclcpp::SubscriptionOptions & opts)
  {
    auto sub = this->create_generic_subscription(
      topic, type, qos,
      [this, topic, type](std::shared_ptr<rclcpp::SerializedMessage> msg) {
        if (!msg) {
          return;
        }
        const auto now_mono = std::chrono::steady_clock::now();
        int64_t stamp_ns = this->get_clock()->now().nanoseconds();
        if (stamp_ns <= 0) {
          return;
        }
        const size_t sz = msg->size();

        std::lock_guard<std::mutex> lock(buf_mutex_);
        buffer_.push_back(BufferedRecord{topic, type, std::move(msg), stamp_ns, now_mono, sz});
        total_bytes_ += sz;

        const int64_t duration_ns = static_cast<int64_t>(buffer_duration_sec_ * 1e9);
        const int64_t ros_cutoff_ns = stamp_ns - duration_ns;
        while (!buffer_.empty() &&
          (buffer_.front().ros_stamp_ns > stamp_ns ||
          buffer_.front().ros_stamp_ns < ros_cutoff_ns ||
          total_bytes_ > max_buffer_bytes_))
        {
          total_bytes_ -= buffer_.front().byte_size;
          buffer_.pop_front();
        }
      },
      opts);
    subs_.push_back(sub);
  }

  static std::string sanitizeTag(const std::string & raw)
  {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
      if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
        c == '_' || c == '-')
      {
        out.push_back(c);
      } else {
        out.push_back('_');
      }
    }
    return out.empty() ? "INCIDENT" : out;
  }

  void onDumpBlackbox(
    const amr_msgs::srv::DumpBlackbox::Request::SharedPtr req,
    amr_msgs::srv::DumpBlackbox::Response::SharedPtr resp)
  {
    const double pre_sec = (req->pre_trigger_sec > 0.0f) ?
      std::clamp(static_cast<double>(req->pre_trigger_sec), 1.0, buffer_duration_sec_) :
      buffer_duration_sec_;
    const double post_sec = (req->post_trigger_sec > 0.0f) ?
      std::clamp(static_cast<double>(req->post_trigger_sec), 0.2, 6.0) : 2.0;

    const auto trigger_mono = std::chrono::steady_clock::now();
    int64_t trigger_ros_ns = this->get_clock()->now().nanoseconds();
    if (trigger_ros_ns <= 0) {
      trigger_ros_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        trigger_mono.time_since_epoch()).count();
    }
    const int64_t post_ns = static_cast<int64_t>(post_sec * 1e9);
    const int64_t end_ros_ns = trigger_ros_ns + post_ns;
    const auto wall_cap = trigger_mono + std::chrono::duration<double>(std::max(15.0, post_sec * 8.0));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < wall_cap) {
      const int64_t cur_ns = this->get_clock()->now().nanoseconds();
      if (cur_ns > 0 && cur_ns >= end_ros_ns) {
        break;
      }
      if (cur_ns == 0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - trigger_mono).count() >= post_sec)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    int64_t end_ns = this->get_clock()->now().nanoseconds();
    if (end_ns <= 0) {
      end_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    const int64_t start_ns = trigger_ros_ns - static_cast<int64_t>(pre_sec * 1e9);

    std::vector<BufferedRecord> snapshot;
    {
      std::lock_guard<std::mutex> lock(buf_mutex_);
      for (const auto & rec : buffer_) {
        if (rec.ros_stamp_ns >= start_ns && rec.ros_stamp_ns <= end_ns) {
          snapshot.push_back(rec);
        }
      }
    }

    const auto wall_now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(wall_now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      wall_now.time_since_epoch()).count() % 1000;
    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);

    std::ostringstream dir_ss;
    dir_ss << sanitizeTag(req->reason_code) << "_"
           << std::put_time(&tm_buf, "%Y%m%d_%H%M%S")
           << "_" << std::setw(3) << std::setfill('0') << ms;

    fs::create_directories(output_dir_);
    const fs::path bag_dir = fs::path(output_dir_) / dir_ss.str();
    const fs::path report_path = bag_dir / "incident_report.json";

    std::map<std::string, size_t> per_topic_counts;
    try {
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions opts;
      opts.uri = bag_dir.string();
      opts.storage_id = "mcap";
      writer.open(opts);

      int64_t last_stamp_ns = 0;
      for (const auto & item : snapshot) {
        int64_t ts_ns = std::max(item.ros_stamp_ns, last_stamp_ns);
        last_stamp_ns = ts_ns;
        writer.write(item.msg, item.topic, item.type, rclcpp::Time(ts_ns));
        ++per_topic_counts[item.topic];
      }
      writer.close();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Failed writing MCAP bag '%s': %s", bag_dir.c_str(), e.what());
      resp->success = false;
      return;
    }

    std::string mcap_path;
    uint64_t mcap_size = 0;
    if (fs::exists(bag_dir)) {
      for (const auto & entry : fs::directory_iterator(bag_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".mcap") {
          mcap_path = entry.path().string();
          mcap_size = fs::file_size(entry.path());
          break;
        }
      }
    }

    {
      std::ofstream jf(report_path);
      jf << "{\n"
         << "  \"robot_id\": \"" << robot_ns_ << "\",\n"
         << "  \"reason_code\": \"" << sanitizeTag(req->reason_code) << "\",\n"
         << "  \"pre_trigger_sec\": " << pre_sec << ",\n"
         << "  \"post_trigger_sec\": " << post_sec << ",\n"
         << "  \"bag_dir\": \"" << bag_dir.string() << "\",\n"
         << "  \"mcap_file_path\": \"" << mcap_path << "\",\n"
         << "  \"file_size_bytes\": " << mcap_size << ",\n"
         << "  \"total_messages\": " << snapshot.size() << ",\n"
         << "  \"per_topic_counts\": {\n";
      size_t idx = 0;
      for (const auto & kv : per_topic_counts) {
        jf << "    \"" << kv.first << "\": " << kv.second
           << (++idx < per_topic_counts.size() ? "," : "") << "\n";
      }
      jf << "  }\n}\n";
    }

    resp->success = !mcap_path.empty() && mcap_size > 0;
    resp->mcap_file_path = mcap_path;
    resp->report_json_path = report_path.string();
    resp->file_size_bytes = mcap_size;

    RCLCPP_WARN(
      this->get_logger(),
      "Blackbox flushed %zu msgs (%lu bytes) -> %s",
      snapshot.size(), static_cast<unsigned long>(mcap_size), mcap_path.c_str());
  }

  std::string robot_ns_;
  double buffer_duration_sec_{30.0};
  size_t max_buffer_bytes_{67108864};
  std::string output_dir_;

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subs_;
  rclcpp::Service<amr_msgs::srv::DumpBlackbox>::SharedPtr dump_srv_;

  std::mutex buf_mutex_;
  std::deque<BufferedRecord> buffer_;
  size_t total_bytes_{0};
};

}  // namespace amr_safety_blackbox

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<amr_safety_blackbox::McapBlackboxNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
