// 2026-11-13 mapper replay test tool (Jetson, C++).
// Reads a rosbag2 sqlite3 bag directly (Jetson has no rosbag2), publishes the
// mapper input topics with their original spacing, shifting every non-zero
// header stamp so the bag looks "live" (the mapper uses the system clock and
// rejects data older than ~0.6-2 s). At the same time it records the mapper
// output topics (raw CDR) to a file for offline comparison.
// Use only on an isolated ROS domain (ROS_LOCALHOST_ONLY=1). No board config is changed.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/serialization.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

extern "C" {
// Minimal sqlite3 C API (stable ABI); headers are not installed on the Jetson.
typedef struct sqlite3 sqlite3;
typedef struct sqlite3_stmt sqlite3_stmt;
int sqlite3_open_v2(const char*, sqlite3**, int, const char*);
int sqlite3_prepare_v2(sqlite3*, const char*, int, sqlite3_stmt**, const char**);
int sqlite3_step(sqlite3_stmt*);
long long sqlite3_column_int64(sqlite3_stmt*, int);
const unsigned char* sqlite3_column_text(sqlite3_stmt*, int);
const void* sqlite3_column_blob(sqlite3_stmt*, int);
int sqlite3_column_bytes(sqlite3_stmt*, int);
int sqlite3_finalize(sqlite3_stmt*);
int sqlite3_close(sqlite3*);
const char* sqlite3_errmsg(sqlite3*);
}
static constexpr int SQLITE_ROW = 100, SQLITE_OPEN_READONLY = 1;

namespace {
struct Message { int64_t t; std::string topic; std::vector<uint8_t> data; };
struct Topic { std::string type; bool latched; bool has_header; };

int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
const std::map<std::string, std::string>& input_topics() {
  static const std::map<std::string, std::string> m{
      {"/tf_static", "latched"}, {"/oak/calibration/factory", "latched"},
      {"/nomad/localization/status", ""}, {"/nomad/localization/odometry", ""},
      {"/scan", ""}, {"/point_cloud", ""}, {"/oak/depth/points", ""},
      {"/perception/semantic/class_ids", ""}, {"/zed/zed_node/left/camera_info", ""}};
  return m;
}
const std::vector<std::pair<std::string, std::string>>& output_topics(const std::string& prefix) {
  static std::vector<std::pair<std::string, std::string>> v;
  if (v.empty()) {
    for (auto& [name, type] : std::vector<std::pair<std::string, std::string>>{
             {"/navigation_costmap", "nav_msgs/msg/OccupancyGrid"},
             {"/navigation_local_costmap", "nav_msgs/msg/OccupancyGrid"},
             {"/camera_observation_support", "nav_msgs/msg/OccupancyGrid"},
             {"/planning_cost_layers", "nomad_interfaces/msg/PlanningCostLayers"},
             {"/perception/status", "nomad_interfaces/msg/ModuleStatus"},
             // 2026-11-13 mapper2 internal layers and status (absent topics are simply not recorded)
             {"/map2/height", "grid_map_msgs/msg/GridMap"},
             {"/map2/semantic", "grid_map_msgs/msg/GridMap"},
             {"/map2/status/height", "nomad_interfaces/msg/ModuleStatus"},
             {"/map2/status/semantic", "nomad_interfaces/msg/ModuleStatus"},
             {"/map2/block_reason", "nav_msgs/msg/OccupancyGrid"},
             // 2026-11-14 slope angle image (all three mappers publish it for the GUI slope panel)
             {"/semantic_validation/slope_deg", "sensor_msgs/msg/Image"}})
      v.emplace_back(prefix + name, type);
  }
  return v;
}
// CDR (little endian): 4-byte encapsulation, then std_msgs/Header.stamp {int32 sec, uint32 nanosec}.
void shift_stamp(std::vector<uint8_t>& d, int64_t offset) {
  if (d.size() < 12) return;
  int32_t sec; uint32_t nsec;
  std::memcpy(&sec, d.data() + 4, 4); std::memcpy(&nsec, d.data() + 8, 4);
  const int64_t t = int64_t(sec) * 1000000000LL + nsec;
  if (t <= 0) return;                       // static transforms stay at 0
  const int64_t s = t + offset;
  sec = int32_t(s / 1000000000LL); nsec = uint32_t(s % 1000000000LL);
  std::memcpy(d.data() + 4, &sec, 4); std::memcpy(d.data() + 8, &nsec, 4);
}
void write_record(std::ofstream& out, int64_t t, const std::string& topic, const uint8_t* p, uint32_t n) {
  const uint16_t tl = uint16_t(topic.size());
  out.write(reinterpret_cast<const char*>(&t), 8);
  out.write(reinterpret_cast<const char*>(&tl), 2);
  out.write(topic.data(), tl);
  out.write(reinterpret_cast<const char*>(&n), 4);
  out.write(reinterpret_cast<const char*>(p), n);
}
std::string arg(int argc, char** argv, const std::string& key, const std::string& fallback) {
  for (int i = 1; i + 1 < argc; ++i) if (key == argv[i]) return argv[i + 1];
  return fallback;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string bag = arg(argc, argv, "--bag", ""), out_path = arg(argc, argv, "--out", "");
  const std::string prefix = arg(argc, argv, "--output-prefix", "/nomad");
  const double lead_s = std::stod(arg(argc, argv, "--lead-s", "4")), tail_s = std::stod(arg(argc, argv, "--tail-s", "6"));
  if (bag.empty() || out_path.empty()) { std::fprintf(stderr, "usage: --bag X.db3 --out rec.bin [--output-prefix /nomad]\n"); return 2; }

  // ---- read bag
  sqlite3* db = nullptr;
  if (sqlite3_open_v2(bag.c_str(), &db, SQLITE_OPEN_READONLY, nullptr)) { std::fprintf(stderr, "open failed\n"); return 2; }
  std::map<long long, std::string> names; std::map<std::string, Topic> topics;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(db, "select id,name,type from topics", -1, &st, nullptr);
  while (sqlite3_step(st) == SQLITE_ROW) {
    const std::string name = reinterpret_cast<const char*>(sqlite3_column_text(st, 1));
    const std::string type = reinterpret_cast<const char*>(sqlite3_column_text(st, 2));
    auto it = input_topics().find(name);
    if (it == input_topics().end()) continue;
    names[sqlite3_column_int64(st, 0)] = name;
    topics[name] = {type, it->second == "latched", type != "tf2_msgs/msg/TFMessage" && type != "std_msgs/msg/String"};
  }
  sqlite3_finalize(st);
  std::vector<Message> msgs;
  sqlite3_prepare_v2(db, "select topic_id,timestamp,data from messages order by timestamp", -1, &st, nullptr);
  while (sqlite3_step(st) == SQLITE_ROW) {
    auto it = names.find(sqlite3_column_int64(st, 0));
    if (it == names.end()) continue;
    auto p = static_cast<const uint8_t*>(sqlite3_column_blob(st, 2));
    msgs.push_back({sqlite3_column_int64(st, 1), it->second, std::vector<uint8_t>(p, p + sqlite3_column_bytes(st, 2))});
  }
  sqlite3_finalize(st); sqlite3_close(db);
  if (topics.size() != input_topics().size()) { std::fprintf(stderr, "bag lacks some input topics (%zu)\n", topics.size()); return 2; }

  // ---- ROS
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("nomad_bag_shift_replay");
  std::map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> pubs;
  for (auto& [name, t] : topics) {
    rclcpp::QoS q = t.latched ? rclcpp::QoS(1).reliable().transient_local() : rclcpp::QoS(10).reliable();
    pubs[name] = node->create_generic_publisher(name, t.type, q);
  }
  std::ofstream out(out_path, std::ios::binary);
  std::mutex out_mutex;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subs;
  std::map<std::string, uint64_t> counts;
  for (auto& [name, type] : output_topics(prefix)) {
    subs.push_back(node->create_generic_subscription(name, type, rclcpp::QoS(50).reliable(),
        [&, name](std::shared_ptr<rclcpp::SerializedMessage> m) {
          const auto& r = m->get_rcl_serialized_message();
          std::lock_guard<std::mutex> lock(out_mutex);
          write_record(out, wall_ns(), name, r.buffer, uint32_t(r.buffer_length));
          ++counts[name];
        }));
  }
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&] { exec.spin(); });

  // The bag has no /tf. Pi5 fusion broadcasts odom->base_link with each odometry
  // message (same stamp and pose); rebuild exactly that from the shifted odometry.
  auto tf_pub = node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100).reliable());
  rclcpp::Serialization<nav_msgs::msg::Odometry> odom_serializer;
  auto publish = [&](Message& m, int64_t offset) {
    if (topics[m.topic].has_header) shift_stamp(m.data, offset);
    rclcpp::SerializedMessage s(m.data.size());
    auto& r = s.get_rcl_serialized_message();
    std::memcpy(r.buffer, m.data.data(), m.data.size());
    r.buffer_length = m.data.size();
    pubs[m.topic]->publish(s);
    if (m.topic == "/nomad/localization/odometry") {
      nav_msgs::msg::Odometry odom;
      odom_serializer.deserialize_message(&s, &odom);
      geometry_msgs::msg::TransformStamped t;
      t.header = odom.header;
      t.child_frame_id = odom.child_frame_id;
      t.transform.translation.x = odom.pose.pose.position.x;
      t.transform.translation.y = odom.pose.pose.position.y;
      t.transform.translation.z = odom.pose.pose.position.z;
      t.transform.rotation = odom.pose.pose.orientation;
      tf2_msgs::msg::TFMessage tf;
      tf.transforms.push_back(t);
      tf_pub->publish(tf);
    }
  };
  // Latched inputs first (static TF, OAK factory calibration), then wait for discovery.
  const int64_t bag_t0 = msgs.front().t, start = wall_ns() + int64_t(lead_s * 1e9);
  const int64_t offset = start - bag_t0;
  {
    std::lock_guard<std::mutex> lock(out_mutex);
    const std::string meta = "offset_ns=" + std::to_string(offset) + " bag_t0=" + std::to_string(bag_t0) + " bag=" + bag;
    write_record(out, wall_ns(), "#meta", reinterpret_cast<const uint8_t*>(meta.data()), uint32_t(meta.size()));
  }
  for (auto& m : msgs) if (topics[m.topic].latched) publish(m, offset);
  size_t sent = 0;
  for (auto& m : msgs) {
    if (!rclcpp::ok()) break;
    if (topics[m.topic].latched) continue;
    const int64_t due = m.t + offset;
    while (rclcpp::ok() && wall_ns() < due) std::this_thread::sleep_for(std::chrono::microseconds(500));
    publish(m, offset);
    ++sent;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(int64_t(tail_s * 1000)));
  exec.cancel(); spinner.join();
  {
    std::lock_guard<std::mutex> lock(out_mutex);
    out.flush();
  }
  std::printf("{\"sent\":%zu,\"offset_ns\":%lld", sent, static_cast<long long>(offset));
  for (auto& [k, v] : counts) std::printf(",\"%s\":%llu", k.c_str(), static_cast<unsigned long long>(v));
  std::printf("}\n");
  rclcpp::shutdown();
  return 0;
}
