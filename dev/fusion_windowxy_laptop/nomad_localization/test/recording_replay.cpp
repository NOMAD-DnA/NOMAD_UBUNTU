// Replays real VIO poses and GNSS fixes (CSV extracted from a GUI .nomad
// recording) into one fusion_node at the original pace, and records the
// node's primary and global odometry. PC test tool; not part of the vehicle.
// CSV rows:  V,t,x,y,z,qw,qx,qy,qz    G,t,lat,lon,alt,h_acc_m,solution,satellites,pdop
// Usage: recording_replay <in.csv> <out.csv>   (topics /replay/vio, /replay/fix, /replay/quality)
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nomad_interfaces/msg/gnss_quality.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using Odom = nav_msgs::msg::Odometry;
using Fix = sensor_msgs::msg::NavSatFix;
using Quality = nomad_interfaces::msg::GnssQuality;
using Diag = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;

struct Row { char kind; double t; double v[7]; };

int main(int argc, char **argv) {
  if (argc < 3) { std::fprintf(stderr, "usage: recording_replay <in.csv> <out.csv>\n"); return 2; }
  std::vector<Row> rows;
  {
    std::ifstream in(argv[1]);
    std::string line;
    while (std::getline(in, line)) {
      std::stringstream ss(line);
      std::string cell;
      Row r{};
      std::getline(ss, cell, ','); r.kind = cell.empty() ? '?' : cell[0];
      std::getline(ss, cell, ','); r.t = std::stod(cell);
      for (int k = 0; k < 7 && std::getline(ss, cell, ','); ++k) r.v[k] = std::stod(cell);
      rows.push_back(r);
    }
  }
  if (rows.empty()) { std::fprintf(stderr, "empty input\n"); return 2; }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("recording_replay");
  auto vio = node->create_publisher<Odom>("/replay/vio", rclcpp::SensorDataQoS());
  auto fix = node->create_publisher<Fix>("/replay/fix", rclcpp::SensorDataQoS());
  auto quality = node->create_publisher<Quality>("/replay/quality", rclcpp::SensorDataQoS());
  std::ofstream out(argv[2]);
  out.precision(15);
  out << "kind,t,x,y,z,qw,qx,qy,qz,mode\n";
  std::string mode = "?";
  auto status = node->create_subscription<Diag>("/fusion/status", 20, [&](Diag::ConstSharedPtr m) {
    for (const auto &kv : m->status.at(0).values) if (kv.key == "mode") mode = kv.value;
  });
  auto write = [&](const char *kind, const Odom &m) {
    const auto &p = m.pose.pose.position; const auto &q = m.pose.pose.orientation;
    out << kind << ',' << rclcpp::Time(m.header.stamp).seconds() << ',' << p.x << ',' << p.y << ',' << p.z << ','
        << q.w << ',' << q.x << ',' << q.y << ',' << q.z << ',' << mode << '\n';
  };
  auto primary = node->create_subscription<Odom>("/fusion/odometry", 50, [&](Odom::ConstSharedPtr m) { write("P", *m); });
  auto global = node->create_subscription<Odom>("/fusion/global_odometry", 50, [&](Odom::ConstSharedPtr m) { write("W", *m); });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  // Let the fusion node discover us first.
  const auto settle_end = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < settle_end) exec.spin_some(20ms);
  const double t0 = rows.front().t;
  const auto wall0 = std::chrono::steady_clock::now();
  const double ros0 = node->now().seconds();
  for (const auto &r : rows) {
    const auto due = wall0 + std::chrono::duration<double>(r.t - t0);
    while (std::chrono::steady_clock::now() < due) exec.spin_some(5ms);
    const rclcpp::Time stamp(static_cast<std::int64_t>((ros0 + (r.t - t0)) * 1e9), RCL_ROS_TIME);
    if (r.kind == 'V') {
      Odom m;
      m.header.stamp = stamp; m.header.frame_id = "world"; m.child_frame_id = "odom";
      m.pose.pose.position.x = r.v[0]; m.pose.pose.position.y = r.v[1]; m.pose.pose.position.z = r.v[2];
      m.pose.pose.orientation.w = r.v[3]; m.pose.pose.orientation.x = r.v[4];
      m.pose.pose.orientation.y = r.v[5]; m.pose.pose.orientation.z = r.v[6];
      vio->publish(m);
    } else if (r.kind == 'G') {
      Fix f;
      f.header.stamp = stamp; f.header.frame_id = "gnss_antenna";
      f.status.status = 0;
      f.latitude = r.v[0]; f.longitude = r.v[1]; f.altitude = r.v[2];
      const double h = r.v[3];
      f.position_covariance = {h * h, 0, 0, 0, h * h, 0, 0, 0, 4 * h * h};
      f.position_covariance_type = Fix::COVARIANCE_TYPE_APPROXIMATED;
      Quality q;
      q.header = f.header;
      q.solution_type = static_cast<std::uint8_t>(r.v[4]);
      q.satellites_used = static_cast<std::uint16_t>(r.v[5]);
      q.pdop = r.v[6];
      q.valid_fields = Quality::SOLUTION_VALID | Quality::SATELLITES_VALID | Quality::PDOP_VALID;
      q.correction_age_s = std::numeric_limits<double>::quiet_NaN();
      quality->publish(q);
      fix->publish(f);
    }
  }
  const auto tail_end = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < tail_end) exec.spin_some(20ms);
  rclcpp::shutdown();
  std::printf("replayed %zu rows over %.1f s\n", rows.size(), rows.back().t - t0);
  return 0;
}
