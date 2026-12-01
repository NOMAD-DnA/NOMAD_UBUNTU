// Synthetic transport/lifecycle checks; these are not sensor accuracy tests.
// Run one fresh fusion_node with the matching test/config YAML per scenario.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Odom = nav_msgs::msg::Odometry;
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;
constexpr double kLat = 37.0;
constexpr double kLon = 127.0;
constexpr double kEarth = 6378137.0;

static std::string quote(const std::string &value) {
  std::ostringstream out;
  out << '"';
  for (char c : value) {
    if (c == '"' || c == '\\') out << '\\';
    if (c == '\n') out << "\\n";
    else out << c;
  }
  out << '"';
  return out.str();
}

static double yaw(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                   1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
static double angleDifference(double a, double b) {
  return std::atan2(std::sin(a - b), std::cos(a - b));
}
static double distance(const Odom &a, const Odom &b) {
  const auto &x = a.pose.pose.position;
  const auto &y = b.pose.pose.position;
  return std::sqrt(std::pow(x.x - y.x, 2) + std::pow(x.y - y.y, 2) +
                   std::pow(x.z - y.z, 2));
}

struct Options {
  std::string scenario = "lifecycle";
  std::string prefix;
  std::string odom_topic = "/fusion/odometry";
  std::string status_topic = "/fusion/status";
  std::string epoch_topic = "/fusion/vio_epoch";
  std::string restart_service = "/fusion/restart_vio";
  std::string result_path;
};
struct Observation {
  double t = 0;
  Odom odom;
  bool have_odom = false;
  std::map<std::string, std::string> values;
  std::string mode;
};
struct Check {
  std::string name;
  bool passed;
  std::string detail;
};

class FusionScenario final : public rclcpp::Node {
 public:
  explicit FusionScenario(Options options)
      : Node("fusion_scenario_probe"), options_(std::move(options)),
        started_(Clock::now()) {
    if (options_.prefix.empty()) options_.prefix = "/synthetic/" + options_.scenario;
    if (options_.scenario == "lifecycle") duration_ = 16.0;
    else if (options_.scenario == "rejection") duration_ = 6.5;
    else if (options_.scenario == "late_gnss" || options_.scenario == "gnss_correction") duration_ = 6.0;
    else if (options_.scenario == "low_rate_vio") duration_ = 5.0;
    else if (options_.scenario == "corrected_fallback") duration_ = 6.2;
    else if (options_.scenario == "vio_only" || options_.scenario == "initial_zero" ||
             options_.scenario == "initial_raw_yaw" || options_.scenario == "initial_mag" ||
             options_.scenario == "gnss_only")
      duration_ = 3.8;
    else throw std::invalid_argument("unknown scenario: " + options_.scenario);
    const auto qos = rclcpp::SensorDataQoS();
    vio_pub_ = create_publisher<Odom>(options_.prefix + "/vio", qos);
    gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(options_.prefix + "/fix", qos);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(options_.prefix + "/imu", qos);
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>(options_.prefix + "/mag", qos);
    epoch_pub_ = create_publisher<std_msgs::msg::UInt32>(
        options_.epoch_topic, rclcpp::QoS(1).transient_local());
    odom_sub_ = create_subscription<Odom>(options_.odom_topic, rclcpp::QoS(100),
        [this](Odom::ConstSharedPtr msg) { onOdom(*msg); });
    if (options_.scenario == "gnss_correction") {
      raw_local_sub_ = create_subscription<Odom>("/fusion/local_odometry", rclcpp::QoS(100),
          [this](Odom::ConstSharedPtr msg) {
            ++raw_local_samples_;
            const auto &p = msg->pose.pose.position;
            const auto &q = msg->pose.pose.orientation;
            const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
            if (msg->header.frame_id != "fusion_vio_odom" ||
                msg->child_frame_id != "oak_imu_frame" ||
                !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-5)
              ++raw_local_contract_violations_;
          });
    }
    status_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        options_.status_topic, rclcpp::QoS(100),
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          for (const auto &status : msg->status) {
            if (status.name != "fusion" && msg->status.size() != 1) continue;
            latest_.values.clear();
            for (const auto &value : status.values) latest_.values[value.key] = value.value;
            auto it = latest_.values.find("mode");
            latest_.mode = it == latest_.values.end() ? status.message : it->second;
            latest_.t = elapsed();
            observations_.push_back(latest_);
          }
        });
    restart_spy_ = create_service<std_srvs::srv::Trigger>(options_.restart_service,
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          ++restart_calls_;
          response->success = false;
          response->message = "synthetic probe: restart was not authorized";
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { tick(); });
  }

  bool done() const { return finished_; }
  int finish() {
    if (!finished_) evaluate();
    int failures = 0;
    for (const auto &check : checks_) if (!check.passed) ++failures;
    std::ostringstream out;
    out << std::setprecision(10)
        << "{\"scenario\":" << quote(options_.scenario)
        << ",\"synthetic_only\":true,\"physical_accuracy_validated\":false"
        << ",\"passed\":" << (failures ? "false" : "true")
        << ",\"duration_s\":" << elapsed()
        << ",\"input_prefix\":" << quote(options_.prefix)
        << ",\"odom_samples\":" << odoms_.size()
        << ",\"raw_local_samples\":" << raw_local_samples_
        << ",\"status_samples\":" << observations_.size()
        << ",\"maxinterarrivalgap_s\":" << max_interarrival_gap_
        << ",\"interarrival_gap_soft_ceiling_s\":0.15"
        << ",\"restart_service_calls\":" << restart_calls_
        << ",\"checks\":[";
    bool first = true;
    for (const auto &check : checks_) {
      if (!first) out << ',';
      first = false;
      out << "{\"name\":" << quote(check.name)
          << ",\"passed\":" << (check.passed ? "true" : "false")
          << ",\"detail\":" << quote(check.detail) << '}';
    }
    out << "]}";
    std::cout << out.str() << std::endl;
    if (!options_.result_path.empty()) {
      std::ofstream file(options_.result_path);
      if (!file) throw std::runtime_error("cannot create result: " + options_.result_path);
      file << out.str() << '\n';
    }
    return failures ? 1 : 0;
  }

 private:
  double elapsed() const {
    return std::chrono::duration<double>(Clock::now() - started_).count();
  }
  builtin_interfaces::msg::Time stamp(double offset = 0) const {
    return rclcpp::Time(now().nanoseconds() + static_cast<int64_t>(offset * 1e9));
  }
  void publishVio(double x, double y = 0, double heading = 0,
                  double time_offset = 0, bool invalid = false) {
    Odom msg;
    msg.header.stamp = stamp(time_offset);
    msg.header.frame_id = "synthetic_vio_world";
    msg.child_frame_id = "synthetic_imu";
    msg.pose.pose.position.x = invalid ? std::numeric_limits<double>::quiet_NaN() : x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(heading / 2.0);
    msg.pose.pose.orientation.w = std::cos(heading / 2.0);
    for (int k = 0; k < 6; ++k) msg.pose.covariance[7 * k] = 0.01;
    vio_pub_->publish(msg);
  }
  void publishFix(double east, double north = 0, double time_offset = 0,
                  bool invalid = false) {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = stamp(time_offset);
    msg.header.frame_id = "synthetic_gnss";
    msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    // Small ENU offsets, no claims about long-distance geodetic precision.
    msg.latitude = invalid ? std::numeric_limits<double>::quiet_NaN()
                           : kLat + north / kEarth * 180.0 / kPi;
    msg.longitude = kLon + east / (kEarth * std::cos(kLat * kPi / 180.0)) * 180.0 / kPi;
    msg.altitude = 0;
    msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    msg.position_covariance[0] = msg.position_covariance[4] = 0.01;
    msg.position_covariance[8] = 0.04;
    gps_pub_->publish(msg);
  }
  void publishHeading(double heading, double rate, bool mag) {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp();
    imu.header.frame_id = "synthetic_imu";
    imu.orientation_covariance[0] = -1;
    imu.angular_velocity.z = rate;  // radians per second, not degrees.
    imu.linear_acceleration.z = 9.80665;
    imu_pub_->publish(imu);
    if (mag && ticks_ % 5 == 0) {
      sensor_msgs::msg::MagneticField field;
      field.header = imu.header;
      // B_ENU=(0,50uT,-10uT), transformed into a level body at yaw heading.
      field.magnetic_field.x = 50e-6 * std::sin(heading);
      field.magnetic_field.y = 50e-6 * std::cos(heading);
      field.magnetic_field.z = -10e-6;
      mag_pub_->publish(field);
    }
  }
  void onOdom(const Odom &msg) {
    latest_.odom = msg;
    latest_.have_odom = true;
    const auto &p = msg.pose.pose.position;
    const auto &q = msg.pose.pose.orientation;
    if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
          std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)))
      ++nonfinite_outputs_;
    if (msg.header.frame_id != "fusion_odom" || msg.child_frame_id != "oak_imu_frame")
      ++frame_contract_violations_;
    const double qnorm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(qnorm) || std::abs(qnorm - 1.0) > 1e-5)
      ++quaternion_contract_violations_;
    odoms_.push_back({elapsed(), msg});
  }
  void tick() {
    const double t = elapsed();
    ++ticks_;
    const bool vio_tick = ticks_ % 5 == 0;   // 10Hz pose input.
    const bool gps_tick = ticks_ % 10 == 0; // 5Hz GNSS input.
    if (t < 0.5) return;                   // DDS discovery warm-up.
    if (t >= duration_) { evaluate(); finished_ = true; return; }
    const auto &scenario = options_.scenario;
    if (scenario == "lifecycle") {
      double x = 0.4 * std::max(0.0, t - 0.8);
      const double turn_time = std::clamp(t - 6.2, 0.0, 1.8);
      const double heading = 0.35 * turn_time;
      if (t < 12.5) publishHeading(heading, (t >= 6.2 && t < 8.0) ? 0.35 : 0.0, true);
      if (vio_tick && t >= 0.8 && t < 6.0) publishVio(x);
      if (gps_tick && t >= 3.0 && t < 12.5) publishFix(x);
      if (!epoch_sent_ && t >= 9.0) {
        std_msgs::msg::UInt32 epoch;
        epoch.data = 1;
        epoch_pub_->publish(epoch);
        epoch_sent_ = true;
      }
      if (vio_tick && t >= 9.1 && t < 12.5)
        publishVio(0.4 * (t - 9.1), 0, heading);
    } else if (scenario == "initial_mag") {
      publishHeading(kPi / 4.0, 0, true);
      if (vio_tick && t >= 1.2) publishVio(0);
    } else if (scenario == "initial_zero" || scenario == "vio_only") {
      if (vio_tick && t >= 0.8) publishVio(0.3 * (t - 0.8));
    } else if (scenario == "initial_raw_yaw") {
      // Raw estimator coordinates have an arbitrary nonzero initial yaw.
      const double heading = 1.1;
      if (vio_tick && t >= 0.8)
        publishVio(0.3 * (t - 0.8) * std::cos(heading),
                   0.3 * (t - 0.8) * std::sin(heading), heading);
    } else if (scenario == "low_rate_vio") {
      // 2 metres per one-second measurement interval is a normal 2m/s motion.
      // Clipping its true dt to 0.3s must not reject or shrink this displacement.
      if (ticks_ % 50 == 0 && t >= 0.8) publishVio(2.0 * (t - 0.8));
    } else if (scenario == "gnss_only") {
      // Deliberately far from the configured geodetic datum: the primary
      // output still begins at local zero, rather than ENU (123,-85) metres.
      if (gps_tick) publishFix(123.0 + 0.2 * (t - 0.5), -85.0);
    } else if (scenario == "late_gnss") {
      if (vio_tick && t >= 0.8) publishVio(0.4 * (t - 0.8));
      if (gps_tick && t >= 2.5) publishFix(500.0 + 0.4 * (t - 0.8), -100.0);
    } else if (scenario == "gnss_correction") {
      // A controlled VIO scale error. A primary output that merely republishes
      // raw VIO local poses will follow 0.5 m/s and must fail this scenario.
      if (vio_tick && t >= 0.8) publishVio(0.5 * (t - 0.8));
      if (gps_tick && t >= 0.8) publishFix(0.25 * (t - 0.8));
    } else if (scenario == "corrected_fallback") {
      // GNSS rotates the originally arbitrary VIO world into a different yaw.
      // Once VIO stops, the zero-rate gyro must continue the corrected attitude.
      const double corrected_yaw = 0.55;
      publishHeading(corrected_yaw, 0, false);
      const double travel = 0.4 * std::max(0.0, t - 0.8);
      if (vio_tick && t >= 0.8 && t < 4.2) publishVio(travel);
      if (gps_tick && t >= 0.8)
        publishFix(travel * std::cos(corrected_yaw), travel * std::sin(corrected_yaw));
    } else if (scenario == "rejection") {
      if (t < 2.0) {
        if (vio_tick) publishVio(0);
        if (gps_tick) publishFix(0);
      } else {
        const double offset = t < 3.0 ? -5.0 : (t < 4.0 ? 5.0 : 0.0);
        if (vio_tick) publishVio(0, 0, 0, offset, t >= 4.0);
        if (gps_tick) publishFix(0, 0, offset, t >= 4.0);
      }
    }
  }
  const Observation *at(double t) const {
    const Observation *best = nullptr;
    for (const auto &item : observations_) if (item.t <= t) best = &item;
    return best;
  }
  static std::string value(const Observation *item, const std::string &key) {
    if (!item) return "<missing status>";
    auto found = item->values.find(key);
    return found == item->values.end() ? "<missing key>" : found->second;
  }
  static bool truth(const Observation *item, const std::string &key) {
    const auto text = value(item, key);
    return text == "true" || text == "1";
  }
  static int count(const Observation *item, const std::string &key) {
    try { return std::stoi(value(item, key)); } catch (...) { return -1; }
  }
  void check(const std::string &name, bool passed, const std::string &detail) {
    checks_.push_back({name, passed, detail});
  }
  void expectMode(double t, const std::string &mode) {
    const auto item = at(t);
    check("mode_at_" + std::to_string(t), item && item->mode == mode,
          "expected=" + mode + ", observed=" + (item ? item->mode : "<missing>"));
  }
  void expectValid(double t, bool position, bool orientation) {
    const auto item = at(t);
    check("validity_at_" + std::to_string(t),
          item && item->values.count("position_valid") &&
          item->values.count("orientation_valid") &&
          truth(item, "position_valid") == position &&
          truth(item, "orientation_valid") == orientation,
          "position=" + value(item, "position_valid") +
          ", orientation=" + value(item, "orientation_valid"));
  }
  void evaluate() {
    if (evaluated_) return;
    evaluated_ = true;
    check("status_received", observations_.size() >= 10,
          "samples=" + std::to_string(observations_.size()));
    check("finite_output", nonfinite_outputs_ == 0,
          "nonfinite_samples=" + std::to_string(nonfinite_outputs_));
    check("same_local_frame_in_every_mode", frame_contract_violations_ == 0 && !odoms_.empty(),
          "expected frame_id=fusion_odom, child_frame_id=oak_imu_frame; violations=" +
          std::to_string(frame_contract_violations_));
    check("unit_output_quaternion", quaternion_contract_violations_ == 0 && !odoms_.empty(),
          "unit norm tolerance=1e-5; violations=" + std::to_string(quaternion_contract_violations_));
    check("no_automatic_restart", restart_calls_ == 0,
          "restart_service_calls=" + std::to_string(restart_calls_));
    const auto last = at(duration_);
    const auto first_steady = std::find_if(odoms_.begin(), odoms_.end(),
        [](const auto &item) { return item.first >= 1.0; });
    for (size_t i = 1; i < odoms_.size(); ++i)
      if (odoms_[i-1].first >= 1.0)
        max_interarrival_gap_ = std::max(max_interarrival_gap_, odoms_[i].first - odoms_[i-1].first);
    double rate = 0;
    if (first_steady != odoms_.end() && std::distance(first_steady, odoms_.end()) > 1)
      rate = (std::distance(first_steady, odoms_.end()) - 1) /
             (odoms_.back().first - first_steady->first);
    check("fixed_20hz_output", rate >= 16.0 && rate <= 25.0,
          "arrival_hz=" + std::to_string(rate) + "; synthetic input VIO=" +
          (options_.scenario == "low_rate_vio" ? std::string("1Hz") : std::string("10Hz")) +
          ", GNSS=5Hz where enabled");
    check("output_interarrival_soft_ceiling", !odoms_.empty() && max_interarrival_gap_ <= 0.15,
          "max_gap_s=" + std::to_string(max_interarrival_gap_) + "; soft ceiling=0.15s after discovery warm-up");
    const auto &scenario = options_.scenario;
    if (scenario == "lifecycle") {
      expectMode(2.5, "VIO_ONLY");
      expectValid(2.5, true, true);
      expectMode(5.7, "FUSED");
      check("optimizer_solved", count(at(5.7), "solves") > 0,
            "solves=" + value(at(5.7), "solves"));
      expectMode(8.7, "GNSS_HEADING");
      expectValid(8.7, true, true);
      const auto before = at(6.1);
      const auto after = at(8.7);
      double rotation = before && after && before->have_odom && after->have_odom
          ? std::abs(angleDifference(yaw(after->odom.pose.pose.orientation),
                                     yaw(before->odom.pose.pose.orientation))) : 0;
      check("heading_changes_after_vio_loss", rotation > 0.25,
            "yaw_change_rad=" + std::to_string(rotation));
      expectMode(11.9, "FUSED");
      check("fresh_epoch_accepted", count(at(11.9), "epoch") >= 1,
            "epoch=" + value(at(11.9), "epoch"));
      double recovery_jump = 0;
      for (size_t i = 1; i < odoms_.size(); ++i)
        if (odoms_[i].first >= 8.8 && odoms_[i].first <= 9.8)
          recovery_jump = std::max(recovery_jump, distance(odoms_[i].second, odoms_[i-1].second));
      check("epoch_origin_is_reanchored", recovery_jump < 0.75,
            "largest_output_step_around_epoch_m=" + std::to_string(recovery_jump));
      expectMode(15.2, "NO_POSITION");
      expectValid(15.2, false, false);
    } else if (scenario == "initial_mag") {
      expectMode(3.2, "VIO_ONLY");
      expectValid(3.2, true, true);
      const auto item = at(3.2);
      double error = item && item->have_odom
          ? std::abs(angleDifference(yaw(item->odom.pose.pose.orientation), kPi / 4.0)) : kPi;
      check("mag_initial_yaw", error < 0.15,
            "target_rad=0.7853981634, absolute_error_rad=" + std::to_string(error));
      check("mag_provides_global_heading", truth(item, "global_heading_valid"),
            "global_heading_valid=" + value(item, "global_heading_valid"));
    } else if (scenario == "initial_zero" || scenario == "vio_only" || scenario == "initial_raw_yaw") {
      expectMode(3.2, "VIO_ONLY");
      expectValid(3.2, true, true);
      const auto item = at(3.2);
      const double heading = item && item->have_odom ? yaw(item->odom.pose.pose.orientation) : kPi;
      check("zero_initial_yaw_without_mag", std::abs(heading) < 0.1,
            "yaw_rad=" + std::to_string(heading));
      check("zero_yaw_is_only_a_local_reference", item &&
            item->values.count("global_heading_valid") && !truth(item, "global_heading_valid"),
            "global_heading_valid=" + value(item, "global_heading_valid"));
      check("no_gnss_required_for_position", item && item->have_odom &&
            item->odom.pose.pose.position.x > 0.35,
            "local VIO motion must publish before any GNSS");
    } else if (scenario == "low_rate_vio") {
      expectMode(4.7, "VIO_ONLY");
      expectValid(4.7, true, true);
      const auto item = at(4.7);
      const double x = item && item->have_odom ? item->odom.pose.pose.position.x : -1;
      check("one_hz_vio_preserves_true_interval_motion", x > 5.5 && x < 6.5,
            "expected ~6m between first input at1s and latest input at4s; local_x_m=" + std::to_string(x));
      check("one_hz_vio_is_not_speed_rejected", count(item, "rejected_vio") == 0,
            "rejected_vio=" + value(item, "rejected_vio"));
    } else if (scenario == "gnss_only") {
      expectMode(3.2, "GNSS_ONLY");
      expectValid(3.2, true, false);
      check("heading_not_invented_from_stationary_fix", !truth(last, "orientation_valid"),
            "orientation_valid=" + value(last, "orientation_valid"));
      const Observation *first_position = nullptr;
      for (const auto &item : observations_)
        if (item.have_odom && truth(&item, "position_valid")) { first_position = &item; break; }
      double first_norm = std::numeric_limits<double>::infinity();
      if (first_position) {
        const auto &p = first_position->odom.pose.pose.position;
        first_norm = std::sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
      }
      check("first_gnss_fix_starts_at_local_zero", first_norm < 0.1,
            "first_position_norm_m=" + std::to_string(first_norm) +
            "; GNSS fix is deliberately offset from datum by (123,-85)m");
      const auto moving = at(3.2);
      const double x = moving && moving->have_odom ? moving->odom.pose.pose.position.x : -1;
      const double y = moving && moving->have_odom ? moving->odom.pose.pose.position.y : -1;
      check("gnss_local_output_uses_metres", x > 0.25 && x < 0.85 && std::abs(y) < 0.15,
            "after ~2.6s at 0.2m/s, local x_m=" + std::to_string(x) +
            ", y_m=" + std::to_string(y));
    } else if (scenario == "late_gnss") {
      expectMode(2.2, "VIO_ONLY");
      expectValid(2.2, true, true);
      expectMode(5.5, "FUSED");
      check("late_gnss_optimized", count(last, "solves") > 0,
            "solves=" + value(last, "solves"));
      const auto before = at(2.3);
      const auto after = at(3.1);
      const double old_x = before && before->have_odom ? before->odom.pose.pose.position.x : -1;
      const double new_x = after && after->have_odom ? after->odom.pose.pose.position.x : -1;
      double arrival_step = 0;
      for (size_t i = 1; i < odoms_.size(); ++i)
        if (odoms_[i].first >= 2.4 && odoms_[i].first <= 3.4)
          arrival_step = std::max(arrival_step, distance(odoms_[i].second, odoms_[i-1].second));
      check("late_gnss_preserves_local_origin", old_x > 0.35 && new_x > old_x - 0.15 &&
            new_x < old_x + 0.9 && arrival_step < 0.75,
            "before_x_m=" + std::to_string(old_x) + ", after_x_m=" +
            std::to_string(new_x) + ", largest_arrival_step_m=" + std::to_string(arrival_step) +
            "; GNSS fix is offset from datum by (500,-100)m");
    } else if (scenario == "gnss_correction") {
      expectMode(5.5, "FUSED");
      expectValid(5.5, true, true);
      const auto item = at(5.5);
      const double actual = item && item->have_odom ? item->odom.pose.pose.position.x : -1;
      const double raw_vio = 0.5 * (5.5 - 0.8);
      const double gnss_local = 0.25 * (5.5 - 0.8);
      const bool corrected = actual > 0.35 && actual < raw_vio - 0.15 &&
          std::abs(actual - gnss_local) < 0.8 * std::abs(raw_vio - gnss_local);
      check("gnss_correction_reaches_primary_local_output", corrected,
            "primary_x_m=" + std::to_string(actual) + ", raw_vio_x_m=" +
            std::to_string(raw_vio) + ", approximate_gnss_local_x_m=" + std::to_string(gnss_local));
      check("correction_was_optimized", count(item, "solves") > 0,
            "solves=" + value(item, "solves"));
      check("raw_vio_local_output_has_its_own_frame",
            raw_local_samples_ >= 10 && raw_local_contract_violations_ == 0,
            "expected frame_id=fusion_vio_odom, child_frame_id=oak_imu_frame, finite position and unit quaternion; samples=" +
            std::to_string(raw_local_samples_) + ", violations=" + std::to_string(raw_local_contract_violations_));
    } else if (scenario == "corrected_fallback") {
      expectMode(4.0, "FUSED");
      expectMode(5.5, "GNSS_HEADING");
      expectValid(5.5, true, true);
      const auto before = at(4.0);
      const auto after = at(5.5);
      const double before_yaw = before && before->have_odom ? yaw(before->odom.pose.pose.orientation) : 10;
      const double after_yaw = after && after->have_odom ? yaw(after->odom.pose.pose.orientation) : -10;
      check("gnss_yaw_correction_exists_before_failure", count(before, "solves") > 0 &&
            std::abs(angleDifference(before_yaw, 0.55)) < 0.2,
            "expected_yaw_rad=0.55, fused_yaw_rad=" + std::to_string(before_yaw));
      check("corrected_yaw_is_continuous_across_vio_failure",
            std::abs(angleDifference(after_yaw, before_yaw)) < 0.15,
            "before_rad=" + std::to_string(before_yaw) + ", after_rad=" + std::to_string(after_yaw));
    } else if (scenario == "rejection") {
      const std::array<std::pair<double, const char *>, 3> phases = {{{2.8, "stale"}, {3.8, "future"}, {5.8, "nan"}}};
      const Observation *previous = at(1.8);
      for (const auto &phase : phases) {
        const auto item = at(phase.first);
        for (const auto &key : {"rejected_gps", "rejected_vio"}) {
          const int old_count = count(previous, key), new_count = count(item, key);
          check(std::string(phase.second) + "_" + key,
                old_count >= 0 && new_count > old_count,
                "before=" + std::to_string(old_count) + ", after=" + std::to_string(new_count));
        }
        previous = item;
      }
      expectMode(5.8, "NO_POSITION");
      expectValid(5.8, false, false);
    }
  }

  Options options_;
  Clock::time_point started_;
  double duration_ = 0;
  double max_interarrival_gap_ = 0;
  uint64_t ticks_ = 0;
  bool finished_ = false, evaluated_ = false, epoch_sent_ = false;
  int restart_calls_ = 0, nonfinite_outputs_ = 0;
  int frame_contract_violations_ = 0, quaternion_contract_violations_ = 0;
  int raw_local_samples_ = 0, raw_local_contract_violations_ = 0;
  Observation latest_;
  std::vector<Observation> observations_;
  std::vector<std::pair<double, Odom>> odoms_;
  std::vector<Check> checks_;
  rclcpp::Publisher<Odom>::SharedPtr vio_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr epoch_pub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Odom>::SharedPtr raw_local_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr restart_spy_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    Options options;
    auto args = rclcpp::remove_ros_arguments(argc, argv);
    for (size_t i = 1; i < args.size(); ++i) {
      const std::string key = args[i];
      if (key == "--help") {
        std::cout << "fusion_scenario --scenario lifecycle|vio_only|initial_zero|initial_raw_yaw|initial_mag|gnss_only|late_gnss|gnss_correction|low_rate_vio|corrected_fallback|rejection "
                     "[--prefix /synthetic/name] [--result file.json] "
                     "[--odom-topic topic] [--status-topic topic] "
                     "[--epoch-topic topic] [--restart-service name]\n";
        rclcpp::shutdown();
        return 0;
      }
      if (i + 1 >= args.size()) throw std::invalid_argument("value required for " + key);
      const std::string value = args[++i];
      if (key == "--scenario") options.scenario = value;
      else if (key == "--prefix") options.prefix = value;
      else if (key == "--result") options.result_path = value;
      else if (key == "--odom-topic") options.odom_topic = value;
      else if (key == "--status-topic") options.status_topic = value;
      else if (key == "--epoch-topic") options.epoch_topic = value;
      else if (key == "--restart-service") options.restart_service = value;
      else throw std::invalid_argument("unknown argument: " + key);
    }
    auto node = std::make_shared<FusionScenario>(options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->done())
      executor.spin_once(std::chrono::milliseconds(50));
    const int result = node->finish();
    rclcpp::shutdown();
    return result;
  } catch (const std::exception &error) {
    std::cerr << "fusion_scenario: " << error.what() << '\n';
    rclcpp::shutdown();
    return 2;
  }
}
