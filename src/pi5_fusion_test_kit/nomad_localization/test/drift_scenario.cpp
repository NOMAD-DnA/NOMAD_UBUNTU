// Synthetic end-to-end check of gnss_fusion_mode: drift_correction.
// Run against one fresh fusion_node started with test/config/gnss_drift.yaml.
// Phases: A standstill with wandering GNSS, B 40 m straight drive (VIO heading
// off by 10 deg), C GNSS jumps 20 m east and stays, D standstill again.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nomad_interfaces/msg/gnss_quality.hpp>
#include <nomad_gnss_msgs/msg/gnss_signal_quality.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <string>

using Odom = nav_msgs::msg::Odometry;
using Fix = sensor_msgs::msg::NavSatFix;
using Quality = nomad_interfaces::msg::GnssQuality;
using Signal = nomad_gnss_msgs::msg::GnssSignalQuality;
using Diag = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTrueYaw = 10.0 * kPi / 180.0;  // ENU = R(10 deg) * VIO

static double yaw_of(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class Driver : public rclcpp::Node {
 public:
  Driver() : Node("drift_scenario"), rng_(11) {
    vio_ = create_publisher<Odom>("/synthetic/drift/vio", rclcpp::SensorDataQoS());
    fix_ = create_publisher<Fix>("/synthetic/drift/fix", rclcpp::SensorDataQoS());
    quality_ = create_publisher<Quality>("/synthetic/drift/quality", rclcpp::SensorDataQoS());
    signal_ = create_publisher<Signal>("/synthetic/drift/signal", rclcpp::SensorDataQoS());
    global_sub_ = create_subscription<Odom>("/fusion/global_odometry", 20, [this](Odom::ConstSharedPtr m) { global = *m; ++globals; });
    primary_sub_ = create_subscription<Odom>("/fusion/odometry", 20, [this](Odom::ConstSharedPtr m) { primary = *m; ++primaries; });
    status_sub_ = create_subscription<Diag>("/fusion/status", 20, [this](Diag::ConstSharedPtr m) {
      for (const auto &kv : m->status.at(0).values) status[kv.key] = kv.value;
    });
    vio_timer_ = create_wall_timer(100ms, [this] { tick_vio(); });
    gnss_timer_ = create_wall_timer(1000ms, [this] { tick_gnss(); });
  }
  double speed = 0.0;              // m/s along VIO x
  double gnss_offset_east = 0.0;   // injected GNSS bias
  double s = 0.0;                  // distance along VIO x
  Odom global, primary;
  int globals = 0, primaries = 0;
  std::map<std::string, std::string> status;
  double truth_e() const { return std::cos(kTrueYaw) * s; }
  double truth_n() const { return std::sin(kTrueYaw) * s; }

 private:
  void tick_vio() {
    s += speed * 0.1;
    Odom m;
    m.header.stamp = now(); m.header.frame_id = "world"; m.child_frame_id = "odom";
    m.pose.pose.position.x = s;
    m.pose.pose.orientation.w = 1.0;
    vio_->publish(m);
  }
  void tick_gnss() {
    std::normal_distribution<double> n(0.0, 1.0);
    walk_e_ = 0.95 * walk_e_ + 0.25 * n(rng_);  // bounded slowly wandering error (~0.8 m)
    walk_n_ = 0.95 * walk_n_ + 0.25 * n(rng_);
    const double e = truth_e() + walk_e_ + 0.5 * n(rng_) + gnss_offset_east;
    const double nn = truth_n() + walk_n_ + 0.5 * n(rng_);
    const auto stamp = now();
    Fix f;
    f.header.stamp = stamp; f.header.frame_id = "gnss_antenna";
    f.status.status = 0;
    f.latitude = 37.0 + nn / 6378137.0 * 180.0 / kPi;
    f.longitude = 127.0 + e / (6378137.0 * std::cos(37.0 * kPi / 180.0)) * 180.0 / kPi;
    f.altitude = 2.0 * n(rng_);  // noisy altitude must not move z
    f.position_covariance = {1.0, 0, 0, 0, 1.0, 0, 0, 0, 4.0};
    f.position_covariance_type = Fix::COVARIANCE_TYPE_APPROXIMATED;
    Quality q;
    q.header = f.header; q.solution_type = Quality::SINGLE; q.satellites_used = 14; q.pdop = 1.2;
    q.valid_fields = Quality::SOLUTION_VALID | Quality::SATELLITES_VALID | Quality::PDOP_VALID;
    q.correction_age_s = std::numeric_limits<double>::quiet_NaN();
    Signal g;
    g.header = f.header;
    g.valid_fields = Signal::PVT_VALID | Signal::DOP_VALID | Signal::SATELLITES_VALID;
    g.hdop = 0.8f; g.used_cn0_ge_35 = 11; g.used_cn0_mean_top4 = 46.f; g.used_cn0_median = 40.f;
    g.constellations_used = 4; g.used_low_elevation = 2; g.used_high_elev_weak = 0; g.used_pr_residual_rms_m = 1.5f;
    g.sat_used.assign(14, true);
    quality_->publish(q); signal_->publish(g); fix_->publish(f);
  }
  std::mt19937 rng_;
  double walk_e_ = 0, walk_n_ = 0;
  rclcpp::Publisher<Odom>::SharedPtr vio_;
  rclcpp::Publisher<Fix>::SharedPtr fix_;
  rclcpp::Publisher<Quality>::SharedPtr quality_;
  rclcpp::Publisher<Signal>::SharedPtr signal_;
  rclcpp::Subscription<Odom>::SharedPtr global_sub_, primary_sub_;
  rclcpp::Subscription<Diag>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr vio_timer_, gnss_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Driver>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  int failed = 0;
  auto check = [&](const std::string &name, bool ok, double value = std::numeric_limits<double>::quiet_NaN()) {
    std::printf("%s %s", ok ? "PASS" : "FAIL", name.c_str());
    if (std::isfinite(value)) std::printf("  [%.3f]", value);
    std::printf("\n"); std::fflush(stdout);
    if (!ok) ++failed;
  };
  // Spin for s seconds and track the worst value of f() over that time.
  auto spin_track = [&](double seconds, const std::function<void()> &every) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) { exec.spin_some(20ms); every(); }
  };
  auto gxy = [&] { return std::make_pair(node->global.pose.pose.position.x, node->global.pose.pose.position.y); };
  auto pxyz = [&] { const auto &p = node->primary.pose.pose.position; return std::array<double, 3>{p.x, p.y, p.z}; };

  // A: standstill, GNSS wandering.
  spin_track(4.0, [] {});
  check("0 outputs and drift mode active", node->globals > 0 && node->status["gnss_fusion_mode"] == "drift_correction");
  auto p0 = pxyz();
  double wander = 0;
  spin_track(15.0, [&] { const auto p = pxyz(); wander = std::max(wander, std::hypot(p[0] - p0[0], p[1] - p0[1])); });
  check("A1 standstill 15 s: output does not follow wandering GNSS (< 2 cm)", wander < 0.02, wander);
  check("A2 standstill adds no drift pairs", std::atoi(node->status["drift_pairs"].c_str()) <= 1);

  // B: drive ~110 m at 2 m/s. VIO heading is 10 deg off from ENU.
  node->speed = 2.0;
  double z_max = 0, max_step = 0, err_at_settle = -1;
  auto last = pxyz();
  spin_track(55.0, [&] {
    const auto p = pxyz();
    if (err_at_settle < 0 && node->status["drift_settled"] == "true")
      err_at_settle = std::hypot(node->global.pose.pose.position.x - node->truth_e(), node->global.pose.pose.position.y - node->truth_n());
    z_max = std::max(z_max, std::abs(p[2] - p0[2]));
    max_step = std::max(max_step, std::hypot(p[0] - last[0], p[1] - last[1]));
    last = p;
  });
  const auto g = gxy();
  const double err_b = std::hypot(g.first - node->truth_e(), g.second - node->truth_n());
  const double heading_err = std::atan2(std::sin(yaw_of(node->global.pose.pose.orientation) - kTrueYaw),
                                        std::cos(yaw_of(node->global.pose.pose.orientation) - kTrueYaw)) * 180 / kPi;
  check("B1 yaw fitted from GNSS/VIO motion", node->status["drift_fit"] == "xy_yaw" && node->status["drift_settled"] == "true");
  check("B2 global heading within 3 deg of truth", std::abs(heading_err) < 3.0, heading_err);
  std::printf("     position error when yaw was fixed %.3f m, after 110 m %.3f m\n", err_at_settle, err_b);
  // The fitted target (local VIO -> ENU) evaluated at the vehicle vs truth.
  auto num = [&](const char *k) { return node->status.count(k) ? std::stod(node->status[k]) : std::numeric_limits<double>::quiet_NaN(); };
  const double ttx = num("drift_target_tx"), tty = num("drift_target_ty");
  const double tyaw = num("drift_target_yaw");
  // Local antenna position: VIO x = s (local frame starts aligned with VIO; output yaw 0 before init).
  const double fe = std::cos(tyaw) * node->s + ttx, fn = std::sin(tyaw) * node->s + tty;
  const double target_err = std::hypot(fe - node->truth_e(), fn - node->truth_n());
  check("B3 fitted GNSS target within 2 m of truth at the vehicle", std::isfinite(target_err) && target_err < 2.0, target_err);
  check("B3b position error bounded (< 3.5 m)", err_b < 3.5, err_b);
  check("B4 z untouched by noisy GNSS altitude (< 1 cm)", z_max < 0.01, z_max);

  // C: GNSS jumps 20 m east and stays there.
  const double c0e = node->global.pose.pose.position.x - node->truth_e();
  const double c0n = node->global.pose.pose.position.y - node->truth_n();
  node->gnss_offset_east = 20.0;
  const int pairs_before = std::atoi(node->status["drift_pairs_added"].c_str());
  double c_move = 0, toward_jump = 0;
  spin_track(30.0, [&] {
    const double ce = node->global.pose.pose.position.x - node->truth_e(), cn = node->global.pose.pose.position.y - node->truth_n();
    c_move = std::max(c_move, std::hypot(ce - c0e, cn - c0n));
    toward_jump = std::max(toward_jump, ce - c0e);
    static auto next = std::chrono::steady_clock::now();
    if (std::chrono::steady_clock::now() >= next) {
      next += 3s;
      std::printf("     C t: east %+.3f north %+.3f fit=%s offset=%s blocked=%s rejected=%s following=%s sigma=%s why=%s\n",
                  ce - c0e, cn - c0n, node->status["drift_fit"].c_str(), node->status["drift_target_offset_m"].c_str(),
                  node->status["drift_blocked_fits"].c_str(), node->status["gnss_rejected_fixes"].c_str(),
                  node->status["drift_following"].c_str(), node->status["gnss_sigma_m"].c_str(), node->status["gnss_weight_reasons"].c_str());
    }
  });
  check("C1 20 m GNSS jump: no movement toward the jump (< 0.3 m east)", toward_jump < 0.3, toward_jump);
  const int pairs_added = std::atoi(node->status["drift_pairs_added"].c_str()) - pairs_before;
  check("C1b no jumped fix entered the fit (pairs added <= 1)", pairs_added <= 1, pairs_added);
  std::printf("     correction change incl. residual heading effect: %.3f m\n", c_move);
  check("C2 jump reported (rejected fixes or blocked fit)",
        std::atoi(node->status["gnss_rejected_fixes"].c_str()) > 0 || std::atoi(node->status["drift_blocked_fits"].c_str()) > 0);

  // D: standstill again.
  node->speed = 0.0;
  spin_track(1.0, [] {});
  const auto d0 = pxyz();
  double d_wander = 0;
  spin_track(12.0, [&] { const auto p = pxyz(); d_wander = std::max(d_wander, std::hypot(p[0] - d0[0], p[1] - d0[1])); });
  check("D1 standstill after driving: output holds (< 2 cm)", d_wander < 0.02, d_wander);
  check("E1 no large single-tick jump while driving at 2 m/s (< 0.3 m per tick)", max_step < 0.3, max_step);

  std::printf("RESULT %s %d failed\n", failed ? "FAIL" : "PASS", failed);
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
