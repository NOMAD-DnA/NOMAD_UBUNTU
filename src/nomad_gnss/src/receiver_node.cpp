// ZED-F9P GNSS input for NOMAD (C++ replacement of nomad_gnss/node.py).
// - Polls NAV-SAT, NAV-DOP and NAV-PVT; never writes receiver configuration.
// - Publishes the same /gps/fix and /gps/quality contract as the Python driver,
//   plus /gps/signal_quality (nomad_gnss_msgs/GnssSignalQuality) for adaptive weighting.
// - Accepts an epoch only when its GNSS UTC time is at most max_future_s ahead of
//   and at most max_age_s behind the host ROS clock; the measured offset is
//   published and logged so a field clock problem is visible.
// - Optional NTRIP RTK (off at start, controlled over a private UNIX socket).
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <nomad_interfaces/msg/gnss_quality.hpp>
#include <nomad_gnss_msgs/msg/gnss_signal_quality.hpp>

#include "nomad_gnss/rtk.hpp"
#include "nomad_gnss/ubx.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <thread>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace nomad_gnss {

using Fix = sensor_msgs::msg::NavSatFix;
using Quality = nomad_interfaces::msg::GnssQuality;
using Signal = nomad_gnss_msgs::msg::GnssSignalQuality;
using namespace std::chrono_literals;
static std::atomic<bool> g_failed{false};

class SerialPort {
 public:
  SerialPort(const std::string &path, int baud) {
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("cannot open GNSS port " + path + ": " + std::strerror(errno));
    if (::ioctl(fd_, TIOCEXCL) != 0) { const int e = errno; ::close(fd_); throw std::runtime_error(std::string("cannot lock GNSS port: ") + std::strerror(e)); }
    termios tio{};
    if (::tcgetattr(fd_, &tio) == 0) {
      ::cfmakeraw(&tio);
      const speed_t speed = baud == 115200 ? B115200 : baud == 230400 ? B230400 : baud == 460800 ? B460800 : baud == 921600 ? B921600 : B9600;
      ::cfsetispeed(&tio, speed); ::cfsetospeed(&tio, speed);
      tio.c_cflag |= CLOCAL | CREAD;
      tio.c_cc[VMIN] = 0; tio.c_cc[VTIME] = 0;
      ::tcsetattr(fd_, TCSANOW, &tio);  // USB CDC ignores baud; a pty may refuse some flags.
    }
  }
  ~SerialPort() { if (fd_ >= 0) ::close(fd_); }
  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;

  // Bounded write: retries EAGAIN until the deadline. Returns bytes written.
  long write_all(const std::uint8_t *data, std::size_t n, double timeout_s) {
    std::size_t done = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (done < n) {
      const ssize_t w = ::write(fd_, data + done, n - done);
      if (w > 0) { done += static_cast<std::size_t>(w); continue; }
      if (w < 0 && errno != EAGAIN && errno != EINTR) throw std::runtime_error(std::string("GNSS write failed: ") + std::strerror(errno));
      if (std::chrono::steady_clock::now() >= deadline) break;
      std::this_thread::sleep_for(1ms);
    }
    return static_cast<long>(done);
  }
  std::vector<std::uint8_t> read_some() {
    std::vector<std::uint8_t> buf(8192);
    const ssize_t r = ::read(fd_, buf.data(), buf.size());
    if (r < 0) {
      if (errno == EAGAIN || errno == EINTR) return {};
      throw std::runtime_error(std::string("GNSS read failed: ") + std::strerror(errno));
    }
    if (r == 0) return {};
    buf.resize(static_cast<std::size_t>(r));
    return buf;
  }

 private:
  int fd_ = -1;
};

static float nanf32() { return std::numeric_limits<float>::quiet_NaN(); }

class Receiver : public rclcpp::Node {
 public:
  Receiver() : Node("nomad_gnss") {
    port_ = declare_parameter<std::string>("port", "/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00");
    const int baud = static_cast<int>(declare_parameter<int>("baud", 115200));
    frame_id_ = declare_parameter<std::string>("frame_id", "gnss_antenna");
    const auto fix_topic = declare_parameter<std::string>("fix_topic", "/gps/fix");
    const auto quality_topic = declare_parameter<std::string>("quality_topic", "/gps/quality");
    const auto signal_topic = declare_parameter<std::string>("signal_quality_topic", "/gps/signal_quality");
    poll_hz_ = declare_parameter<double>("poll_hz", 1.0);
    max_age_s_ = declare_parameter<double>("max_age_s", 2.0);
    max_future_s_ = declare_parameter<double>("max_future_s", 0.2);
    poll_sat_ = declare_parameter<bool>("poll_nav_sat", true);
    poll_dop_ = declare_parameter<bool>("poll_nav_dop", true);
    const bool rtk_control = declare_parameter<bool>("rtk_control", true);
    const auto rtk_socket = declare_parameter<std::string>("rtk_socket_path", "");
    if (get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Real GNSS requires use_sim_time=false");
    if (!(poll_hz_ > 0 && poll_hz_ <= 10) || !(max_age_s_ > 0) || !(max_future_s_ >= 0 && max_future_s_ <= 1.0))
      throw std::runtime_error("poll_hz must be (0,10], max_age_s positive, max_future_s in [0,1]");

    fix_pub_ = create_publisher<Fix>(fix_topic, 10);
    quality_pub_ = create_publisher<Quality>(quality_topic, 10);
    signal_pub_ = create_publisher<Signal>(signal_topic, 10);
    serial_ = std::make_unique<SerialPort>(port_, baud);
    rtk_ = std::make_unique<Rtk>();
    if (rtk_control) {
      try { control_ = std::make_unique<RtkControl>(*rtk_, rtk_socket); }
      catch (const std::exception &) { RCLCPP_WARN(get_logger(), "RTK control unavailable; ordinary GNSS continues"); }
    }
    last_rx_ = steady();
    poll_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / poll_hz_), [this] { poll(); });
    read_timer_ = create_wall_timer(20ms, [this] { read(); });
    summary_timer_ = create_wall_timer(10s, [this] { summary(); });
    RCLCPP_INFO(get_logger(), "GNSS opened; optional RTK is OFF; no receiver configuration writes; future tolerance %.2f s, max age %.2f s",
                max_future_s_, max_age_s_);
  }
  ~Receiver() override {
    control_.reset();
    if (rtk_) rtk_->close();
  }

 private:
  static double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  void warn(const std::string &message) {
    if (steady() - last_warning_ > 5) { RCLCPP_WARN(get_logger(), "%s", message.c_str()); last_warning_ = steady(); }
  }
  void fatal(const std::exception &error) {
    RCLCPP_ERROR(get_logger(), "%s; GNSS input stops (reconnect the receiver and restart)", error.what());
    failed_ = true;
    g_failed = true;
    rclcpp::shutdown();
  }
  void send(const Bytes &packet) { serial_->write_all(packet.data(), packet.size(), 0.5); }

  void poll() {
    if (failed_) return;
    try {
      // SAT and DOP first so they are usually already here when the PVT of the same epoch arrives.
      if (poll_sat_) send(ubx_packet(0x01, 0x35));
      if (poll_dop_) send(ubx_packet(0x01, 0x04));
      send(ubx_packet(0x01, 0x07));
    } catch (const std::exception &e) { fatal(e); return; }
    if (steady() - last_rx_ > 3) warn("No usable fresh GNSS epoch; check sky view and host clock (receipt-epoch offset is logged on rejection)");
  }

  void read() {
    if (failed_) return;
    try {
      rtk_->inject([this](const std::uint8_t *data, std::size_t n) { return serial_->write_all(data, n, 0.03); });
      const auto data = serial_->read_some();
      if (data.empty()) return;
      for (const auto &frame : stream_.feed(data.data(), data.size())) handle(frame);
    } catch (const std::exception &e) { fatal(e); }
  }

  void handle(const UbxFrame &f) {
    if (f.cls == 0x02 && f.id == 0x32) { rtk_->receiver_rtcm(f.payload); return; }
    if (f.cls != 0x01) return;
    if (f.id == 0x04) {
      if (auto d = decode_dop(f.payload)) {
        dop_ = *d; ++dop_frames_;
        if (std::isfinite(d->h) && d->h > 0) { last_hdop_ = d->h; last_hdop_at_ = steady(); }
      }
      return;
    }
    if (f.id == 0x35) { if (auto s = decode_sat(f.payload)) { sat_ = std::move(*s); ++sat_frames_; } return; }
    if (f.id != 0x07) return;
    ++pvt_frames_;
    const auto pvt = decode_pvt(f.payload);
    if (!pvt) { warn("Expected 92-byte NAV-PVT"); return; }
    // 2026-11-17: VRS casters (서울시 gnss.eseoul.go.kr) send no corrections when the GGA HDOP field is
    // empty. NAV-DOP of the same epoch often arrives after NAV-PVT, so reuse the latest HDOP for up to
    // 5 s, and as a last resort report 99.9 (explicitly poor) instead of leaving the field empty.
    double hdop = dop_ && dop_->itow_ms == pvt->itow_ms ? dop_->h : kNaN;
    if (!(std::isfinite(hdop) && hdop > 0) && last_hdop_ > 0 && steady() - last_hdop_at_ <= 5.0) hdop = last_hdop_;
    if (!(std::isfinite(hdop) && hdop > 0)) hdop = 99.9;
    if (!pvt->utc_resolved) {
      ++rejected_utc_;
      rtk_->receiver_update(*pvt, hdop);
      warn("GNSS UTC not resolved");
      return;
    }
    const std::int64_t now_ns = get_clock()->now().nanoseconds();
    const double offset = static_cast<double>(now_ns - pvt->stamp_ns) / 1e9;  // receipt - epoch
    offsets_.push_back(offset);
    if (offsets_.size() > 60) offsets_.pop_front();
    if (offset < -max_future_s_ || offset > max_age_s_) {
      if (offset < 0) ++rejected_future_; else ++rejected_stale_;
      char text[200];
      std::snprintf(text, sizeof text, "GNSS epoch rejected: host clock - GNSS time = %+.3f s (allowed %+.2f..%+.2f s); synchronize the Pi 5 clock",
                    offset, -max_future_s_, max_age_s_);
      warn(text);
      return;
    }
    if (pvt->stamp_ns <= last_stamp_) return;
    last_stamp_ = pvt->stamp_ns;
    last_rx_ = steady();
    ++accepted_;
    rtk_->receiver_update(*pvt, hdop);
    publish(*pvt, offset);
  }

  void publish(const Pvt &p, double offset) {
    Fix fix;
    fix.header.stamp = rclcpp::Time(p.stamp_ns, RCL_ROS_TIME);
    fix.header.frame_id = frame_id_;
    fix.status.status = p.valid ? sensor_msgs::msg::NavSatStatus::STATUS_FIX : sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    // NAV-PVT has no per-constellation usage; leave service bitmask unspecified (0).
    fix.latitude = p.latitude; fix.longitude = p.longitude; fix.altitude = p.altitude;
    if (p.valid && p.hacc > 0 && p.hacc < 1e6 && p.vacc > 0 && p.vacc < 1e6) {
      fix.position_covariance = {p.hacc * p.hacc, 0., 0., 0., p.hacc * p.hacc, 0., 0., 0., p.vacc * p.vacc};
      fix.position_covariance_type = Fix::COVARIANCE_TYPE_APPROXIMATED;
    }
    Quality q;
    q.header = fix.header;
    q.solution_type = p.solution;
    q.valid_fields = Quality::SOLUTION_VALID | Quality::SATELLITES_VALID;
    q.satellites_used = p.satellites;
    q.pdop = kNaN;
    if (p.valid && p.pdop > 0 && p.pdop < 99.99) { q.pdop = p.pdop; q.valid_fields |= Quality::PDOP_VALID; }
    q.correction_age_s = kNaN;  // same contract as before: bucketed age goes to /gps/signal_quality

    Signal s;
    s.header = fix.header;
    s.receipt_minus_epoch_s = offset;
    s.fix_type = p.fix_type; s.gnss_fix_ok = p.gnss_fix_ok; s.diff_soln = p.diff_soln;
    s.carrier_solution = p.carrier; s.satellites_used = p.satellites;
    s.h_acc_m = static_cast<float>(p.hacc); s.v_acc_m = static_cast<float>(p.vacc); s.t_acc_s = static_cast<float>(p.tacc);
    s.valid_fields = p.valid ? Signal::PVT_VALID : 0;
    s.vel_north_mps = s.vel_east_mps = s.vel_down_mps = s.ground_speed_mps = s.speed_acc_mps = nanf32();
    s.heading_motion_deg = s.heading_acc_deg = nanf32();
    if (p.valid) {
      s.vel_north_mps = static_cast<float>(p.vel_n); s.vel_east_mps = static_cast<float>(p.vel_e);
      s.vel_down_mps = static_cast<float>(p.vel_d); s.ground_speed_mps = static_cast<float>(p.gspeed);
      s.speed_acc_mps = static_cast<float>(p.sacc);
      s.heading_motion_deg = static_cast<float>(p.head_mot); s.heading_acc_deg = static_cast<float>(p.head_acc);
      s.valid_fields |= Signal::VELOCITY_VALID;
    }
    s.correction_age_max_s = static_cast<float>(p.correction_age_max);
    if (std::isfinite(p.correction_age_max)) s.valid_fields |= Signal::CORRECTION_AGE_VALID;
    s.gdop = s.pdop = s.hdop = s.vdop = s.ndop = s.edop = nanf32();
    if (dop_ && dop_->itow_ms == p.itow_ms) {
      s.gdop = static_cast<float>(dop_->g); s.pdop = static_cast<float>(dop_->p); s.hdop = static_cast<float>(dop_->h);
      s.vdop = static_cast<float>(dop_->v); s.ndop = static_cast<float>(dop_->n); s.edop = static_cast<float>(dop_->e);
      s.valid_fields |= Signal::DOP_VALID;
    }
    s.used_cn0_mean_top4 = s.used_cn0_median = s.used_cn0_min = s.used_pr_residual_rms_m = nanf32();
    if (sat_ && sat_->itow_ms == p.itow_ms) {
      const auto sum = summarize(*sat_);
      s.satellites_tracked = static_cast<std::uint8_t>(std::min(sum.tracked, 255));
      s.constellations_used = static_cast<std::uint8_t>(sum.constellations);
      s.used_cn0_ge_35 = static_cast<std::uint8_t>(std::min(sum.cn0_ge_35, 255));
      s.used_cn0_mean_top4 = static_cast<float>(sum.cn0_top4);
      s.used_cn0_median = static_cast<float>(sum.cn0_median);
      s.used_cn0_min = static_cast<float>(sum.cn0_min);
      s.used_low_elevation = static_cast<std::uint8_t>(std::min(sum.low_elev, 255));
      s.used_high_elev_weak = static_cast<std::uint8_t>(std::min(sum.high_elev_weak, 255));
      s.used_pr_residual_rms_m = static_cast<float>(sum.pr_rms);
      for (const auto &sat : sat_->sats) {
        s.sat_gnss_id.push_back(sat.gnss_id); s.sat_sv_id.push_back(sat.sv_id); s.sat_cn0.push_back(sat.cn0);
        s.sat_elevation_deg.push_back(sat.elevation); s.sat_azimuth_deg.push_back(sat.azimuth);
        s.sat_pr_residual_m.push_back(static_cast<float>(sat.pr_residual_m)); s.sat_used.push_back(sat.used);
        s.sat_quality.push_back(sat.quality);
      }
      s.valid_fields |= Signal::SATELLITES_VALID;
    }
    quality_pub_->publish(q);
    fix_pub_->publish(fix);
    signal_pub_->publish(s);
  }

  void summary() {
    if (sat_) {
      const auto sum = summarize(*sat_);
      RCLCPP_INFO(get_logger(), "GNSS frames NAV-PVT=%llu NAV-DOP=%llu NAV-SAT=%llu; last NAV-SAT tracked=%d used=%d C/N0 used median %.1f top4 %.1f dB-Hz; HDOP %.2f",
                  static_cast<unsigned long long>(pvt_frames_), static_cast<unsigned long long>(dop_frames_),
                  static_cast<unsigned long long>(sat_frames_), sum.tracked, sum.used, sum.cn0_median, sum.cn0_top4,
                  dop_ ? dop_->h : kNaN);
    } else {
      RCLCPP_INFO(get_logger(), "GNSS frames NAV-PVT=%llu NAV-DOP=%llu NAV-SAT=%llu", static_cast<unsigned long long>(pvt_frames_),
                  static_cast<unsigned long long>(dop_frames_), static_cast<unsigned long long>(sat_frames_));
    }
    if (offsets_.empty() && !rejected_utc_) return;
    std::vector<double> o(offsets_.begin(), offsets_.end());
    std::sort(o.begin(), o.end());
    const double med = o.empty() ? kNaN : o[o.size() / 2];
    RCLCPP_INFO(get_logger(), "GNSS epochs accepted=%llu rejected_future=%llu rejected_stale=%llu utc_unresolved=%llu; host-GNSS offset last %zu: median %+.3f min %+.3f max %+.3f s",
                static_cast<unsigned long long>(accepted_), static_cast<unsigned long long>(rejected_future_),
                static_cast<unsigned long long>(rejected_stale_), static_cast<unsigned long long>(rejected_utc_),
                o.size(), med, o.empty() ? kNaN : o.front(), o.empty() ? kNaN : o.back());
  }

  std::string port_, frame_id_;
  double poll_hz_, max_age_s_, max_future_s_;
  bool poll_sat_, poll_dop_, failed_ = false;
  std::unique_ptr<SerialPort> serial_;
  std::unique_ptr<Rtk> rtk_;
  std::unique_ptr<RtkControl> control_;
  UbxStream stream_;
  std::optional<Dop> dop_;
  double last_hdop_ = -1.0, last_hdop_at_ = 0.0;  // latest valid NAV-DOP HDOP (GGA for RTK)
  std::optional<SatSet> sat_;
  std::int64_t last_stamp_ = -1;
  double last_rx_ = 0, last_warning_ = -100;
  std::deque<double> offsets_;
  std::uint64_t pvt_frames_ = 0, dop_frames_ = 0, sat_frames_ = 0;
  std::uint64_t accepted_ = 0, rejected_future_ = 0, rejected_stale_ = 0, rejected_utc_ = 0;
  rclcpp::Publisher<Fix>::SharedPtr fix_pub_;
  rclcpp::Publisher<Quality>::SharedPtr quality_pub_;
  rclcpp::Publisher<Signal>::SharedPtr signal_pub_;
  rclcpp::TimerBase::SharedPtr poll_timer_, read_timer_, summary_timer_;
};

}  // namespace nomad_gnss

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<nomad_gnss::Receiver>();
    rclcpp::spin(node);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "%s\n", error.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return nomad_gnss::g_failed ? 1 : code;
}
