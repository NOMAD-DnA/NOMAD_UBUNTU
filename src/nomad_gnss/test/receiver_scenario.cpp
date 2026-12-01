// End-to-end check of the receiver executable against a fake F9P on a pseudo
// terminal. No real receiver, network or board is used.
// Usage: receiver_scenario <path to receiver executable>
// Run in an isolated ROS domain (ROS_DOMAIN_ID) and localhost-only discovery.
#include "fake_f9p.hpp"
#include "nomad_gnss/ubx.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nomad_interfaces/msg/gnss_quality.hpp>
#include <nomad_gnss_msgs/msg/gnss_signal_quality.hpp>

#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

extern char **environ;
using namespace nomad_gnss;
using namespace std::chrono_literals;
using Fix = sensor_msgs::msg::NavSatFix;
using Quality = nomad_interfaces::msg::GnssQuality;
using Signal = nomad_gnss_msgs::msg::GnssSignalQuality;

static std::int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// Fake receiver: answers SAT/DOP/PVT polls. Epoch time = wall clock + offset.
class FakeF9p {
 public:
  explicit FakeF9p(int master) : fd_(master), thread_([this] { run(); }) {}
  ~FakeF9p() { stop_ = true; thread_.join(); }
  std::atomic<double> epoch_offset_s{-0.05};
  std::atomic<bool> utc_resolved{true};
  std::atomic<int> polls{0};

 private:
  void run() {
    UbxStream stream;
    std::int64_t epoch = 0;
    while (!stop_) {
      std::uint8_t buf[512];
      const ssize_t r = ::read(fd_, buf, sizeof buf);
      if (r <= 0) { std::this_thread::sleep_for(5ms); continue; }
      for (const auto &f : stream.feed(buf, static_cast<std::size_t>(r))) {
        if (f.cls != 1 || !f.payload.empty()) continue;
        ++polls;
        // A new epoch starts with the SAT poll (first of each poll cycle).
        if (f.id == 0x35 || epoch == 0) epoch = now_ns() + static_cast<std::int64_t>(epoch_offset_s * 1e9);
        const auto itow = static_cast<std::uint32_t>((epoch / 1000000) % 604800000LL);
        Bytes reply;
        if (f.id == 0x35) reply = ubx_packet(1, 0x35, fake::sat(itow, {{0, 1, 44, 60, 100, 0.5, true}, {0, 2, 40, 40, 200, -0.3, true},
                                                                         {2, 3, 36, 25, 300, 0.2, true}, {3, 4, 31, 12, 10, 1.1, true},
                                                                         {6, 5, 25, 50, 90, 0.0, false}}));
        else if (f.id == 0x04) reply = ubx_packet(1, 0x04, fake::dop(itow, 2.0, 1.7, 1.0, 1.4, 0.95, 0.7, 0.6));
        else if (f.id == 0x07) {
          fake::PvtSpec spec; spec.stamp_ns = epoch; spec.itow_ms = itow; spec.utc_resolved = utc_resolved;
          reply = ubx_packet(1, 0x07, fake::pvt(spec));
        }
        if (!reply.empty() && ::write(fd_, reply.data(), reply.size()) < 0) {}
      }
    }
  }
  int fd_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

class Probe : public rclcpp::Node {
 public:
  Probe() : Node("gnss_receiver_scenario") {
    fix_ = create_subscription<Fix>("/gps/fix", 10, [this](Fix::ConstSharedPtr m) { std::lock_guard<std::mutex> l(mu_); ++fixes; last_fix = *m; });
    quality_ = create_subscription<Quality>("/gps/quality", 10, [this](Quality::ConstSharedPtr m) { std::lock_guard<std::mutex> l(mu_); ++qualities; last_quality = *m; });
    signal_ = create_subscription<Signal>("/gps/signal_quality", 10, [this](Signal::ConstSharedPtr m) { std::lock_guard<std::mutex> l(mu_); ++signals; last_signal = *m; });
  }
  std::mutex mu_;
  int fixes = 0, qualities = 0, signals = 0;
  Fix last_fix; Quality last_quality; Signal last_signal;

 private:
  rclcpp::Subscription<Fix>::SharedPtr fix_;
  rclcpp::Subscription<Quality>::SharedPtr quality_;
  rclcpp::Subscription<Signal>::SharedPtr signal_;
};

int main(int argc, char **argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: receiver_scenario <receiver>\n"); return 2; }
  int master = -1, slave = -1;
  char name[128];
  if (openpty(&master, &slave, name, nullptr, nullptr) != 0) { std::perror("openpty"); return 2; }
  termios tio{};
  tcgetattr(slave, &tio); cfmakeraw(&tio); tcsetattr(slave, TCSANOW, &tio);
  fcntl(master, F_SETFL, O_NONBLOCK);
  fcntl(slave, F_SETFD, FD_CLOEXEC);
  fcntl(master, F_SETFD, FD_CLOEXEC);

  char socket_dir[] = "/tmp/nomad_gnss_scenario_XXXXXX";
  if (!mkdtemp(socket_dir)) { std::perror("mkdtemp"); return 2; }
  const std::string sock = std::string(socket_dir) + "/rtk/rtk.sock";
  const std::string port_arg = std::string("port:=") + name;
  const std::string sock_arg = "rtk_socket_path:=" + sock;
  const char *child_argv[] = {argv[1], "--ros-args", "-p", port_arg.c_str(), "-p", "poll_hz:=5.0", "-p", sock_arg.c_str(), nullptr};
  pid_t child = -1;
  if (posix_spawn(&child, argv[1], nullptr, nullptr, const_cast<char **>(child_argv), environ) != 0) { std::perror("spawn"); return 2; }

  rclcpp::init(argc, argv);
  auto probe = std::make_shared<Probe>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(probe);
  FakeF9p f9p(master);
  int failed = 0;
  auto check = [&](const char *n, bool ok) { std::printf("%s %s\n", ok ? "PASS" : "FAIL", n); std::fflush(stdout); if (!ok) ++failed; };
  auto wait_for = [&](const std::function<bool()> &ok, double s) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
    while (std::chrono::steady_clock::now() < end) { exec.spin_some(20ms); { std::lock_guard<std::mutex> l(probe->mu_); if (ok()) return true; } }
    return false;
  };
  auto fixes = [&] { std::lock_guard<std::mutex> l(probe->mu_); return probe->fixes; };

  check("1 normal epochs published on /gps/fix, /gps/quality, /gps/signal_quality",
        wait_for([&] { return probe->fixes >= 3 && probe->qualities >= 3 && probe->signals >= 3; }, 15.0));
  {
    std::lock_guard<std::mutex> l(probe->mu_);
    const auto &s = probe->last_signal;
    const auto &q = probe->last_quality;
    const auto &f = probe->last_fix;
    check("2 fix/quality contract unchanged (SINGLE, sats, PDOP, covariance)",
          f.status.status == 0 && q.solution_type == Quality::SINGLE && q.satellites_used == 12 && std::fabs(q.pdop - 1.3) < 1e-6 &&
          std::isnan(q.correction_age_s) && std::fabs(f.position_covariance[0] - 2.25) < 1e-6 &&
          rclcpp::Time(f.header.stamp) == rclcpp::Time(q.header.stamp) && rclcpp::Time(s.header.stamp) == rclcpp::Time(f.header.stamp));
    check("3 signal quality: DOP + satellites of the same epoch",
          (s.valid_fields & Signal::DOP_VALID) && (s.valid_fields & Signal::SATELLITES_VALID) && (s.valid_fields & Signal::VELOCITY_VALID) &&
          std::fabs(s.hdop - 0.95f) < 1e-4 && s.used_cn0_ge_35 == 3 && s.constellations_used == 3 && s.satellites_tracked == 5 &&
          s.sat_cn0.size() == 5 && std::fabs(s.used_cn0_mean_top4 - 37.75f) < 1e-4 && s.used_low_elevation == 1);
    check("4 receipt-epoch offset reported (~+0.05 s)", s.receipt_minus_epoch_s > 0.0 && s.receipt_minus_epoch_s < 0.5);
  }

  f9p.epoch_offset_s = 0.10;  // epoch 0.1 s ahead of the host clock: inside the 0.2 s tolerance
  int before = fixes();
  check("5 epoch 0.1 s in the future is accepted", wait_for([&] { return probe->fixes >= before + 3; }, 5.0));
  { std::lock_guard<std::mutex> l(probe->mu_); check("6 negative offset visible", probe->last_signal.receipt_minus_epoch_s < 0.0); }

  f9p.epoch_offset_s = 0.50;  // beyond tolerance
  wait_for([] { return false; }, 0.6);
  before = fixes();
  wait_for([] { return false; }, 2.0);
  check("7 epoch 0.5 s in the future is rejected", fixes() == before);

  f9p.epoch_offset_s = -3.0;  // stale
  wait_for([] { return false; }, 0.6);
  before = fixes();
  wait_for([] { return false; }, 2.0);
  check("8 epoch 3 s old is rejected", fixes() == before);

  f9p.epoch_offset_s = -0.05;
  f9p.utc_resolved = false;
  wait_for([] { return false; }, 0.6);
  before = fixes();
  wait_for([] { return false; }, 2.0);
  check("9 unresolved UTC is not published", fixes() == before);

  f9p.utc_resolved = true;
  before = fixes();
  check("10 recovers when epochs are valid again", wait_for([&] { return probe->fixes >= before + 3; }, 5.0));
  check("11 RTK control socket created (private dir)", ::access(sock.c_str(), F_OK) == 0);

  // Unplug: close the pseudo terminal. The driver must exit with an error.
  ::close(master);
  ::close(slave);
  int status = 0;
  bool exited = false;
  for (int k = 0; k < 100 && !exited; ++k) { exited = waitpid(child, &status, WNOHANG) == child; std::this_thread::sleep_for(50ms); }
  check("12 receiver unplugged -> driver exits with error", exited && WIFEXITED(status) && WEXITSTATUS(status) != 0);
  if (!exited) { kill(child, SIGINT); waitpid(child, &status, 0); }
  std::string cleanup = std::string("rm -rf ") + socket_dir;
  if (std::system(cleanup.c_str()) != 0) {}
  rclcpp::shutdown();
  std::printf("RESULT %s %d failed\n", failed ? "FAIL" : "PASS", failed);
  return failed ? 1 : 0;
}
