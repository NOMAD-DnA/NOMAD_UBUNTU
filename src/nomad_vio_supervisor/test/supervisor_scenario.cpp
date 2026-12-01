// Synthetic check of vio_supervisor against a fake Basalt group.
// Started by run_supervisor_scenario.sh, which prepares a temporary run dir,
// pointer file, lock dir and a fake run_basalt script. No real VIO, sensors or
// motors are involved.
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>

using Diag = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;

static std::string env(const char *k) { const char *v = std::getenv(k); return v ? v : ""; }
static std::string first_line(const std::string &p) { std::ifstream in(p); std::string l; std::getline(in, l); return l; }
static int lines(const std::string &p) { std::ifstream in(p); std::string l; int n = 0; while (std::getline(in, l)) ++n; return n; }
static bool alive(const std::string &pid) { return !pid.empty() && kill(std::stoi(pid), 0) == 0; }

class Driver : public rclcpp::Node {
 public:
  Driver() : Node("supervisor_scenario") {
    status_ = create_publisher<Diag>("/fusion/status", rclcpp::QoS(10));
    imu_ = create_publisher<sensor_msgs::msg::Imu>("/oak/imu/data", rclcpp::SensorDataQoS());
    epoch_sub_ = create_subscription<std_msgs::msg::UInt32>("/fusion/vio_epoch", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::UInt32::ConstSharedPtr m) { epoch_ = m->data; ++epochs_; });
    sup_sub_ = create_subscription<Diag>("/vio_supervisor/status", rclcpp::QoS(5).reliable(), [this](Diag::ConstSharedPtr m) {
      for (const auto &kv : m->status.at(0).values) if (kv.key == "state") sup_state_ = kv.value;
    });
    status_timer_ = create_wall_timer(100ms, [this] { publish_status(); });
    imu_timer_ = create_wall_timer(10ms, [this] { publish_imu(); });
  }
  std::string mode_ = "WAITING", sup_state_;
  bool still_ = false;
  uint32_t epoch_ = 0;
  int epochs_ = 0;

 private:
  void publish_status() {
    Diag a;
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "fusion";
    diagnostic_msgs::msg::KeyValue kv; kv.key = "mode"; kv.value = mode_;
    s.values.push_back(kv);
    a.status.push_back(s);
    status_->publish(a);
  }
  void publish_imu() {
    sensor_msgs::msg::Imu m;
    m.header.stamp = now();
    m.linear_acceleration.z = 9.81;
    m.angular_velocity.z = still_ ? 0.001 : 0.5;
    imu_->publish(m);
  }
  rclcpp::Publisher<Diag>::SharedPtr status_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<Diag>::SharedPtr sup_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_, imu_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  const std::string run = env("NOMAD_TEST_RUN"), starts = env("NOMAD_TEST_STARTS");
  auto node = std::make_shared<Driver>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  auto wait_for = [&](const std::function<bool()> &ok, double s) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
    while (std::chrono::steady_clock::now() < end) { exec.spin_some(20ms); if (ok()) return true; }
    return false;
  };
  auto spin_for = [&](double s) { wait_for([] { return false; }, s); };
  int failed = 0;
  auto check = [&](const char *name, bool pass) {
    std::cout << (pass ? "PASS " : "FAIL ") << name << "  [sup=" << node->sup_state_ << " epochs=" << node->epochs_
              << " starts=" << lines(starts) << " pid=" << first_line(run + "/vio.pid") << "]\n" << std::flush;
    if (!pass) ++failed;
  };

  const std::string pid0 = first_line(run + "/vio.pid");
  check("0 supervisor reports status", wait_for([&] { return !node->sup_state_.empty(); }, 10.0));

  // Not armed yet (VIO never worked in this run): a failure is not acted on.
  node->mode_ = "VIO_FAILED";
  node->still_ = true;
  spin_for(2.5);
  check("1 no restart before VIO has ever worked", node->epochs_ == 0 && first_line(run + "/vio.pid") == pid0);

  // Arm, then fail while moving: supervisor waits for a stationary vehicle.
  node->mode_ = "VIO_ONLY";
  node->still_ = false;
  spin_for(0.5);
  node->mode_ = "VIO_FAILED";
  check("2 waits for stationary while moving", wait_for([&] { return node->sup_state_ == "WAIT_STATIONARY"; }, 3.0) &&
        node->epochs_ == 0);
  node->still_ = true;
  check("3 restart once stationary", wait_for([&] { return node->epochs_ == 1; }, 6.0));
  spin_for(0.5);
  const std::string pid1 = first_line(run + "/vio.pid");
  check("4 old group stopped, new group running, pid file updated",
        pid1 != pid0 && !alive(pid0) && alive(pid1) && lines(starts) == 2);
  check("5 epoch file matches published epoch", first_line(run + "/vio_restart_epoch") == std::to_string(node->epoch_));

  // Still failing right after a restart: cooldown prevents another restart.
  spin_for(2.0);
  check("6 no second restart inside cooldown", node->epochs_ == 1);

  // Recovery: back to normal while waiting is not restarted.
  node->mode_ = "VIO_ONLY";
  spin_for(2.0);
  // Failure while moving: after the stationary timeout it restarts anyway.
  node->still_ = false;
  node->mode_ = "VIO_FAILED";
  check("7 restart after stationary timeout", wait_for([&] { return node->epochs_ == 2; }, 9.0));
  spin_for(0.5);
  const std::string pid2 = first_line(run + "/vio.pid");
  check("8 second restart replaced the group", pid2 != pid1 && !alive(pid1) && alive(pid2) && lines(starts) == 3);

  // Limit (2 per window): the next failure latches and leaves VIO alone.
  node->still_ = true;
  check("9 limit reached -> LATCHED", wait_for([&] { return node->sup_state_ == "LATCHED"; }, 8.0));
  spin_for(1.0);
  check("10 latched: no further restart, VIO untouched", node->epochs_ == 2 && first_line(run + "/vio.pid") == pid2 &&
        alive(pid2) && lines(starts) == 3);

  std::cout << (failed ? "RESULT FAIL " : "RESULT PASS ") << failed << " failed\n";
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
