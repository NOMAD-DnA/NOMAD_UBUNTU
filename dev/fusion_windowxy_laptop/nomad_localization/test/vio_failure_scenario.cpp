// Synthetic check of the /basalt/health -> VIO_FAILED -> recovery path.
// Run against one fresh fusion_node started with test/config/vio_failure.yaml.
// It drives fake VIO odometry and health only; no sensor accuracy is implied.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nomad_interfaces/msg/module_status.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <iostream>
#include <string>

using Status = nomad_interfaces::msg::ModuleStatus;
using namespace std::chrono_literals;

class Driver : public rclcpp::Node {
 public:
  Driver() : Node("vio_failure_scenario") {
    odom_ = create_publisher<nav_msgs::msg::Odometry>("/basalt/odom", rclcpp::SensorDataQoS());
    health_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/basalt/health", rclcpp::QoS(10).reliable());
    status_sub_ = create_subscription<Status>("/nomad/localization/status", rclcpp::QoS(10).reliable(),
        [this](Status::ConstSharedPtr m) { state_ = m->state; detail_ = m->detail; have_status_ = true; });
    odom_timer_ = create_wall_timer(100ms, [this] { publish_odom(); });
    health_timer_ = create_wall_timer(100ms, [this] { if (send_health_) publish_health(); });
  }
  bool have_status_ = false, send_health_ = true;
  uint8_t state_ = 255;
  std::string detail_;
  uint64_t failures_ = 0;
  bool finite_ = true;

 private:
  void publish_odom() {
    nav_msgs::msg::Odometry m;
    m.header.stamp = now();
    m.header.frame_id = "world";
    m.child_frame_id = "odom";
    m.pose.pose.position.x = 0.01 * static_cast<double>(++ticks_) * 0.0;  // stationary
    m.pose.pose.orientation.w = 1.0;
    odom_->publish(m);
  }
  void publish_health() {
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "basalt_vio";
    auto add = [&s](const std::string &k, const std::string &v) {
      diagnostic_msgs::msg::KeyValue kv; kv.key = k; kv.value = v; s.values.push_back(kv);
    };
    add("numerical_failures_total", std::to_string(failures_));
    add("last_output_finite", finite_ ? "true" : "false");
    a.status.push_back(s);
    health_->publish(a);
  }
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr health_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr odom_timer_, health_timer_;
  uint64_t ticks_ = 0;
};

static bool wait_for(rclcpp::executors::SingleThreadedExecutor &exec, const std::function<bool()> &ok, double seconds) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    exec.spin_some(20ms);
    if (ok()) return true;
  }
  return false;
}
static void spin_for(rclcpp::executors::SingleThreadedExecutor &exec, double seconds) {
  wait_for(exec, [] { return false; }, seconds);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Driver>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  int failed = 0;
  auto check = [&](const char *name, bool pass) {
    std::cout << (pass ? "PASS " : "FAIL ") << name << "  [state=" << int(node->state_) << " detail=" << node->detail_ << "]\n";
    if (!pass) ++failed;
  };
  const auto has = [&](const std::string &text) { return node->detail_.find(text) != std::string::npos; };

  check("1 healthy VIO becomes READY", wait_for(exec, [&] { return node->state_ == Status::READY; }, 8.0));

  // Three failures inside one second -> WAITING / VIO_FAILED.
  node->failures_ += 5;
  check("2 numerical failures -> WAITING VIO_FAILED",
        wait_for(exec, [&] { return node->state_ == Status::WAITING && has("mode=VIO_FAILED"); }, 1.0));

  // No further failures: stays not READY during the 1 s recovery hold
  // (the failure window itself needs up to 1 s to clear first).
  spin_for(exec, 1.2);
  check("3 still not READY during recovery hold", node->state_ != Status::READY && has("mode=VIO_RECOVERING"));
  check("4 READY again after recovery hold", wait_for(exec, [&] { return node->state_ == Status::READY; }, 2.5));

  // Non-finite estimate flag -> failed immediately.
  node->finite_ = false;
  check("5 non-finite estimate -> VIO_FAILED",
        wait_for(exec, [&] { return node->state_ == Status::WAITING && has("mode=VIO_FAILED"); }, 1.0));
  node->finite_ = true;
  check("6 READY again after non-finite clears", wait_for(exec, [&] { return node->state_ == Status::READY; }, 6.0));

  // Health reports stop while odometry continues -> failed after timeout.
  node->send_health_ = false;
  check("7 missing health report -> VIO_FAILED",
        wait_for(exec, [&] { return node->state_ == Status::WAITING && has("mode=VIO_FAILED"); }, 2.0));
  node->send_health_ = true;
  check("8 READY again after health resumes", wait_for(exec, [&] { return node->state_ == Status::READY; }, 6.0));

  // A restarted VIO process counts from zero; that alone is not a failure.
  node->failures_ = 0;
  spin_for(exec, 1.5);
  check("9 counter reset after VIO restart stays READY", node->state_ == Status::READY);

  std::cout << (failed ? "RESULT FAIL " : "RESULT PASS ") << failed << " failed\n";
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
