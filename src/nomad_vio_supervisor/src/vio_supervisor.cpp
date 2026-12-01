// NOMAD Pi5 VIO supervisor.
// Watches /fusion/status. When fusion reports mode=VIO_FAILED for a sustained
// period, waits until the vehicle is stationary (OAK IMU, the same stream
// Basalt uses; it keeps arriving from the Jetson while Basalt is down), then restarts only
// the tracked Basalt process group of the current trial run and announces a new
// /fusion/vio_epoch so fusion re-anchors without a pose jump. Restarts are rate
// limited; after the limit the supervisor latches and stops acting (fusion stays WAITING).
// It never touches fusion, sensors, Pi4 or motors.
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace {
using Diag = diagnostic_msgs::msg::DiagnosticArray;
using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

std::optional<std::string> read_first_line(const std::string &path) {
  struct stat st{};
  if (lstat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid()) return std::nullopt;
  std::ifstream in(path);
  std::string line;
  if (!std::getline(in, line)) return std::nullopt;
  return line;
}

bool write_atomic(const std::string &path, const std::string &text) {
  const std::string tmp = path + ".next";
  {
    std::ofstream out(tmp, std::ios::trunc);
    if (!out) return false;
    out << text << '\n';
    if (!out) return false;
  }
  return std::rename(tmp.c_str(), path.c_str()) == 0;
}

std::vector<std::string> cmdline_of(pid_t pid) {
  std::ifstream in("/proc/" + std::to_string(pid) + "/cmdline", std::ios::binary);
  std::vector<std::string> argv;
  std::string arg;
  while (std::getline(in, arg, '\0')) argv.push_back(arg);
  return argv;
}

bool group_alive(pid_t pgid) {
  // A Basalt group started by this supervisor is our child: reap it first so a
  // finished leader does not look alive as a zombie.
  while (waitpid(-1, nullptr, WNOHANG) > 0) {}
  return kill(-pgid, 0) == 0 || errno == EPERM;
}

// Non-blocking advisory lock; released when the returned fd is closed.
int try_lock(const std::string &path) {
  const int fd = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (fd < 0) return -1;
  if (flock(fd, LOCK_EX | LOCK_NB) != 0) { close(fd); return -1; }
  return fd;
}
}  // namespace

class VioSupervisor : public rclcpp::Node {
 public:
  VioSupervisor() : Node("vio_supervisor") {
    run_dir_ = declare_parameter<std::string>("run_dir", "");
    pointer_file_ = declare_parameter<std::string>("pointer_file", "/tmp/nomad_integrated_pi_run_dir");
    lock_dir_ = declare_parameter<std::string>("lock_dir", "/tmp");
    basalt_script_ = declare_parameter<std::string>("basalt_script", "/home/user/nomad_ws/scripts/run_basalt_cpp.sh");
    vio_profile_ = declare_parameter<std::string>("vio_profile", "/home/user/nomad_ws/config/oak_fastdds_wired.xml");
    failed_hold_s_ = declare_parameter<double>("failed_hold_s", 2.0);
    startup_grace_s_ = declare_parameter<double>("startup_grace_s", 20.0);
    cooldown_s_ = declare_parameter<double>("cooldown_s", 10.0);
    max_restarts_ = declare_parameter<int>("max_restarts", 3);
    restart_window_s_ = declare_parameter<double>("restart_window_s", 300.0);
    stationary_gyro_ = declare_parameter<double>("stationary_gyro_rad_s", 0.05);
    stationary_accel_tol_ = declare_parameter<double>("stationary_accel_tolerance_m_s2", 0.3);
    stationary_hold_s_ = declare_parameter<double>("stationary_hold_s", 1.0);
    stationary_timeout_s_ = declare_parameter<double>("stationary_timeout_s", 10.0);
    status_timeout_s_ = declare_parameter<double>("fusion_status_timeout_s", 1.0);
    stop_step_s_ = declare_parameter<double>("stop_step_s", 2.0);
    if (run_dir_.empty() || basalt_script_.empty() || max_restarts_ < 1 || failed_hold_s_ <= 0 ||
        startup_grace_s_ < 0 || cooldown_s_ < 0 || restart_window_s_ <= 0 || stationary_hold_s_ <= 0 ||
        stationary_timeout_s_ < 0 || stop_step_s_ <= 0)
      throw std::invalid_argument("vio_supervisor: invalid parameters (run_dir is required)");

    epoch_pub_ = create_publisher<std_msgs::msg::UInt32>("/fusion/vio_epoch", rclcpp::QoS(1).reliable().transient_local());
    status_pub_ = create_publisher<Diag>("/vio_supervisor/status", rclcpp::QoS(5).reliable());
    status_sub_ = create_subscription<Diag>(declare_parameter<std::string>("fusion_status_topic", "/fusion/status"),
        rclcpp::QoS(20), [this](Diag::ConstSharedPtr m) { on_fusion_status(*m); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        declare_parameter<std::string>("imu_topic", "/oak/imu/data"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(*m); });
    tick_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    report_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
    started_ = Clock::now();
    RCLCPP_INFO(get_logger(), "VIO supervisor for %s: restart after VIO_FAILED for %.1f s, at most %d per %.0f s",
                run_dir_.c_str(), failed_hold_s_, max_restarts_, restart_window_s_);
  }

 private:
  enum class State { IDLE, WAIT_STATIONARY, LATCHED };
  static const char *name(State s) {
    switch (s) { case State::IDLE: return "IDLE"; case State::WAIT_STATIONARY: return "WAIT_STATIONARY"; default: return "LATCHED"; }
  }

  void on_fusion_status(const Diag &m) {
    for (const auto &st : m.status) {
      if (st.name != "fusion") continue;
      for (const auto &kv : st.values) if (kv.key == "mode") mode_ = kv.value;
      last_status_ = Clock::now();
      have_status_ = true;
      if (mode_ == "VIO_ONLY" || mode_ == "FUSED") armed_ = true;
    }
  }

  void on_imu(const sensor_msgs::msg::Imu &m) {
    const auto &g = m.angular_velocity;
    const auto &a = m.linear_acceleration;
    const double gyro = std::sqrt(g.x * g.x + g.y * g.y + g.z * g.z);
    const double accel = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    const bool still = std::isfinite(gyro) && std::isfinite(accel) && gyro <= stationary_gyro_ &&
                       std::abs(accel - 9.80665) <= stationary_accel_tol_;
    last_imu_ = Clock::now();
    if (!still) still_since_.reset();
    else if (!still_since_) still_since_ = last_imu_;
  }

  bool stationary() const {
    return still_since_ && seconds_since(last_imu_) <= 0.5 && seconds_since(*still_since_) >= stationary_hold_s_;
  }

  void tick() {
    const bool fresh = have_status_ && seconds_since(last_status_) <= status_timeout_s_;
    const bool failed = fresh && mode_ == "VIO_FAILED";
    if (!failed) failed_since_.reset();
    else if (!failed_since_) failed_since_ = Clock::now();
    if (state_ == State::LATCHED) return;
    if (state_ == State::WAIT_STATIONARY) {
      if (!failed) { set_state(State::IDLE, "VIO recovered while waiting; no restart"); return; }
      const bool timed_out = seconds_since(wait_started_) >= stationary_timeout_s_;
      if (stationary() || timed_out) restart(timed_out ? "vehicle not confirmed stationary within timeout" : "vehicle stationary");
      return;
    }
    if (!armed_ || !failed || seconds_since(*failed_since_) < failed_hold_s_) return;
    if (last_restart_ && seconds_since(*last_restart_) < std::max(startup_grace_s_, cooldown_s_)) return;
    while (!restarts_.empty() && seconds_since(restarts_.front()) > restart_window_s_) restarts_.pop_front();
    if (static_cast<int>(restarts_.size()) >= max_restarts_) {
      set_state(State::LATCHED, "restart limit reached (" + std::to_string(max_restarts_) + " per " +
                std::to_string(static_cast<int>(restart_window_s_)) + " s); no more automatic restarts, operator must check VIO");
      RCLCPP_ERROR(get_logger(), "[VIO_SUPERVISOR_LATCHED] %s", reason_.c_str());
      return;
    }
    wait_started_ = Clock::now();
    set_state(State::WAIT_STATIONARY, "VIO_FAILED for " + std::to_string(failed_hold_s_) + " s; waiting for stationary vehicle");
  }

  void set_state(State s, const std::string &why) {
    if (s != state_ || why != reason_) RCLCPP_WARN(get_logger(), "[VIO_SUPERVISOR] %s: %s", name(s), why.c_str());
    state_ = s;
    reason_ = why;
  }

  void restart(const std::string &why) {
    while (waitpid(-1, nullptr, WNOHANG) > 0) {}
    const uid_t uid = getuid();
    // Never race the trial stop script or the GUI restart button.
    const int stop_fd = try_lock(lock_dir_ + "/nomad_visual_trial_stop_" + std::to_string(uid) + ".lock");
    if (stop_fd < 0) { set_state(State::IDLE, "trial stop in progress; restart skipped"); return; }
    struct Unlock { int fd; ~Unlock() { if (fd >= 0) close(fd); } } unlock_stop{stop_fd};
    // Same lock as the GUI 'VIO restart' button: the two never overlap.
    const int restart_fd = try_lock(lock_dir_ + "/nomad_vio_restart_" + std::to_string(uid) + ".lock");
    if (restart_fd < 0) { set_state(State::IDLE, "another VIO restart in progress; skipped"); return; }
    Unlock unlock_restart{restart_fd};

    const auto pointer = read_first_line(pointer_file_);
    if (!pointer || *pointer != run_dir_) {
      set_state(State::LATCHED, "trial run changed or ended; supervisor stops acting");
      return;
    }
    // Stop the tracked Basalt group recorded by the start script.
    if (const auto text = read_first_line(run_dir_ + "/vio.pid")) {
      pid_t pid = 0;
      try { pid = static_cast<pid_t>(std::stol(*text)); } catch (...) { pid = 0; }
      if (pid > 1 && kill(pid, 0) == 0) {
        const auto argv = cmdline_of(pid);
        const bool ours = (!argv.empty() && argv[0] == basalt_script_) ||
                          (argv.size() > 1 && argv[0].size() >= 4 && argv[0].substr(argv[0].size() - 4) == "bash" && argv[1] == basalt_script_);
        if (!ours || getpgid(pid) != pid || getsid(pid) != pid) {
          set_state(State::LATCHED, "vio.pid does not identify the tracked Basalt group; not touching it");
          return;
        }
        for (int sig : {SIGINT, SIGTERM, SIGKILL}) {
          kill(-pid, sig);
          const auto began = Clock::now();
          while (group_alive(pid) && seconds_since(began) < (sig == SIGKILL ? 0.5 : stop_step_s_))
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
          if (!group_alive(pid)) break;
        }
        if (group_alive(pid)) { set_state(State::LATCHED, "old VIO group did not stop"); return; }
      }
    }
    // New epoch: never smaller than wall seconds or the previous value.
    uint32_t epoch = static_cast<uint32_t>(std::time(nullptr));
    if (const auto prev = read_first_line(run_dir_ + "/vio_restart_epoch")) {
      try { const auto p = std::stoull(*prev); if (p >= epoch && p < 4294967295ULL) epoch = static_cast<uint32_t>(p + 1); } catch (...) {}
    }
    std_msgs::msg::UInt32 msg;
    msg.data = epoch;
    epoch_pub_->publish(msg);
    write_atomic(run_dir_ + "/vio_restart_epoch", std::to_string(epoch));

    // Start a fresh Basalt group exactly like the start script (setsid, wired profile).
    const std::string log = run_dir_ + "/vio.log";
    const std::string kept = run_dir_ + "/vio_before_supervisor_restart_" + std::to_string(std::time(nullptr)) + ".log";
    std::rename(log.c_str(), kept.c_str());
    std::vector<std::string> env_store;
    for (char **e = environ; *e; ++e) {
      const std::string kv(*e);
      if (kv.rfind("FASTRTPS_DEFAULT_PROFILES_FILE=", 0) == 0 || kv.rfind("ROS_LOG_DIR=", 0) == 0) continue;
      env_store.push_back(kv);
    }
    env_store.push_back("FASTRTPS_DEFAULT_PROFILES_FILE=" + vio_profile_);
    env_store.push_back("ROS_LOG_DIR=" + run_dir_ + "/ros");
    std::vector<char *> envp;
    for (auto &s : env_store) envp.push_back(s.data());
    envp.push_back(nullptr);
    std::string bash = "/bin/bash", script = basalt_script_;
    char *argv[] = {bash.data(), script.data(), nullptr};
    const int out = open(log.c_str(), O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0644);
    const int in = open("/dev/null", O_RDONLY | O_CLOEXEC);
    if (out < 0 || in < 0) { if (out >= 0) close(out); if (in >= 0) close(in); set_state(State::LATCHED, "cannot open VIO log"); return; }
    const pid_t child = fork();
    if (child == 0) {
      setsid();
      dup2(in, 0); dup2(out, 1); dup2(out, 2);
      execve(argv[0], argv, envp.data());
      _exit(127);
    }
    close(out); close(in);
    if (child < 0) { set_state(State::LATCHED, std::string("fork failed: ") + std::strerror(errno)); return; }
    write_atomic(run_dir_ + "/vio.pid", std::to_string(child));
    restarts_.push_back(Clock::now());
    last_restart_ = Clock::now();
    ++restart_total_;
    set_state(State::IDLE, "VIO restarted (" + why + "), epoch " + std::to_string(epoch) + ", pid " + std::to_string(child));
    RCLCPP_WARN(get_logger(), "[VIO_SUPERVISOR_RESTART] %s", reason_.c_str());
  }

  void report() {
    // Reap any finished child so it does not stay a zombie.
    while (waitpid(-1, nullptr, WNOHANG) > 0) {}
    Diag array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "vio_supervisor";
    st.level = state_ == State::LATCHED ? diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = name(state_);
    auto add = [&st](const std::string &k, const std::string &v) {
      diagnostic_msgs::msg::KeyValue kv; kv.key = k; kv.value = v; st.values.push_back(kv);
    };
    add("state", name(state_));
    add("reason", reason_);
    add("fusion_mode", mode_);
    add("armed", armed_ ? "true" : "false");
    add("restarts_total", std::to_string(restart_total_));
    add("restarts_in_window", std::to_string(restarts_.size()));
    add("stationary", stationary() ? "true" : "false");
    array.status.push_back(st);
    status_pub_->publish(array);
  }

  std::string run_dir_, pointer_file_, lock_dir_, basalt_script_, vio_profile_;
  double failed_hold_s_, startup_grace_s_, cooldown_s_, restart_window_s_, stationary_gyro_, stationary_accel_tol_,
      stationary_hold_s_, stationary_timeout_s_, status_timeout_s_, stop_step_s_;
  int max_restarts_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr epoch_pub_;
  rclcpp::Publisher<Diag>::SharedPtr status_pub_;
  rclcpp::Subscription<Diag>::SharedPtr status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_, report_timer_;
  State state_ = State::IDLE;
  std::string mode_, reason_ = "waiting for fusion status";
  bool have_status_ = false, armed_ = false;
  Clock::time_point last_status_{}, last_imu_{}, wait_started_{}, started_{};
  std::optional<Clock::time_point> failed_since_, still_since_, last_restart_;
  std::deque<Clock::time_point> restarts_;
  uint64_t restart_total_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try { rclcpp::spin(std::make_shared<VioSupervisor>()); }
  catch (const std::exception &e) { std::cerr << "vio_supervisor: " << e.what() << '\n'; code = 1; }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
