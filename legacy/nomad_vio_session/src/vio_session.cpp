#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

std::string json_string(const std::string &value) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : value) {
    switch (c) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\b': out << "\\b"; break;
      case '\f': out << "\\f"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (c < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<unsigned int>(c) << std::dec;
        } else {
          out << c;
        }
    }
  }
  out << '"';
  return out.str();
}

std::string csv_string(const std::string &value) {
  if (value.find_first_of(",\r\n\"") == std::string::npos) return value;
  std::string result = "\"";
  for (char c : value) {
    if (c == '"') result += '"';
    result += c;
  }
  return result + '"';
}

std::int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

template<typename Stamp>
std::int64_t stamp_ns(const Stamp &stamp) {
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

std::string new_id() {
  std::random_device random;
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (int i = 0; i < 4; ++i) out << std::setw(8) << random();
  return out.str();
}

// The command channel intentionally accepts only a flat object of JSON strings.
// It does not evaluate text, shell fragments, or paths supplied by the viewer.
class CommandParser {
 public:
  explicit CommandParser(const std::string &text) : text_(text) {}
  std::map<std::string, std::string> parse() {
    std::map<std::string, std::string> fields;
    consume('{');
    if (peek('}')) {
      consume('}');
    } else {
      while (true) {
        auto key = string();
        consume(':');
        auto value = string();
        if (!fields.emplace(key, value).second) fail();
        if (peek('}')) { consume('}'); break; }
        consume(',');
      }
    }
    whitespace();
    if (position_ != text_.size()) fail();
    return fields;
  }

 private:
  const std::string &text_;
  std::size_t position_ = 0;
  [[noreturn]] void fail() const { throw std::runtime_error("Invalid command JSON"); }
  void whitespace() {
    while (position_ < text_.size() &&
        (text_[position_] == ' ' || text_[position_] == '\t' ||
         text_[position_] == '\n' || text_[position_] == '\r')) ++position_;
  }
  bool peek(char c) { whitespace(); return position_ < text_.size() && text_[position_] == c; }
  void consume(char c) {
    whitespace();
    if (position_ == text_.size() || text_[position_++] != c) fail();
  }
  std::string string() {
    consume('"');
    std::string result;
    while (position_ < text_.size()) {
      unsigned char c = text_[position_++];
      if (c == '"') return result;
      if (c < 0x20) fail();
      if (c != '\\') { result += static_cast<char>(c); continue; }
      if (position_ == text_.size()) fail();
      char escaped = text_[position_++];
      switch (escaped) {
        case '"': case '\\': case '/': result += escaped; break;
        case 'b': result += '\b'; break;
        case 'f': result += '\f'; break;
        case 'n': result += '\n'; break;
        case 'r': result += '\r'; break;
        case 't': result += '\t'; break;
        default: fail();
      }
    }
    fail();
  }
};

struct Options {
  std::filesystem::path run_dir;
  std::filesystem::path basalt_script;
  bool probe_only = false;
  double duration = 0.0;
  std::string left_topic = "/oak/left/image_rect";
  std::string right_topic = "/oak/right/image_rect";
  std::string imu_topic = "/oak/imu/data";
  std::string odom_topic = "/basalt/odom";
};

void usage() {
  std::cerr << "vio_session --run-dir ABS --basalt-script ABS [--duration SEC]\n"
      "vio_session --probe-only --duration 10 [--run-dir ABS]\n"
      "Optional: --left-topic TOPIC --right-topic TOPIC --imu-topic TOPIC --odom-topic TOPIC\n"
      "stdin: {\"command\":\"restart_vio\",\"request_id\":\"unique-id\"}\n"
      "stdout: pose/status JSON lines; diagnostics and Basalt logs use separate files/stderr.\n";
}

Options parse_options(int argc, char **argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    auto value = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error("Missing value after " + arg);
      return argv[i];
    };
    if (arg == "--run-dir") options.run_dir = value();
    else if (arg == "--basalt-script") options.basalt_script = value();
    else if (arg == "--probe-only") options.probe_only = true;
    else if (arg == "--duration") options.duration = std::stod(value());
    else if (arg == "--left-topic") options.left_topic = value();
    else if (arg == "--right-topic") options.right_topic = value();
    else if (arg == "--imu-topic") options.imu_topic = value();
    else if (arg == "--odom-topic") options.odom_topic = value();
    else if (arg == "--help" || arg == "-h") { usage(); std::exit(0); }
    else throw std::runtime_error("Unknown option: " + arg);
  }
  if (!std::isfinite(options.duration) || options.duration < 0.0)
    throw std::runtime_error("--duration must be finite and nonnegative");
  if (!options.run_dir.empty() && !options.run_dir.is_absolute())
    throw std::runtime_error("--run-dir must be absolute");
  if (!options.probe_only) {
    if (options.run_dir.empty() || !options.basalt_script.is_absolute())
      throw std::runtime_error("--run-dir and absolute --basalt-script are required");
    if (!std::filesystem::is_regular_file(options.basalt_script))
      throw std::runtime_error("Basalt script is not a regular file");
  }
  return options;
}

struct RateStats {
  std::deque<Clock::time_point> arrivals;
  std::uint64_t count = 0;
  std::uint64_t backwards = 0;
  std::uint64_t duplicates = 0;
  std::int64_t last_stamp = 0;
  std::int64_t greatest_stamp = 0;
  double max_source_gap = 0.0;
  Clock::time_point last_arrival{};
  void add(std::int64_t stamp) {
    auto now = Clock::now();
    arrivals.push_back(now);
    last_arrival = now;
    prune(now);
    if (count != 0) {
      if (stamp < last_stamp) ++backwards;
      else if (stamp == last_stamp) ++duplicates;
      else max_source_gap = std::max(max_source_gap, (stamp - last_stamp) / 1e9);
    }
    last_stamp = stamp;
    greatest_stamp = std::max(greatest_stamp, stamp);
    ++count;
  }
  void prune(Clock::time_point now) {
    while (!arrivals.empty() && now - arrivals.front() > 5s) arrivals.pop_front();
  }
  double hz(Clock::time_point now) {
    prune(now);
    if (arrivals.size() < 2) return 0.0;
    const auto span = std::chrono::duration<double>(now - arrivals.front()).count();
    return span > 0.0 ? (arrivals.size() - 1) / span : 0.0;
  }
  double age(Clock::time_point now) const {
    return count ? std::chrono::duration<double>(now - last_arrival).count() : -1.0;
  }
};

struct ProcessInfo {
  pid_t pid = -1;
  pid_t group = -1;
  pid_t session = -1;
  unsigned long long start_ticks = 0;
  char state = '?';
};

bool process_info(pid_t pid, ProcessInfo &result) {
  std::ifstream stat("/proc/" + std::to_string(pid) + "/stat");
  std::string line;
  if (!std::getline(stat, line)) return false;
  auto end_name = line.rfind(')');
  if (end_name == std::string::npos) return false;
  std::istringstream fields(line.substr(end_name + 2));
  std::vector<std::string> data;
  std::string field;
  while (fields >> field) data.push_back(field);
  if (data.size() < 20) return false;
  try {
    result.pid = pid;
    result.state = data[0][0];
    result.group = static_cast<pid_t>(std::stol(data[2]));
    result.session = static_cast<pid_t>(std::stol(data[3]));
    result.start_ticks = std::stoull(data[19]);
  } catch (...) { return false; }
  return true;
}

// Only the group and session created by this instance's fork/setsid are targeted.
// The leader may exit before its frontend/backend children, so cleanup does not
// rely on the leader still being alive. A reused leader PID is explicitly rejected.
class BasaltProcess {
 public:
  ~BasaltProcess() { stop(); }
  pid_t pid() const { return pid_; }
  int exit_code() const { return exit_code_; }
  bool spawned() const { return pid_ > 0; }

  void start(const std::filesystem::path &script, const std::filesystem::path &log) {
    if (pid_ > 0) throw std::runtime_error("Previous Basalt group is still owned");
    const int output = ::open(log.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (output < 0) throw std::runtime_error("Cannot open Basalt log: " + std::string(std::strerror(errno)));
    const pid_t child = ::fork();
    if (child < 0) { ::close(output); throw std::runtime_error("fork failed"); }
    if (child == 0) {
      if (::setsid() < 0) ::_exit(126);
      const int input = ::open("/dev/null", O_RDONLY);
      if (input >= 0) { ::dup2(input, STDIN_FILENO); if (input > STDERR_FILENO) ::close(input); }
      if (::dup2(output, STDOUT_FILENO) < 0 || ::dup2(output, STDERR_FILENO) < 0) ::_exit(126);
      if (output > STDERR_FILENO) ::close(output);
      ::signal(SIGINT, SIG_DFL);
      ::signal(SIGTERM, SIG_DFL);
      ::signal(SIGPIPE, SIG_DFL);
      ::execl("/bin/bash", "bash", script.c_str(), static_cast<char *>(nullptr));
      const char message[] = "Could not exec /bin/bash for Basalt\n";
      const auto ignored = ::write(STDERR_FILENO, message, sizeof(message) - 1);
      (void)ignored;
      ::_exit(127);
    }
    ::close(output);
    pid_ = child;
    reaped_ = false;
    exit_code_ = 0;
    ProcessInfo info;
    for (int attempt = 0; attempt < 100; ++attempt) {
      if (process_info(child, info)) {
        start_ticks_ = info.start_ticks;
        if (info.session == child && info.group == child) return;
      }
      std::this_thread::sleep_for(1ms);
    }
    stop();
    throw std::runtime_error("Basalt child failed to establish its private process group");
  }

  bool poll_exit() {
    if (pid_ <= 0 || reaped_) return reaped_;
    int status = 0;
    const auto result = ::waitpid(pid_, &status, WNOHANG);
    if (result == pid_) {
      reaped_ = true;
      exit_code_ = WIFEXITED(status) ? WEXITSTATUS(status) :
          (WIFSIGNALED(status) ? 128 + WTERMSIG(status) : 255);
      return true;
    }
    if (result < 0 && errno == ECHILD) { reaped_ = true; exit_code_ = 255; return true; }
    return false;
  }

  void stop() noexcept {
    if (pid_ <= 0) return;
    signal_group(SIGINT);
    if (!wait_group(3s)) {
      signal_group(SIGTERM);
      if (!wait_group(2s)) {
        signal_group(SIGKILL);
        wait_group(1s);
      }
    }
    poll_exit();
    if (!reaped_) {
      // A child that never reached setsid still belongs to us; do not signal
      // the parent's process group when handling that startup failure.
      ProcessInfo info;
      if (process_info(pid_, info) && info.start_ticks == start_ticks_) ::kill(pid_, SIGKILL);
      int status = 0;
      while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {}
    }
    pid_ = -1;
    start_ticks_ = 0;
    reaped_ = false;
  }

 private:
  pid_t pid_ = -1;
  unsigned long long start_ticks_ = 0;
  bool reaped_ = false;
  int exit_code_ = 0;

  std::vector<pid_t> owned_members() const noexcept {
    std::vector<pid_t> members;
    if (pid_ <= 0) return members;
    ProcessInfo leader;
    if (process_info(pid_, leader) && start_ticks_ != 0 && leader.start_ticks != start_ticks_) return members;
    std::error_code error;
    for (std::filesystem::directory_iterator it("/proc", error), end; !error && it != end; it.increment(error)) {
      auto name = it->path().filename().string();
      if (name.empty() || !std::all_of(name.begin(), name.end(), [](char c) { return c >= '0' && c <= '9'; })) continue;
      ProcessInfo info;
      try {
        if (process_info(static_cast<pid_t>(std::stol(name)), info) &&
            info.group == pid_ && info.session == pid_ &&
            info.start_ticks >= start_ticks_ && info.state != 'Z' && info.state != 'X') members.push_back(info.pid);
      } catch (...) {}
    }
    return members;
  }
  void signal_group(int signal) noexcept {
    if (!owned_members().empty()) ::kill(-pid_, signal);
  }
  bool wait_group(Clock::duration timeout) noexcept {
    const auto deadline = Clock::now() + timeout;
    do {
      poll_exit();
      if (owned_members().empty()) return true;
      std::this_thread::sleep_for(25ms);
    } while (Clock::now() < deadline);
    return owned_members().empty();
  }
};

class StdinFlags {
 public:
  StdinFlags() : flags_(::fcntl(STDIN_FILENO, F_GETFL)) {
    if (flags_ >= 0) ::fcntl(STDIN_FILENO, F_SETFL, flags_ | O_NONBLOCK);
  }
  ~StdinFlags() { if (flags_ >= 0) ::fcntl(STDIN_FILENO, F_SETFL, flags_); }
 private:
  int flags_;
};

class VioSession {
 public:
  explicit VioSession(Options options) : options_(std::move(options)),
      node_(std::make_shared<rclcpp::Node>("nomad_vio_session")) {
    if (!options_.run_dir.empty()) std::filesystem::create_directories(options_.run_dir);
    auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
    if (options_.probe_only) {
      // The dedicated probe measures actual image delivery. A normal VIO
      // session must not add another full-image DDS reader beside Basalt:
      // separate reliable readers can duplicate the unicast image traffic.
      auto image_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
      left_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(options_.left_topic, image_qos,
          [this](sensor_msgs::msg::Image::ConstSharedPtr message) { left_.add(stamp_ns(message->header.stamp)); });
      right_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(options_.right_topic, image_qos,
          [this](sensor_msgs::msg::Image::ConstSharedPtr message) { right_.add(stamp_ns(message->header.stamp)); });
    } else {
      rates_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
          "/oak/publish_rates", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
          [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr message) {
            if (message->data.size() < 2 || !std::isfinite(message->data[0]) ||
                !std::isfinite(message->data[1]) || message->data[0] < 0.0 || message->data[1] < 0.0) return;
            publisher_image_hz_ = message->data[0];
            publisher_imu_hz_ = message->data[1];
            rates_arrival_ = Clock::now();
            ++rates_count_;
          });
    }
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(options_.imu_topic, imu_qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { imu_.add(stamp_ns(message->header.stamp)); });
    executor_.add_node(node_);
  }

  ~VioSession() {
    odom_sub_.reset();
    child_.stop();
    if (csv_) csv_.flush();
  }

  int run() {
    const auto began = Clock::now();
    if (options_.probe_only) {
      session_id_ = new_id();
      session_started_ns_ = wall_ns();
      state_ = "waiting";
    } else {
      begin_session(false, "");
    }
    StdinFlags stdin_flags;
    auto next_status = Clock::now();
    auto next_flush = Clock::now() + 1s;
    bool eof = false;
    while (rclcpp::ok() && !quit_) {
      executor_.spin_some(10ms);
      const auto now = Clock::now();
      if (options_.probe_only && left_.count && right_.count && imu_.count) state_ = "running";
      if (!options_.probe_only) {
        if (child_.spawned() && child_.poll_exit()) {
          const int exit = child_.exit_code();
          child_.stop();
          state_ = "error";
          error_ = "Basalt launcher exited with code " + std::to_string(exit);
          emit_status();
        }
        if ((state_ == "waiting" || state_ == "restarting") && now >= pose_deadline_) {
          state_ = "error";
          error_ = "No fresh Basalt pose within 20 seconds";
          emit_status();
        }
      }
      if (now >= next_status) { emit_status(); next_status = now + 1s; }
      if (now >= next_flush) {
        if (csv_) { csv_.flush(); if (!csv_) throw std::runtime_error("Trajectory CSV write failed"); }
        next_flush = now + 1s;
      }
      if (options_.duration > 0.0 && std::chrono::duration<double>(now - began).count() >= options_.duration) break;
      if (!eof) eof = read_commands();
      if (eof && !options_.probe_only) break;
      pollfd descriptor{eof ? -1 : STDIN_FILENO, POLLIN, 0};
      // spin_some handles each ready entity once; a 10 ms pause here would
      // cap the IMU callback near 100 Hz even when the sensor sends 200 Hz.
      ::poll(&descriptor, 1, 1);
    }
    odom_sub_.reset();
    child_.stop();
    if (csv_) csv_.flush();
    write_metadata(true);
    return state_ == "error" ? 1 : 0;
  }

 private:
  Options options_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub_, right_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr rates_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  RateStats left_, right_, imu_, odom_;
  BasaltProcess child_;
  std::ofstream csv_;
  std::filesystem::path csv_path_;
  std::filesystem::path basalt_log_;
  std::string session_id_, request_id_, error_, stdin_buffer_;
  std::string state_ = "waiting";
  std::int64_t minimum_pose_stamp_ = 0;
  std::int64_t session_started_ns_ = 0;
  std::uint64_t stale_poses_ = 0;
  std::uint64_t rates_count_ = 0;
  double publisher_image_hz_ = 0.0;
  double publisher_imu_hz_ = 0.0;
  Clock::time_point rates_arrival_{};
  bool quit_ = false;
  bool dropping_command_ = false;
  Clock::time_point pose_deadline_ = Clock::now();

  void begin_session(bool restart, const std::string &request) {
    request_id_ = request;
    error_.clear();
    state_ = restart ? "restarting" : "waiting";
    emit_status();
    odom_sub_.reset();
    child_.stop();
    if (csv_.is_open()) { csv_.flush(); csv_.close(); }
    // Drain sensor callbacks before choosing the source-time watermark. These
    // times are from OAK, so Jetson/Pi wall-clock offsets do not affect gating.
    executor_.spin_some(20ms);
    minimum_pose_stamp_ = restart ? imu_.greatest_stamp : 0;
    odom_ = RateStats{};
    stale_poses_ = 0;
    session_id_ = new_id();
    session_started_ns_ = wall_ns();
    csv_path_ = options_.run_dir / ("trajectory_" + session_id_ + ".csv");
    basalt_log_ = options_.run_dir / ("basalt_" + session_id_ + ".log");
    csv_.clear();
    csv_.open(csv_path_, std::ios::out | std::ios::trunc);
    if (!csv_) throw std::runtime_error("Cannot open trajectory CSV");
    csv_ << "timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,frame_id\n" << std::setprecision(17);
    csv_.flush();
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(options_.odom_topic,
        rclcpp::QoS(rclcpp::KeepLast(20)).reliable().durability_volatile(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { on_pose(*message); });
    child_.start(options_.basalt_script, basalt_log_);
    pose_deadline_ = Clock::now() + 20s;
    write_metadata(false);
    emit_status();
  }

  void on_pose(const nav_msgs::msg::Odometry &message) {
    if (state_ == "error") return;
    const auto stamp = stamp_ns(message.header.stamp);
    if (stamp <= minimum_pose_stamp_) { ++stale_poses_; return; }
    const auto &p = message.pose.pose.position;
    const auto &q = message.pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) return;
    odom_.add(stamp);
    csv_ << stamp << ',' << p.x << ',' << p.y << ',' << p.z << ','
        << q.x << ',' << q.y << ',' << q.z << ',' << q.w << ',' << csv_string(message.header.frame_id) << '\n';
    if (state_ != "running") {
      state_ = "running";
      error_.clear();
      emit_status();
    }
    std::cout << "{\"type\":\"pose\",\"session_id\":" << json_string(session_id_)
        << ",\"t\":" << std::setprecision(17) << stamp / 1e9
        << ",\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z << "}\n" << std::flush;
  }

  std::string status_json() {
    const auto now = Clock::now();
    const double left_hz = left_.hz(now), right_hz = right_.hz(now);
    const double rates_age = rates_count_ ? std::chrono::duration<double>(now - rates_arrival_).count() : -1.0;
    const double image_hz = options_.probe_only ? (left_hz + right_hz) * 0.5 :
        (rates_count_ && rates_age <= 3.0 ? publisher_image_hz_ : 0.0);
    const double image_age = options_.probe_only ? std::max(left_.age(now), right_.age(now)) : rates_age;
    std::ostringstream out;
    out << std::setprecision(10)
        << "{\"type\":\"status\",\"session_id\":" << json_string(session_id_)
        << ",\"state\":" << json_string(state_)
        << ",\"request_id\":" << json_string(request_id_)
        << ",\"error\":" << json_string(error_)
        << ",\"odom_hz\":" << odom_.hz(now)
        << ",\"image_hz\":" << image_hz
        << ",\"image_hz_source\":" << json_string(options_.probe_only ? "receiver" : "publisher")
        << ",\"imu_hz\":" << imu_.hz(now)
        << ",\"odom_count\":" << odom_.count
        << ",\"imu_count\":" << imu_.count
        << ",\"odom_age_s\":" << odom_.age(now)
        << ",\"image_age_s\":" << image_age
        << ",\"imu_age_s\":" << imu_.age(now)
        << ",\"imu_max_source_gap_s\":" << imu_.max_source_gap
        << ",\"odom_max_source_gap_s\":" << odom_.max_source_gap
        << ",\"imu_stamp_backwards\":" << imu_.backwards
        << ",\"stale_poses_ignored\":" << stale_poses_
        << ",\"basalt_pid\":" << child_.pid()
        << ",\"trajectory_csv\":" << json_string(csv_path_.string());
    if (options_.probe_only) {
      out << ",\"left_hz\":" << left_hz << ",\"right_hz\":" << right_hz
          << ",\"left_count\":" << left_.count << ",\"right_count\":" << right_.count
          << ",\"left_max_source_gap_s\":" << left_.max_source_gap
          << ",\"right_max_source_gap_s\":" << right_.max_source_gap
          << ",\"left_stamp_backwards\":" << left_.backwards
          << ",\"right_stamp_backwards\":" << right_.backwards;
    } else {
      out << ",\"publisher_imu_hz\":" << publisher_imu_hz_
          << ",\"publish_rates_count\":" << rates_count_;
    }
    out << '}';
    return out.str();
  }

  void emit_status() {
    std::cout << status_json() << '\n' << std::flush;
    write_metadata(false);
  }

  void write_metadata(bool stopped) {
    if (options_.run_dir.empty()) return;
    const auto temporary = options_.run_dir / "session_state.json.tmp";
    const auto destination = options_.run_dir / "session_state.json";
    std::ofstream metadata(temporary, std::ios::out | std::ios::trunc);
    if (!metadata) throw std::runtime_error("Cannot write session state");
    const auto status = status_json();
    metadata << status.substr(0, status.size() - 1)
        << ",\"session_started_wall_ns\":" << session_started_ns_
        << ",\"saved_wall_ns\":" << wall_ns()
        << ",\"session_pid\":" << ::getpid()
        << ",\"basalt_pgid\":" << child_.pid()
        << ",\"basalt_log\":" << json_string(basalt_log_.string())
        << ",\"minimum_pose_capture_stamp_ns\":" << minimum_pose_stamp_
        << ",\"probe_only\":" << (options_.probe_only ? "true" : "false")
        << ",\"stopped\":" << (stopped ? "true" : "false") << "}\n";
    metadata.close();
    if (!metadata) throw std::runtime_error("Session state write failed");
    std::filesystem::rename(temporary, destination);
  }

  void command_error(const std::string &request, const std::string &error) {
    // A malformed or overlapping request must not overwrite an active session's
    // state or the acknowledgement associated with its pending restart.
    auto saved_request = request_id_, saved_error = error_, saved_state = state_;
    request_id_ = request;
    error_ = error;
    state_ = "error";
    std::cout << status_json() << '\n' << std::flush;
    request_id_ = saved_request;
    error_ = saved_error;
    state_ = saved_state;
  }

  void handle_command(const std::string &line) {
    if (line.empty()) return;
    std::string request;
    try {
      const auto fields = CommandParser(line).parse();
      auto id = fields.find("request_id");
      if (id != fields.end()) request = id->second;
      if (request.empty() || request.size() > 80 ||
          !std::all_of(request.begin(), request.end(), [](unsigned char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') || c == '-' || c == '_' || c == ':' || c == '.';
          })) throw std::runtime_error("request_id must contain 1..80 identifier characters");
      auto command = fields.find("command");
      if (command == fields.end() || command->second != "restart_vio" || fields.size() != 2)
        throw std::runtime_error("Only restart_vio with request_id is supported");
      if (options_.probe_only) throw std::runtime_error("Restart is unavailable in probe-only mode");
      if (request == request_id_) {
        emit_status();
        return;
      }
      if (state_ == "restarting") throw std::runtime_error("A VIO restart is already pending");
      try {
        begin_session(true, request);
      } catch (const std::exception &error) {
        child_.stop();
        state_ = "error";
        error_ = error.what();
        emit_status();
      }
    } catch (const std::exception &error) {
      command_error(request, error.what());
    }
  }

  bool read_commands() {
    std::array<char, 4096> data{};
    for (;;) {
      const auto length = ::read(STDIN_FILENO, data.data(), data.size());
      if (length == 0) return true;
      if (length < 0) {
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) return false;
        throw std::runtime_error("stdin read failed");
      }
      for (ssize_t i = 0; i < length; ++i) {
        const char c = data[static_cast<std::size_t>(i)];
        if (c == '\n') {
          if (!dropping_command_) handle_command(stdin_buffer_);
          stdin_buffer_.clear();
          dropping_command_ = false;
        } else if (!dropping_command_) {
          stdin_buffer_ += c;
          if (stdin_buffer_.size() > 4096) {
            command_error("", "Command line exceeds 4096 bytes");
            stdin_buffer_.clear();
            dropping_command_ = true;
          }
        }
      }
    }
  }
};
}  // namespace

int main(int argc, char **argv) {
  std::signal(SIGPIPE, SIG_IGN);
  ::setenv("RCUTILS_LOGGING_USE_STDOUT", "0", 1);
  try {
    auto options = parse_options(argc, argv);
    rclcpp::init(0, nullptr);
    int exit_code = 0;
    {
      VioSession session(std::move(options));
      exit_code = session.run();
    }
    rclcpp::shutdown();
    return exit_code;
  } catch (const std::exception &error) {
    std::cerr << "vio_session: " << error.what() << '\n';
    std::cout << "{\"type\":\"status\",\"session_id\":\"\",\"state\":\"error\",\"request_id\":\"\",\"error\":"
        << json_string(error.what()) << "}\n" << std::flush;
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
