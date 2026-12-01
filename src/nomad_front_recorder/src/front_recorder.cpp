// Pi5 front video recorder: saves the OAK left image that Pi5 already receives
// for VIO (mono, about 10 Hz) as 1-minute MJPEG AVI segments plus a CSV of the
// original image stamps, and keeps a small status.json for the GUI check.
//
// It only subscribes; it publishes nothing and never touches VIO. Frames are
// copied into a short queue and written by a worker thread, so a slow SD card
// drops frames (counted) instead of delaying the ROS executor.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <sys/statvfs.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using Image = sensor_msgs::msg::Image;
using CompressedImage = sensor_msgs::msg::CompressedImage;

namespace {
int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
double free_gb(const fs::path &dir) {
  struct statvfs s {};
  if (statvfs(dir.c_str(), &s) != 0) return -1.0;
  return static_cast<double>(s.f_bavail) * s.f_frsize / 1e9;
}
std::string json_escape(const std::string &v) {
  std::string o;
  for (char c : v) {
    if (c == '"' || c == '\\') o += '\\';
    if (static_cast<unsigned char>(c) >= 0x20) o += c;
  }
  return o;
}
}  // namespace

struct Frame {
  cv::Mat image;       // CV_8UC1 or CV_8UC3 (BGR); empty for JPEG input
  std::vector<uint8_t> jpeg;  // compressed input: written to disk as received
  int64_t stamp_ns;    // original header stamp
  int64_t received_ns; // Pi5 wall clock at receive
};

class FrontRecorder : public rclcpp::Node {
 public:
  FrontRecorder() : Node("front_recorder") {
    topic_ = declare_parameter<std::string>("topic", "/oak/left/image_rect");
    std::string run_dir = declare_parameter<std::string>("run_dir", "");
    const std::string pointer = declare_parameter<std::string>("pointer_file", "/tmp/nomad_integrated_pi_run_dir");
    segment_s_ = declare_parameter<double>("segment_s", 60.0);
    fps_ = declare_parameter<double>("fps", 10.0);
    min_free_gb_ = declare_parameter<double>("min_free_gb", 5.0);
    queue_max_ = static_cast<size_t>(declare_parameter<int>("queue_max", 30));
    // true: topic is sensor_msgs/CompressedImage JPEG (OAK color encoded on the
    // camera); frames are stored byte-for-byte as .mjpeg, no decode/re-encode.
    compressed_ = declare_parameter<bool>("compressed", false);
    if (run_dir.empty()) {
      std::ifstream in(pointer);
      std::getline(in, run_dir);
    }
    if (run_dir.empty() || !fs::is_directory(run_dir)) {
      throw std::runtime_error("run_dir missing: set run_dir or pointer_file");
    }
    if (segment_s_ < 5.0 || segment_s_ > 600.0 || fps_ <= 0.0 || fps_ > 60.0 || queue_max_ < 1) {
      throw std::runtime_error("invalid recorder parameters");
    }
    out_dir_ = fs::path(run_dir) / "front_video";
    fs::create_directories(out_dir_);
    started_ns_ = wall_ns();
    write_status("WAITING");
    if (compressed_) {
      compressed_sub_ = create_subscription<CompressedImage>(
          topic_, rclcpp::SensorDataQoS(), [this](CompressedImage::ConstSharedPtr m) { on_jpeg(*m); });
    } else {
      sub_ = create_subscription<Image>(topic_, rclcpp::SensorDataQoS(),
                                        [this](Image::ConstSharedPtr m) { on_image(*m); });
    }
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { write_status(); });
    worker_ = std::thread([this] { work(); });
    RCLCPP_INFO(get_logger(), "FRONT_RECORDER topic=%s (%s) dir=%s segment=%.0fs", topic_.c_str(),
                compressed_ ? "jpeg passthrough" : "raw image", out_dir_.c_str(), segment_s_);
  }

  ~FrontRecorder() override { finish(); }

  void finish() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_) return;
      stopping_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    write_status("STOPPED");
    RCLCPP_INFO(get_logger(), "FRONT_RECORDER stopped frames=%llu dropped=%llu segments=%d",
                static_cast<unsigned long long>(frames_.load()),
                static_cast<unsigned long long>(dropped_.load()), segments_.load());
  }

 private:
  void on_jpeg(const CompressedImage &m) {
    const auto &d = m.data;
    const bool jpeg = m.format.find("jpeg") != std::string::npos || m.format.find("jpg") != std::string::npos;
    if (!jpeg || d.size() < 4 || d[0] != 0xFF || d[1] != 0xD8 || d[d.size() - 2] != 0xFF || d[d.size() - 1] != 0xD9) {
      if (bad_encoding_.empty()) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        bad_encoding_ = "compressed:" + m.format.substr(0, 32);
      }
      ++rejected_;
      return;
    }
    Frame f;
    f.jpeg = d;
    f.stamp_ns = static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL + m.header.stamp.nanosec;
    f.received_ns = wall_ns();
    enqueue(std::move(f));
  }

  void enqueue(Frame &&f) {
    last_received_ns_ = f.received_ns;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_) return;
      if (queue_.size() >= queue_max_) {
        ++dropped_;
        return;
      }
      queue_.push_back(std::move(f));
    }
    cv_.notify_one();
  }

  void on_image(const Image &m) {
    cv::Mat view;
    if (m.encoding == "mono8" || m.encoding == "8UC1") {
      view = cv::Mat(m.height, m.width, CV_8UC1, const_cast<uint8_t *>(m.data.data()), m.step);
    } else if (m.encoding == "bgr8" || m.encoding == "rgb8") {
      view = cv::Mat(m.height, m.width, CV_8UC3, const_cast<uint8_t *>(m.data.data()), m.step);
    } else {
      if (bad_encoding_.empty()) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        bad_encoding_ = m.encoding;
      }
      ++rejected_;
      return;
    }
    if (m.data.size() < static_cast<size_t>(m.step) * m.height || m.width == 0 || m.height == 0) {
      ++rejected_;
      return;
    }
    Frame f;
    if (m.encoding == "rgb8") cv::cvtColor(view, f.image, cv::COLOR_RGB2BGR);
    else f.image = view.clone();
    f.stamp_ns = static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL + m.header.stamp.nanosec;
    f.received_ns = wall_ns();
    enqueue(std::move(f));
  }

  void work() {
    for (;;) {
      Frame f;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (queue_.empty()) break;  // stopping and drained
        f = std::move(queue_.front());
        queue_.pop_front();
      }
      write_frame(f);
    }
    close_segment();
  }

  // JPEG input: append the bytes to seg_NNNN.mjpeg (a plain MJPEG stream that
  // ffmpeg/VLC read directly); the CSV keeps each frame's stamp, offset and size.
  void write_jpeg(const Frame &f) {
    const bool too_long = mjpeg_.is_open() && f.received_ns - segment_started_ns_ >= segment_s_ * 1e9;
    if (too_long) close_segment();
    if (!mjpeg_.is_open()) {
      if (disk_low_ || free_gb(out_dir_) < min_free_gb_) {
        disk_low_ = true;
        ++dropped_;
        return;
      }
      char name[32];
      std::snprintf(name, sizeof(name), "seg_%04d", segments_.load());
      const fs::path video = out_dir_ / (std::string(name) + ".mjpeg");
      mjpeg_.open(video, std::ios::binary | std::ios::trunc);
      if (!mjpeg_) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        error_ = "cannot open " + video.string();
        ++dropped_;
        return;
      }
      csv_.open(out_dir_ / (std::string(name) + ".csv"));
      csv_ << "frame,stamp_ns,received_ns,offset,bytes\n";
      segment_started_ns_ = f.received_ns;
      segment_frames_ = 0;
      segment_offset_ = 0;
      {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_file_ = video.filename().string();
        backend_ = "jpeg_passthrough";
      }
      ++segments_;
    }
    mjpeg_.write(reinterpret_cast<const char *>(f.jpeg.data()), static_cast<std::streamsize>(f.jpeg.size()));
    csv_ << segment_frames_++ << ',' << f.stamp_ns << ',' << f.received_ns << ',' << segment_offset_ << ','
         << f.jpeg.size() << '\n';
    segment_offset_ += f.jpeg.size();
    ++frames_;
    if (first_stamp_ns_ == 0) first_stamp_ns_ = f.stamp_ns;
    last_stamp_ns_ = f.stamp_ns;
  }

  void write_frame(const Frame &f) {
    if (!f.jpeg.empty()) {
      write_jpeg(f);
      return;
    }
    // Writers get 3 channels: OpenCV's built-in MJPEG writer breaks 1-channel input
    // (checked 2026-11-11: decoder errors, mean error 13/255).
    cv::Mat bgr;
    if (f.image.channels() == 1) cv::cvtColor(f.image, bgr, cv::COLOR_GRAY2BGR);
    else bgr = f.image;
    const bool size_changed = writer_.isOpened() && bgr.size() != size_;
    const bool too_long = writer_.isOpened() && f.received_ns - segment_started_ns_ >= segment_s_ * 1e9;
    if (size_changed || too_long) close_segment();
    if (!writer_.isOpened()) {
      if (disk_low_ || free_gb(out_dir_) < min_free_gb_) {
        disk_low_ = true;
        ++dropped_;
        return;
      }
      char name[32];
      std::snprintf(name, sizeof(name), "seg_%04d", segments_.load());
      const fs::path video = out_dir_ / (std::string(name) + ".avi");
      size_ = bgr.size();
      // FFmpeg's MJPEG encoder first (OpenCV's built-in one emits malformed JPEG
      // segments on some frames); the built-in writer is only a fallback.
      const int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
      bool opened = writer_.open(video.string(), cv::CAP_FFMPEG, fourcc, fps_, size_, true);
      if (opened) backend_ = "ffmpeg";
      else if ((opened = writer_.open(video.string(), cv::CAP_OPENCV_MJPEG, fourcc, fps_, size_, true))) backend_ = "opencv_mjpeg";
      if (!opened) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        error_ = "cannot open " + video.string();
        ++dropped_;
        return;
      }
      csv_.open(out_dir_ / (std::string(name) + ".csv"));
      csv_ << "frame,stamp_ns,received_ns,width,height\n";
      segment_started_ns_ = f.received_ns;
      segment_frames_ = 0;
      {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_file_ = video.filename().string();
      }
      ++segments_;
    }
    writer_.write(bgr);
    csv_ << segment_frames_++ << ',' << f.stamp_ns << ',' << f.received_ns << ',' << f.image.cols << ','
         << f.image.rows << '\n';
    ++frames_;
    if (first_stamp_ns_ == 0) first_stamp_ns_ = f.stamp_ns;
    last_stamp_ns_ = f.stamp_ns;
  }

  void close_segment() {
    if (writer_.isOpened()) writer_.release();
    if (mjpeg_.is_open()) mjpeg_.close();
    if (csv_.is_open()) csv_.close();
  }

  void write_status(const char *forced = nullptr) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    const int64_t now = wall_ns();
    const int64_t last = last_received_ns_.load();
    const double age = last ? (now - last) / 1e9 : -1.0;
    std::string state;
    if (forced) state = forced;
    else if (!error_.empty()) state = "ERROR";
    else if (disk_low_) state = "DISK_LOW";
    else if (last == 0) state = "WAITING";
    else state = age <= 3.0 ? "RECORDING" : "NO_IMAGES";
    uintmax_t bytes = 0;
    std::error_code ec;
    for (const auto &e : fs::directory_iterator(out_dir_, ec)) {
      if (e.is_regular_file(ec)) bytes += e.file_size(ec);
    }
    const double duration = first_stamp_ns_ && last_stamp_ns_ > first_stamp_ns_
                                ? (last_stamp_ns_ - first_stamp_ns_) / 1e9 : 0.0;
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(2);
    o << "{\"state\":\"" << state << "\",\"topic\":\"" << json_escape(topic_) << "\",\"dir\":\""
      << json_escape(out_dir_.string()) << "\",\"file\":\"" << json_escape(current_file_) << "\",\"backend\":\"" << backend_ << "\",\"segments\":"
      << segments_.load() << ",\"frames\":" << frames_.load() << ",\"dropped\":" << dropped_.load()
      << ",\"rejected\":" << rejected_.load() << ",\"duration_s\":" << duration << ",\"bytes\":" << bytes
      << ",\"free_gb\":" << free_gb(out_dir_) << ",\"last_frame_age_s\":" << age
      << ",\"started_unix\":" << started_ns_ / 1000000000LL << ",\"updated_unix\":" << now / 1000000000LL
      << ",\"pid\":" << getpid() << ",\"error\":\"" << json_escape(error_.empty() && !bad_encoding_.empty()
                                                                   ? "unsupported encoding " + bad_encoding_
                                                                   : error_)
      << "\"}\n";
    const fs::path tmp = out_dir_ / "status.json.tmp";
    {
      std::ofstream out(tmp, std::ios::trunc);
      out << o.str();
    }
    fs::rename(tmp, out_dir_ / "status.json", ec);
  }

  std::string topic_;
  fs::path out_dir_;
  double segment_s_ = 60.0, fps_ = 10.0, min_free_gb_ = 5.0;
  size_t queue_max_ = 30;
  int64_t started_ns_ = 0;
  rclcpp::Subscription<Image>::SharedPtr sub_;
  rclcpp::Subscription<CompressedImage>::SharedPtr compressed_sub_;
  bool compressed_ = false;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::mutex mutex_, status_mutex_;
  std::condition_variable cv_;
  std::deque<Frame> queue_;
  bool stopping_ = false;
  std::thread worker_;

  // Worker-owned writer state (status reads are tolerant of small races).
  cv::VideoWriter writer_;
  std::ofstream mjpeg_;
  uint64_t segment_offset_ = 0;
  std::ofstream csv_;
  cv::Size size_;
  int64_t segment_started_ns_ = 0;
  uint64_t segment_frames_ = 0;
  std::string current_file_, error_, bad_encoding_, backend_;
  std::atomic<bool> disk_low_{false};
  std::atomic<int64_t> last_received_ns_{0};
  std::atomic<int64_t> first_stamp_ns_{0}, last_stamp_ns_{0};
  std::atomic<uint64_t> frames_{0}, dropped_{0}, rejected_{0};
  std::atomic<int> segments_{0};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<FrontRecorder> node;
  try {
    node = std::make_shared<FrontRecorder>();
  } catch (const std::exception &e) {
    std::fprintf(stderr, "FRONT_RECORDER ERROR %s\n", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::spin(node);  // SIGINT/SIGTERM end the spin
  node->finish();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
