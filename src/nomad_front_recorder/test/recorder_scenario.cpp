// Synthetic check of front_recorder. Started by run_recorder_scenario.sh.
//   recorder_scenario publish DIR   publishes fake mono frames and checks live status
//   recorder_scenario verify DIR    checks the files after the recorder stopped
// No real camera, VIO or vehicle is involved.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/imgcodecs.hpp>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <regex>
#include <sstream>
#include <vector>
#include <string>
#include <thread>

namespace fs = std::filesystem;
using namespace std::chrono_literals;

static std::string slurp(const fs::path &p) {
  std::ifstream in(p);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
static std::string field(const std::string &json, const std::string &key) {
  std::smatch m;
  std::regex re("\"" + key + "\":\"?([^\",}]*)");
  return std::regex_search(json, m, re) ? m[1].str() : "";
}

static int failed = 0;
static void check(const std::string &name, bool pass, const std::string &info = "") {
  std::cout << (pass ? "PASS " : "FAIL ") << name << (info.empty() ? "" : "  [" + info + "]") << "\n" << std::flush;
  if (!pass) ++failed;
}

static bool jpeg_mode = false;

static int publish(const fs::path &dir) {
  auto node = std::make_shared<rclcpp::Node>("recorder_scenario");
  auto pub = node->create_publisher<sensor_msgs::msg::Image>("/test_front/image", rclcpp::SensorDataQoS());
  auto jpub = node->create_publisher<sensor_msgs::msg::CompressedImage>("/test_front/compressed", rclcpp::SensorDataQoS());
  const fs::path status = dir / "front_video" / "status.json";
  auto wait_for = [&](const std::function<bool()> &ok, double s) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
      if (ok()) return true;
      std::this_thread::sleep_for(50ms);
    }
    return false;
  };
  check("0 status WAITING before images",
        wait_for([&] { return field(slurp(status), "state") == "WAITING"; }, 10.0), slurp(status));
  wait_for([&] { return (jpeg_mode ? jpub->get_subscription_count() : pub->get_subscription_count()) > 0; }, 5.0);
  wait_for([] { return false; }, 1.5);  // best effort: let discovery settle before the first frame

  if (jpeg_mode) {
    sensor_msgs::msg::CompressedImage bad;
    bad.format = "png"; bad.data = {0x89, 'P', 'N', 'G'};
    jpub->publish(bad);
  } else {
    sensor_msgs::msg::Image bad;
    bad.encoding = "16UC1"; bad.width = 4; bad.height = 4; bad.step = 8; bad.data.assign(32, 0);
    pub->publish(bad);
  }
  wait_for([] { return false; }, 0.3);

  const int frames = 120;  // 12 s at 10 Hz -> 3 segments of 5 s
  for (int i = 0; i < frames; ++i) {
    sensor_msgs::msg::Image m;
    m.header.stamp = node->now();
    m.header.frame_id = "oak_left";
    m.encoding = "mono8"; m.width = 640; m.height = 480; m.step = 640;
    // Odd flat values: OpenCV's built-in MJPEG encoder mis-encodes a perfectly flat
    // frame of exactly 128 (zero DC); real camera frames never are. Every 10th frame
    // carries texture so the check below also covers a natural-looking image.
    m.data.assign(640 * 480, static_cast<uint8_t>(i * 2 + 1));
    if (i % 10 == 5)
      for (size_t k = 0; k < m.data.size(); ++k) m.data[k] = static_cast<uint8_t>((k % 640) / 5 + (k / 640) / 5);
    if (jpeg_mode) {
      cv::Mat color(360, 640, CV_8UC3);
      for (int r = 0; r < 360; ++r)
        for (int c = 0; c < 640; ++c) color.at<cv::Vec3b>(r, c) = cv::Vec3b((c + i) % 256, r % 256, (2 * i) % 256);
      sensor_msgs::msg::CompressedImage j;
      j.header = m.header;
      j.format = "jpeg";
      cv::imencode(".jpg", color, j.data);
      jpub->publish(j);
    } else {
      pub->publish(m);
    }
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(100ms);
    if (i == 60) {
      const std::string s = slurp(status);
      check("1 status RECORDING while images arrive", field(s, "state") == "RECORDING", s);
    }
  }
  check("2 status NO_IMAGES after images stop",
        wait_for([&] { return field(slurp(status), "state") == "NO_IMAGES"; }, 6.0), slurp(status));
  std::ofstream(dir / "published") << frames << "\n";
  return failed;
}

static int verify_jpeg(const fs::path &dir) {
  const fs::path out = dir / "front_video";
  const std::string s = slurp(out / "status.json");
  const int published = std::stoi(slurp(dir / "published"));
  check("3 status STOPPED after SIGINT", field(s, "state") == "STOPPED", s);
  check("4 non-JPEG compressed input rejected", field(s, "rejected") == "1" && s.find("compressed:png") != std::string::npos);
  check("4b backend is jpeg passthrough", field(s, "backend") == "jpeg_passthrough");
  int files = 0, rows = 0, decoded = 0;
  bool offsets_ok = true, monotonic = true;
  int64_t last_stamp = 0;
  for (int i = 0;; ++i) {
    char name[32];
    std::snprintf(name, sizeof(name), "seg_%04d", i);
    const fs::path video = out / (std::string(name) + ".mjpeg"), table = out / (std::string(name) + ".csv");
    if (!fs::exists(video)) break;
    ++files;
    std::ifstream in(video, std::ios::binary);
    const std::string bytes((std::istreambuf_iterator<char>(in)), {});
    std::ifstream csv(table);
    std::string line;
    std::getline(csv, line);
    uint64_t expected = 0;
    while (std::getline(csv, line)) {
      ++rows;
      std::vector<std::string> col;
      std::stringstream ss(line);
      for (std::string v; std::getline(ss, v, ',');) col.push_back(v);
      const int64_t stamp = std::stoll(col[1]);
      const uint64_t offset = std::stoull(col[3]), size = std::stoull(col[4]);
      if (stamp <= last_stamp) monotonic = false;
      last_stamp = stamp;
      if (offset != expected || offset + size > bytes.size()) { offsets_ok = false; break; }
      std::vector<uint8_t> one(bytes.begin() + offset, bytes.begin() + offset + size);
      const cv::Mat img = cv::imdecode(one, cv::IMREAD_COLOR);
      if (!img.empty() && img.cols == 640 && img.rows == 360) ++decoded;
      expected = offset + size;
    }
    if (expected != bytes.size()) offsets_ok = false;
  }
  check("6 segments rotated (>= 2 .mjpeg files of 5 s)", files >= 2, std::to_string(files) + " files");
  check("7 all published JPEG frames stored", rows == published && field(s, "frames") == std::to_string(published) &&
        field(s, "dropped") == "0", std::to_string(rows) + "/" + std::to_string(published));
  check("8 csv offsets/sizes tile each file exactly", offsets_ok);
  check("8a every stored frame decodes as 640x360 color", decoded == published, std::to_string(decoded));
  check("8b csv stamps strictly increasing", monotonic);
  return failed;
}

static int verify(const fs::path &dir) {
  if (jpeg_mode) return verify_jpeg(dir);
  const fs::path out = dir / "front_video";
  const std::string s = slurp(out / "status.json");
  const int published = std::stoi(slurp(dir / "published"));
  check("3 status STOPPED after SIGINT", field(s, "state") == "STOPPED", s);
  check("4 unsupported encoding rejected", field(s, "rejected") == "1" && s.find("16UC1") != std::string::npos);
  int avi = 0, video_frames = 0, csv_rows = 0;
  int64_t last_stamp = 0;
  bool monotonic = true, decoded_ok = true;
  for (const auto &e : fs::directory_iterator(out)) {
    if (e.path().extension() != ".avi") continue;
    ++avi;
    cv::VideoCapture cap(e.path().string(), cv::CAP_OPENCV_MJPEG);
    cv::Mat f;
    int n = 0, exact = 0;
    while (cap.read(f)) {
      ++n;
      // flat frames decode flat; the gradient frame decodes close to its formula
      cv::Mat expect(f.size(), CV_8UC3);
      const bool textured = f.at<cv::Vec3b>(0, 0)[0] < 4 && f.at<cv::Vec3b>(479, 639)[0] > 200;
      for (int r = 0; r < f.rows; ++r)
        for (int c = 0; c < f.cols; ++c)
          expect.at<cv::Vec3b>(r, c) = cv::Vec3b::all(textured ? c / 5 + r / 5 : f.at<cv::Vec3b>(240, 320)[0]);
      if (cv::norm(f, expect, cv::NORM_L1) / f.total() / 3 <= 2.0) ++exact;
    }
    decoded_ok = decoded_ok && exact == n;
    video_frames += n;
    std::ifstream csv(fs::path(e.path()).replace_extension(".csv"));
    std::string line;
    std::getline(csv, line);
    int rows = 0;
    while (std::getline(csv, line)) ++rows;
    csv_rows += rows;
    check("5 " + e.path().filename().string() + " video frames == csv rows", n == rows && n > 0,
          std::to_string(n) + " vs " + std::to_string(rows));
  }
  // stamps are monotonic across segments in name order
  for (int i = 0;; ++i) {
    char name[32];
    std::snprintf(name, sizeof(name), "seg_%04d.csv", i);
    std::ifstream csv(out / name);
    if (!csv) break;
    std::string line;
    std::getline(csv, line);
    while (std::getline(csv, line)) {
      const int64_t stamp = std::stoll(line.substr(line.find(',') + 1));
      if (stamp <= last_stamp) monotonic = false;
      last_stamp = stamp;
    }
  }
  check("6 segments rotated (>= 2 files of 5 s)", avi >= 2, std::to_string(avi) + " files");
  check("7 all published frames recorded", video_frames == published && csv_rows == published &&
        field(s, "frames") == std::to_string(published) && field(s, "dropped") == "0",
        std::to_string(video_frames) + "/" + std::to_string(published));
  check("8a decoded frames are clean (flat in, flat out)", decoded_ok);
  check("8 csv stamps strictly increasing", monotonic);
  check("9 no temp status file left", !fs::exists(out / "status.json.tmp"));
  return failed;
}

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  const std::string mode = argv[1];
  const fs::path dir = argv[2];
  jpeg_mode = argc > 3 && std::string(argv[3]) == "jpeg";
  int code = 0;
  if (mode == "publish") {
    rclcpp::init(argc, argv);
    code = publish(dir);
    rclcpp::shutdown();
  } else {
    code = verify(dir);
    std::cout << (code ? "RESULT FAIL " : "RESULT PASS ") << code << " failed\n";
  }
  return code ? 1 : 0;
}
