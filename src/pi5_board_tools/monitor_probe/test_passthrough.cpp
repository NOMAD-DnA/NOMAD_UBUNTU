// Isolated ROS fixture: exercises the actual observer with two independent readers.
#define main monitor_application_main
#include "monitor_probe.cpp"
#undef main
#include <fstream>

namespace {
// Capture real Probe JSONL, rather than reproducing its rate gate in the test.
class StdoutCapture {
 public:
  StdoutCapture() : previous_(std::cout.rdbuf(buffer_.rdbuf())) {}
  ~StdoutCapture() { restore(); }
  std::string str() const { return buffer_.str(); }
  std::string finish() { restore(); return buffer_.str(); }
 private:
  std::ostringstream buffer_;
  std::streambuf* previous_;
  void restore() { if (previous_) { std::cout.rdbuf(previous_); previous_ = nullptr; } }
};

std::vector<std::string> packets(const std::string& output, const std::string& kind,
                                 const std::string& source) {
  std::vector<std::string> result;
  const std::string needle = "\"kind\":\"" + kind + "\",\"source\":\"" + source + "\"";
  std::istringstream lines(output);
  for (std::string line; std::getline(lines, line);)
    if (line.find(needle) != std::string::npos) result.push_back(std::move(line));
  return result;
}

bool capture_spacing(const std::vector<std::string>& output) {
  double previous = -1;
  for (const auto& line : output) {
    const auto field = line.find("\"t\":");
    if (field == std::string::npos) return false;
    const double stamp = std::stod(line.substr(field + 4));
    // Arrival-gated 1 Hz output may choose the next 20 Hz input. Allow small
    // executor scheduling jitter, but reject a return to the old 2 Hz gate.
    if (previous >= 0 && stamp - previous < .95) return false;
    previous = stamp;
  }
  return true;
}
}  // namespace

int main(int argc, char** argv) {
  const char* domain = std::getenv("ROS_DOMAIN_ID");
  const char* local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || std::atoi(domain) < 100 || std::atoi(domain) > 230 ||
      !local || std::string(local) != "1") {
    std::cerr << "Refusing: isolated ROS_DOMAIN_ID 100..230 and ROS_LOCALHOST_ONLY=1 required\n";
    return 2;
  }
  setenv("RCUTILS_LOGGING_USE_STDOUT", "0", 1);
  rclcpp::init(argc, argv);
  cv::Mat pixels(480, 640, CV_8UC3, cv::Scalar(90, 90, 90));
  cv::line(pixels, {20, 20}, {620, 460}, cv::Scalar(0, 255, 0), 3);
  std::vector<uint8_t> jpg;
  cv::imencode(".jpg", pixels, jpg, {cv::IMWRITE_JPEG_QUALITY, 65});
  if (nomad_monitor::jpeg_dimensions(jpg) != std::make_pair(640, 480)) return 10;
  std::vector<uint8_t> progressive;
  cv::imencode(".jpg", pixels, progressive, {cv::IMWRITE_JPEG_PROGRESSIVE, 1});
  if (nomad_monitor::jpeg_dimensions(progressive) != std::make_pair(640, 480)) return 11;
  for (const auto& broken : std::vector<std::vector<uint8_t>>{
         {}, {0xff, 0xd8, 0xff, 0xd9},
         {0xff, 0xd8, 0xff, 0xe0, 0xff, 0xff, 0xff, 0xd9},
         std::vector<uint8_t>(jpg.begin(), jpg.end() - 2)}) {
    bool rejected = false;
    try { (void)nomad_monitor::jpeg_dimensions(broken); }
    catch (const std::runtime_error&) { rejected = true; }
    if (!rejected) return 12;
  }
  StdoutCapture capture;
  auto a = std::make_shared<Probe>("pi");
  auto b = std::make_shared<Probe>("pi");
  auto jetson = std::make_shared<Probe>("jetson");
  auto publisher_node = std::make_shared<rclcpp::Node>("tracking_passthrough_fixture");
  auto pub = publisher_node->create_publisher<sensor_msgs::msg::CompressedImage>(
    "/basalt/flow_image/compressed", rclcpp::SensorDataQoS().keep_last(1));
  auto vio_pub = publisher_node->create_publisher<Odometry>(
    "/basalt/odom", rclcpp::QoS(100).best_effort());
  auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
  auto map_qos = rclcpp::QoS(1).reliable().transient_local();
  auto rgb_pub = publisher_node->create_publisher<Image>(
    "/zed/zed_node/left/image_rect_color", image_qos);
  auto semantic_pub = publisher_node->create_publisher<Image>(
    "/perception/semantic/class_ids", image_qos);
  auto costmap_pub = publisher_node->create_publisher<Grid>(
    "/nomad/navigation_costmap", map_qos);
  auto slope_pub = publisher_node->create_publisher<Image>(
    "/nomad/semantic_validation/slope_deg", map_qos);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(a); executor.add_node(b); executor.add_node(jetson); executor.add_node(publisher_node);
  auto spin_for = [&](double seconds) {
    const auto until = Clock::now() + std::chrono::duration<double>(seconds);
    while (Clock::now() < until) { executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
  };
  spin_for(2.0);
  const auto raw = publisher_node->get_subscriptions_info_by_topic("/oak/left/image_rect").size();
  const auto readers = pub->get_subscription_count();
  std::cerr << "FIXTURE_GRAPH raw_image_readers=" << raw << " compressed_readers=" << readers << '\n';
  if (raw != 0 || readers != 2 || rgb_pub->get_subscription_count() != 1 ||
      semantic_pub->get_subscription_count() != 1 || costmap_pub->get_subscription_count() != 1 ||
      slope_pub->get_subscription_count() != 1 || vio_pub->get_subscription_count() != 2) return 13;
  sensor_msgs::msg::CompressedImage msg;
  msg.header.stamp.sec = 1234; msg.header.stamp.nanosec = 567000000;
  msg.format = "bgr8; jpeg compressed bgr8"; msg.data = jpg;
  std::ofstream file("/tmp/nomad_tracking_passthrough_fixture.jpg", std::ios::binary);
  file.write(reinterpret_cast<const char*>(jpg.data()), jpg.size()); file.close();
  pub->publish(msg); spin_for(0.4);
  auto original = packets(capture.str(), "image", "vio_tracking");
  if (original.size() != 2) return 14;
  const std::string jpeg_field = "\"data\":\"" + base64(jpg) + "\"";
  for (const auto& packet : original)
    if (packet.find(jpeg_field) == std::string::npos ||
        packet.find("\"width\":640,\"height\":480") == std::string::npos ||
        packet.find("\"jpeg_passthrough\":true") == std::string::npos ||
        packet.find("\"t\":1234.567") == std::string::npos) return 15;
  // These must report errors without forwarding corrupt/stampless previews.
  // Space them beyond the cap so invalid-message coverage does not depend on
  // whether the receiver validates before or after its cheap rate gate.
  spin_for(1.1);
  msg.data.pop_back(); pub->publish(msg); spin_for(0.2);
  spin_for(1.1);
  msg.data = jpg; msg.header.stamp.sec = 0; msg.header.stamp.nanosec = 0;
  pub->publish(msg); spin_for(0.2);
  if (packets(capture.str(), "image", "vio_tracking").size() != original.size()) return 16;
  spin_for(1.1);

  Image rgb;
  rgb.header.frame_id = "zed_left_camera_optical_frame";
  rgb.width = 64; rgb.height = 48; rgb.encoding = "bgr8"; rgb.step = rgb.width * 3;
  rgb.data.assign(rgb.step * rgb.height, 90);
  Image semantic = rgb;
  semantic.encoding = "mono8"; semantic.step = semantic.width;
  semantic.data.assign(semantic.step * semantic.height, 6);
  Grid grid;
  grid.header.frame_id = "odom";
  grid.info.width = 20; grid.info.height = 20; grid.info.resolution = .1;
  grid.info.origin.orientation.w = 1;
  grid.data.assign(grid.info.width * grid.info.height, 0);
  Image slope;
  slope.header.frame_id = grid.header.frame_id;
  slope.width = grid.info.width; slope.height = grid.info.height;
  slope.encoding = "32FC1"; slope.step = slope.width * sizeof(float);
  const uint16_t endian = 1;
  slope.is_bigendian = *reinterpret_cast<const uint8_t*>(&endian) == 0;
  slope.data.resize(slope.step * slope.height);
  const float slope_value = 5.f;
  for (size_t offset = 0; offset < slope.data.size(); offset += sizeof(float))
    std::memcpy(slope.data.data() + offset, &slope_value, sizeof(float));
  Odometry odom;
  odom.header.frame_id = "odom"; odom.child_frame_id = "base_link";
  odom.pose.pose.orientation.w = 1;
  const size_t before = capture.str().size();
  constexpr double burst_seconds = 3.2;
  int sent = 0;
  const auto start = Clock::now();
  const auto until = start + std::chrono::duration<double>(burst_seconds);
  auto next = start;
  while (Clock::now() < until) {
    const auto now = Clock::now();
    if (now >= next) {
      const auto stamp = publisher_node->now();
      msg.header.stamp = stamp; msg.data = jpg;
      rgb.header.stamp = stamp; semantic.header.stamp = stamp;
      grid.header.stamp = stamp; slope.header.stamp = stamp; odom.header.stamp = stamp;
      odom.pose.pose.position.x = sent * .01;
      pub->publish(msg); vio_pub->publish(odom);
      rgb_pub->publish(rgb); semantic_pub->publish(semantic);
      // Exact frame/stamp/dimensions must pair slope with grid metadata.
      costmap_pub->publish(grid); slope_pub->publish(slope);
      ++sent;
      next += std::chrono::milliseconds(50);
    }
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  spin_for(.15);
  const std::string output = capture.finish();
  const std::string burst_output = output.substr(before);
  // Keep the JSONL available to the external test runner for independent checks.
  std::cout << output;
  bool ok = sent >= 55;
  for (const auto& source : {"vio_tracking", "rgb", "semantic", "costmap", "slope"}) {
    const auto images = packets(burst_output, "image", source);
    const size_t copies = std::string(source) == "vio_tracking" ? 2 : 1;
    const bool count_ok = images.size() >= copies * 3 && images.size() <= copies * 4;
    const bool spacing_ok = copies == 2 || capture_spacing(images);
    bool exact_jpeg = true;
    if (copies == 2) for (const auto& image : images)
      exact_jpeg = exact_jpeg && image.find(jpeg_field) != std::string::npos &&
                   image.find("\"jpeg_passthrough\":true") != std::string::npos;
    const bool source_ok = count_ok && spacing_ok && exact_jpeg;
    ok = source_ok && ok;
    std::cerr << "FIXTURE_CAP source=" << source << " sent=" << sent
              << " readers=" << copies << " forwarded=" << images.size()
              << " spacing=" << spacing_ok << " result=" << (source_ok ? "PASS" : "FAIL") << '\n';
  }
  const size_t poses = packets(burst_output, "pose", "vio").size();
  const bool poses_ok = poses >= static_cast<size_t>(sent * 2 * .8) &&
                        poses <= static_cast<size_t>(sent * 2);
  ok = poses_ok && ok;
  const auto raw_after = publisher_node->get_subscriptions_info_by_topic("/oak/left/image_rect").size();
  ok = raw_after == 0 && ok;
  std::cerr << "FIXTURE_POSE source=vio sent=" << sent << " forwarded=" << poses
            << " readers=2 result=" << (poses_ok ? "PASS" : "FAIL") << '\n';
  std::cerr << "FIXTURE_" << (ok ? "PASS" : "FAIL")
            << " jpeg_metadata=6 raw_image_readers=" << raw_after
            << " compressed_readers=2 burst_seconds=" << burst_seconds << '\n';
  executor.remove_node(a); executor.remove_node(b); executor.remove_node(jetson); executor.remove_node(publisher_node);
  rclcpp::shutdown();
  return ok ? 0 : 17;
}
