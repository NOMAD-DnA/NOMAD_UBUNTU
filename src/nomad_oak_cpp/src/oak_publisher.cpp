#include "imu_sync.hpp"
#include <depthai/depthai.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <array>
#include <fstream>
#include <sstream>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {
using SteadyClock = std::chrono::steady_clock;
using Nanoseconds = std::chrono::nanoseconds;
using namespace std::chrono_literals;

// DepthAI getTimestamp() is already synchronized to the host's steady clock.
// Keep one fixed mapping to Unix time for all cameras and IMU reports. Never
// replace capture times with the time at which a message happens to be sent.
std::int64_t epoch_offset_ns() {
  const auto before = SteadyClock::now();
  const auto wall = std::chrono::system_clock::now();
  const auto after = SteadyClock::now();
  const auto steady_midpoint = before + (after - before) / 2;
  return std::chrono::duration_cast<Nanoseconds>(wall.time_since_epoch()).count() -
         std::chrono::duration_cast<Nanoseconds>(steady_midpoint.time_since_epoch()).count();
}

builtin_interfaces::msg::Time capture_stamp(
    SteadyClock::time_point timestamp, std::int64_t offset_ns) {
  constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
  const auto ns = std::chrono::duration_cast<Nanoseconds>(timestamp.time_since_epoch()).count() +
                  offset_ns;
  const auto seconds = ns / kNanosecondsPerSecond;
  if (ns < 0 || seconds > std::numeric_limits<std::int32_t>::max()) {
    throw std::runtime_error("Capture time is outside the ROS Time range");
  }
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(seconds);
  result.nanosec = static_cast<std::uint32_t>(ns % kNanosecondsPerSecond);
  return result;
}

struct StereoPair {
  std::shared_ptr<dai::ImgFrame> left;
  std::shared_ptr<dai::ImgFrame> right;
};

class OakPublisher final : public rclcpp::Node {
 public:
  OakPublisher() : Node("oak") {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;  // The device graph is fixed at startup.
    const auto fps = declare_parameter<double>("fps", 10.0, descriptor);
    const auto imu_rate = declare_parameter<int>("imu_rate_hz", 100, descriptor);
    const auto stereo_queue_size = declare_parameter<int>("stereo_queue_size", 8, descriptor);
    const auto imu_queue_size = declare_parameter<int>("imu_queue_size", 256, descriptor);
    const auto max_pending = declare_parameter<int>("max_pending_pairs", 20, descriptor);
    report_interval_s_ = declare_parameter<double>("report_interval_s", 5.0, descriptor);
    depth_enabled_ = declare_parameter<bool>("enable_device_depth", false, descriptor);
    depth_hz_ = declare_parameter<double>("device_depth_output_hz", 1.0, descriptor);
    const auto depth_calibration = declare_parameter<std::string>("rectified_calibration_json", "", descriptor);
    const auto factory_calibration = declare_parameter<std::string>("factory_calibration_json", "", descriptor);
    const auto expected_id = declare_parameter<std::string>("expected_device_id", "1944301091BA147E00", descriptor);
    // Front color video for recording (2026-11-11). Off by default. The color
    // sensor JPEG-encodes on the OAK itself; the mono/IMU graph is unchanged.
    color_enabled_ = declare_parameter<bool>("enable_color_jpeg", false, descriptor);
    const auto color_fps = declare_parameter<double>("color_fps", 10.0, descriptor);
    const auto color_quality = declare_parameter<int>("color_jpeg_quality", 80, descriptor);
    if (color_enabled_ && (!std::isfinite(color_fps) || color_fps <= 0.0 || color_fps > 15.0 ||
                           color_quality < 1 || color_quality > 100)) {
      throw std::invalid_argument("Invalid OAK color FPS or JPEG quality");
    }
    if (!std::isfinite(fps) || fps <= 0.0 || fps > 30.0 || imu_rate <= 0 ||
        stereo_queue_size <= 0 || imu_queue_size <= 0 || max_pending <= 0 ||
        !std::isfinite(report_interval_s_) || report_interval_s_ <= 0.0) {
      throw std::invalid_argument("Invalid OAK FPS, queue size, IMU rate, or report interval");
    }
    imu_rate_hz_ = imu_rate;
    stereo_queue_size_ = static_cast<std::size_t>(stereo_queue_size);
    max_pending_pairs_ = static_cast<std::size_t>(max_pending);
    if (depth_enabled_) {
      if (!std::isfinite(depth_hz_) || depth_hz_ <= 0 || depth_hz_ > fps || depth_calibration.empty() || factory_calibration.empty())
        throw std::invalid_argument("Device depth requires bounded output rate and both original calibration files");
      load_depth_calibration(depth_calibration, factory_calibration);
      depth_publisher_ = create_publisher<sensor_msgs::msg::Image>("/oak/device_depth/image_rect", rclcpp::SensorDataQoS().keep_last(1));
      depth_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>("/oak/device_depth/camera_info", rclcpp::QoS(1).reliable().transient_local());
    }

    const auto image_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    const auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();
    left_publisher_ = create_publisher<sensor_msgs::msg::Image>("/oak/left/image_rect", image_qos);
    right_publisher_ = create_publisher<sensor_msgs::msg::Image>("/oak/right/image_rect", image_qos);
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>("/oak/imu/data", imu_qos);
    publish_rates_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "/oak/publish_rates", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    publish_rates_message_.layout.dim.resize(1);
    publish_rates_message_.layout.dim[0].label = "stereo_hz,imu_hz";
    publish_rates_message_.layout.dim[0].size = 2;
    publish_rates_message_.layout.dim[0].stride = 2;
    publish_rates_message_.data.resize(2);

    dai::Pipeline pipeline;
    const auto left = pipeline.create<dai::node::MonoCamera>();
    const auto right = pipeline.create<dai::node::MonoCamera>();
    left->setBoardSocket(dai::CameraBoardSocket::CAM_B);
    right->setBoardSocket(dai::CameraBoardSocket::CAM_C);
    for (const auto& camera : {left, right}) {
      camera->setResolution(dai::MonoCameraProperties::SensorResolution::THE_480_P);
      camera->setFps(static_cast<float>(fps));
    }
    const auto stereo = pipeline.create<dai::node::StereoDepth>();
    left->out.link(stereo->left);
    right->out.link(stereo->right);
    if (depth_enabled_) {
      // These settings affect matching/depth only. Keep existing mono/VIO image
      // resolution, camera graph, EEPROM rectification and raw IMU unchanged.
      stereo->setDepthAlign(dai::StereoDepthProperties::DepthAlign::RECTIFIED_LEFT);
      stereo->setLeftRightCheck(true);
      stereo->setSubpixel(true);
      stereo->setSubpixelFractionalBits(3);
      stereo->setExtendedDisparity(false);
      stereo->initialConfig.setConfidenceThreshold(200);
      stereo->setFocalLength(static_cast<float>(depth_k_[0]));
      stereo->setBaseline(static_cast<float>(depth_baseline_cm_));
      stereo->setDisparityToDepthUseSpecTranslation(false);
      // Defaults retain only current-frame evidence. No temporal persistence,
      // spatial hole filling, or decimation is enabled for map geometry.
      auto config = stereo->initialConfig.get();
      config.algorithmControl.depthUnit = dai::RawStereoDepthConfig::AlgorithmControl::DepthUnit::MILLIMETER;
      config.postProcessing.temporalFilter.enable = false;
      config.postProcessing.spatialFilter.enable = false;
      config.postProcessing.decimationFilter.decimationFactor = 1;
      stereo->initialConfig.set(config);
      const auto depth_out = pipeline.create<dai::node::XLinkOut>();
      depth_out->setStreamName("depth");
      depth_out->input.setBlocking(false);
      depth_out->input.setQueueSize(2);
      stereo->depth.link(depth_out->input);
    }

    const auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, imu_rate);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_RAW, imu_rate);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    const auto left_out = pipeline.create<dai::node::XLinkOut>();
    const auto right_out = pipeline.create<dai::node::XLinkOut>();
    const auto imu_out = pipeline.create<dai::node::XLinkOut>();
    left_out->setStreamName("left");
    right_out->setStreamName("right");
    imu_out->setStreamName("imu");
    stereo->rectifiedLeft.link(left_out->input);
    stereo->rectifiedRight.link(right_out->input);
    imu->out.link(imu_out->input);

    if (color_enabled_) {
      const auto color = pipeline.create<dai::node::ColorCamera>();
      color->setBoardSocket(dai::CameraBoardSocket::CAM_A);
      color->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
      color->setIspScale(1, 3);  // 1920x1080 -> 640x360
      color->setVideoSize(640, 360);
      color->setFps(static_cast<float>(color_fps));
      const auto encoder = pipeline.create<dai::node::VideoEncoder>();
      encoder->setDefaultProfilePreset(static_cast<float>(color_fps), dai::VideoEncoderProperties::Profile::MJPEG);
      encoder->setQuality(color_quality);
      color->video.link(encoder->input);
      const auto color_out = pipeline.create<dai::node::XLinkOut>();
      color_out->setStreamName("color_mjpeg");
      color_out->input.setBlocking(false);  // never back-pressure the device graph
      color_out->input.setQueueSize(2);
      encoder->bitstream.link(color_out->input);
      color_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
          "/oak/color/image/compressed", rclcpp::SensorDataQoS().keep_last(2));
    }

    // Exactly one Device owns OAK. Both point-cloud choices reuse this graph;
    // changing the cloud source never reconnects the camera or restarts VIO.
    device_ = std::make_unique<dai::Device>(pipeline);
    if (depth_enabled_) {
      if (device_->getMxId() != expected_id) throw std::runtime_error("Device depth calibration serial mismatch");
      verify_live_factory();
      depth_queue_ = device_->getOutputQueue("depth", 2, false);
      sensor_msgs::msg::CameraInfo info;
      info.header.frame_id = "oak_left_camera_optical_frame";
      info.width = 640; info.height = 480; info.distortion_model = "plumb_bob";
      info.k = {depth_k_[0],0,depth_k_[2],0,depth_k_[1],depth_k_[3],0,0,1};
      info.r = {1,0,0,0,1,0,0,0,1};
      info.p = {depth_k_[0],0,depth_k_[2],0,0,depth_k_[1],depth_k_[3],0,0,0,1,0};
      depth_info_publisher_->publish(info); // Static calibration, no fabricated capture time.
    }
    left_queue_ = device_->getOutputQueue("left", stereo_queue_size, false);
    right_queue_ = device_->getOutputQueue("right", stereo_queue_size, false);
    imu_queue_ = device_->getOutputQueue("imu", imu_queue_size, false);
    if (color_enabled_) color_queue_ = device_->getOutputQueue("color_mjpeg", 2, false);
    epoch_offset_ns_ = epoch_offset_ns();
    RCLCPP_INFO(get_logger(),
                "OAK: rectified mono8 640x480 %.2f Hz; raw IMU requested %d Hz; "
                "independent IMU publisher (gyro capture + bounded accel interpolation); device depth=%s %.2f Hz; USB speed enum=%d; build=oak-imu100-monotonic-20261110-1",
                fps, static_cast<int>(imu_rate), depth_enabled_ ? "rectified-left mm" : "disabled",
                depth_enabled_ ? depth_hz_ : 0.0, static_cast<int>(device_->getUsbSpeed()));
    if (color_enabled_)
      RCLCPP_INFO(get_logger(), "OAK color: CAM_A 640x360 MJPEG on device, %.2f Hz, quality %d -> /oak/color/image/compressed; build=oak-color-jpeg-20261111-1",
                  color_fps, static_cast<int>(color_quality));
    RCLCPP_INFO(get_logger(), "IMU sensor=%s; requested/output target=%d Hz; actual raw/output rates logged; fixed steady-to-epoch mapping; max accel interpolation bracket=30ms, queues=64",
                device_->getConnectedIMU().c_str(), imu_rate_hz_);
  }

  ~OakPublisher() override { stop(); }

  // Main thread receives/publishes stereo; IMU never waits for this loop.
  void run() {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(shared_from_this());
    imu_thread_ = std::thread([this] { imu_loop(); });
    auto last_report = SteadyClock::now();
    auto last_rate_report = last_report;
    try {
      while (rclcpp::ok() && !stop_requested_.load()) {
        bool received = false;
        // Alternate sides so draining the left queue cannot starve the right.
        // Bound work per cycle even if the producer continuously has new frames.
        for (std::size_t i = 0; i < stereo_queue_size_; ++i) {
          const auto left = left_queue_->tryGet<dai::ImgFrame>();
          const auto right = right_queue_->tryGet<dai::ImgFrame>();
          if (!left && !right) break;
          if (left) accept_frame(left, true);
          if (right) accept_frame(right, false);
          received = true;
          if (!rclcpp::ok() || stop_requested_.load()) break;
        }
        if (color_enabled_) publish_color();
        if (depth_enabled_) {
          for (int i = 0; i < 2; ++i) {
            const auto depth = depth_queue_->tryGet<dai::ImgFrame>();
            if (!depth) break;
            pending_depth_[depth->getSequenceNum()] = depth;
          }
          publish_depth();
        }
        executor.spin_some(1ms);
        const auto now = SteadyClock::now();
        const double rate_elapsed = std::chrono::duration<double>(now - last_rate_report).count();
        if (rate_elapsed >= 1.0) {
          // Send only these two numbers to monitoring clients. They need not
          // subscribe to full stereo images and duplicate the Ethernet payload.
          // Independent counters leave the five-second logging window intact.
          publish_rates_message_.data[0] = stereo_rate_count_.exchange(0) / rate_elapsed;
          publish_rates_message_.data[1] = imu_rate_count_.exchange(0) / rate_elapsed;
          publish_rates_publisher_->publish(publish_rates_message_);
          last_rate_report = now;
        }
        const double report_elapsed = std::chrono::duration<double>(now - last_report).count();
        if (report_elapsed >= report_interval_s_) {
          const auto pairs = stereo_published_.exchange(0);
          const auto samples = imu_published_.exchange(0);
          RCLCPP_INFO(get_logger(),
                      "last %.3f s: stereo=%llu (%.2f Hz), imu=%llu (%.2f Hz), "
                      "pending_pairs=%zu, discarded_pairs=%llu, device_depth=%llu, depth_rejected=%llu, color_jpeg=%llu",
                      report_elapsed, static_cast<unsigned long long>(pairs), pairs / report_elapsed,
                      static_cast<unsigned long long>(samples), samples / report_elapsed,
                      pending_.size(), static_cast<unsigned long long>(discarded_pairs_),
                      static_cast<unsigned long long>(depth_published_.exchange(0)),
                      static_cast<unsigned long long>(depth_rejected_),
                      static_cast<unsigned long long>(color_published_.exchange(0)));
          const auto steady_ns = std::chrono::duration_cast<Nanoseconds>(now.time_since_epoch()).count();
          const auto publish_ns = steady_ns + epoch_offset_ns_;
          const auto wall_ns = std::chrono::duration_cast<Nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
          const auto clock_delta_ns = wall_ns - publish_ns;
          RCLCPP_INFO(get_logger(),
                      "capture_timing fixed_publish_ns=%lld wall_ns=%lld wall_minus_fixed_ms=%.3f "
                      "imu_capture_ns=%lld imu_publish_ns=%lld imu_age_ms=%.3f gyro_accel_skew_ms=%.3f "
                      "raw_unique_gyro_hz=%.2f imu_duplicate=%llu imu_reordered=%llu "
                      "imu_unbracketed=%llu imu_rate_skipped=%llu imu_queue_dropped=%llu",
                      static_cast<long long>(publish_ns), static_cast<long long>(wall_ns), clock_delta_ns/1e6,
                      static_cast<long long>(last_imu_capture_ns_.load()),
                      static_cast<long long>(last_imu_publish_ns_.load()), last_imu_age_ns_.load()/1e6,
                      last_imu_skew_ns_.load()/1e6, gyro_raw_rate_count_.exchange(0)/report_elapsed,
                      static_cast<unsigned long long>(imu_duplicate_.load()),
                      static_cast<unsigned long long>(imu_reordered_.load()),
                      static_cast<unsigned long long>(imu_unbracketed_.load()),
                      static_cast<unsigned long long>(imu_rate_skipped_.load()),
                      static_cast<unsigned long long>(imu_queue_dropped_.load()));
          if (std::abs(clock_delta_ns)>50000000LL)
            RCLCPP_WARN(get_logger(), "Wall clock changed relative to fixed sensor epoch by %.3fms; capture timestamps kept unchanged; synchronize boards before the next sensor start", clock_delta_ns/1e6);
          last_report = now;
        }
        if (!received) std::this_thread::sleep_for(1ms);
      }
    } catch (...) {
      stop();
      throw;
    }
    stop();
    std::lock_guard<std::mutex> lock(error_mutex_);
    if (imu_error_) std::rethrow_exception(imu_error_);
  }

 private:
  using Tree = boost::property_tree::ptree;
  void load_depth_calibration(const std::string& vio_path, const std::string& factory_path) {
    Tree vio; boost::property_tree::read_json(vio_path, vio);
    boost::property_tree::read_json(factory_path, depth_factory_);
    const auto& value = vio.get_child("value0");
    for (const auto& resolution : value.get_child("resolution")) {
      auto it = resolution.second.begin();
      if (resolution.second.size() != 2 || it->second.get_value<int>() != 640 || (++it)->second.get_value<int>() != 480)
        throw std::runtime_error("Device depth requires original VGA rectified calibration");
    }
    std::vector<std::array<double,4>> intrinsics;
    for (const auto& c : value.get_child("intrinsics")) {
      const auto& k = c.second.get_child("intrinsics");
      intrinsics.push_back({k.get<double>("fx"),k.get<double>("fy"),k.get<double>("cx"),k.get<double>("cy")});
    }
    if (intrinsics.size() != 2) throw std::runtime_error("Expected two rectified calibration models");
    depth_k_ = intrinsics[0];
    for (int i = 0; i < 4; ++i)
      if (!std::isfinite(depth_k_[i]) || std::abs(depth_k_[i] - intrinsics[1][i]) > 0.01)
        throw std::runtime_error("Device depth requires matching rectified left/right intrinsics");
    if (depth_k_[0] <= 0 || depth_k_[1] <= 0) throw std::runtime_error("Invalid device depth focal length");
    std::map<int,Tree> cameras;
    for (const auto& c : depth_factory_.get_child("cameraData")) {
      auto it=c.second.begin(); const int socket=(it++)->second.get_value<int>(); cameras.emplace(socket,it->second);
    }
    const auto& t=cameras.at(1).get_child("extrinsics.translation");
    const std::array<double,3> translation{t.get<double>("x"),t.get<double>("y"),t.get<double>("z")};
    int i=0; depth_baseline_cm_=0;
    for (const auto& x : depth_factory_.get_child("stereoRectificationData.rectifiedRotationRight").begin()->second)
      depth_baseline_cm_ -= x.second.get_value<double>() * translation[i++];
    if (i != 3 || depth_baseline_cm_ < 5 || depth_baseline_cm_ > 10)
      throw std::runtime_error("Invalid calibrated stereo baseline");
  }
  void verify_live_factory() {
    const auto calibration = device_->readCalibration();
    for (const auto& item : depth_factory_.get_child("cameraData")) {
      auto it=item.second.begin(); const int socket=(it++)->second.get_value<int>();
      if (socket != 1 && socket != 2) continue;
      const auto& saved = it->second.get_child("extrinsics");
      const int target=saved.get<int>("toCameraSocket");
      const auto actual=calibration.getCameraExtrinsics(static_cast<dai::CameraBoardSocket>(socket),static_cast<dai::CameraBoardSocket>(target),false);
      int r=0;
      for (const auto& row : saved.get_child("rotationMatrix")) {
        int c=0; for (const auto& v : row.second)
          if (std::abs(actual.at(r).at(c++)-v.second.get_value<double>()) > 1e-5) throw std::runtime_error("Live OAK factory rotation mismatch");
        ++r;
      }
      const auto& t=saved.get_child("translation");
      for (int axis=0;axis<3;++axis)
        if (std::abs(actual.at(axis).at(3)-t.get<double>(std::array<const char*,3>{"x","y","z"}[axis])) > 1e-4)
          throw std::runtime_error("Live OAK factory translation mismatch");
    }
    for (int side=0;side<2;++side) {
      const auto actual = side ? calibration.getStereoRightRectificationRotation() : calibration.getStereoLeftRectificationRotation();
      int r=0;
      for (const auto& row : depth_factory_.get_child(side ? "stereoRectificationData.rectifiedRotationRight" : "stereoRectificationData.rectifiedRotationLeft")) {
        int c=0; for (const auto& v : row.second)
          if (std::abs(actual.at(r).at(c++)-v.second.get_value<double>()) > 1e-5) throw std::runtime_error("Live OAK rectification mismatch");
        ++r;
      }
    }
  }
  void publish_depth() {
    for (auto it=pending_depth_.begin();it!=pending_depth_.end();) {
      const auto matched=stereo_stamps_.find(it->first);
      if (matched==stereo_stamps_.end()) { ++it; continue; }
      const auto frame=it->second;
      const auto canonical=matched->second;
      it=pending_depth_.erase(it);
      const auto depth_stamp=capture_stamp(frame->getTimestamp(),epoch_offset_ns_);
      const auto ns=[](const auto& t){return std::int64_t(t.sec)*1000000000LL+t.nanosec;};
      if (std::abs(ns(depth_stamp)-ns(canonical)) > 1000000LL || frame->getWidth()!=640 || frame->getHeight()!=480 ||
          frame->getData().size()!=640u*480u*2u) { ++depth_rejected_; continue; }
      const auto current=SteadyClock::now();
      if (have_depth_published_ && std::chrono::duration<double>(current-last_depth_publish_).count() < 1.0/depth_hz_) continue;
      auto message=std::make_unique<sensor_msgs::msg::Image>();
      message->header.stamp=canonical; message->header.frame_id="oak_left_camera_optical_frame";
      message->width=640; message->height=480; message->encoding="16UC1"; message->is_bigendian=false; message->step=1280;
      message->data=std::move(frame->getData());
      depth_publisher_->publish(std::move(message));
      last_depth_publish_=current; have_depth_published_=true; ++depth_published_;
    }
    while (pending_depth_.size()>max_pending_pairs_) {pending_depth_.erase(pending_depth_.begin());++depth_rejected_;}
  }
  // Already JPEG on the OAK: pass the bytes through, no decode or re-encode here.
  void publish_color() {
    for (int i = 0; i < 2; ++i) {
      const auto frame = color_queue_->tryGet<dai::ImgFrame>();
      if (!frame) break;
      auto message = std::make_unique<sensor_msgs::msg::CompressedImage>();
      message->header.stamp = capture_stamp(frame->getTimestamp(), epoch_offset_ns_);
      message->header.frame_id = "oak_rgb_camera_optical_frame";
      message->format = "jpeg";
      message->data = std::move(frame->getData());
      color_publisher_->publish(std::move(message));
      ++color_published_;
    }
  }
  void stop() noexcept {
    stop_requested_.store(true);
    if (imu_thread_.joinable()) imu_thread_.join();
  }

  std::unique_ptr<sensor_msgs::msg::Image> image_message(
      const std::shared_ptr<dai::ImgFrame>& frame,
      const builtin_interfaces::msg::Time& stamp, const char* frame_id) {
    if (frame->getWidth() != 640 || frame->getHeight() != 480 ||
        frame->getData().size() != 640u * 480u) {
      throw std::runtime_error("OAK frame does not match the 640x480 mono8 calibration");
    }
    auto message = std::make_unique<sensor_msgs::msg::Image>();
    message->header.stamp = stamp;
    message->header.frame_id = frame_id;
    message->height = 480;
    message->width = 640;
    message->encoding = "mono8";
    message->is_bigendian = false;
    message->step = 640;
    // This frame has one consumer here. Transfer the native byte vector instead
    // of validating each pixel in a language binding or creating a second copy.
    message->data = std::move(frame->getData());
    return message;
  }

  void accept_frame(const std::shared_ptr<dai::ImgFrame>& frame, bool is_left) {
    const auto sequence = frame->getSequenceNum();
    if (have_published_sequence_ && sequence <= last_published_sequence_) {
      ++discarded_pairs_;
      return;
    }
    auto& pair = pending_[sequence];
    (is_left ? pair.left : pair.right) = frame;
    if (pair.left && pair.right) {
      // Basalt receives one identical capture time for the two rectified views.
      const auto stamp = capture_stamp(pair.left->getTimestamp(), epoch_offset_ns_);
      auto left_message = image_message(pair.left, stamp, "oak_left_camera_optical_frame");
      auto right_message = image_message(pair.right, stamp, "oak_right_camera_optical_frame");
      left_publisher_->publish(std::move(left_message));
      right_publisher_->publish(std::move(right_message));
      ++stereo_published_;
      ++stereo_rate_count_;
      if (depth_enabled_) {
        stereo_stamps_[sequence]=stamp;
        while (stereo_stamps_.size()>128) stereo_stamps_.erase(stereo_stamps_.begin());
      }
      last_published_sequence_ = sequence;
      have_published_sequence_ = true;
      // A completed newer pair must not be followed by a late older pair.
      const auto completed = pending_.find(sequence);
      discarded_pairs_ += static_cast<std::uint64_t>(std::distance(pending_.begin(), completed));
      pending_.erase(pending_.begin(), std::next(completed));
    }
    while (pending_.size() > max_pending_pairs_) {
      pending_.erase(pending_.begin());
      ++discarded_pairs_;
    }
  }

  void imu_loop() noexcept {
    try {
      nomad_oak::ImuSynchronizer sync(imu_rate_hz_);
      std::uint64_t last_unique_gyro=0;
      while (rclcpp::ok() && !stop_requested_.load()) {
        bool timed_out = false;
        const auto data = imu_queue_->get<dai::IMUData>(25ms, timed_out);
        if (timed_out || !data) continue;
        for (const auto& packet : data->packets) {
          if (!rclcpp::ok() || stop_requested_.load()) break;
          const auto gyro_ns = std::chrono::duration_cast<Nanoseconds>(packet.gyroscope.getTimestamp().time_since_epoch()).count();
          const auto accel_ns = std::chrono::duration_cast<Nanoseconds>(packet.acceleroMeter.getTimestamp().time_since_epoch()).count();
          last_imu_skew_ns_.store(gyro_ns-accel_ns);
          sync.accel({accel_ns,{packet.acceleroMeter.x,packet.acceleroMeter.y,packet.acceleroMeter.z}});
          sync.gyro({gyro_ns,{packet.gyroscope.x,packet.gyroscope.y,packet.gyroscope.z}});
          nomad_oak::SyncedImu sample;
          while (sync.pop(sample)) {
            sensor_msgs::msg::Imu message;
            message.header.stamp = capture_stamp(SteadyClock::time_point(Nanoseconds(sample.ns)), epoch_offset_ns_);
            message.header.frame_id = "oak_imu_frame";
            message.orientation_covariance[0] = -1.0;
            message.angular_velocity.x = sample.angular_velocity[0];
            message.angular_velocity.y = sample.angular_velocity[1];
            message.angular_velocity.z = sample.angular_velocity[2];
            message.linear_acceleration.x = sample.acceleration[0];
            message.linear_acceleration.y = sample.acceleration[1];
            message.linear_acceleration.z = sample.acceleration[2];
            const auto send_ns = std::chrono::duration_cast<Nanoseconds>(SteadyClock::now().time_since_epoch()).count();
            last_imu_capture_ns_.store(sample.ns+epoch_offset_ns_);
            last_imu_age_ns_.store(send_ns-sample.ns);
            last_imu_publish_ns_.store(send_ns+epoch_offset_ns_);
            imu_publisher_->publish(message);
            ++imu_published_;
            ++imu_rate_count_;
          }
        }
        gyro_raw_rate_count_.fetch_add(sync.unique_gyro-last_unique_gyro);
        last_unique_gyro=sync.unique_gyro;
        imu_duplicate_.store(sync.duplicate_accel+sync.duplicate_gyro);
        imu_reordered_.store(sync.reordered_accel+sync.reordered_gyro);
        imu_unbracketed_.store(sync.unbracketed);
        imu_rate_skipped_.store(sync.rate_skipped);
        imu_queue_dropped_.store(sync.queue_dropped);
      }
    } catch (...) {
      // SIGINT shuts down the ROS context; that is an expected exit, not a
      // sensor failure. For other failures, notify the main thread and exit.
      if (rclcpp::ok() && !stop_requested_.load()) {
        std::lock_guard<std::mutex> lock(error_mutex_);
        imu_error_ = std::current_exception();
      }
      stop_requested_.store(true);
    }
  }

  std::unique_ptr<dai::Device> device_;
  std::shared_ptr<dai::DataOutputQueue> left_queue_, right_queue_, imu_queue_, depth_queue_, color_queue_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr color_publisher_;
  bool color_enabled_{false};
  std::atomic<std::uint64_t> color_published_{0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_publisher_;
  bool depth_enabled_{false}, have_depth_published_{false};
  double depth_hz_{1.0}, depth_baseline_cm_{};
  std::array<double,4> depth_k_{};
  Tree depth_factory_;
  SteadyClock::time_point last_depth_publish_{};
  std::map<std::int64_t,builtin_interfaces::msg::Time> stereo_stamps_;
  std::map<std::int64_t,std::shared_ptr<dai::ImgFrame>> pending_depth_;
  std::atomic<std::uint64_t> depth_published_{0};
  std::uint64_t depth_rejected_{0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_publisher_, right_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publish_rates_publisher_;
  std_msgs::msg::Float64MultiArray publish_rates_message_;
  std::thread imu_thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<std::uint64_t> stereo_published_{0}, imu_published_{0};
  std::atomic<std::uint64_t> stereo_rate_count_{0}, imu_rate_count_{0}, gyro_raw_rate_count_{0};
  std::atomic<std::uint64_t> imu_duplicate_{0}, imu_reordered_{0}, imu_unbracketed_{0}, imu_rate_skipped_{0}, imu_queue_dropped_{0};
  std::atomic<std::int64_t> last_imu_capture_ns_{0}, last_imu_publish_ns_{0}, last_imu_age_ns_{0}, last_imu_skew_ns_{0};
  int imu_rate_hz_{100};
  std::mutex error_mutex_;
  std::exception_ptr imu_error_;
  std::map<std::int64_t, StereoPair> pending_;
  std::size_t stereo_queue_size_{8}, max_pending_pairs_{20};
  double report_interval_s_{5.0};
  std::int64_t epoch_offset_ns_{0}, last_published_sequence_{0};
  bool have_published_sequence_{false};
  std::uint64_t discarded_pairs_{0};
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<OakPublisher>();
    node->run();
  } catch (const std::exception& error) {
    if (rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("oak"), "%s", error.what());
      exit_code = 1;
    }
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("oak"), "Unknown OAK publisher failure");
    exit_code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return exit_code;
}

