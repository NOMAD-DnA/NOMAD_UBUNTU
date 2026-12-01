#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace nomad_oak {
struct ImuReport {
  std::int64_t ns;
  std::array<double, 3> v;
};
struct SyncedImu {
  std::int64_t ns;
  std::array<double, 3> acceleration, angular_velocity;
};
// DepthAI packets may repeat one sensor report while the other sensor advances.
// Emit distinct gyro captures only, with measured accelerometer samples on both
// sides. Neither receipt time nor a synthetic timestamp replaces a capture.
class ImuSynchronizer {
 public:
  explicit ImuSynchronizer(int output_hz, std::int64_t max_gap_ns=30000000,
                           std::size_t queue_limit=64)
      : period_(output_hz>0?1000000000LL/output_hz:0), max_gap_(max_gap_ns), limit_(queue_limit) {
    if (output_hz<=0 || output_hz>1000 || max_gap_ns<=0 || queue_limit<2)
      throw std::invalid_argument("Invalid IMU synchronization bounds");
  }
  void accel(ImuReport sample) {
    if (!ordered(sample.ns,last_accel_,duplicate_accel,reordered_accel)) return;
    accelerometers_.push_back(sample);
    if (accelerometers_.size()>limit_) { accelerometers_.pop_front(); ++queue_dropped; }
  }
  void gyro(ImuReport sample) {
    if (!ordered(sample.ns,last_gyro_,duplicate_gyro,reordered_gyro)) return;
    ++unique_gyro;
    gyroscopes_.push_back(sample);
    if (gyroscopes_.size()>limit_) { gyroscopes_.pop_front(); ++queue_dropped; }
  }
  bool pop(SyncedImu& output) {
    while (!gyroscopes_.empty() && accelerometers_.size()>=2) {
      const auto gyro=gyroscopes_.front();
      if (gyro.ns < accelerometers_.front().ns) {
        gyroscopes_.pop_front(); ++unbracketed; continue;
      }
      if (gyro.ns > accelerometers_.back().ns) return false;
      while (accelerometers_.size()>2 && accelerometers_[1].ns<=gyro.ns)
        accelerometers_.pop_front();
      const auto a=accelerometers_[0], b=accelerometers_[1];
      gyroscopes_.pop_front();
      if (b.ns-a.ns>max_gap_) { ++unbracketed; continue; }
      if (next_due_ && gyro.ns+period_/4<next_due_) { ++rate_skipped; continue; }
      const double alpha=double(gyro.ns-a.ns)/double(b.ns-a.ns);
      output.ns=gyro.ns;
      output.angular_velocity=gyro.v;
      for (int i=0;i<3;++i) output.acceleration[i]=a.v[i]+alpha*(b.v[i]-a.v[i]);
      // Scheduled phase avoids halving the rate for timestamp jitter around
      // exactly 10 ms (a quarter-period acceptance window), and caps output
      // if the sensor rounds the requested ODR up.
      if (!next_due_) next_due_=gyro.ns+period_;
      else next_due_+=((gyro.ns+period_/4-next_due_)/period_+1)*period_;
      return true;
    }
    return false;
  }
  std::uint64_t duplicate_accel=0,reordered_accel=0,duplicate_gyro=0,reordered_gyro=0;
  std::uint64_t unique_gyro=0,unbracketed=0,rate_skipped=0,queue_dropped=0;
  std::size_t pending() const { return gyroscopes_.size(); }
 private:
  static bool ordered(std::int64_t ns,std::int64_t& last,
                      std::uint64_t& duplicate,std::uint64_t& reordered) {
    if (ns<=0 || (last && ns<last)) {++reordered;return false;}
    if (last && ns==last) {++duplicate;return false;}
    last=ns;return true;
  }
  std::int64_t period_,max_gap_,last_accel_=0,last_gyro_=0,next_due_=0;
  std::size_t limit_;
  std::deque<ImuReport> accelerometers_,gyroscopes_;
};
}  // namespace nomad_oak
