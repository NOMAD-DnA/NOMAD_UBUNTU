// Optional NTRIP RTK correction transport (C++ port of nomad_gnss/rtk.py and
// rtk_control.py). No ROS, no serial ownership, no driving decisions here.
// Network runs on its own thread; the serial owner calls inject() from its loop.
// Settings and credentials stay in memory only: never logged, printed or stored.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <iosfwd>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "nomad_gnss/json.hpp"
#include "nomad_gnss/ubx.hpp"

namespace nomad_gnss {

double monotonic_seconds();

// Error carrying an upper-case reason code (mirrors Python ValueError('CODE')).
struct RtkFail : std::invalid_argument {
  explicit RtkFail(const std::string &code) : std::invalid_argument(code) {}
};

struct RtkConfig {
  std::string host = "gnss.eseoul.go.kr";
  int port = 2101;
  std::string mountpoint = "VRS-RTCM32";
  // 공개 저장소용으로 비워 둠(원본에는 공개 VRS 기본 계정이 들어 있었음).
  // 실제 계정은 GUI RTK 창이 SSH stdin으로 넘긴다. 저장소에 넣지 말 것.
  std::string username = "";
  std::string password = "";
  bool tls = false;
};

// Validates like rtk.configuration(); throws RtkFail(INVALID_SETTINGS|INVALID_HOST|
// INVALID_PORT|INVALID_MOUNTPOINT|INVALID_CREDENTIALS). Missing keys take defaults.
RtkConfig rtk_configuration(const Json &value);

std::uint32_t crc24q(const std::uint8_t *data, std::size_t n);

class RtcmStream {
 public:
  std::vector<Bytes> feed(const std::uint8_t *data, std::size_t n);
  std::uint64_t bad_crc = 0;

 private:
  Bytes buffer_;
};

// Bounded HTTP chunk decoder; throws RtkFail(BAD_CHUNK|STREAM_ENDED).
class Chunked {
 public:
  Bytes feed(const std::uint8_t *data, std::size_t n);

 private:
  Bytes buffer_;
  std::optional<std::size_t> size_;
};

class Rtk {
 public:
  explicit Rtk(std::function<double()> clock = monotonic_seconds);
  ~Rtk();
  Rtk(const Rtk &) = delete;
  Rtk &operator=(const Rtk &) = delete;

  void receiver_update(const Pvt &p, double hdop = kNaN);  // every NAV-PVT, incl. invalid
  void receiver_rtcm(const Bytes &rxm_rtcm_payload);        // UBX RXM-RTCM (0x02 0x32)
  // Serial owner only. At most 2 frames per call; expired/backlogged RTCM is never replayed.
  void inject(const std::function<long(const std::uint8_t *, std::size_t)> &write);
  Json status() const;
  void start(const Json &config, bool check);  // throws RtkFail (config code or BUSY_STOP_FIRST)
  void stop();
  void close();

  class Link;  // network connection (plain TCP or TLS); defined in rtk.cpp

 private:
  struct Cancel {
    std::mutex m;
    std::condition_variable cv;
    bool set = false;
    void fire();
    bool is_set();
    void wait(double seconds);
  };
  struct Frame { std::uint64_t generation; double received; Bytes data; };

  void event(const std::string &code);
  bool transition(std::uint64_t generation, const std::string &state, const std::string &reason = "");
  std::string fresh_gga();
  std::unique_ptr<Link> open(const RtkConfig &cfg, const std::string &path, std::uint64_t generation,
                             const std::shared_ptr<Cancel> &cancel, bool &chunked);
  void release(Link &link);
  void run(RtkConfig cfg, std::uint64_t generation, std::shared_ptr<Cancel> cancel, bool check);

  mutable std::recursive_mutex lock_;
  std::function<double()> clock_;
  std::uint64_t generation_ = 0;
  bool enabled_ = false;
  std::string state_ = "OFF", reason_ = "DISABLED";
  int socket_fd_ = -1;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::shared_ptr<Cancel> cancel_;
  std::deque<Frame> frames_;
  std::deque<Json> events_;
  std::uint64_t event_id_ = 0;
  Json receiver_ = Json::object();
  std::optional<int> last_solution_;
  std::optional<double> receiver_at_, gga_at_, rx_at_, tx_at_, used_at_;
  std::string gga_;
  std::uint64_t rx_bytes_ = 0, tx_bytes_ = 0, crc_errors_ = 0, dropped_ = 0;
  std::vector<std::string> mountpoints_;
  bool check_ok_ = false;
  std::string session_;
};

// Private local control endpoint: /tmp/nomad-gnss-<uid>/rtk.sock (dir 0700, socket 0600).
std::string rtk_endpoint();

class RtkControl {
 public:
  // Throws std::runtime_error when the directory is not private, another
  // control is already active, or the socket cannot be created.
  explicit RtkControl(Rtk &rtk, const std::string &path = "");
  ~RtkControl();
  RtkControl(const RtkControl &) = delete;
  RtkControl &operator=(const RtkControl &) = delete;

 private:
  Json dispatch(const Json &request);
  void run();
  Rtk &rtk_;
  std::string path_;
  int server_ = -1;
  std::atomic<bool> closed_{false};
  std::thread thread_;
};

// One request/response round trip (rtk_control.request). Never throws.
Json rtk_request(const Json &value, const std::string &path = "");

// SSH stdin/stdout JSON-lines bridge (rtk_control.main). Secrets only via stdin.
int rtk_bridge_main();
int rtk_bridge_main(const std::string &path, std::istream &in, std::ostream &out);

}  // namespace nomad_gnss
