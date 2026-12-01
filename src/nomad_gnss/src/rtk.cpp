// C++ port of nomad_gnss/rtk.py (NTRIP transport). See rtk.hpp.
#include "nomad_gnss/rtk.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <regex>
#include <set>

#ifdef NOMAD_GNSS_WITH_OPENSSL
#include <openssl/err.h>
#include <openssl/ssl.h>
#include <openssl/x509v3.h>
#endif

namespace nomad_gnss {

double monotonic_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static double wall_seconds() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------- configuration
RtkConfig rtk_configuration(const Json &value) {
  if (!value.is_object()) throw RtkFail("INVALID_SETTINGS");
  RtkConfig cfg;
  static const std::regex host_re("[A-Za-z0-9][A-Za-z0-9.-]*");
  static const std::regex mount_re("[A-Za-z0-9_.-]{1,128}");
  const Json &host = value.at("host"), &port = value.at("port"), &mount = value.at("mountpoint");
  const Json &user = value.at("username"), &pass = value.at("password"), &tls = value.at("tls");
  if (value.has("host")) {
    if (!host.is_string()) throw RtkFail("INVALID_HOST");
    cfg.host = host.str();
  }
  if (cfg.host.size() > 253 || !std::regex_match(cfg.host, host_re)) throw RtkFail("INVALID_HOST");
  if (value.has("port")) {
    // Python: type(port) is int (bool and float are rejected).
    if (!port.is_number() || !port.integral_) throw RtkFail("INVALID_PORT");
    const double p = port.number();
    if (p < 1 || p > 65535) throw RtkFail("INVALID_PORT");
    cfg.port = static_cast<int>(p);
  }
  if (value.has("mountpoint")) {
    if (!mount.is_string()) throw RtkFail("INVALID_MOUNTPOINT");
    cfg.mountpoint = mount.str();
  }
  if (!std::regex_match(cfg.mountpoint, mount_re)) throw RtkFail("INVALID_MOUNTPOINT");
  auto credential = [](const Json &j, std::string &out) {
    if (!j.is_string()) throw RtkFail("INVALID_CREDENTIALS");
    out = j.str();
  };
  if (value.has("username")) credential(user, cfg.username);
  if (value.has("password")) credential(pass, cfg.password);
  for (const std::string *s : {&cfg.username, &cfg.password}) {
    if (s->size() > 256) throw RtkFail("INVALID_CREDENTIALS");
    for (unsigned char c : *s) if (c < 32) throw RtkFail("INVALID_CREDENTIALS");
  }
  if (cfg.username.find(':') != std::string::npos) throw RtkFail("INVALID_SETTINGS");
  if (value.has("tls")) {
    if (!tls.is_bool()) throw RtkFail("INVALID_SETTINGS");
    cfg.tls = tls.boolean();
  }
  return cfg;
}

// ---------------------------------------------------------------- RTCM / chunked
std::uint32_t crc24q(const std::uint8_t *data, std::size_t n) {
  std::uint32_t crc = 0;
  for (std::size_t i = 0; i < n; ++i) {
    crc ^= static_cast<std::uint32_t>(data[i]) << 16;
    for (int k = 0; k < 8; ++k) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864cfb;
    }
  }
  return crc & 0xffffff;
}

std::vector<Bytes> RtcmStream::feed(const std::uint8_t *data, std::size_t n) {
  buffer_.insert(buffer_.end(), data, data + n);
  std::vector<Bytes> frames;
  while (!buffer_.empty()) {
    auto it = std::find(buffer_.begin(), buffer_.end(), 0xd3);
    if (it == buffer_.end()) { buffer_.clear(); break; }
    buffer_.erase(buffer_.begin(), it);
    if (buffer_.size() < 3) break;
    if (buffer_[1] & 0xfc) { buffer_.erase(buffer_.begin()); continue; }
    const std::size_t size = (((buffer_[1] & 3u) << 8) | buffer_[2]) + 6;
    if (buffer_.size() < size) break;
    const std::uint32_t crc = (static_cast<std::uint32_t>(buffer_[size - 3]) << 16) |
                              (static_cast<std::uint32_t>(buffer_[size - 2]) << 8) | buffer_[size - 1];
    if (crc24q(buffer_.data(), size - 3) == crc) {
      frames.emplace_back(buffer_.begin(), buffer_.begin() + static_cast<long>(size));
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(size));
    } else {
      ++bad_crc;
      buffer_.erase(buffer_.begin());
    }
  }
  return frames;
}

Bytes Chunked::feed(const std::uint8_t *data, std::size_t n) {
  buffer_.insert(buffer_.end(), data, data + n);
  Bytes out;
  while (true) {
    if (!size_) {
      std::size_t end = std::string::npos;
      for (std::size_t i = 0; i + 1 < buffer_.size(); ++i)
        if (buffer_[i] == '\r' && buffer_[i + 1] == '\n') { end = i; break; }
      if (end == std::string::npos) {
        if (buffer_.size() > 128) throw RtkFail("BAD_CHUNK");
        break;
      }
      std::string line(buffer_.begin(), buffer_.begin() + static_cast<long>(end));
      line = line.substr(0, line.find(';'));
      // int(x, 16): surrounding whitespace allowed, otherwise hex digits only.
      const auto first = line.find_first_not_of(" \t"), last = line.find_last_not_of(" \t");
      if (first == std::string::npos) throw RtkFail("BAD_CHUNK");
      line = line.substr(first, last - first + 1);
      if (line.size() > 2 && line[0] == '0' && (line[1] == 'x' || line[1] == 'X')) line = line.substr(2);
      if (line.empty() || line.size() > 12 ||
          !std::all_of(line.begin(), line.end(), [](unsigned char c) { return std::isxdigit(c); }))
        throw RtkFail("BAD_CHUNK");
      const unsigned long long size = std::stoull(line, nullptr, 16);
      if (size == 0) throw RtkFail("STREAM_ENDED");
      if (size > 65536) throw RtkFail("BAD_CHUNK");
      size_ = static_cast<std::size_t>(size);
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(end) + 2);
    }
    if (buffer_.size() < *size_ + 2) break;
    if (buffer_[*size_] != '\r' || buffer_[*size_ + 1] != '\n') throw RtkFail("BAD_CHUNK");
    out.insert(out.end(), buffer_.begin(), buffer_.begin() + static_cast<long>(*size_));
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(*size_) + 2);
    size_.reset();
  }
  return out;
}

// ---------------------------------------------------------------- network link
class Rtk::Link {
 public:
  ~Link() { close(); }
  int fd = -1;
#ifdef NOMAD_GNSS_WITH_OPENSSL
  SSL_CTX *ctx = nullptr;
  SSL *ssl = nullptr;
#endif
  void close() {
#ifdef NOMAD_GNSS_WITH_OPENSSL
    if (ssl) { SSL_free(ssl); ssl = nullptr; }
    if (ctx) { SSL_CTX_free(ctx); ctx = nullptr; }
#endif
    if (fd >= 0) { ::close(fd); fd = -1; }
  }
  void send_all(const std::string &data) {
    std::size_t sent = 0;
    while (sent < data.size()) {
      long k;
#ifdef NOMAD_GNSS_WITH_OPENSSL
      if (ssl) {
        k = SSL_write(ssl, data.data() + sent, static_cast<int>(data.size() - sent));
        if (k <= 0) throw RtkFail("NETWORK_ERROR");
      } else
#endif
      {
        k = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (k < 0) {
          if (errno == EINTR) continue;
          throw RtkFail("NETWORK_ERROR");  // includes send timeout (Python socket.timeout is OSError)
        }
      }
      sent += static_cast<std::size_t>(k);
    }
  }
  // >0 bytes, 0 = peer closed, -1 = receive timeout. Throws on error.
  long recv(std::uint8_t *buf, std::size_t n) {
#ifdef NOMAD_GNSS_WITH_OPENSSL
    if (ssl) {
      const int k = SSL_read(ssl, buf, static_cast<int>(n));
      if (k > 0) return k;
      const int err = SSL_get_error(ssl, k);
      if (err == SSL_ERROR_ZERO_RETURN) return 0;
      if (err == SSL_ERROR_WANT_READ || (err == SSL_ERROR_SYSCALL && (errno == EAGAIN || errno == EWOULDBLOCK)))
        return -1;
      if (err == SSL_ERROR_SYSCALL && k == 0) return 0;
      throw RtkFail("NETWORK_ERROR");
    }
#endif
    while (true) {
      const long k = ::recv(fd, buf, n, 0);
      if (k >= 0) return k;
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) return -1;
      throw RtkFail("NETWORK_ERROR");
    }
  }
};

static void set_timeouts(int fd, double seconds) {
  timeval tv{};
  tv.tv_sec = static_cast<long>(seconds);
  tv.tv_usec = static_cast<long>((seconds - static_cast<double>(tv.tv_sec)) * 1e6);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
}

static std::string base64(const std::string &in) {
  static const char *table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  std::size_t i = 0;
  for (; i + 2 < in.size(); i += 3) {
    const unsigned v = (static_cast<unsigned char>(in[i]) << 16) | (static_cast<unsigned char>(in[i + 1]) << 8) |
                       static_cast<unsigned char>(in[i + 2]);
    out += table[v >> 18]; out += table[(v >> 12) & 63]; out += table[(v >> 6) & 63]; out += table[v & 63];
  }
  if (i + 1 == in.size()) {
    const unsigned v = static_cast<unsigned char>(in[i]) << 16;
    out += table[v >> 18]; out += table[(v >> 12) & 63]; out += "==";
  } else if (i + 2 == in.size()) {
    const unsigned v = (static_cast<unsigned char>(in[i]) << 16) | (static_cast<unsigned char>(in[i + 1]) << 8);
    out += table[v >> 18]; out += table[(v >> 12) & 63]; out += table[(v >> 6) & 63]; out += '=';
  }
  return out;
}

static std::string lower(std::string s) {
  for (auto &c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

// Reads the response header byte by byte (6 s). Returns the first line; sets chunked.
static std::string response_header(Rtk::Link &sock, bool &chunked);

// ---------------------------------------------------------------- Rtk
void Rtk::Cancel::fire() { { std::lock_guard<std::mutex> g(m); set = true; } cv.notify_all(); }
bool Rtk::Cancel::is_set() { std::lock_guard<std::mutex> g(m); return set; }
void Rtk::Cancel::wait(double seconds) {
  std::unique_lock<std::mutex> g(m);
  cv.wait_for(g, std::chrono::duration<double>(seconds), [this] { return set; });
}

Rtk::Rtk(std::function<double()> clock) : clock_(std::move(clock)), cancel_(std::make_shared<Cancel>()) {
  session_ = std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
}

Rtk::~Rtk() { close(); }

void Rtk::event(const std::string &code) {
  std::lock_guard<std::recursive_mutex> g(lock_);
  Json e = Json::object();
  e["id"] = Json(static_cast<unsigned long long>(++event_id_));
  e["t"] = Json(wall_seconds());
  e["code"] = Json(code);
  events_.push_back(e);
  while (events_.size() > 80) events_.pop_front();
}

bool Rtk::transition(std::uint64_t generation, const std::string &state, const std::string &reason) {
  std::lock_guard<std::recursive_mutex> g(lock_);
  if (generation != generation_) return false;
  if (state != state_ || reason != reason_) {
    state_ = state;
    reason_ = reason;
    event(reason.empty() ? state : reason);
  }
  return true;
}

void Rtk::receiver_update(const Pvt &p, double hdop) {
  std::lock_guard<std::recursive_mutex> g(lock_);
  const auto previous = last_solution_;
  receiver_ = Json::object();
  receiver_["solution"] = Json(static_cast<int>(p.solution));
  receiver_["satellites"] = Json(static_cast<int>(p.satellites));
  receiver_["hacc"] = p.valid && std::isfinite(p.hacc) ? Json(p.hacc) : Json();
  last_solution_ = p.solution;
  receiver_at_ = clock_();
  gga_ = gga_sentence(p, hdop);
  if (gga_.empty()) gga_at_.reset(); else gga_at_ = clock_();
  if (previous != std::optional<int>(p.solution)) {
    static const char *names[] = {"UNKNOWN", "NO_FIX", "SINGLE", "DGNSS", "RTK_FLOAT", "RTK_FIXED"};
    event(p.solution >= 1 && p.solution <= 5 ? names[p.solution] : "UNKNOWN");
  }
}

void Rtk::receiver_rtcm(const Bytes &payload) {
  if (payload.size() >= 8 && payload[0] == 2) {
    std::lock_guard<std::recursive_mutex> g(lock_);
    if (!(payload[1] & 1) && ((payload[1] >> 1) & 3) == 2) used_at_ = clock_();
  }
}

std::string Rtk::fresh_gga() {
  std::lock_guard<std::recursive_mutex> g(lock_);
  return gga_at_ && clock_() - *gga_at_ <= 2.5 ? gga_ : std::string();
}

Json Rtk::status() const {
  std::lock_guard<std::recursive_mutex> g(lock_);
  const double now = clock_();
  auto age = [now](const std::optional<double> &t) { return t ? Json(std::max(0.0, now - *t)) : Json(); };
  Json s = Json::object();
  s["session"] = Json(session_);
  s["enabled"] = Json(enabled_);
  s["state"] = Json(state_);
  s["reason"] = Json(reason_);
  s["receiver"] = receiver_;
  s["receiver_age_s"] = age(receiver_at_);
  s["receiving"] = Json(enabled_ && state_ == "RECEIVING" && rx_at_ && std::max(0.0, now - *rx_at_) < 3);
  s["rx_age_s"] = age(rx_at_);
  s["tx_age_s"] = age(tx_at_);
  s["used_age_s"] = age(used_at_);
  s["rx_bytes"] = Json(static_cast<unsigned long long>(rx_bytes_));
  s["tx_bytes"] = Json(static_cast<unsigned long long>(tx_bytes_));
  s["crc_errors"] = Json(static_cast<unsigned long long>(crc_errors_));
  s["dropped_frames"] = Json(static_cast<unsigned long long>(dropped_));
  Json events = Json::array();
  for (const auto &e : events_) events.push(e);
  s["events"] = events;
  s["working"] = Json(running_.load());
  Json mounts = Json::array();
  for (const auto &m : mountpoints_) mounts.push(Json(m));
  s["mountpoints"] = mounts;
  s["check_ok"] = Json(check_ok_);
  return s;
}

void Rtk::stop() {
  std::lock_guard<std::recursive_mutex> g(lock_);
  ++generation_;
  enabled_ = false;
  cancel_->fire();
  frames_.clear();
  if (socket_fd_ >= 0) {
    ::shutdown(socket_fd_, SHUT_RDWR);  // the network thread closes the descriptor
    socket_fd_ = -1;
  }
  transition(generation_, "OFF", "DISABLED");
}

void Rtk::start(const Json &config, bool check) {
  const RtkConfig cfg = rtk_configuration(config);
  std::lock_guard<std::recursive_mutex> g(lock_);
  if (running_) throw RtkFail("BUSY_STOP_FIRST");
  if (thread_.joinable()) thread_.join();  // finished thread: running_ is its last write
  const std::uint64_t generation = ++generation_;
  cancel_ = std::make_shared<Cancel>();
  enabled_ = !check;
  check_ok_ = false;
  frames_.clear();
  rx_at_.reset(); tx_at_.reset(); used_at_.reset();
  rx_bytes_ = tx_bytes_ = crc_errors_ = dropped_ = 0;
  transition(generation, check ? "CHECKING" : "CONNECTING");
  running_ = true;
  auto cancel = cancel_;
  thread_ = std::thread([this, cfg, generation, cancel, check] { run(cfg, generation, cancel, check); });
}

void Rtk::close() {
  stop();
  if (thread_.joinable()) thread_.join();
}

void Rtk::release(Link &link) {
  {
    std::lock_guard<std::recursive_mutex> g(lock_);
    if (socket_fd_ == link.fd) socket_fd_ = -1;
  }
  link.close();
}

static std::string response_header(Rtk::Link &sock, bool &chunked) {
  std::string data;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < deadline) {
    std::uint8_t byte;
    const long k = sock.recv(&byte, 1);
    if (k < 0) continue;
    if (k == 0) throw RtkFail("CONNECTION_CLOSED");
    data += static_cast<char>(byte);
    if (data.size() > 16384) throw RtkFail("BAD_RESPONSE");
    if (data.size() >= 2 && data.compare(data.size() - 2, 2, "\r\n") == 0) {
      const std::string first = data.substr(0, data.find("\r\n"));
      std::vector<std::string> parts;
      std::size_t i = 0;
      while (i < first.size()) {
        while (i < first.size() && std::isspace(static_cast<unsigned char>(first[i]))) ++i;
        std::size_t j = i;
        while (j < first.size() && !std::isspace(static_cast<unsigned char>(first[j]))) ++j;
        if (j > i) parts.push_back(first.substr(i, j - i));
        i = j;
      }
      if (parts.size() < 2 || parts[1] != "200")
        throw RtkFail(first.find("401") != std::string::npos || first.find("403") != std::string::npos
                          ? "AUTH_FAILED" : "MOUNTPOINT_REJECTED");
      // NTRIP v1 ICY may consist of ONLY this line. Do not wait for GGA-dependent data.
      if (first.rfind("ICY ", 0) == 0 || first.rfind("SOURCETABLE ", 0) == 0) { chunked = false; return first; }
      if (data.size() >= 4 && data.compare(data.size() - 4, 4, "\r\n\r\n") == 0) {
        chunked = lower(data).find("transfer-encoding: chunked") != std::string::npos;
        return first;
      }
    }
  }
  throw RtkFail("RESPONSE_TIMEOUT");
}

std::unique_ptr<Rtk::Link> Rtk::open(const RtkConfig &cfg, const std::string &path, std::uint64_t generation,
                                     const std::shared_ptr<Cancel> &cancel, bool &chunked) {
  auto link = std::make_unique<Link>();
#ifndef NOMAD_GNSS_WITH_OPENSSL
  if (cfg.tls) throw RtkFail("TLS_UNAVAILABLE");
#endif
  addrinfo hints{}, *found = nullptr;
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  if (getaddrinfo(cfg.host.c_str(), std::to_string(cfg.port).c_str(), &hints, &found) != 0 || !found)
    throw RtkFail("NETWORK_ERROR");
  std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> holder(found, freeaddrinfo);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  for (addrinfo *a = found; a && link->fd < 0; a = a->ai_next) {
    const int fd = ::socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, a->ai_protocol);
    if (fd < 0) continue;
    const int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int rc = ::connect(fd, a->ai_addr, a->ai_addrlen);
    if (rc < 0 && errno == EINPROGRESS) {
      // Connect in short slices so stop() does not wait the full 5 s.
      while (true) {
        if (cancel->is_set()) { ::close(fd); throw RtkFail("CANCELLED"); }
        pollfd p{fd, POLLOUT, 0};
        const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count());
        if (ms <= 0) break;
        const int r = ::poll(&p, 1, std::min(ms, 100));
        if (r > 0) {
          int err = 0;
          socklen_t len = sizeof err;
          getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);
          rc = err ? -1 : 0;
          break;
        }
        if (r < 0 && errno != EINTR) break;
      }
    }
    if (rc == 0) {
      fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
      link->fd = fd;
    } else {
      ::close(fd);
    }
  }
  if (link->fd < 0) throw RtkFail("NETWORK_ERROR");
#ifdef NOMAD_GNSS_WITH_OPENSSL
  if (cfg.tls) {
    // Same intent as ssl.create_default_context(): system CAs, peer and host name verified.
    set_timeouts(link->fd, 5.0);
    link->ctx = SSL_CTX_new(TLS_client_method());
    if (!link->ctx) throw RtkFail("NETWORK_ERROR");
    SSL_CTX_set_min_proto_version(link->ctx, TLS1_2_VERSION);
    SSL_CTX_set_default_verify_paths(link->ctx);
    SSL_CTX_set_verify(link->ctx, SSL_VERIFY_PEER, nullptr);
    link->ssl = SSL_new(link->ctx);
    if (!link->ssl || SSL_set_fd(link->ssl, link->fd) != 1 ||
        SSL_set_tlsext_host_name(link->ssl, cfg.host.c_str()) != 1 || SSL_set1_host(link->ssl, cfg.host.c_str()) != 1 ||
        SSL_connect(link->ssl) != 1) {
      ERR_clear_error();
      throw RtkFail("NETWORK_ERROR");
    }
  }
#endif
  set_timeouts(link->fd, 0.5);
  {
    std::lock_guard<std::recursive_mutex> g(lock_);
    if (cancel->is_set() || generation != generation_) throw RtkFail("CANCELLED");
    socket_fd_ = link->fd;
  }
  try {
    const std::string request = "GET /" + path + " HTTP/1.0\r\nHost: " + cfg.host + ":" + std::to_string(cfg.port) +
        "\r\nUser-Agent: NTRIP NOMAD/1.0\r\nAuthorization: Basic " + base64(cfg.username + ":" + cfg.password) +
        "\r\nConnection: close\r\n\r\n";
    link->send_all(request);
    const std::string first = response_header(*link, chunked);
    if (!path.empty() && first.rfind("SOURCETABLE", 0) == 0) throw RtkFail("MOUNTPOINT_REJECTED");
  } catch (...) {
    release(*link);
    throw;
  }
  return link;
}

void Rtk::run(RtkConfig cfg, std::uint64_t generation, std::shared_ptr<Cancel> cancel, bool check) {
  static const std::set<std::string> known = {"AUTH_FAILED", "MOUNTPOINT_REJECTED", "CONNECTION_CLOSED",
      "RESPONSE_TIMEOUT", "BAD_RESPONSE", "BAD_CHUNK", "STREAM_ENDED", "NO_CORRECTIONS", "WAITING_VALID_GGA",
      "TLS_UNAVAILABLE"};
  static const std::regex mount_re("[A-Za-z0-9_.-]{1,128}");
  double retry = 1;
  std::uint8_t buf[8192];
  while (!cancel->is_set()) {
    std::unique_ptr<Link> sock;
    bool skip_wait = false, finished = false;
    try {
      if (check) {
        bool chunked = false;
        sock = open(cfg, "", generation, cancel, chunked);
        Chunked decoder;
        std::string data;
        const double deadline = clock_() + 6;
        while (clock_() < deadline && data.size() < 131072 && !cancel->is_set()) {
          const long k = sock->recv(buf, sizeof buf);
          if (k < 0) continue;
          if (k == 0) break;
          if (chunked) { const Bytes d = decoder.feed(buf, static_cast<std::size_t>(k)); data.append(d.begin(), d.end()); }
          else data.append(reinterpret_cast<char *>(buf), static_cast<std::size_t>(k));
          if (data.find("ENDSOURCETABLE") != std::string::npos) break;
        }
        std::vector<std::string> names;
        std::size_t i = 0;
        while (i <= data.size()) {  // str.splitlines()
          std::size_t j = data.find_first_of("\r\n", i);
          if (j == std::string::npos) j = data.size();
          const std::string line = data.substr(i, j - i);
          if (line.rfind("STR;", 0) == 0) {
            std::vector<std::string> fields;
            std::size_t a = 0;
            while (true) { const auto b = line.find(';', a); fields.push_back(line.substr(a, b - a)); if (b == std::string::npos) break; a = b + 1; }
            if (fields.size() > 3 && std::regex_match(fields[1], mount_re) && names.size() < 100) names.push_back(fields[1]);
          }
          if (j >= data.size()) break;
          i = j + ((data[j] == '\r' && j + 1 < data.size() && data[j + 1] == '\n') ? 2 : 1);
        }
        {
          std::lock_guard<std::recursive_mutex> g(lock_);
          if (generation == generation_) mountpoints_ = names;
        }
        release(*sock);
        sock = open(cfg, cfg.mountpoint, generation, cancel, chunked);
        {
          std::lock_guard<std::recursive_mutex> g(lock_);
          if (generation == generation_) check_ok_ = true;
        }
        transition(generation, "CHECK_OK", "AUTH_OK");
        finished = true;
      } else {
        const std::string gga = fresh_gga();
        if (gga.empty()) {
          transition(generation, "WAITING_FIX", "WAITING_VALID_GGA");
          cancel->wait(.5);
          skip_wait = true;  // Python 'continue': skips the retry back-off
        } else {
          transition(generation, "CONNECTING");
          bool chunked = false;
          sock = open(cfg, cfg.mountpoint, generation, cancel, chunked);
          transition(generation, "CONNECTED", "AUTH_OK");
          RtcmStream parser;
          Chunked decoder;
          double last_frame = clock_(), last_gga = -100.;
          retry = 1;
          while (!cancel->is_set()) {
            const double now = clock_();
            if (now - last_frame > 10) throw RtkFail("NO_CORRECTIONS");
            if (now - last_gga >= 5) {
              const std::string g = fresh_gga();
              if (g.empty()) throw RtkFail("WAITING_VALID_GGA");
              sock->send_all(g);
              last_gga = now;
            }
            const long k = sock->recv(buf, sizeof buf);
            if (k < 0) {
              if (now - last_frame > 10) throw RtkFail("NO_CORRECTIONS");
              continue;
            }
            if (k == 0) throw RtkFail("CONNECTION_CLOSED");
            std::vector<Bytes> frames;
            if (chunked) { const Bytes d = decoder.feed(buf, static_cast<std::size_t>(k)); frames = parser.feed(d.data(), d.size()); }
            else frames = parser.feed(buf, static_cast<std::size_t>(k));
            {
              std::lock_guard<std::recursive_mutex> g(lock_);
              if (generation != generation_ || cancel->is_set()) { finished = true; break; }
              crc_errors_ = parser.bad_crc;
              for (auto &frame : frames) {
                if (frames_.size() == 64) { frames_.pop_front(); ++dropped_; }
                rx_bytes_ += frame.size();
                rx_at_ = clock_();
                last_frame = *rx_at_;
                frames_.push_back(Frame{generation, *rx_at_, std::move(frame)});
              }
            }
            if (!frames.empty()) transition(generation, "RECEIVING");
          }
        }
      }
    } catch (const RtkFail &exc) {
      if (!cancel->is_set()) {
        const std::string reason = known.count(exc.what()) ? exc.what() : "NETWORK_ERROR";
        transition(generation, check ? "CHECK_FAILED" : "RETRYING", reason);
        if (check) finished = true;
      } else {
        finished = true;
      }
    } catch (const std::exception &) {
      if (!cancel->is_set()) {
        transition(generation, check ? "CHECK_FAILED" : "RETRYING", "NETWORK_ERROR");
        if (check) finished = true;
      } else {
        finished = true;
      }
    }
    // finally:
    if (sock) release(*sock);
    {
      std::lock_guard<std::recursive_mutex> g(lock_);
      if (generation == generation_) frames_.clear();
    }
    if (finished || cancel->is_set()) break;
    if (skip_wait) continue;
    cancel->wait(retry);
    retry = std::min(retry * 2, 15.0);
  }
  running_ = false;  // last write of the thread
}

void Rtk::inject(const std::function<long(const std::uint8_t *, std::size_t)> &write) {
  std::lock_guard<std::recursive_mutex> g(lock_);
  for (int n = 0; n < 2; ++n) {
    if (!enabled_ || frames_.empty()) return;
    Frame frame = std::move(frames_.front());
    frames_.pop_front();
    if (frame.generation != generation_ || clock_() - frame.received > 2) {
      ++dropped_;
      continue;
    }
    long written = -1;
    try { written = write(frame.data.data(), frame.data.size()); } catch (const std::exception &) { written = -1; }
    if (written != static_cast<long>(frame.data.size())) {
      stop();
      transition(generation_, "ERROR", "RECEIVER_WRITE_FAILED");
      return;
    }
    tx_bytes_ += frame.data.size();
    tx_at_ = clock_();
  }
}

}  // namespace nomad_gnss
