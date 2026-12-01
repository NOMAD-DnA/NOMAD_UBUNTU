// C++ port of nomad_gnss/rtk_control.py: private local control endpoint and the
// SSH stdin/stdout bridge. The bridge never opens the receiver.
#include "nomad_gnss/rtk.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>
#include <system_error>

namespace nomad_gnss {

std::string rtk_endpoint() { return "/tmp/nomad-gnss-" + std::to_string(getuid()) + "/rtk.sock"; }

static void timeouts(int fd, double seconds) {
  timeval tv{};
  tv.tv_sec = static_cast<long>(seconds);
  tv.tv_usec = static_cast<long>((seconds - static_cast<double>(tv.tv_sec)) * 1e6);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
}

static sockaddr_un address(const std::string &path) {
  sockaddr_un a{};
  a.sun_family = AF_UNIX;
  if (path.size() >= sizeof a.sun_path) throw std::runtime_error("RTK socket path too long");
  std::memcpy(a.sun_path, path.c_str(), path.size() + 1);
  return a;
}

static bool send_all(int fd, const std::string &data) {
  std::size_t sent = 0;
  while (sent < data.size()) {
    const long k = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (k < 0) { if (errno == EINTR) continue; return false; }
    sent += static_cast<std::size_t>(k);
  }
  return true;
}

// Python str.isupper(): at least one cased character and no lower-case one.
static bool is_upper_code(const std::string &s) {
  bool cased = false;
  for (unsigned char c : s) {
    if (c >= 'a' && c <= 'z') return false;
    if (c >= 'A' && c <= 'Z') cased = true;
  }
  return cased;
}

static void make_private_dir(const std::string &dir) {
  if (::mkdir(dir.c_str(), 0700) != 0 && errno != EEXIST)
    throw std::runtime_error("RTK socket directory cannot be created");
  struct stat st{};
  if (::lstat(dir.c_str(), &st) != 0 || !S_ISDIR(st.st_mode) || st.st_uid != getuid() || (st.st_mode & 077))
    throw std::runtime_error("RTK socket directory must be private and owned by this user");
}

RtkControl::RtkControl(Rtk &rtk, const std::string &path) : rtk_(rtk), path_(path.empty() ? rtk_endpoint() : path) {
  const auto slash = path_.rfind('/');
  if (slash != std::string::npos && slash > 0) make_private_dir(path_.substr(0, slash));
  const sockaddr_un a = address(path_);
  struct stat st{};
  if (::lstat(path_.c_str(), &st) == 0) {
    const int probe = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (probe < 0) throw std::runtime_error("RTK control probe failed");
    const int rc = ::connect(probe, reinterpret_cast<const sockaddr *>(&a), sizeof a);
    const int err = errno;
    ::close(probe);
    if (rc == 0) throw std::runtime_error("GNSS RTK control already active");
    if (err != ECONNREFUSED || !S_ISSOCK(st.st_mode) || st.st_uid != getuid())
      throw std::runtime_error("RTK control path exists and is not a stale socket of this user");
    ::unlink(path_.c_str());
  }
  server_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (server_ < 0) throw std::runtime_error("RTK control socket failed");
  if (::bind(server_, reinterpret_cast<const sockaddr *>(&a), sizeof a) != 0 || ::chmod(path_.c_str(), 0600) != 0 ||
      ::listen(server_, 4) != 0) {
    ::close(server_);
    server_ = -1;
    throw std::runtime_error("RTK control socket bind/listen failed");
  }
  thread_ = std::thread([this] { run(); });
}

RtkControl::~RtkControl() {
  closed_ = true;
  if (thread_.joinable()) thread_.join();
  if (server_ >= 0) ::close(server_);
  ::unlink(path_.c_str());
}

Json RtkControl::dispatch(const Json &request) {
  if (!request.is_object()) throw RtkFail("INVALID_REQUEST");
  const Json &action = request.at("action");
  const std::string name = action.is_string() ? action.str() : std::string("\x01");
  if (name == "stop") rtk_.stop();
  else if (name == "start" || name == "check") rtk_.start(request.has("config") ? request.at("config") : Json::object(), name == "check");
  else if (name != "status") throw RtkFail("INVALID_ACTION");
  Json result = Json::object();
  result["ok"] = Json(true);
  result["status"] = rtk_.status();
  return result;
}

void RtkControl::run() {
  while (!closed_) {
    pollfd p{server_, POLLIN, 0};
    const int r = ::poll(&p, 1, 300);
    if (r <= 0) continue;
    const int connection = ::accept4(server_, nullptr, nullptr, SOCK_CLOEXEC);
    if (connection < 0) continue;
    timeouts(connection, 1.0);
    Json result;
    bool reply = true;
    try {
      // read_line(): one byte at a time, at most 16384 bytes before the newline.
      std::string data;
      bool done = false;
      while (data.size() <= 16384) {
        char c;
        const long k = ::recv(connection, &c, 1, 0);
        if (k < 0) {
          if (errno == EINTR) continue;
          throw std::system_error(errno, std::generic_category());  // OSError: no reply
        }
        if (k == 0) throw RtkFail("TRUNCATED_REQUEST");
        if (c == '\n') { done = true; break; }
        data += c;
      }
      if (!done) throw RtkFail("REQUEST_TOO_LARGE");
      result = dispatch(Json::parse(data));
    } catch (const std::system_error &) {
      reply = false;
    } catch (const std::invalid_argument &exc) {
      std::string code = exc.what();
      if (!is_upper_code(code) || code.size() > 64) code = "INVALID_REQUEST";
      result = Json::object();
      result["ok"] = Json(false);
      result["reason"] = Json(code);
    } catch (const std::exception &) {
      result = Json::object();
      result["ok"] = Json(false);
      result["reason"] = Json("INVALID_REQUEST");
    }
    if (reply) send_all(connection, result.dump() + "\n");
    ::close(connection);
  }
}

static Json failure(const char *reason) {
  Json r = Json::object();
  r["ok"] = Json(false);
  r["reason"] = Json(reason);
  return r;
}

Json rtk_request(const Json &value, const std::string &path) {
  try {
    const sockaddr_un a = address(path.empty() ? rtk_endpoint() : path);
    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return failure("GNSS_NOT_RUNNING");
    timeouts(fd, 2.0);
    struct Closer { int fd; ~Closer() { ::close(fd); } } closer{fd};
    if (::connect(fd, reinterpret_cast<const sockaddr *>(&a), sizeof a) != 0) return failure("GNSS_NOT_RUNNING");
    if (!send_all(fd, value.dump() + "\n")) return failure("GNSS_NOT_RUNNING");
    // Replies include bounded event history and source-table names.
    std::string data;
    char buf[4096];
    while (data.size() <= 65536) {
      const long k = ::recv(fd, buf, sizeof buf, 0);
      if (k < 0) { if (errno == EINTR) continue; return failure("GNSS_NOT_RUNNING"); }
      if (k == 0) break;
      data.append(buf, static_cast<std::size_t>(k));
      const auto nl = data.find('\n');
      if (nl != std::string::npos) return Json::parse(data.substr(0, nl));
    }
    return failure("CONTROL_RESPONSE_INVALID");
  } catch (const std::exception &) {
    return failure("GNSS_NOT_RUNNING");
  }
}

int rtk_bridge_main(const std::string &path, std::istream &in, std::ostream &out) {
  // Secrets travel in SSH stdin and memory, never argv, disk, or status events.
  while (true) {
    std::string line;
    bool newline = false;
    char c;
    while (line.size() < 16385 && in.get(c)) {  // sys.stdin.readline(16385)
      line += c;
      if (c == '\n') { newline = true; break; }
    }
    if (line.empty()) return 0;
    Json result;
    try {
      if (line.size() > 16384) throw std::invalid_argument("too large");
      result = rtk_request(Json::parse(newline ? line.substr(0, line.size() - 1) : line), path);
    } catch (const std::exception &) {
      result = failure("INVALID_REQUEST");
    }
    out << result.dump() << '\n' << std::flush;
  }
}

int rtk_bridge_main() { return rtk_bridge_main("", std::cin, std::cout); }

}  // namespace nomad_gnss
