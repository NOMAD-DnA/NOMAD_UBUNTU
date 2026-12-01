// RTK transport checks against a local fake NTRIP caster on 127.0.0.1 and a
// temporary control socket. No receiver, board, internet or real caster is used.
#include "nomad_gnss/rtk.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>

using namespace nomad_gnss;
using namespace std::chrono_literals;

static int failed = 0;
static void check(const std::string &name, bool pass, const std::string &detail = "") {
  std::cout << (pass ? "PASS " : "FAIL ") << name << (detail.empty() ? "" : "  [" + detail + "]") << "\n" << std::flush;
  if (!pass) ++failed;
}
static std::string code_of(const std::function<void()> &f) {
  try { f(); return "OK"; } catch (const RtkFail &e) { return e.what(); }
}
static bool wait_until(const std::function<bool()> &ok, double s) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
  while (std::chrono::steady_clock::now() < end) { if (ok()) return true; std::this_thread::sleep_for(20ms); }
  return ok();
}
static Bytes rtcm(const Bytes &payload) {
  Bytes f{0xd3, static_cast<std::uint8_t>((payload.size() >> 8) & 3), static_cast<std::uint8_t>(payload.size() & 0xff)};
  f.insert(f.end(), payload.begin(), payload.end());
  const std::uint32_t c = crc24q(f.data(), f.size());
  f.push_back(static_cast<std::uint8_t>(c >> 16)); f.push_back(static_cast<std::uint8_t>(c >> 8)); f.push_back(static_cast<std::uint8_t>(c));
  return f;
}
static std::string S(const Bytes &b) { return std::string(b.begin(), b.end()); }
static void send_str(int fd, const std::string &s) { (void)::send(fd, s.data(), s.size(), MSG_NOSIGNAL); }

// Fake caster: each accepted connection is handed to `handler` with the request header.
class Caster {
 public:
  // Handler swapped by the test thread while the caster thread may be running one:
  // the caster invokes a copy taken under the lock.
  struct Handler {
    using F = std::function<void(int, const std::string &)>;
    std::mutex m;
    F f;
    Handler &operator=(F g) { std::lock_guard<std::mutex> l(m); f = std::move(g); return *this; }
    Handler &operator=(std::nullptr_t) { std::lock_guard<std::mutex> l(m); f = nullptr; return *this; }
    F get() { std::lock_guard<std::mutex> l(m); return f; }
  } handler;
  std::atomic<int> connections{0};
  std::mutex m;
  std::string last_request;
  int port = 0;
  Caster() {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1; setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
    ::bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof a);
    socklen_t len = sizeof a; getsockname(fd_, reinterpret_cast<sockaddr *>(&a), &len);
    port = ntohs(a.sin_port);
    ::listen(fd_, 8);
    thread_ = std::thread([this] { loop(); });
  }
  ~Caster() { stop_ = true; thread_.join(); ::close(fd_); }

 private:
  void loop() {
    while (!stop_) {
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, 50) <= 0) continue;
      const int c = ::accept(fd_, nullptr, nullptr);
      if (c < 0) continue;
      ++connections;
      std::string req; char ch;
      timeval tv{2, 0}; setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
      while (req.size() < 4096 && ::recv(c, &ch, 1, 0) == 1) { req += ch; if (req.size() >= 4 && req.compare(req.size() - 4, 4, "\r\n\r\n") == 0) break; }
      { std::lock_guard<std::mutex> g(m); last_request = req; }
      if (auto h = handler.get()) h(c, req);
      ::close(c);
    }
  }
  int fd_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

static Json cfg(int port, const std::string &mount = "MP1") {
  Json c = Json::object();
  c["host"] = Json("127.0.0.1");
  Json p = Json::parse(std::to_string(port));
  c["port"] = p;
  c["mountpoint"] = Json(mount);
  c["username"] = Json("tester");
  c["password"] = Json("pw");
  c["tls"] = Json(false);
  return c;
}
static Pvt valid_pvt() {
  Pvt p;
  p.valid = true; p.solution = 2; p.satellites = 11; p.hacc = 1.2;
  p.stamp_ns = 1794451100250000000LL; p.latitude = 37.4805194; p.longitude = 126.8778389;
  p.altitude = 95.285; p.msl_altitude = 76.123;
  return p;
}

int main() {
  // ---------------- configuration codes
  auto J = [](const std::string &s) { return Json::parse(s); };
  check("cfg defaults", code_of([&] { auto c = rtk_configuration(J("{}")); if (c.host != "gnss.eseoul.go.kr" || c.port != 2101 || c.mountpoint != "VRS-RTCM32" || c.tls) throw RtkFail("BAD"); }) == "OK");
  check("cfg not object", code_of([&] { rtk_configuration(J("[1]")); }) == "INVALID_SETTINGS");
  check("cfg null", code_of([&] { rtk_configuration(Json()); }) == "INVALID_SETTINGS");
  check("cfg host", code_of([&] { rtk_configuration(J(R"({"host":"-bad"})")); }) == "INVALID_HOST");
  check("cfg host type", code_of([&] { rtk_configuration(J(R"({"host":5})")); }) == "INVALID_HOST");
  check("cfg port 0", code_of([&] { rtk_configuration(J(R"({"port":0})")); }) == "INVALID_PORT");
  check("cfg port float", code_of([&] { rtk_configuration(J(R"({"port":2101.0})")); }) == "INVALID_PORT");
  check("cfg port bool", code_of([&] { rtk_configuration(J(R"({"port":true})")); }) == "INVALID_PORT");
  check("cfg port string", code_of([&] { rtk_configuration(J(R"({"port":"2101"})")); }) == "INVALID_PORT");
  check("cfg mount", code_of([&] { rtk_configuration(J(R"({"mountpoint":"a b"})")); }) == "INVALID_MOUNTPOINT");
  check("cfg credentials ctrl", code_of([&] { rtk_configuration(J(R"({"password":"a\u0001"})")); }) == "INVALID_CREDENTIALS");
  check("cfg credentials type", code_of([&] { rtk_configuration(J(R"({"username":1})")); }) == "INVALID_CREDENTIALS");
  check("cfg username colon", code_of([&] { rtk_configuration(J(R"({"username":"a:b"})")); }) == "INVALID_SETTINGS");
  check("cfg tls type", code_of([&] { rtk_configuration(J(R"({"tls":"yes"})")); }) == "INVALID_SETTINGS");

  // ---------------- CRC / RTCM / chunked / GGA
  const std::string nine = "123456789";
  check("crc24q check value", crc24q(reinterpret_cast<const std::uint8_t *>(nine.data()), 9) == 0xcde703);
  {
    RtcmStream s;
    const Bytes a = rtcm({1, 2, 3, 4, 5}), b = rtcm(Bytes(300, 7));
    Bytes bad = rtcm({9, 9, 9}); bad.back() ^= 1;
    Bytes all{0x00, 0x11};
    all.insert(all.end(), a.begin(), a.end()); all.insert(all.end(), bad.begin(), bad.end()); all.insert(all.end(), b.begin(), b.end());
    std::vector<Bytes> got;
    for (std::size_t i = 0; i < all.size(); i += 7) {
      auto f = s.feed(all.data() + i, std::min<std::size_t>(7, all.size() - i));
      got.insert(got.end(), f.begin(), f.end());
    }
    check("rtcm split frames + bad crc", got.size() == 2 && got[0] == a && got[1] == b && s.bad_crc == 1,
          "frames=" + std::to_string(got.size()) + " bad=" + std::to_string(s.bad_crc));
  }
  {
    Chunked c;
    const std::string in = "4\r\nabcd\r\n3;ext\r\nefg\r\n";
    std::string out;
    for (char ch : in) { auto d = c.feed(reinterpret_cast<const std::uint8_t *>(&ch), 1); out += S(d); }
    check("chunked decode", out == "abcdefg", out);
    check("chunked end", code_of([] { Chunked k; std::string s = "0\r\n\r\n"; k.feed(reinterpret_cast<const std::uint8_t *>(s.data()), s.size()); }) == "STREAM_ENDED");
    check("chunked bad size", code_of([] { Chunked k; std::string s = "zz\r\n"; k.feed(reinterpret_cast<const std::uint8_t *>(s.data()), s.size()); }) == "BAD_CHUNK");
    check("chunked bad trailer", code_of([] { Chunked k; std::string s = "2\r\nabXY"; k.feed(reinterpret_cast<const std::uint8_t *>(s.data()), s.size()); }) == "BAD_CHUNK");
    check("chunked long size line", code_of([] { Chunked k; std::string s(200, '1'); k.feed(reinterpret_cast<const std::uint8_t *>(s.data()), s.size()); }) == "BAD_CHUNK");
  }
  {
    // Expected strings produced by Python nomad_gnss.rtk.gga_sentence for the same inputs.
    Pvt p = valid_pvt();
    check("gga matches python", gga_sentence(p) == "$GPGGA,023820.25,3728.8311640,N,12652.6703340,E,1,11,,76.123,M,19.162,M,,*72\r\n", gga_sentence(p));
    p.latitude = -33.9999999999; p.longitude = -0.5; p.solution = 5; p.satellites = 120; p.stamp_ns = 1794451199999000000LL;
    check("gga rounding/south/west matches python", gga_sentence(p) == "$GPGGA,023959.99,3400.0000000,S,00030.0000000,W,4,99,,76.123,M,19.162,M,,*74\r\n", gga_sentence(p));
    p.valid = false;
    check("gga invalid empty", gga_sentence(p).empty());
  }

  Caster caster;
  const Bytes f1 = rtcm({1, 1, 1, 1}), f2 = rtcm(Bytes(40, 2)), f3 = rtcm({3, 3});
  std::atomic<bool> release_batch2{false}, server_close{false};

  // ---------------- check: sourcetable + mountpoint auth
  caster.handler = [&](int c, const std::string &req) {
    if (req.rfind("GET / ", 0) == 0) {
      send_str(c, "SOURCETABLE 200 OK\r\nContent-Type: text/plain\r\n\r\nSTR;MP1;x;RTCM 3.2;\r\nSTR;BAD MP;x;y;\r\nCAS;x;y;\r\nENDSOURCETABLE\r\n");
    } else if (req.rfind("GET /MP1 ", 0) == 0) {
      send_str(c, "ICY 200 OK\r\n");
      std::this_thread::sleep_for(300ms);
    }
  };
  {
    Rtk rtk;
    rtk.start(cfg(caster.port), true);
    const bool ok = wait_until([&] { return rtk.status().at("state").str() == "CHECK_OK"; }, 8);
    const Json st = rtk.status();
    const auto &m = st.at("mountpoints").elements();
    check("check -> CHECK_OK/AUTH_OK", ok && st.at("reason").str() == "AUTH_OK" && st.at("check_ok").boolean(), st.at("state").str() + "/" + st.at("reason").str());
    check("check mountpoint list filtered", m.size() == 1 && m[0].str() == "MP1");
    check("check not enabled", !st.at("enabled").boolean());
    std::string req; { std::lock_guard<std::mutex> g(caster.m); req = caster.last_request; }
    check("basic auth header", req.find("Authorization: Basic dGVzdGVyOnB3\r\n") != std::string::npos && req.find("User-Agent: NTRIP NOMAD/1.0") != std::string::npos);
    check("check thread finishes", wait_until([&] { return !rtk.status().at("working").boolean(); }, 3));
  }

  // ---------------- auth failure
  caster.handler = [&](int c, const std::string &) { send_str(c, "HTTP/1.0 401 Unauthorized\r\n\r\n"); };
  {
    Rtk rtk;
    rtk.start(cfg(caster.port), true);
    check("check auth fail -> CHECK_FAILED/AUTH_FAILED",
          wait_until([&] { auto s = rtk.status(); return s.at("state").str() == "CHECK_FAILED" && s.at("reason").str() == "AUTH_FAILED"; }, 8));
    wait_until([&] { return !rtk.status().at("working").boolean(); }, 3);
    rtk.start(cfg(caster.port), false);  // previous thread finished -> start allowed
    check("start without fix -> WAITING_FIX/WAITING_VALID_GGA",
          wait_until([&] { auto s = rtk.status(); return s.at("state").str() == "WAITING_FIX" && s.at("reason").str() == "WAITING_VALID_GGA"; }, 3));
    check("busy start rejected", code_of([&] { rtk.start(cfg(caster.port), false); }) == "BUSY_STOP_FIRST");
    rtk.stop();
    check("stop -> OFF/DISABLED", rtk.status().at("state").str() == "OFF" && rtk.status().at("reason").str() == "DISABLED");
  }

  // ---------------- streaming, inject freshness, close -> RETRYING
  std::atomic<double> fake_now{1000.0};
  std::string gga_seen;
  std::mutex gga_m;
  caster.handler = [&](int c, const std::string &req) {
    if (req.rfind("GET /MP1 ", 0) != 0) return;
    send_str(c, "ICY 200 OK\r\n");
    std::string line; char ch;
    while (::recv(c, &ch, 1, 0) == 1) { line += ch; if (ch == '\n') break; }
    { std::lock_guard<std::mutex> g(gga_m); gga_seen = line; }
    Bytes batch1 = f1; batch1.push_back(0x55); Bytes bad = rtcm({7}); bad[3] ^= 0xff; batch1.insert(batch1.end(), bad.begin(), bad.end());
    batch1.insert(batch1.end(), f2.begin(), f2.end());
    // send in 3 pieces to exercise reassembly
    send_str(c, S(Bytes(batch1.begin(), batch1.begin() + 3)));
    std::this_thread::sleep_for(50ms);
    send_str(c, S(Bytes(batch1.begin() + 3, batch1.end())));
    while (!release_batch2) std::this_thread::sleep_for(10ms);
    send_str(c, S(f3) + S(f3));
    while (!server_close) std::this_thread::sleep_for(10ms);
  };
  {
    Rtk rtk([&] { return fake_now.load(); });
    rtk.receiver_update(valid_pvt());
    rtk.start(cfg(caster.port), false);
    const bool receiving = wait_until([&] { auto s = rtk.status(); return s.at("state").str() == "RECEIVING" && s.at("rx_bytes").number() == f1.size() + f2.size(); }, 8);
    Json st = rtk.status();
    check("stream -> RECEIVING with 2 frames", receiving, std::to_string(st.at("rx_bytes").number()));
    check("stream crc error counted", st.at("crc_errors").number() == 1);
    check("receiving flag", st.at("receiving").boolean() && st.at("enabled").boolean());
    { std::lock_guard<std::mutex> g(gga_m); check("GGA sent to caster", gga_seen.rfind("$GPGGA,023820.25,", 0) == 0, gga_seen); }
    Bytes written;
    auto writer = [&](const std::uint8_t *d, std::size_t n) { written.insert(written.end(), d, d + n); return static_cast<long>(n); };
    rtk.inject(writer);
    Bytes expect = f1; expect.insert(expect.end(), f2.begin(), f2.end());
    check("inject writes fresh frames in order", written == expect);
    check("tx_bytes counted", rtk.status().at("tx_bytes").number() == expect.size());
    written.clear();
    release_batch2 = true;
    wait_until([&] { return rtk.status().at("rx_bytes").number() == f1.size() + f2.size() + 2 * f3.size(); }, 5);
    fake_now = fake_now.load() + 2.5;  // frames now older than 2 s
    rtk.inject(writer);
    check("inject drops expired frames", written.empty() && rtk.status().at("dropped_frames").number() == 2,
          std::to_string(rtk.status().at("dropped_frames").number()));
    fake_now = fake_now.load() - 2.4;  // keep GGA fresh for any reconnect
    rtk.receiver_update(valid_pvt());
    server_close = true;
    check("server close -> RETRYING/CONNECTION_CLOSED",
          wait_until([&] { auto s = rtk.status(); return s.at("state").str() == "RETRYING" && s.at("reason").str() == "CONNECTION_CLOSED"; }, 5));
    // RXM-RTCM "used" report
    Bytes rxm(8, 0); rxm[0] = 2; rxm[1] = 2 << 1;
    rtk.receiver_rtcm(rxm);
    check("rxm-rtcm used age", rtk.status().at("used_age_s").is_number());
    // write failure stops corrections
    rtk.close();
    check("close -> thread stopped", !rtk.status().at("working").boolean());
  }
  caster.handler = nullptr;

#ifndef NOMAD_GNSS_WITH_OPENSSL
  {
    Rtk rtk;
    Json c = cfg(caster.port); c["tls"] = Json(true);
    rtk.start(c, true);
    check("tls without OpenSSL -> TLS_UNAVAILABLE",
          wait_until([&] { auto s = rtk.status(); return s.at("state").str() == "CHECK_FAILED" && s.at("reason").str() == "TLS_UNAVAILABLE"; }, 3));
  }
#endif

  // ---------------- receiver events
  {
    Rtk rtk;
    Pvt p = valid_pvt(); p.valid = false; p.solution = 1; p.hacc = kNaN;
    rtk.receiver_update(p);
    rtk.receiver_update(valid_pvt());
    rtk.receiver_update(valid_pvt());
    const Json status = rtk.status();
    const auto &ev = status.at("events").elements();
    check("solution change events", ev.size() == 2 && ev[0].at("code").str() == "NO_FIX" && ev[1].at("code").str() == "SINGLE");
    check("receiver hacc", rtk.status().at("receiver").at("hacc").number() == 1.2);
  }

  // ---------------- control socket + bridge
  char tmpl[] = "/tmp/nomad_rtk_test_XXXXXX";
  const std::string dir = ::mkdtemp(tmpl);
  const std::string path = dir + "/rtk.sock";
  caster.handler = [&](int c, const std::string &req) { if (req.rfind("GET / ", 0) == 0) send_str(c, "SOURCETABLE 200 OK\r\n\r\nSTR;MP1;x;y;\r\nENDSOURCETABLE\r\n"); else send_str(c, "ICY 200 OK\r\n"); };
  {
    Rtk rtk;
    {
      RtkControl control(rtk, path);
      struct stat st{};
      ::stat(path.c_str(), &st);
      check("socket mode 0600", (st.st_mode & 0777) == 0600);
      Json r = rtk_request(J(R"({"action":"status"})"), path);
      check("control status", r.at("ok").boolean() && r.at("status").at("state").str() == "OFF");
      r = rtk_request(J(R"({"action":"bogus"})"), path);
      check("control INVALID_ACTION", !r.at("ok").boolean() && r.at("reason").str() == "INVALID_ACTION");
      r = rtk_request(J(R"([1,2])"), path);
      check("control non-object INVALID_REQUEST", r.at("reason").str() == "INVALID_REQUEST");
      r = rtk_request(J(R"({"action":"start","config":{"port":"x"}})"), path);
      check("control config code", r.at("reason").str() == "INVALID_PORT");
      Json req = Json::object(); req["action"] = Json("check"); req["config"] = cfg(caster.port);
      r = rtk_request(req, path);
      check("control check accepted", r.at("ok").boolean() && r.at("status").at("state").str() == "CHECKING");
      check("control check completes", wait_until([&] { return rtk_request(J(R"({"action":"status"})"), path).at("status").at("state").str() == "CHECK_OK"; }, 8));
      r = rtk_request(J(R"({"action":"stop"})"), path);
      check("control stop", r.at("ok").boolean() && r.at("status").at("state").str() == "OFF");
      // raw invalid JSON line
      {
        const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        sockaddr_un a{}; a.sun_family = AF_UNIX; std::strcpy(a.sun_path, path.c_str());
        ::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof a);
        send_str(fd, "not json\n");
        char buf[256] = {0}; const long k = ::recv(fd, buf, sizeof buf - 1, 0); ::close(fd);
        check("control invalid JSON", k > 0 && std::string(buf).find("\"reason\": \"INVALID_REQUEST\"") != std::string::npos, buf);
      }
      bool threw = false;
      try { RtkControl second(rtk, path); } catch (const std::runtime_error &) { threw = true; }
      check("second control rejected", threw);
      // bridge stdin -> socket -> stdout
      std::istringstream in("{\"action\":\"status\"}\n{oops\n\n");
      std::ostringstream out;
      rtk_bridge_main(path, in, out);
      std::istringstream lines(out.str());
      std::string l1, l2, l3;
      std::getline(lines, l1); std::getline(lines, l2); std::getline(lines, l3);
      check("bridge status line", Json::parse(l1).at("ok").boolean());
      check("bridge invalid lines", Json::parse(l2).at("reason").str() == "INVALID_REQUEST" && Json::parse(l3).at("reason").str() == "INVALID_REQUEST");
      check("bridge output has no credentials", out.str().find("pw") == std::string::npos && out.str().find("tester") == std::string::npos);
    }
    struct stat st{};
    check("socket removed on close", ::stat(path.c_str(), &st) != 0);
    // stale socket file is replaced
    {
      const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
      sockaddr_un a{}; a.sun_family = AF_UNIX; std::strcpy(a.sun_path, path.c_str());
      ::bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof a); ::close(fd);
      bool ok = true;
      try { RtkControl again(rtk, path); ok = rtk_request(J(R"({"action":"status"})"), path).at("ok").boolean(); } catch (const std::exception &) { ok = false; }
      check("stale socket replaced", ok);
    }
    std::istringstream in("{\"action\":\"status\"}\n");
    std::ostringstream out;
    rtk_bridge_main(path, in, out);
    check("bridge without node -> GNSS_NOT_RUNNING", out.str().find("GNSS_NOT_RUNNING") != std::string::npos, out.str());
    // non-private directory refused
    ::chmod(dir.c_str(), 0755);
    bool threw = false;
    try { RtkControl bad(rtk, path); } catch (const std::runtime_error &) { threw = true; }
    check("non-private directory refused", threw);
  }
  ::rmdir(dir.c_str());

  std::cout << (failed ? "RESULT FAIL " : "RESULT PASS ") << failed << " failed\n";
  return failed ? 1 : 0;
}
