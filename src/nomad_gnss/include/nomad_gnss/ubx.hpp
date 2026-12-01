// u-blox UBX framing and NAV-PVT / NAV-DOP / NAV-SAT decoding for ZED-F9P
// (HPG 1.51, protocol 27.50). Pure functions: no I/O, no ROS. Configuration
// messages are never produced here; only poll requests (empty payload).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace nomad_gnss {

using Bytes = std::vector<std::uint8_t>;

inline Bytes ubx_packet(std::uint8_t cls, std::uint8_t id, const Bytes &payload = {}) {
  Bytes data{cls, id, static_cast<std::uint8_t>(payload.size() & 0xff), static_cast<std::uint8_t>(payload.size() >> 8)};
  data.insert(data.end(), payload.begin(), payload.end());
  std::uint8_t a = 0, b = 0;
  for (auto v : data) { a = static_cast<std::uint8_t>(a + v); b = static_cast<std::uint8_t>(b + a); }
  Bytes out{0xb5, 0x62};
  out.insert(out.end(), data.begin(), data.end());
  out.push_back(a); out.push_back(b);
  return out;
}

struct UbxFrame { std::uint8_t cls, id; Bytes payload; };

// Bounded stream splitter. Non-UBX bytes (NMEA etc.) are skipped.
class UbxStream {
 public:
  std::vector<UbxFrame> feed(const std::uint8_t *data, std::size_t n) {
    buffer_.insert(buffer_.end(), data, data + n);
    std::vector<UbxFrame> out;
    while (true) {
      auto it = std::search(buffer_.begin(), buffer_.end(), sync_, sync_ + 2);
      if (it == buffer_.end()) {
        const bool keep = !buffer_.empty() && buffer_.back() == 0xb5;
        buffer_.clear();
        if (keep) buffer_.push_back(0xb5);
        break;
      }
      buffer_.erase(buffer_.begin(), it);
      if (buffer_.size() < 6) break;
      const std::size_t length = buffer_[4] | (buffer_[5] << 8);
      if (length > 4096) { buffer_.erase(buffer_.begin()); ++bad_; continue; }
      if (buffer_.size() < length + 8) break;
      std::uint8_t a = 0, b = 0;
      for (std::size_t i = 2; i < length + 6; ++i) { a = static_cast<std::uint8_t>(a + buffer_[i]); b = static_cast<std::uint8_t>(b + a); }
      if (a == buffer_[length + 6] && b == buffer_[length + 7]) {
        out.push_back({buffer_[2], buffer_[3], Bytes(buffer_.begin() + 6, buffer_.begin() + 6 + static_cast<long>(length))});
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(length) + 8);
      } else {
        ++bad_;
        buffer_.erase(buffer_.begin());
      }
    }
    if (buffer_.size() > 65536) buffer_.clear();
    return out;
  }
  std::uint64_t bad_frames() const { return bad_; }

 private:
  static constexpr std::uint8_t sync_[2] = {0xb5, 0x62};
  Bytes buffer_;
  std::uint64_t bad_ = 0;
};

namespace detail {
inline std::uint16_t u2(const Bytes &p, std::size_t o) { return static_cast<std::uint16_t>(p[o] | (p[o + 1] << 8)); }
inline std::int16_t i2(const Bytes &p, std::size_t o) { return static_cast<std::int16_t>(u2(p, o)); }
inline std::uint32_t u4(const Bytes &p, std::size_t o) {
  return static_cast<std::uint32_t>(p[o]) | (static_cast<std::uint32_t>(p[o + 1]) << 8) |
         (static_cast<std::uint32_t>(p[o + 2]) << 16) | (static_cast<std::uint32_t>(p[o + 3]) << 24);
}
inline std::int32_t i4(const Bytes &p, std::size_t o) { return static_cast<std::int32_t>(u4(p, o)); }
// Days since 1970-01-01 for a proleptic Gregorian date (no time zone, no tables).
inline std::int64_t days_from_civil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return static_cast<std::int64_t>(era) * 146097 + static_cast<std::int64_t>(doe) - 719468;
}
}  // namespace detail

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// GnssQuality enum used on /gps/quality: NO_FIX=1, SINGLE=2, DGNSS=3, FLOAT=4, FIXED=5.
struct Pvt {
  std::uint32_t itow_ms = 0;
  bool utc_resolved = false;     // valid date + time + fully resolved
  std::int64_t stamp_ns = 0;     // GNSS UTC measurement time (only if utc_resolved)
  bool valid = false;            // usable position (same rule as the Python driver)
  std::uint8_t solution = 1;
  std::uint8_t fix_type = 0, carrier = 0, satellites = 0;
  bool gnss_fix_ok = false, diff_soln = false, invalid_llh = false;
  double latitude = kNaN, longitude = kNaN, altitude = kNaN, msl_altitude = kNaN;
  double hacc = kNaN, vacc = kNaN, tacc = kNaN;
  double vel_n = kNaN, vel_e = kNaN, vel_d = kNaN, gspeed = kNaN, sacc = kNaN;
  double head_mot = kNaN, head_acc = kNaN, pdop = kNaN;
  double correction_age_max = kNaN;
};

// Upper bound (s) of the NAV-PVT flags3 lastCorrectionAge bucket; NaN if not available.
inline double correction_age_upper(unsigned bucket) {
  static const double upper[] = {kNaN, 1, 2, 5, 10, 15, 20, 30, 45, 60, 90, 120, 1e9};
  return bucket < 13 ? upper[bucket] : kNaN;
}

// Returns nullopt only for a malformed payload. An unresolved UTC is returned
// with utc_resolved=false so the caller can report it (never invent a time).
inline std::optional<Pvt> decode_pvt(const Bytes &p) {
  using namespace detail;
  if (p.size() != 92) return std::nullopt;
  Pvt r;
  r.itow_ms = u4(p, 0);
  r.fix_type = p[20];
  r.gnss_fix_ok = p[21] & 1;
  r.diff_soln = p[21] & 2;
  r.carrier = (p[21] >> 6) & 3;
  r.satellites = p[23];
  r.invalid_llh = u2(p, 78) & 1;
  r.correction_age_max = correction_age_upper((u2(p, 78) >> 1) & 0x0f);
  r.hacc = u4(p, 40) * 1e-3; r.vacc = u4(p, 44) * 1e-3; r.tacc = u4(p, 12) * 1e-9;
  r.pdop = u2(p, 76) * 0.01;
  r.utc_resolved = (p[11] & 7) == 7;
  if (r.utc_resolved) {
    const int year = u2(p, 4);
    const unsigned month = p[6], day = p[7], hour = p[8], minute = p[9], second = p[10];
    if (year < 2000 || month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || minute > 59 || second > 60) {
      r.utc_resolved = false;
    } else {
      const std::int64_t days = days_from_civil(year, month, day);
      r.stamp_ns = ((days * 24 + hour) * 60 + minute) * 60 * 1000000000LL + second * 1000000000LL + i4(p, 16);
    }
  }
  const std::int32_t lon = i4(p, 24), lat = i4(p, 28);
  r.valid = r.utc_resolved && r.gnss_fix_ok && r.fix_type == 3 && !r.invalid_llh &&
            lon >= -1800000000 && lon <= 1800000000 && lat >= -900000000 && lat <= 900000000 && r.carrier != 3;
  r.solution = r.valid ? (r.carrier == 2 ? 5 : r.carrier == 1 ? 4 : r.diff_soln ? 3 : 2) : 1;
  if (r.valid) {
    r.latitude = lat * 1e-7; r.longitude = lon * 1e-7;
    r.altitude = i4(p, 32) * 1e-3; r.msl_altitude = i4(p, 36) * 1e-3;
    r.vel_n = i4(p, 48) * 1e-3; r.vel_e = i4(p, 52) * 1e-3; r.vel_d = i4(p, 56) * 1e-3;
    r.gspeed = i4(p, 60) * 1e-3; r.sacc = u4(p, 68) * 1e-3;
    r.head_mot = i4(p, 64) * 1e-5; r.head_acc = u4(p, 72) * 1e-5;
  }
  return r;
}

struct Dop { std::uint32_t itow_ms = 0; double g = kNaN, p = kNaN, t = kNaN, v = kNaN, h = kNaN, n = kNaN, e = kNaN; };

inline std::optional<Dop> decode_dop(const Bytes &p) {
  using namespace detail;
  if (p.size() != 18) return std::nullopt;
  Dop d;
  d.itow_ms = u4(p, 0);
  d.g = u2(p, 4) * .01; d.p = u2(p, 6) * .01; d.t = u2(p, 8) * .01; d.v = u2(p, 10) * .01;
  d.h = u2(p, 12) * .01; d.n = u2(p, 14) * .01; d.e = u2(p, 16) * .01;
  return d;
}

struct Sat {
  std::uint8_t gnss_id, sv_id, cn0, quality;
  std::int8_t elevation;
  std::int16_t azimuth;
  double pr_residual_m;
  bool used, health_ok;
};
struct SatSet { std::uint32_t itow_ms = 0; std::vector<Sat> sats; };

inline std::optional<SatSet> decode_sat(const Bytes &p) {
  using namespace detail;
  if (p.size() < 8 || p[4] != 1) return std::nullopt;
  const std::size_t n = p[5];
  if (p.size() != 8 + 12 * n) return std::nullopt;
  SatSet s;
  s.itow_ms = u4(p, 0);
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t o = 8 + 12 * k;
    const std::uint32_t flags = u4(p, o + 8);
    s.sats.push_back(Sat{p[o], p[o + 1], p[o + 2], static_cast<std::uint8_t>(flags & 7),
                         static_cast<std::int8_t>(p[o + 3]), i2(p, o + 4), i2(p, o + 6) * 0.1,
                         static_cast<bool>(flags & 8), ((flags >> 4) & 3) != 2});
  }
  return s;
}

struct SatSummary {
  int tracked = 0, constellations = 0, cn0_ge_35 = 0, low_elev = 0, high_elev_weak = 0, used = 0;
  double cn0_top4 = kNaN, cn0_median = kNaN, cn0_min = kNaN, pr_rms = kNaN;
};

inline SatSummary summarize(const SatSet &set) {
  SatSummary s;
  std::vector<double> cn0;
  std::vector<int> gnss;
  double pr2 = 0;
  for (const auto &sat : set.sats) {
    if (sat.cn0 > 0) ++s.tracked;
    if (!sat.used) continue;
    ++s.used;
    cn0.push_back(sat.cn0);
    if (std::find(gnss.begin(), gnss.end(), sat.gnss_id) == gnss.end()) gnss.push_back(sat.gnss_id);
    if (sat.cn0 >= 35) ++s.cn0_ge_35;
    if (sat.elevation < 15) ++s.low_elev;
    if (sat.elevation >= 45 && sat.cn0 < 30) ++s.high_elev_weak;
    pr2 += sat.pr_residual_m * sat.pr_residual_m;
  }
  s.constellations = static_cast<int>(gnss.size());
  if (!cn0.empty()) {
    std::sort(cn0.begin(), cn0.end());
    s.cn0_min = cn0.front();
    const std::size_t m = cn0.size();
    s.cn0_median = m % 2 ? cn0[m / 2] : 0.5 * (cn0[m / 2 - 1] + cn0[m / 2]);
    const std::size_t k = std::min<std::size_t>(4, m);
    double top = 0;
    for (std::size_t i = 0; i < k; ++i) top += cn0[m - 1 - i];
    s.cn0_top4 = top / static_cast<double>(k);
    s.pr_rms = std::sqrt(pr2 / static_cast<double>(m));
  }
  return s;
}

// NMEA GGA for NTRIP VRS. Fresh valid NAV-PVT only; MSL altitude + geoid separation.
// NAV-PVT has pDOP, not hDOP: hDOP is left empty unless the caller supplies it.
inline std::string gga_sentence(const Pvt &p, double hdop = kNaN) {
  if (!p.valid) return {};
  auto angle = [](double value, int width) {
    value = std::fabs(value);
    int degrees = static_cast<int>(value);
    double minutes = std::round((value - degrees) * 60 * 1e7) / 1e7;
    if (minutes >= 60) { ++degrees; minutes = 0; }
    char buf[32];
    std::snprintf(buf, sizeof buf, "%0*d%010.7f", width, degrees, minutes);
    return std::string(buf);
  };
  const std::int64_t sec = p.stamp_ns / 1000000000LL;
  const std::int64_t centi = (p.stamp_ns % 1000000000LL) / 10000000LL;
  const std::int64_t day_s = ((sec % 86400) + 86400) % 86400;
  const int quality = p.solution == 2 ? 1 : p.solution == 3 ? 2 : p.solution == 4 ? 5 : p.solution == 5 ? 4 : 0;
  char hd[16] = "";
  if (std::isfinite(hdop) && hdop > 0 && hdop < 100) std::snprintf(hd, sizeof hd, "%.2f", hdop);
  char body[200];
  std::snprintf(body, sizeof body, "GPGGA,%02lld%02lld%02lld.%02lld,%s,%c,%s,%c,%d,%02d,%s,%.3f,M,%.3f,M,,",
                static_cast<long long>(day_s / 3600), static_cast<long long>(day_s / 60 % 60),
                static_cast<long long>(day_s % 60), static_cast<long long>(centi),
                angle(p.latitude, 2).c_str(), p.latitude >= 0 ? 'N' : 'S',
                angle(p.longitude, 3).c_str(), p.longitude >= 0 ? 'E' : 'W',
                quality, std::min<int>(p.satellites, 99), hd, p.msl_altitude, p.altitude - p.msl_altitude);
  std::uint8_t checksum = 0;
  for (const char *c = body; *c; ++c) checksum ^= static_cast<std::uint8_t>(*c);
  char out[240];
  std::snprintf(out, sizeof out, "$%s*%02X\r\n", body, checksum);
  return out;
}

}  // namespace nomad_gnss
