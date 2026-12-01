// Builders for synthetic F9P UBX payloads (tests only).
#pragma once

#include "nomad_gnss/ubx.hpp"

#include <cstdint>
#include <ctime>

namespace nomad_gnss::fake {

inline void put_u1(Bytes &p, std::size_t o, std::uint8_t v) { p[o] = v; }
inline void put_u2(Bytes &p, std::size_t o, std::uint16_t v) { p[o] = v & 0xff; p[o + 1] = v >> 8; }
inline void put_u4(Bytes &p, std::size_t o, std::uint32_t v) { for (int k = 0; k < 4; ++k) p[o + k] = (v >> (8 * k)) & 0xff; }
inline void put_i4(Bytes &p, std::size_t o, std::int32_t v) { put_u4(p, o, static_cast<std::uint32_t>(v)); }

struct PvtSpec {
  std::int64_t stamp_ns = 0;          // GNSS UTC epoch
  bool utc_resolved = true;
  std::uint8_t fix_type = 3, flags = 0x01, satellites = 12;  // flags bit0 gnssFixOK, bit1 diffSoln, bits6-7 carrSoln
  double lat = 37.4805194, lon = 126.8778389, height = 95.285, msl = 69.0;
  double hacc = 1.5, vacc = 2.5, pdop = 1.3;
  double vel_n = 0.1, vel_e = -0.2, vel_d = 0.0, sacc = 0.3;
  std::uint32_t itow_ms = 0;
  std::uint16_t flags3 = 0;
};

inline Bytes pvt(const PvtSpec &s) {
  Bytes p(92, 0);
  put_u4(p, 0, s.itow_ms);
  const std::int64_t sec = s.stamp_ns / 1000000000LL;
  std::int64_t nano = s.stamp_ns % 1000000000LL;
  std::time_t t = static_cast<std::time_t>(sec);
  // Round to the nearest second like a receiver (nano in [-5e8, 5e8]).
  if (nano > 500000000) { ++t; nano -= 1000000000LL; }
  std::tm utc{};
  gmtime_r(&t, &utc);
  put_u2(p, 4, static_cast<std::uint16_t>(utc.tm_year + 1900));
  p[6] = static_cast<std::uint8_t>(utc.tm_mon + 1); p[7] = static_cast<std::uint8_t>(utc.tm_mday);
  p[8] = static_cast<std::uint8_t>(utc.tm_hour); p[9] = static_cast<std::uint8_t>(utc.tm_min); p[10] = static_cast<std::uint8_t>(utc.tm_sec);
  p[11] = s.utc_resolved ? 0x37 : 0x03;
  put_u4(p, 12, 30);
  put_i4(p, 16, static_cast<std::int32_t>(nano));
  p[20] = s.fix_type; p[21] = s.flags; p[22] = 0xe0; p[23] = s.satellites;
  put_i4(p, 24, static_cast<std::int32_t>(std::llround(s.lon * 1e7)));
  put_i4(p, 28, static_cast<std::int32_t>(std::llround(s.lat * 1e7)));
  put_i4(p, 32, static_cast<std::int32_t>(std::llround(s.height * 1e3)));
  put_i4(p, 36, static_cast<std::int32_t>(std::llround(s.msl * 1e3)));
  put_u4(p, 40, static_cast<std::uint32_t>(std::llround(s.hacc * 1e3)));
  put_u4(p, 44, static_cast<std::uint32_t>(std::llround(s.vacc * 1e3)));
  put_i4(p, 48, static_cast<std::int32_t>(std::llround(s.vel_n * 1e3)));
  put_i4(p, 52, static_cast<std::int32_t>(std::llround(s.vel_e * 1e3)));
  put_i4(p, 56, static_cast<std::int32_t>(std::llround(s.vel_d * 1e3)));
  put_i4(p, 60, static_cast<std::int32_t>(std::llround(std::hypot(s.vel_n, s.vel_e) * 1e3)));
  put_i4(p, 64, 4500000);
  put_u4(p, 68, static_cast<std::uint32_t>(std::llround(s.sacc * 1e3)));
  put_u4(p, 72, 1000000);
  put_u2(p, 76, static_cast<std::uint16_t>(std::llround(s.pdop * 100)));
  put_u2(p, 78, s.flags3);
  return p;
}

inline Bytes dop(std::uint32_t itow, double g, double p, double t, double v, double h, double n, double e) {
  Bytes b(18, 0);
  put_u4(b, 0, itow);
  const double values[] = {g, p, t, v, h, n, e};
  for (int k = 0; k < 7; ++k) put_u2(b, 4 + 2 * k, static_cast<std::uint16_t>(std::llround(values[k] * 100)));
  return b;
}

struct SatSpec { std::uint8_t gnss, sv, cn0; std::int8_t elev; std::int16_t azim; double pr; bool used; std::uint8_t quality = 7; };

inline Bytes sat(std::uint32_t itow, const std::vector<SatSpec> &sats) {
  Bytes b(8 + 12 * sats.size(), 0);
  put_u4(b, 0, itow); b[4] = 1; b[5] = static_cast<std::uint8_t>(sats.size());
  for (std::size_t k = 0; k < sats.size(); ++k) {
    const std::size_t o = 8 + 12 * k;
    const auto &s = sats[k];
    b[o] = s.gnss; b[o + 1] = s.sv; b[o + 2] = s.cn0; b[o + 3] = static_cast<std::uint8_t>(s.elev);
    put_u2(b, o + 4, static_cast<std::uint16_t>(s.azim));
    put_u2(b, o + 6, static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(s.pr * 10))));
    put_u4(b, o + 8, (s.quality & 7u) | (s.used ? 8u : 0u) | (1u << 4));
  }
  return b;
}

}  // namespace nomad_gnss::fake
