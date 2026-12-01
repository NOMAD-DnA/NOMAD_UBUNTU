// Pure UBX decoding checks (no ROS, no device).
#include "fake_f9p.hpp"
#include "nomad_gnss/ubx.hpp"

#include <cmath>
#include <cstdio>
#include <string>

using namespace nomad_gnss;
static int failed = 0;
static void check(const char *name, bool ok) { std::printf("%s %s\n", ok ? "PASS" : "FAIL", name); if (!ok) ++failed; }
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
  // Poll request bytes for NAV-PVT are fixed by the protocol.
  const Bytes poll = ubx_packet(0x01, 0x07);
  check("1 NAV-PVT poll bytes", poll == Bytes({0xb5, 0x62, 0x01, 0x07, 0x00, 0x00, 0x08, 0x19}));

  // Stream: NMEA noise, a corrupted frame, then a frame split in two reads.
  fake::PvtSpec spec;
  spec.stamp_ns = 1794377129999855364LL; spec.lat = -37.4805194; spec.flags = 0x41; spec.satellites = 11;
  const Bytes frame = ubx_packet(0x01, 0x07, fake::pvt(spec));
  Bytes bad = frame; bad[20] ^= 0xff;
  Bytes all;
  const std::string nmea = "$GNGGA,junk*00\r\n";
  all.insert(all.end(), nmea.begin(), nmea.end());
  all.insert(all.end(), bad.begin(), bad.end());
  all.insert(all.end(), frame.begin(), frame.end());
  UbxStream stream;
  auto first = stream.feed(all.data(), all.size() - 10);
  auto second = stream.feed(all.data() + all.size() - 10, 10);
  check("2 corrupted frame skipped, split frame joined", first.empty() && second.size() == 1 && stream.bad_frames() >= 1 &&
        second[0].cls == 1 && second[0].id == 7 && second[0].payload.size() == 92);

  // Same values as the Python driver for this payload (cross-checked against node.py/rtk.py).
  const auto p = decode_pvt(second[0].payload);
  check("3 NAV-PVT decoded like Python", p && p->valid && p->stamp_ns == 1794377129999855364LL && p->solution == 4 &&
        near(p->latitude, -37.4805194, 1e-9) && near(p->longitude, 126.8778389, 1e-9) && p->satellites == 11);
  check("4 GGA identical to Python", p && gga_sentence(*p) ==
        "$GPGGA,060529.99,3728.8311640,S,12652.6703340,E,5,11,,69.000,M,26.285,M,,*67\r\n");
  check("5 velocity / accuracy fields", p && near(p->vel_n, 0.1, 1e-9) && near(p->vel_e, -0.2, 1e-9) &&
        near(p->hacc, 1.5, 1e-9) && near(p->sacc, 0.3, 1e-9) && near(p->head_mot, 45.0, 1e-9));

  fake::PvtSpec unresolved = spec; unresolved.utc_resolved = false;
  const auto u = decode_pvt(fake::pvt(unresolved));
  check("6 unresolved UTC is reported, not invented", u && !u->utc_resolved && !u->valid && u->solution == 1);

  fake::PvtSpec nofix = spec; nofix.fix_type = 2;
  const auto n = decode_pvt(fake::pvt(nofix));
  check("7 2D fix is not a usable position", n && n->utc_resolved && !n->valid && std::isnan(n->latitude));

  fake::PvtSpec fixed = spec; fixed.flags = 0x81; fixed.flags3 = static_cast<std::uint16_t>(3 << 1);
  const auto f = decode_pvt(fake::pvt(fixed));
  check("8 RTK fixed + correction age bucket", f && f->solution == 5 && near(f->correction_age_max, 5.0, 1e-12));
  fake::PvtSpec dgnss = spec; dgnss.flags = 0x03;
  check("9 DGNSS / single", decode_pvt(fake::pvt(dgnss))->solution == 3 && decode_pvt(fake::pvt(fake::PvtSpec{spec.stamp_ns}))->solution == 2);

  // Leap-day / year boundary date conversion.
  fake::PvtSpec leap = spec; leap.stamp_ns = 1709208000LL * 1000000000LL;  // 2024-02-29 12:00:00 UTC
  check("10 calendar conversion", decode_pvt(fake::pvt(leap))->stamp_ns == leap.stamp_ns);

  const auto d = decode_dop(fake::dop(42, 2.1, 1.8, 1.0, 1.5, 0.9, 0.7, 0.6));
  check("11 NAV-DOP", d && d->itow_ms == 42 && near(d->h, 0.9, 1e-9) && near(d->p, 1.8, 1e-9) && !decode_dop(Bytes(17)));

  const auto s = decode_sat(fake::sat(42, {
      {0, 1, 45, 60, 100, 0.4, true}, {0, 2, 38, 30, 200, -0.8, true}, {2, 11, 28, 70, 10, 2.0, true},
      {3, 20, 33, 10, 300, 1.0, true}, {1, 5, 0, -5, 0, 0.0, false}, {6, 7, 20, 20, 50, 0.0, false}}));
  const auto sum = summarize(*s);
  check("12 NAV-SAT decode", s && s->itow_ms == 42 && s->sats.size() == 6 && s->sats[1].elevation == 30 &&
        near(s->sats[1].pr_residual_m, -0.8, 1e-9) && s->sats[0].used && !s->sats[4].used);
  check("13 NAV-SAT summary", sum.used == 4 && sum.tracked == 5 && sum.constellations == 3 && sum.cn0_ge_35 == 2 &&
        sum.low_elev == 1 && sum.high_elev_weak == 1 && near(sum.cn0_top4, (45 + 38 + 33 + 28) / 4.0, 1e-9) &&
        near(sum.cn0_median, 35.5, 1e-9) && near(sum.cn0_min, 28, 1e-9) &&
        near(sum.pr_rms, std::sqrt((0.16 + 0.64 + 4.0 + 1.0) / 4), 1e-6));
  check("14 malformed NAV-SAT rejected", !decode_sat(Bytes(9)) && !decode_pvt(Bytes(91)));

  std::printf("RESULT %s %d failed\n", failed ? "FAIL" : "PASS", failed);
  return failed ? 1 : 0;
}
