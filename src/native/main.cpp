// Host-only tools, built by `pio run -e native` (never on the ESP32).
//
//   program calc trk_lat trk_lon trk_alt_m ac_lat ac_lon ac_alt_m
//       one-shot az/el (altitudes in the same reference)
//   program feed [period_ms]
//       runs the firmware's telemetry path on a byte stream from stdin
//       (MAVLink + console text, exactly like UART0) and prints TRK lines.
//       e.g.  python3 tools/sim_plane.py --scenario circle --out - | program feed
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "stream_split.h"
#include "tracker_math.h"
#include "tracker_state.h"

namespace {

// Same values as include/config.h (kept separate so this file has no Arduino deps).
constexpr trk::TrackerParams kParams{15.0, 250, 3000, 1.5, 0};

int calc(int argc, char** argv) {
  if (argc != 8) {
    std::fprintf(stderr, "usage: %s calc trk_lat trk_lon trk_alt_m ac_lat ac_lon ac_alt_m\n",
                 argv[0]);
    return 2;
  }
  double v[6];
  for (int i = 0; i < 6; ++i) v[i] = std::strtod(argv[i + 2], nullptr);
  const trk::GeoPoint trk_pos{v[0], v[1], v[2]};
  const trk::GeoPoint ac{v[3], v[4], v[5]};
  const trk::Enu enu = trk::geo_to_enu(trk_pos, ac);
  const trk::Pointing p = trk::enu_to_pointing(enu, 0.0, 0.0, 0.0);
  std::printf("E %.1f m  N %.1f m  U %.1f m\n", enu.e_m, enu.n_m, enu.u_m);
  std::printf("az %.2f deg  el %.2f deg  slant %.1f m  ground %.1f m\n", trk::az_for_print(p.az_deg, 0.01), p.el_deg,
              p.slant_m, p.horiz_m);
  return 0;
}

uint32_t now_ms() {
  using namespace std::chrono;
  static const auto t0 = steady_clock::now();
  return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now() - t0).count());
}

int feed(int argc, char** argv) {
  const uint32_t period_ms = argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 500;
  trk::StreamSplitter split;
  trk::TrackerState tracker(kParams);
  uint32_t last_print = 0;
  unsigned long msgs = 0;
  uint8_t buf[256];
  for (;;) {
    const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
    if (n <= 0) break;
    const uint32_t t = now_ms();
    for (ssize_t i = 0; i < n; ++i) {
      switch (split.feed(buf[i])) {
        case trk::StreamSplitter::Event::kMavlink:
          tracker.on_message(split.message(), t);
          ++msgs;
          break;
        case trk::StreamSplitter::Event::kTextLine: {
          const trk::Command c = trk::parse_command(split.line());
          if (c.type == trk::CmdType::kTrackerPos) tracker.set_manual_origin(c.args[0], c.args[1], c.args[2]);
          std::printf("CMD \"%s\" -> %s\n", split.line(),
                      c.type == trk::CmdType::kError ? c.error : "ok");
          break;
        }
        default:
          break;
      }
    }
    if (t - last_print >= period_ms) {
      last_print = t;
      const trk::TrackOutput o = tracker.update(t);
      if (!o.have_fix || o.origin == trk::OriginSource::kNone) {
        std::printf("t=%.2f TRK wait fix=%d src=%s sys=%u msgs=%lu\n", t / 1000.0, o.have_fix ? 1 : 0,
                    trk::origin_source_name(o.origin), tracker.vehicle_sysid(), msgs);
      } else {
        const char* st = o.state == trk::PredictState::kHold ? "HOLD"
                         : o.pointing.valid                  ? "TRACK"
                                                             : "NEAR";
        std::printf("t=%.2f TRK az=%.1f el=%.1f d=%.0f age=%u src=%s st=%s arm=%d\n", t / 1000.0,
                    trk::az_for_print(o.pointing.az_deg, 0.1),
                    o.pointing.el_deg, o.pointing.slant_m, o.age_ms,
                    trk::origin_source_name(o.origin), st, tracker.armed() ? 1 : 0);
      }
      std::fflush(stdout);
    }
  }
  std::printf("END msgs=%lu crc_err=%u\n", msgs, split.crc_errors());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc >= 2 && std::strcmp(argv[1], "calc") == 0) return calc(argc, argv);
  if (argc >= 2 && std::strcmp(argv[1], "feed") == 0) return feed(argc, argv);
  std::fprintf(stderr, "usage: %s calc ... | feed [period_ms]\n", argv[0]);
  return 2;
}
