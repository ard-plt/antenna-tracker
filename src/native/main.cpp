// Host-only tools, built by `pio run -e native` (never on the ESP32).
//
//   program calc trk_lat trk_lon trk_alt_m ac_lat ac_lon ac_alt_m
//       one-shot az/el (altitudes in the same reference)
//   program feed [period_ms] [pan_start_deg] [tilt_start_deg]
//       runs the firmware's telemetry + motion path on a byte stream from stdin
//       (MAVLink + console text, exactly like UART0) with simulated motors and
//       hall sensors, and prints TRK lines plus the console replies.
//       e.g.  python3 tools/sim_plane.py --scenario circle --out -
//                 --cmd home --cmd track@25 | program feed      (one line)
#include <poll.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "config.h"
#include "ctl_params.h"
#include "sim.h"
#include "stream_split.h"
#include "tracker_ctl.h"
#include "tracker_math.h"
#include "tracker_state.h"

namespace {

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

struct StdoutSink : trk::LineSink {
  void line(const char* text) override {
    std::printf("t=%.2f %s\n", now_ms() / 1000.0, text);
    std::fflush(stdout);
  }
};

// The firmware's telemetry + motion path on the PC. Motors and hall sensors are
// simulated (lib/motion/sim.h); the head starts at a true angle the firmware does
// not know, exactly like a real power-on.
int feed(int argc, char** argv) {
  const uint32_t period_ms = argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 500;
  const double pan_start = argc > 3 ? std::atof(argv[3]) : SIM_PAN_START_DEG;
  const double tilt_start = argc > 4 ? std::atof(argv[4]) : SIM_TILT_START_DEG;

  trk::StreamSplitter split;
  trk::TrackerState tracker(make_tracker_params());
  trk::SimAxis pan{trk::SimStepper{}, sim_pan_hall(), STEPS_PER_DEG, pan_start, 0.0};
  trk::SimAxis tilt{trk::SimStepper{}, sim_tilt_hall(), STEPS_PER_DEG, tilt_start, 0.0};
  StdoutSink sink;
  trk::TrackerCtl ctl(pan.motor, tilt.motor, make_ctl_params(), sink);

  uint32_t last_print = 0, last_aim = 0, last_tick = now_ms();
  trk::TrackOutput track{};
  trk::Aim aim{false, 0.0, 0.0};
  unsigned long msgs = 0;
  bool eof = false;
  uint8_t buf[256];
  while (!eof) {
    // Wait at most 2 ms for input so the simulated motors keep moving.
    pollfd pfd{STDIN_FILENO, POLLIN, 0};
    ssize_t n = 0;
    if (poll(&pfd, 1, 2) > 0) {
      n = read(STDIN_FILENO, buf, sizeof(buf));
      if (n <= 0) eof = true;
    }
    const uint32_t t = now_ms();
    for (ssize_t i = 0; i < n; ++i) {
      switch (split.feed(buf[i])) {
        case trk::StreamSplitter::Event::kMavlink:
          tracker.on_message(split.message(), t);
          ++msgs;
          break;
        case trk::StreamSplitter::Event::kTextLine: {
          const trk::Command c = trk::parse_command(split.line());
          std::printf("t=%.2f CMD \"%s\"\n", t / 1000.0, split.line());
          if (ctl.command(c, t, pan.hall_active(), tilt.hall_active())) break;
          if (c.type == trk::CmdType::kError) {
            std::printf("t=%.2f ERR %s\n", t / 1000.0, c.error);
          } else if (c.type == trk::CmdType::kTrackerPos) {
            tracker.set_manual_origin(c.args[0], c.args[1], c.args[2]);
          } else if (c.type == trk::CmdType::kSet && std::strcmp(c.key, "slip_pan") == 0) {
            pan.slip_deg += c.args[0];
          } else if (c.type == trk::CmdType::kSet && std::strcmp(c.key, "slip_tilt") == 0) {
            tilt.slip_deg += c.args[0];
          }
          break;
        }
        default:
          break;
      }
    }

    pan.motor.advance((t - last_tick) / 1000.0);
    tilt.motor.advance((t - last_tick) / 1000.0);
    last_tick = t;
    if (t - last_aim >= AIM_PERIOD_MS) {
      last_aim = t;
      track = tracker.update(t);
      aim = aim_from(track);
    }
    ctl.update(t, pan.hall_active(), tilt.hall_active(), aim);

    if (t - last_print >= period_ms) {
      last_print = t;
      const trk::TrackOutput& o = track;
      if (!o.have_fix || o.origin == trk::OriginSource::kNone) {
        std::printf("t=%.2f TRK wait fix=%d src=%s sys=%u msgs=%lu mode=%s\n", t / 1000.0,
                    o.have_fix ? 1 : 0, trk::origin_source_name(o.origin), tracker.vehicle_sysid(),
                    msgs, trk::mode_name(ctl.mode()));
      } else {
        char head[96] = "";
        if (ctl.homed()) {
          std::snprintf(head, sizeof(head), " pan=%.1f head_az=%.1f head_el=%.1f true_pan=%.1f",
                        ctl.pan_deg(), trk::az_for_print(ctl.head_az_deg(), 0.1), ctl.tilt_deg(),
                        pan.true_deg());
        }
        std::printf("t=%.2f TRK az=%.1f el=%.1f d=%.0f age=%u src=%s st=%s arm=%d mode=%s%s\n",
                    t / 1000.0, trk::az_for_print(o.pointing.az_deg, 0.1), o.pointing.el_deg,
                    o.pointing.slant_m, o.age_ms, trk::origin_source_name(o.origin),
                    track_state_name(o), tracker.armed() ? 1 : 0, trk::mode_name(ctl.mode()),
                    head);
      }
      std::fflush(stdout);
    }
  }
  std::printf("END msgs=%lu crc_err=%u mode=%s\n", msgs, split.crc_errors(),
              trk::mode_name(ctl.mode()));
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc >= 2 && std::strcmp(argv[1], "calc") == 0) return calc(argc, argv);
  if (argc >= 2 && std::strcmp(argv[1], "feed") == 0) return feed(argc, argv);
  std::fprintf(stderr, "usage: %s calc ... | feed [period_ms]\n", argv[0]);
  return 2;
}
