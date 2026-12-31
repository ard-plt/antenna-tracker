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
//   program replay latency_ms age_ms [age_ms ...]
//       reads fixes "boot_ms,rx_ms,e,n,u,ve,vn,vu" and prints, per fix and age, where both
//       predictors put the aircraft: "e,n" straight, "e,n" turn (tools/predict_compare.py)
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
#include "tracker_app.h"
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

int replay(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s replay latency_ms age_ms [age_ms ...]\n", argv[0]);
    return 2;
  }
  const uint32_t latency = static_cast<uint32_t>(std::atoi(argv[2]));
  trk::TurnFilter filter;
  double boot, rx;
  trk::EnuFix f{};
  while (std::scanf("%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &boot, &rx, &f.pos.e_m, &f.pos.n_m, &f.pos.u_m,
                    &f.ve_mps, &f.vn_mps, &f.vu_mps) == 8) {
    f.t_ms = static_cast<uint32_t>(rx);
    filter.update(f.ve_mps, f.vn_mps, static_cast<uint32_t>(boot), f.t_ms);
    for (int i = 3; i < argc; ++i) {
      const uint32_t now = f.t_ms + static_cast<uint32_t>(std::atoi(argv[i]));
      const trk::Enu a = trk::predict(f, now, latency, UINT32_MAX).pos;
      const trk::Enu b = trk::predict_turn(f, filter, now, latency, UINT32_MAX).pos;
      std::printf("%s%.2f,%.2f,%.2f,%.2f", i > 3 ? "," : "", a.e_m, a.n_m, b.e_m, b.n_m);
    }
    std::printf("\n");
  }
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

// The firmware's application (lib/app) on the PC. Motors and hall sensors are
// simulated (lib/motion/sim.h); the head starts at a true angle the firmware does
// not know, exactly like a real power-on. Settings live in RAM.
int feed(int argc, char** argv) {
  const uint32_t period_ms = argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 500;
  const double pan_start = argc > 3 ? std::atof(argv[3]) : SIM_PAN_START_DEG;
  const double tilt_start = argc > 4 ? std::atof(argv[4]) : SIM_TILT_START_DEG;

  trk::StreamSplitter split;
  trk::SimAxis pan{trk::SimStepper{}, sim_pan_hall(), STEPS_PER_DEG, pan_start, 0.0};
  trk::SimAxis tilt{trk::SimStepper{}, sim_tilt_hall(), STEPS_PER_DEG, tilt_start, 0.0};
  trk::MemStore store;
  StdoutSink sink;
  trk::TrackerApp app(pan.motor, tilt.motor, store, sink, make_app_config(true, period_ms),
                      default_settings());
  app.begin(now_ms());

  uint32_t last_tick = now_ms();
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
          app.on_mavlink(split.message(), t);
          break;
        case trk::StreamSplitter::Event::kTextLine:
          std::printf("t=%.2f CMD \"%s\"\n", t / 1000.0, split.line());
          app.on_line(split.line(), t);
          break;
        default:
          break;
      }
    }
    pan.motor.advance((t - last_tick) / 1000.0);
    tilt.motor.advance((t - last_tick) / 1000.0);
    last_tick = t;
    pan.slip_deg = app.sim_slip_pan_deg;
    tilt.slip_deg = app.sim_slip_tilt_deg;
    app.set_crc_errors(split.crc_errors());
    app.update(t, pan.hall_active(), tilt.hall_active(), 0.0);
  }
  std::printf("END crc_err=%u mode=%s true_pan=%.2f pan=%.2f\n", split.crc_errors(),
              trk::mode_name(app.ctl().mode()), pan.true_deg(), app.ctl().pan_deg());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc >= 2 && std::strcmp(argv[1], "calc") == 0) return calc(argc, argv);
  if (argc >= 2 && std::strcmp(argv[1], "feed") == 0) return feed(argc, argv);
  if (argc >= 2 && std::strcmp(argv[1], "replay") == 0) return replay(argc, argv);
  std::fprintf(stderr, "usage: %s calc ... | feed [period_ms] | replay ...\n", argv[0]);
  return 2;
}
