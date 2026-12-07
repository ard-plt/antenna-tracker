// Host-only pointing calculator, built by `pio run -e native`.
// Usage: program <trk_lat> <trk_lon> <trk_alt_m> <ac_lat> <ac_lon> <ac_alt_m>
// Altitudes must use the same reference (both AMSL, or both relative to home).
#include <cstdio>
#include <cstdlib>

#include "tracker_math.h"

int main(int argc, char** argv) {
  if (argc != 7) {
    std::fprintf(stderr,
                 "usage: %s trk_lat trk_lon trk_alt_m ac_lat ac_lon ac_alt_m\n",
                 argv[0]);
    return 2;
  }
  double v[6];
  for (int i = 0; i < 6; ++i) v[i] = std::strtod(argv[i + 1], nullptr);
  const trk::GeoPoint trk_pos{v[0], v[1], v[2]};
  const trk::GeoPoint ac{v[3], v[4], v[5]};
  const trk::Enu enu = trk::geo_to_enu(trk_pos, ac);
  const trk::Pointing p = trk::enu_to_pointing(enu, 0.0, 0.0, 0.0);
  std::printf("E %.1f m  N %.1f m  U %.1f m\n", enu.e_m, enu.n_m, enu.u_m);
  std::printf("az %.2f deg  el %.2f deg  slant %.1f m  ground %.1f m%s\n", p.az_deg,
              p.el_deg, p.slant_m, p.horiz_m, p.valid ? "" : "  (too close)");
  return 0;
}
