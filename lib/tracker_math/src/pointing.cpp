#include "pointing.h"

#include <cmath>

#include "angles.h"

namespace trk {
namespace {
// Below this horizontal distance the azimuth is just noise.
constexpr double kOverheadHorizM = 0.5;
}  // namespace

Pointing enu_to_pointing(const Enu& enu, double min_dist_m,
                         double prev_az_deg, double prev_el_deg) {
  Pointing p;
  p.horiz_m = std::hypot(enu.e_m, enu.n_m);
  p.slant_m = std::hypot(p.horiz_m, enu.u_m);

  if (p.slant_m < min_dist_m || p.slant_m == 0.0) {
    p.az_deg = prev_az_deg;
    p.el_deg = prev_el_deg;
    p.valid = false;
    return p;
  }

  p.valid = true;
  p.el_deg = rad_to_deg(std::atan2(enu.u_m, p.horiz_m));
  if (p.horiz_m < kOverheadHorizM) {
    p.az_deg = prev_az_deg;  // straight overhead: keep pan where it is
  } else {
    p.az_deg = wrap_360(rad_to_deg(std::atan2(enu.e_m, enu.n_m)));
  }
  return p;
}

}  // namespace trk
