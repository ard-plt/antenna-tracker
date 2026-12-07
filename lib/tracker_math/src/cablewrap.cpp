#include "cablewrap.h"

#include <cmath>

#include "angles.h"

namespace trk {

double az_to_pan_base_deg(double az_deg, double north_deg) {
  return wrap_360(az_deg - north_deg);
}

double pan_to_az_deg(double pan_deg, double north_deg) {
  return wrap_360(pan_deg + north_deg);
}

PanMove choose_pan(double az_deg, double north_deg, double current_pan_deg,
                   double limit_deg, double unwind_margin_deg) {
  const double base = az_to_pan_base_deg(az_deg, north_deg);
  // Shortest way round from where we are now (may be outside the limits).
  const double shortest = current_pan_deg + wrap_180(base - current_pan_deg);

  PanMove m{shortest, false, false};
  if (shortest >= -limit_deg && shortest <= limit_deg) return m;

  // Past a limit. Small overshoot: wait at the limit.
  if (shortest > limit_deg && shortest - limit_deg <= unwind_margin_deg) {
    m.target_pan_deg = limit_deg;
    m.clamped = true;
    return m;
  }
  if (shortest < -limit_deg && -limit_deg - shortest <= unwind_margin_deg) {
    m.target_pan_deg = -limit_deg;
    m.clamped = true;
    return m;
  }

  // Unwind: same direction, one turn back, toward the middle.
  m.target_pan_deg = shortest > limit_deg ? shortest - 360.0 : shortest + 360.0;
  m.unwinding = true;
  return m;
}

double clamp_tilt_deg(double el_deg, double min_deg, double max_deg) {
  if (el_deg < min_deg) return min_deg;
  if (el_deg > max_deg) return max_deg;
  return el_deg;
}

}  // namespace trk
