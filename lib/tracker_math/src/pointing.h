// ENU vector -> azimuth / elevation / distance.
// Azimuth: 0 = true north, clockwise, [0, 360). Elevation: -90..+90, up positive.
#pragma once

#include "geo.h"

namespace trk {

struct Pointing {
  double az_deg;
  double el_deg;
  double slant_m;  // straight-line distance tracker -> aircraft
  double horiz_m;  // ground distance
  // false when the aircraft is closer than min_dist_m: az/el are then the
  // previous values passed in and the caller should hold position.
  bool valid;
};

// prev_az_deg / prev_el_deg are returned when the geometry is undefined:
//  - slant < min_dist_m              -> valid = false, az and el = previous
//  - horizontal distance ~0 (overhead) -> az = previous, el = +/-90, valid = true
// Never returns NaN for finite input.
Pointing enu_to_pointing(const Enu& enu, double min_dist_m,
                         double prev_az_deg, double prev_el_deg);

}  // namespace trk
