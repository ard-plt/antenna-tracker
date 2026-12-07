// lat/lon/alt -> local East-North-Up relative to the tracker.
// Exact WGS84 conversion through ECEF (no flat-earth error at any range),
// so earth curvature is included in u_m (about -31 m at 20 km).
// Needs double precision: ECEF values are ~6.4e6 m. ESP32 doubles are done in
// software, which is fine for a few conversions per fix.
#pragma once

namespace trk {

struct GeoPoint {
  double lat_deg;
  double lon_deg;
  double alt_m;  // height above the WGS84 ellipsoid or AMSL; both points must
                 // use the same reference (the geoid offset cancels out)
};

struct Enu {
  double e_m;
  double n_m;
  double u_m;
};

// Target position relative to `origin` (the tracker antenna).
Enu geo_to_enu(const GeoPoint& origin, const GeoPoint& target);

// Inverse of geo_to_enu. Used by tests and the aircraft simulator.
GeoPoint enu_to_geo(const GeoPoint& origin, const Enu& enu);

}  // namespace trk
