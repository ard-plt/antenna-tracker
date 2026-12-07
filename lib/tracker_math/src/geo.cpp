#include "geo.h"

#include <cmath>

#include "angles.h"

namespace trk {
namespace {

constexpr double kA = 6378137.0;                  // WGS84 semi-major axis, m
constexpr double kF = 1.0 / 298.257223563;        // flattening
constexpr double kE2 = kF * (2.0 - kF);           // first eccentricity squared
constexpr double kB = kA * (1.0 - kF);            // semi-minor axis
constexpr double kEp2 = kE2 / (1.0 - kE2);        // second eccentricity squared

struct Ecef { double x, y, z; };

Ecef to_ecef(const GeoPoint& g) {
  const double lat = deg_to_rad(g.lat_deg);
  const double lon = deg_to_rad(g.lon_deg);
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
  return {(n + g.alt_m) * cl * std::cos(lon), (n + g.alt_m) * cl * std::sin(lon),
          (n * (1.0 - kE2) + g.alt_m) * sl};
}

GeoPoint from_ecef(const Ecef& p) {
  // Bowring's closed form; sub-millimetre for points near the surface.
  const double r = std::hypot(p.x, p.y);
  const double theta = std::atan2(p.z * kA, r * kB);
  const double st = std::sin(theta), ct = std::cos(theta);
  const double lat = std::atan2(p.z + kEp2 * kB * st * st * st, r - kE2 * kA * ct * ct * ct);
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
  // Use the formula that is well conditioned for this latitude.
  const double alt = std::fabs(cl) > 1e-3 ? r / cl - n : p.z / sl - n * (1.0 - kE2);
  return {rad_to_deg(lat), rad_to_deg(std::atan2(p.y, p.x)), alt};
}

}  // namespace

Enu geo_to_enu(const GeoPoint& origin, const GeoPoint& target) {
  const Ecef o = to_ecef(origin);
  const Ecef t = to_ecef(target);
  const double dx = t.x - o.x, dy = t.y - o.y, dz = t.z - o.z;
  const double lat = deg_to_rad(origin.lat_deg), lon = deg_to_rad(origin.lon_deg);
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double so = std::sin(lon), co = std::cos(lon);
  return {-so * dx + co * dy,
          -sl * co * dx - sl * so * dy + cl * dz,
          cl * co * dx + cl * so * dy + sl * dz};
}

GeoPoint enu_to_geo(const GeoPoint& origin, const Enu& enu) {
  const Ecef o = to_ecef(origin);
  const double lat = deg_to_rad(origin.lat_deg), lon = deg_to_rad(origin.lon_deg);
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double so = std::sin(lon), co = std::cos(lon);
  const Ecef t{o.x - so * enu.e_m - sl * co * enu.n_m + cl * co * enu.u_m,
               o.y + co * enu.e_m - sl * so * enu.n_m + cl * so * enu.u_m,
               o.z + cl * enu.n_m + sl * enu.u_m};
  return from_ecef(t);
}

}  // namespace trk
