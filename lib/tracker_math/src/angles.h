// Small angle helpers. Pure C++, no Arduino.
#pragma once

namespace trk {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegPerRad = 180.0 / kPi;
constexpr double kRadPerDeg = kPi / 180.0;

inline double deg_to_rad(double deg) { return deg * kRadPerDeg; }
inline double rad_to_deg(double rad) { return rad * kDegPerRad; }

// Wrap to [0, 360).
double wrap_360(double deg);
// For printing with a fixed step (e.g. 0.1 for "%.1f"): values that would round
// up to 360 print as 0 instead.
inline double az_for_print(double az_deg, double step) {
  return az_deg >= 360.0 - step / 2.0 ? 0.0 : az_deg;
}
// Wrap to [-180, 180).
double wrap_180(double deg);

}  // namespace trk
