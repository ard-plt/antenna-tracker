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
// Wrap to [-180, 180).
double wrap_180(double deg);

}  // namespace trk
