// Pan cable-wrap logic: turn an azimuth into a pan angle inside the soft limits.
//
// Pan angle (pan_deg) is the mechanical angle from the pan zero (hall position +
// offset), continuous, clockwise positive, kept inside [-limit, +limit].
// north_deg is the azimuth the pan zero points at (set by the `north` command).
#pragma once

namespace trk {

// Azimuth (true, any range) -> pan angle in [0, 360) relative to pan zero.
double az_to_pan_base_deg(double az_deg, double north_deg);

// Pan angle -> azimuth [0, 360).
double pan_to_az_deg(double pan_deg, double north_deg);

struct PanMove {
  double target_pan_deg;  // always inside [-limit_deg, +limit_deg]
  bool unwinding;         // true when the move is not the shortest way round
  bool clamped;           // true when held at a limit (inside unwind margin)
};

// Pick the pan angle for azimuth az_deg:
//  1. Of all equivalent angles (az + k*360) inside the limits, take the one
//     closest to current_pan_deg.
//  2. If the shortest way round is past a limit by no more than
//     unwind_margin_deg, stay at the limit instead (prevents a full unwind
//     when the target dithers right at the limit).
// limit_deg must be >= 180 so that every azimuth is reachable.
PanMove choose_pan(double az_deg, double north_deg, double current_pan_deg,
                   double limit_deg, double unwind_margin_deg);

// Clamp tilt to its mechanical range.
double clamp_tilt_deg(double el_deg, double min_deg, double max_deg);

}  // namespace trk
