#include "angles.h"

#include <cmath>

namespace trk {

double wrap_360(double deg) {
  double r = std::fmod(deg, 360.0);
  if (r < 0.0) r += 360.0;
  if (r >= 360.0) r -= 360.0;  // fmod(-1e-17) + 360 can round to 360
  return r;
}

double wrap_180(double deg) {
  return wrap_360(deg + 180.0) - 180.0;
}

}  // namespace trk
