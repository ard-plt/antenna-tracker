#include "turn_filter.h"

#include <cmath>

namespace trk {
namespace {
// Tuned on two ArduPlane SITL flights (random waypoints, 0 and 8 m/s wind), checked on others:
// tools/predict_compare.py.
constexpr double kMeasSd = 0.2;         // velocity measurement noise, m/s
constexpr double kAccelNoise = 0.7;     // speed changes and wind, m/s per sqrt(s)
constexpr double kTurnNoise = 0.12;     // how fast the turn rate may change, rad/s per sqrt(s)
constexpr double kTurnPriorSd = 0.3;    // rad/s
constexpr double kTurnFadeS = 6.0;

constexpr double kMaxTurn = 1.0;        // rad/s; 66 deg of bank at 22 m/s
constexpr double kMinSpeedMps = 5.0;    // slower: the direction is mostly noise
constexpr double kMaxAccel = 30.0;      // m/s^2; a faster change is a glitch
constexpr double kJumpMarginMps = 3.0;
constexpr uint32_t kMaxGapMs = 5000;
constexpr uint32_t kMaxClockDiffMs = 1500;
constexpr double kMaxStepS = 0.5;
}  // namespace

void TurnFilter::start(double ve_mps, double vn_mps) {
  ve_ = ve_mps;
  vn_ = vn_mps;
  w_ = 0.0;
  for (auto& row : p_) {
    for (double& x : row) x = 0.0;
  }
  p_[0][0] = p_[1][1] = kMeasSd * kMeasSd;
  p_[2][2] = kTurnPriorSd * kTurnPriorSd;
  ready_ = true;
}

void TurnFilter::update(double ve_mps, double vn_mps, uint32_t boot_ms, uint32_t rx_ms) {
  const uint32_t boot_dt = boot_ms - boot_ms_;  // unsigned: wrap safe, backwards = huge
  const uint32_t rx_dt = rx_ms - rx_ms_;
  const uint32_t dt_ms = boot_dt > 0 ? boot_dt : rx_dt;
  const uint32_t diff = dt_ms > rx_dt ? dt_ms - rx_dt : rx_dt - dt_ms;
  boot_ms_ = boot_ms;
  rx_ms_ = rx_ms;

  const double dt = dt_ms / 1000.0;
  const double jump = std::hypot(ve_mps - ve_, vn_mps - vn_);
  if (!ready_ || dt_ms > kMaxGapMs || diff > kMaxClockDiffMs ||
      std::hypot(ve_mps, vn_mps) < kMinSpeedMps || jump > kMaxAccel * dt + kJumpMarginMps) {
    start(ve_mps, vn_mps);
    return;
  }

  // Predict: rotate the velocity by w * dt (clockwise from north).
  const double c = std::cos(w_ * dt), s = std::sin(w_ * dt);
  const double e = c * ve_ + s * vn_, n = -s * ve_ + c * vn_;
  const double f[3][3] = {{c, s, n * dt}, {-s, c, -e * dt}, {0.0, 0.0, 1.0}};
  double fp[3][3], p[3][3];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      fp[i][j] = f[i][0] * p_[0][j] + f[i][1] * p_[1][j] + f[i][2] * p_[2][j];
    }
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      p[i][j] = fp[i][0] * f[j][0] + fp[i][1] * f[j][1] + fp[i][2] * f[j][2];
    }
  }
  p[0][0] += kAccelNoise * kAccelNoise * dt;
  p[1][1] += kAccelNoise * kAccelNoise * dt;
  p[2][2] += kTurnNoise * kTurnNoise * dt;

  // Update with the measured velocity (the first two states).
  const double s00 = p[0][0] + kMeasSd * kMeasSd, s11 = p[1][1] + kMeasSd * kMeasSd;
  const double s01 = p[0][1];
  const double det = s00 * s11 - s01 * s01;
  const double re = ve_mps - e, rn = vn_mps - n;
  double k[3][2];
  for (int i = 0; i < 3; ++i) {
    k[i][0] = (p[i][0] * s11 - p[i][1] * s01) / det;
    k[i][1] = (p[i][1] * s00 - p[i][0] * s01) / det;
  }
  ve_ = e + k[0][0] * re + k[0][1] * rn;
  vn_ = n + k[1][0] * re + k[1][1] * rn;
  w_ = std::fmax(-kMaxTurn, std::fmin(kMaxTurn, w_ + k[2][0] * re + k[2][1] * rn));
  for (int i = 0; i < 3; ++i) {
    for (int j = i; j < 3; ++j) {  // both halves from one: stays symmetric
      p_[i][j] = p_[j][i] = p[i][j] - k[i][0] * p[0][j] - k[i][1] * p[1][j];
    }
  }
}

Prediction predict_turn(const EnuFix& fix, const TurnFilter& filter, uint32_t now_ms,
                        uint32_t latency_ms, uint32_t deadreckon_max_ms) {
  Prediction p = predict(fix, now_ms, latency_ms, deadreckon_max_ms);
  if (p.state == PredictState::kHold || !filter.ready()) return p;
  const double lead_s = (static_cast<double>(p.age_ms) + latency_ms) / 1000.0;
  const int steps = static_cast<int>(lead_s / kMaxStepS) + 1;
  const double h = lead_s / steps;
  double e = 0.0, n = 0.0;
  for (int i = 0; i < steps; ++i) {
    const double t = (i + 0.5) * h;
    const double a = filter.turn_rate_rad_s() * kTurnFadeS * (1.0 - std::exp(-t / kTurnFadeS));
    const double c = std::cos(a), s = std::sin(a);
    e += (c * filter.ve_mps() + s * filter.vn_mps()) * h;
    n += (-s * filter.ve_mps() + c * filter.vn_mps()) * h;
  }
  p.pos.e_m = fix.pos.e_m + e;
  p.pos.n_m = fix.pos.n_m + n;
  return p;
}

}  // namespace trk
