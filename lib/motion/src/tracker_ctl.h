// Mode state machine and the motion console commands (home, zero, north, goto,
// track, stop). Arduino-free: the ESP32 and the host harness run the same code.
//
//   UNHOMED --home--> HOMING --ok--> IDLE --track--> TRACKING <-> HOLD
//      \--zero------------------------^              (HOLD: no valid aim)
//   any fault (homing failed, drift too large) -> FAULT, drivers disabled.
//
// Drivers are enabled only by `home` (for the homing moves) or `zero`.
#pragma once

#include <stdint.h>

#include "axis.h"
#include "console.h"
#include "homing.h"

namespace trk {

enum class Mode { kBoot, kUnhomed, kHoming, kIdle, kTracking, kHold, kFault };
const char* mode_name(Mode m);

struct CtlParams {
  AxisParams pan, tilt;            // pan min/max = -/+PAN_LIMIT_DEG
  HomingParams pan_home, tilt_home;
  double pan_unwind_margin_deg;
  double drift_warn_deg, drift_fault_deg;
  double track_deadband_deg;       // re-command an axis only when its target moved this much
};

// Where the antenna should point (from TrackerState). valid=false -> hold still.
struct Aim {
  bool valid;
  double az_deg, el_deg;
};

class LineSink {
 public:
  virtual ~LineSink() = default;
  virtual void line(const char* text) = 0;
};

class TrackerCtl {
 public:
  TrackerCtl(StepperIf& pan, StepperIf& tilt, const CtlParams& p, LineSink& out);

  // Handles home/zero/north/goto/track/stop. Returns false for other commands.
  bool command(const Command& c, uint32_t now_ms, bool hall_pan, bool hall_tilt);
  void update(uint32_t now_ms, bool hall_pan, bool hall_tilt, const Aim& aim);
  void fault(const char* reason);

  Mode mode() const { return mode_; }
  bool homed() const { return homed_; }
  bool drivers_enabled() const { return drivers_; }
  double pan_deg() const { return pan_.position_deg(); }
  double tilt_deg() const { return tilt_.position_deg(); }
  double north_deg() const { return north_deg_; }
  double head_az_deg() const;
  const char* fault_reason() const { return fault_; }

 private:
  void say(const char* fmt, ...);
  void drift(DriftCheck& d, Axis& a, bool hall, const char* name);
  void aim_at(double az_deg, double el_deg, bool force);
  bool can_move() const;

  Axis pan_, tilt_;
  CtlParams p_;
  LineSink& out_;
  Homing pan_home_, tilt_home_;
  DriftCheck pan_drift_, tilt_drift_;
  Mode mode_ = Mode::kUnhomed;
  bool homed_ = false;
  bool drivers_ = false;
  bool pan_homed_ = false, tilt_homed_ = false;
  double north_deg_ = 0.0;
  bool have_cmd_ = false;
  double last_pan_cmd_ = 0.0, last_tilt_cmd_ = 0.0;
  const char* fault_ = "";
};

}  // namespace trk
