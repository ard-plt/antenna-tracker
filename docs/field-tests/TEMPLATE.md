# Field test YYYY-MM-DD — <place>

Copy this file to `YYYY-MM-DD-<place>.md`. Keep the CSV from `tools/field_log.py` next to it.
Both stay on your computer: git ignores them, because they can hold real positions.

## Setup
- Firmware commit: `git -C antenna-tracker-fw log -1 --oneline` →
- Build: `esp32dev` (real halls) / other:
- `config` output (paste the CFG lines, or at least the changed ones):
- Tracker position source (`status`: home / parked / manual):
- North alignment: how measured (`north` value, landmark, phone compass ±?):
- Antennas on the head (X-AIR MK II, Albatross / helical …):
- Battery voltage at start / end:
- Aircraft, autopilot firmware, SiK stream rate (`SRn_POSITION` / `MAVn_*`):
- Weather, wind:

## Checklist before take-off
- [ ] Head turned near the mark by hand, then `home` → `OK homed`
- [ ] `status`: tracker position correct, battery ok, settings saved
- [ ] Walk test / handheld check: head follows a carried GPS source
- [ ] `field_log.py` running, CSV growing
- [ ] `track` → TRACKING

## Flights
| # | Time | Pattern (circle r, overhead pass, range run …) | Max range | Notes |
|---|------|------------------------------------------------|-----------|-------|
| 1 |      |                                                |           |       |

## Results
- Pointing error (field_log summary, p50 / p95 / max):
- SiK RSSI vs distance (summary table):
- 5.8 GHz video: range where it broke up, with vs. without the tracker (wfb-ng RSSI from OSD / wfb-cli):
- Drift lines (`HALL` / `DRIFT`) seen, errors:
- Faults (`FAULT ...`), and why:
- Overhead passes: did the video hold?

## Changes for next time
- Settings to change (`set` key → value, why):
- Mechanics / wiring:
- Firmware:
