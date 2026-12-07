// One place that includes the MAVLink C library (ardupilotmega dialect).
#pragma once
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpragmas"  // ESP32 GCC 8 lacks -Waddress-of-packed-member
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#pragma GCC diagnostic ignored "-Wcast-align"
#endif
#include <ardupilotmega/mavlink.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
