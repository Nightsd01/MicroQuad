#pragma once

#include <stdint.h>

// Shared with the iOS app via the Xcode bridging header (which pre-defines
// CROSS_PLATFORM_ENUM as NS_ENUM before importing this file)
#ifndef CROSS_PLATFORM_ENUM
#define CROSS_PLATFORM_ENUM(_type, _name) enum _name : _type
#endif

// Selectable flight modes. Stabilize is today's angle mode (always available,
// and the automatic fallback whenever the estimate is unhealthy). Its throttle
// stick is a direct thrust command.
//
// AltitudeHold: attitude behaves exactly like Stabilize, but the throttle
// stick commands vertical velocity instead of thrust - centered holds the
// captured altitude, deflection commands climb/descent in m/s.
//
// GPS mode: AltitudeHold's vertical behavior PLUS the right stick commanding
// horizontal velocity (yaw-relative); releasing the sticks brakes and then
// holds the captured position.
//
// NOTE: these raw values cross the BLE wire (flight mode characteristic +
// FlightModeStatus telemetry) and must stay stable. GPS keeps its original
// value of 1 so a firmware/app version skew cannot silently select the wrong
// mode; the app presents them in the order Stabilize, Alt-Hold, GPS.
CROSS_PLATFORM_ENUM(uint8_t, FlightMode){
    FlightModeStabilize = 0,
    FlightModeGPS = 1,
    FlightModeAltitudeHold = 2,
};

// Highest valid FlightMode value - used to validate bytes arriving over BLE
#define FLIGHT_MODE_MAX_VALUE 2
