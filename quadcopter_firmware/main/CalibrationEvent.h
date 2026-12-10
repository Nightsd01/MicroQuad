#pragma once

#include "CrossPlatformEnum.h"

#define NUM_ACCELGYRO_CALIBRATION_STAGES 6

CROSS_PLATFORM_ENUM(uint8_t, CalibrationRequest){
    PlaceFlat = 0,
    PitchUp = 1,
    PitchDown = 2,
    UpsideDown = 3,
    RollRight = 4,
    RollLeft = 5,
    Roll360 = 6,
    Complete = 7,
    Failed = 8,
    // Mag-motor calibration requires the quad to be armed (it spins the
    // motors); sent instead of Failed so the app can say why it won't start
    NotArmed = 9};

CROSS_PLATFORM_ENUM(uint8_t, CalibrationResponse){
    Start = 0,
    Continue = 1,
    Cancel = 2,
};

CROSS_PLATFORM_ENUM(uint8_t, CalibrationType){
    AccelerometerGyro = 0, Magnetometer = 1, MagnetometerMotorsCompensation = 2};

// Altitude is the assisted-mode vertical axis (Alt-Hold / GPS). It is separate
// from Vertical, which stays bound to Stabilize's legacy stick-scaled throttle
// loop - the two run on completely different error scales and cannot share
// gains.
CROSS_PLATFORM_ENUM(uint8_t, ControlAxis){Yaw = 0, Pitch = 1, Roll = 2, Vertical = 3, Horizontal = 4, Altitude = 5};

CROSS_PLATFORM_ENUM(uint8_t, PIDType){
    Angle = 0,
    Rate = 1,
    VerticalVelocity = 2,
    HorizontalVelocity = 3,
    Position = 4,
    AltitudeRate = 5,      // m/s error -> throttle counts (0-255 scale)
    AltitudePosition = 6,  // m error -> m/s climb command
};
