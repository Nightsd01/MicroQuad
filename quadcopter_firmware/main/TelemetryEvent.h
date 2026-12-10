#pragma once

#include "CrossPlatformEnum.h"

CROSS_PLATFORM_ENUM(uint8_t, TelemetryEvent){
    ArmStatusChange = 0,
    BatteryStatusUpdate = 1,
    EulerYawPitchRoll = 2,
    AccelerometerXYZRaw = 3,
    AccelerometerXYZFiltered = 4,
    GyroXYZRaw = 5,
    GyroXYZFiltered = 6,
    MemoryStats = 7,
    MotorValues = 8,
    LoopUpdateRate = 9,
    IMUUpdateRate = 10,
    MagnetometerXYZRaw = 11,
    VL53L1XRawDistance = 12,
    VL53L1XEstimatedAltitudeUpdate = 13,
    EKFAltitudeEstimate = 14,
    EKFVerticalVelocityEstimate = 15,
    GPSFixData = 16,
    EPOUploadStatus = 17,  // payload: {status: u8 (EPOUploadTelemetryStatus), ackedRecords: u8, totalRecords: u8}
    DeviceStatusUpdate = 18,  // payload: {status: u8 (DeviceTelemetryStatus)}
    FlightModeStatus = 19,    // payload: {activeMode: u8 (FlightMode), requestedMode: u8, flags: u8 (FlightModeStatusFlags), consecutiveGpsRejects: u8}
    EKFHorizontalEstimate = 20,  // payload: {px, py, vx, vy, posStd, velStd: 6x float LE} world-frame meters / m/s
    // Alt-Hold / GPS vertical loop, for tuning: the altitude loops can only be
    // exercised in the air, where serial logging is useless.
    // payload: {targetAlt, altitude, climbCmd, verticalVel, hoverThrottle,
    //           baseThrottle: 6x float LE}{flags: u8 (AltitudeHoldFlags)}
    AltitudeHoldState = 21,
    // EKF health counters at 1 Hz, plus immediately whenever the filter had to
    // recover from a non-finite state. Every counter is monotonic since boot.
    // The gates and recoveries they count only matter in the air, where serial
    // logging is useless.
    // payload (61 bytes; the first 49 are the whole payload of older builds):
    //   {stateResets, rejectedInputs, longDtPredicts, accelVibrationSkips,
    //    accelNormSkips, magStrengthRejects, magInnovationRejects, magRealigns,
    //    baroRejects, rangeRejects, rangeReanchors: 11x u32 LE}
    //   {maxImuDtMs: float LE - largest IMU dt since the previous report}
    //   {flags: u8 (EKFHealthFlags)}
    //   {baroReanchors, yawHolds, magForcedFusions: 3x u32 LE}
    EKFHealthStatus = 22,
    Count = 23,  // NOTE: keep this last
};

// Bit flags for the EKFHealthStatus telemetry payload's `flags` byte
CROSS_PLATFORM_ENUM(uint8_t, EKFHealthFlags){
    EKFHealthFlagYawAligned = 1 << 0,       // yaw is set from the compass (false at boot, and again if a hard filter re-initialisation had to give up the attitude, until the next alignment)
    EKFHealthFlagMagRejecting = 1 << 1,     // the most recent compass sample was rejected by a gate
    EKFHealthFlagRangeRejecting = 1 << 2,   // the most recent rangefinder sample was rejected by its gate
    EKFHealthFlagBaroRejecting = 1 << 3,    // the most recent barometer sample was rejected by its gate
    EKFHealthFlagMagForced = 1 << 4,        // the compass heading has disagreed for so long that it is being fused anyway, with limited authority
};

// Bit flags for the FlightModeStatus telemetry payload's `flags` byte
CROSS_PLATFORM_ENUM(uint8_t, FlightModeStatusFlags){
    FlightModeFlagEstimateHealthy = 1 << 0,
    FlightModeFlagOriginSet = 1 << 1,
    FlightModeFlagGpsFresh = 1 << 2,
    FlightModeFlagVelGateOpen = 1 << 3,      // GPS speed high enough to fuse velocity
    FlightModeFlagAltitudeHealthy = 1 << 4,  // altitude estimate usable - gates Alt-Hold (and GPS)
    FlightModeFlagVerticalAirborne = 1 << 5,  // assisted vertical state machine has taken off
};

// Bit flags for the AltitudeHoldState telemetry payload's `flags` byte
CROSS_PLATFORM_ENUM(uint8_t, AltitudeHoldFlags){
    AltitudeHoldFlagAirborne = 1 << 0,
    AltitudeHoldFlagTargetValid = 1 << 1,  // false while the stick is commanding a climb rate
    // The landing detector is not counting: the altitude estimate was set in a
    // step, or a rangefinder sample was held back, a moment ago, or an altitude
    // that was set from the rangefinder has not been confirmed by later samples
    // (QuadcopterController::landingDetectionHeldOff). While it is set there is
    // no automatic motor stop after a touchdown.
    AltitudeHoldFlagLandingDetectionOff = 1 << 2,
};

// Status byte for the EPOUploadStatus telemetry event. Succeeded means the
// GPS module itself acknowledged every EPO record - not merely that bytes
// arrived over BLE.
CROSS_PLATFORM_ENUM(uint8_t, EPOUploadTelemetryStatus){
    EPOStatusIdle = 0,
    EPOStatusApplying = 1,
    EPOStatusSucceeded = 2,
    EPOStatusFailed = 3,
};

// Coarse operational stage of the flight controller so the app can show a
// meaningful status instead of BLE plumbing milestones. Ready means the quick
// gyro calibration completed and the motor outputs are attached (arming
// before that is silently ignored). Emergency is terminal until power cycle -
// the reset characteristic only recreates the PID controller.
CROSS_PLATFORM_ENUM(uint8_t, DeviceTelemetryStatus){
    DeviceStatusInitializing = 0,
    DeviceStatusWaitingForStillness = 1,
    DeviceStatusGyroCalibrating = 2,
    DeviceStatusCalibrationInterrupted = 3,
    DeviceStatusReady = 4,
    DeviceStatusEmergency = 5,
};
