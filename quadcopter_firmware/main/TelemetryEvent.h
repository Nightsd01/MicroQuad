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
    Count = 19,  // NOTE: keep this last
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
