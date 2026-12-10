#ifndef MATLAB_SIM

#include <DebugHelper.h>
#include <Matrix.h>
#include <QMC5883L.h>
#include <QuadcopterController.h>
#include <Wire.h>
#include <esp_partition.h>

#include <algorithm>
#include <vector>

#include "AsyncController.h"
#include "BLEController.h"
#include "Barometer.h"
#include "BatteryController.h"
#include "Constants.h"
#include "ExtendedKalmanFilter.h"
#include "GPSLocalFrame.h"
#include "GPSQuickStartupController.h"
#include "GPSService.h"
#include "IMU.h"
#include "LEDController.h"
#include "Logger.h"
#include "MagnetometerCalibrator.h"
#include "MotionDetector.h"
#include "MotorController.h"
#include "MotorMagCompensationHandler.h"
#include "PIDPreferences.h"
#include "PersistentKeyValueStore.h"
#include "PersistentKeysCommon.h"
#include "TelemetryController.h"
#include "VL53Manager.h"
#include "esp_log.h"
#include "soc/timer_group_struct.h"

static std::vector<MotorController *> _speedControllers;

BatteryController *_batteryController;

// LED Setup

static LEDController _ledController(LED_DATA_PIN);

struct _memory_usage_telemetry_packet_t
{
  uint32_t freeHeap;
  uint32_t minFreeHeap;
  uint32_t totalHeapSize;
};

#define TELEM_UPDATE_INTERVAL_MILLIS 100
static TelemetryController *_telemetryController;

#define MIN_THROTTLE 1015

#define ARM_MICROSECONDS 1000.0f

BLEController _bluetoothController;

static bool _armed = false;
static bool _previousArmStatus = false;

motor_outputs_t _previousMotorOutputs;
static bool _setMotorOutputs = false;

static bool _resetFlag = false;

static bool _motorDebugEnabled = false;
float _motorDebugValues[4] = {1000.0f, 1000.0f, 1000.0f, 1000.0f};

static bool _startMonitoringPid = false;

static bool _sendDebugData = false;
static bool _recordDebugData = false;

static bool _completedFirstArm = false;

// When the quadcopter enters into unacceptable orientation for more than 2
// measurements, the drone will cut power to the motors for safety and must be
// rebooted
static bool _enteredEmergencyMode = false;

// Track when we last had a Bluetooth connection for safety
static uint64_t _lastBluetoothConnectedTimeMillis = 0;
static constexpr uint64_t _bluetoothDisconnectEmergencyTimeoutMillis = 2000;  // 2 seconds

static QMC5883L *_compass;

static mag_update_t _magValues;
static bool _receivedMagUpdate = false;

PersistentKeyValueStore _persistentKvStore;

static IMU *_imu = NULL;
static imu_output_t _imuValues;

static volatile bool _calibrate = false;

static PIDPreferences *_pidPreferences;

static VL53Manager _vl53Manager;

// Used at startup so we can determine when the quadcopter is not in motion, in
// order to perform a quick gyro calibration
static MotionDetector _motionDetector;

EulerAngle _euler;

static ExtendedKalmanFilter::Config _ekfConfig;
static ExtendedKalmanFilter _extendedKalmanFilter(_ekfConfig);

static MagnetometerCalibrator *_magCalibrator;

static Barometer _barometer;
static bool _receivedAltitudeUpdate = false;
static float _relativeAltitudeMeters = 0.0f;

// Fresh-sample flags: each sensor is fused into the EKF only when a new
// sample has arrived since the last fusion. Re-fusing a stale sample every
// IMU cycle would count it as new independent evidence, collapsing the
// filter covariance and drowning out the other sensors.
static bool _baroSampleFresh = false;
static bool _rangefinderSampleFresh = false;
static bool _magSampleFresh = false;

static GPSQuickStartupController *_gpsQuickStartupController = nullptr;
static GPSService *_gpsService = nullptr;

// --- GPS -> EKF fusion state ---
// Origin + lat/lon -> world-frame-meters conversion (calibrated C matrix)
static GPSLocalFrame _gpsLocalFrame(WORLD_FRAME_YAW_OFFSET_DEG, WORLD_FRAME_MIRRORED);
// Fusion sample staged by the GPS callback (same loop task - no locking),
// consumed once per fresh sample in _receivedIMUUpdate
static bool _gpsFusionSampleFresh = false;
static float _gpsFusionX = 0.0f, _gpsFusionY = 0.0f;
static float _gpsFusionVX = 0.0f, _gpsFusionVY = 0.0f;
static float _gpsFusionHdop = 99.9f;
static float _gpsFusionSpeed = 0.0f;
static uint32_t _lastAcceptedGpsPosUpdateMs = 0;
static bool _gpsVelGateOpen = false;

static constexpr float GPS_ORIGIN_MAX_HDOP = 2.5f;
static constexpr uint8_t GPS_ORIGIN_MIN_SATS = 6;
static constexpr float GPS_VEL_FUSION_MIN_SPEED_M_S = 0.7f;
static constexpr int ZUPT_INTERVAL_IMU_CYCLES = 100;  // 10 Hz at the 1 kHz IMU rate

// --- Flight mode & estimate health ---
static FlightMode _requestedFlightMode = FlightModeStabilize;
static FlightMode _activeFlightMode = FlightModeStabilize;
static bool _estimateHealthy = false;
static uint32_t _healthyRawSinceMs = 0;  // 0 = predicate not currently true
static uint32_t _softFailSinceMs = 0;    // 0 = no soft failure in progress

MotorMagCompensationHandler *_motorMagCompensationHandler;

motor_outputs_t _mostRecentMotorValues = {};

// Time Synchronization Globals
bool _hasReceivedTimestamp = false;
double _initialTimestampSeconds = 0.0;
uint64_t _initialMicros = 0;

static QuadcopterController *_controller;
static DebugHelper *_helper;

// Mode-aware throttle-stick interpretation. Defined below (they depend on
// _controllerValues), forward-declared here because the IMU callback's
// on-ground check runs earlier in the file.
static bool _throttleStickCommandsThrust(void);
static bool _throttleDemandIsIdle(void);
static bool _altitudeEstimateHealthy(void);
static void _armProcedure(bool arm);

// When we start recording debug data, we want the LED to flash blue
// for RECORD_DEBUG_DATA_LED_FLASH_INTERVAL_MILLIS. This lets us align
// any video recordings with the debug data that we're recording
#define RECORD_DEBUG_DATA_LED_FLASH_INTERVAL_MILLIS 200
static uint64_t _startedRecordingDebugDataTimeMillis = 0;
static bool _recordDebugDataLEDStateChanged = false;

// We only have 4 RMT channels on the ESP32 and so in order to use 4 motors
// and 1 LED we need to share the channel
static bool _waitingForLED = false;
static void _updateLED(int red, int green, int blue)
{
  if (_waitingForLED) {
    LOG_WARN("Already waiting for LED transition to occur");
    return;
  }
  LOG_INFO("Showing color: %i, %i, %i", red, green, blue);
  if (_speedControllers.size() > 0 && _speedControllers[0]->isConnected) {
    _speedControllers[0]->disconnectRMT();
  } else if (_speedControllers.size() > 0) {
    LOG_WARN("RMT multiplexing issue: Speed controller was already disconnected");
  }
  // Calling showRGB initializes the RMT channel
  _ledController.showRGB(red, green, blue);

  // Give the LED a bit of time to display the color
  _waitingForLED = true;
  AsyncController::main.executeAfter(10, []() {
    _ledController.disconnectRMT();
    if (_speedControllers.size() > 0) {
      _speedControllers[0]->connectRMT();
    }
    _waitingForLED = false;
  });
}

static void updateMotors(motor_outputs_t outputs)
{
  if (!_completedFirstArm) {
    return;
  }
  _mostRecentMotorValues = outputs;
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (!_armed) {
      _speedControllers[i]->setSpeed(MIN_THROTTLE_RANGE);
    } else {
      _speedControllers[i]->setSpeed(map(outputs[i], 1000, 2000, MIN_THROTTLE_RANGE, MAX_THROTTLE_RANGE));
      // LOG_INFO_PERIODIC_MILLIS(100, "Motor %d, %f, %f, %f, %f", i,
      // outputs[0], outputs[1], outputs[2], outputs[3]);
    }
  }
}

static void _updateArmStatus(void)
{
  if (_speedControllers.size() == 0) {
    // Motors are only set up after the quick gyro calibration completes; an
    // arm request before that would otherwise be silently ignored
    if (_armed) {
      LOG_WARN("Arm requested before motor setup (quick gyro calibration incomplete) - motors will NOT respond");
    }
    return;
  }
  if (_armed && !_completedFirstArm) {
    _completedFirstArm = true;
    _updateLED(_armed ? 255 : 0, _armed ? 0 : 255, 0);
    AsyncController::main.executeAfter(50, []() { updateMotors({1000.0f, 1000.0f, 1000.0f, 1000.0f}); });
    return;
  }
  _telemetryController->updateTelemetryEvent(TelemetryEvent::ArmStatusChange, &_armed, sizeof(bool));
  if (!_enteredEmergencyMode) {
    _updateLED(_armed ? 255 : 0, _armed ? 0 : 255, 0);
  }
}

void _setupMotors(void)
{
  LOG_INFO("Setting up motor outputs");
  for (int i = 0; i < NUM_MOTORS; i++) {
    LOG_INFO("Attaching motor %i to pin %i", i, MOTOR_PINS[i]);
    MotorController *controller = new MotorController(MOTOR_PINS[i], MOTOR_TELEM_PINS[i], false);
    _speedControllers.push_back(controller);
  }
}

static float _getHeadingFromMagGaussReading(mag_update_t mag)
{
  float heading = atan2f(mag.y, mag.x) * (180.0f / (float)M_PI);
  if (heading < 0.0f) {
    heading += 360.0f;
  }
  return heading;
}

static void _gotMagUpdate(mag_update_t update)
{
  _receivedMagUpdate = true;
  _magValues = update;
  _helper->magValuesRaw[0] = update.x;
  _helper->magValuesRaw[1] = update.y;
  _helper->magValuesRaw[2] = update.z;
  _helper->magValuesRaw[3] = _magValues.heading;
  if (_magCalibrator->isCalibrating()) {
    _magCalibrator->addMeasurement({{update.x}, {update.y}, {update.z}});
    return;
  } else if (_magCalibrator->isCalibrationComplete()) {
    Vector3float mag = {{_magValues.x}, {_magValues.y}, {_magValues.z}};
    mag = _magCalibrator->applyCorrection(mag);
    _magValues.x = mag(0, 0);
    _magValues.y = mag(1, 0);
    _magValues.z = mag(2, 0);
    _magValues.heading = _getHeadingFromMagGaussReading(_magValues);
    _helper->magValuesPostSoftHardMatrixCalibration[0] = _magValues.x;
    _helper->magValuesPostSoftHardMatrixCalibration[1] = _magValues.y;
    _helper->magValuesPostSoftHardMatrixCalibration[2] = _magValues.z;
    _helper->magValuesPostSoftHardMatrixCalibration[3] = _magValues.heading;
    LOG_INFO_PERIODIC_MILLIS(
        500,
        "Magnetometer soft/hard iron calibration applied, magnitude before: "
        "%.3f, after: %.3f",
        std::sqrt(update.x * update.x + update.y * update.y + update.z * update.z),
        std::sqrt(_magValues.x * _magValues.x + _magValues.y * _magValues.y + _magValues.z * _magValues.z));
  } else {
    LOG_WARN_PERIODIC_MILLIS(500, "Magnetometer not calibrated, using raw values");
  }

  if (_motorMagCompensationHandler->isCalibrating) {
    // Feed the same post-soft/hard-iron values the compensation is later
    // applied to - offsets measured on raw values would be wrong by the
    // soft-iron transform when subtracted from corrected values
    _motorMagCompensationHandler->updateMagValue(_magValues);
  } else if (_completedFirstArm && _mostRecentMotorValues[0] > 0 && _motorMagCompensationHandler->isCalibrated) {
    _magValues = _motorMagCompensationHandler->applyMagneticMotorCompensation(_magValues, _mostRecentMotorValues);
    _helper->magValuesPostMotorMagCompCalibration[0] = _magValues.x;
    _helper->magValuesPostMotorMagCompCalibration[1] = _magValues.y;
    _helper->magValuesPostMotorMagCompCalibration[2] = _magValues.z;
    _helper->magValuesPostMotorMagCompCalibration[3] = _magValues.heading;
  }

  _magSampleFresh = true;

  EXECUTE_PERIODIC(1000, {
    LOG_INFO("Sending mag update with heading %f, from update %f", _magValues.heading, update.heading);
    _telemetryController->updateTelemetryEvent(TelemetryEvent::MagnetometerXYZRaw, &_magValues, sizeof(mag_update_t));
  });
}

static void _configureMagnetometer(void)
{
  _compass = new QMC5883L(&Wire, QMC5883_ADDRESS);
  _compass->addObserver([&](mag_update_t update) { _gotMagUpdate(update); });

  _compass->setRange(QMC5883_RANGE_2GA);
  _compass->setMeasurementMode(QMC5883_CONTINOUS);
  _compass->setDataRate(QMC5883_DATARATE_200HZ);
  _compass->setSamples(QMC5883_SAMPLES_4);
  _compass->setDeclinationAngle(DECLINATION_ANGLE_DEG);

  if (!_compass->begin()) {
    LOG_ERROR("Failed to begin compass");
    abort();
  }
}

static void initController()
{
  delete _controller;
  _controller = new QuadcopterController(_helper, micros());
  _controller->setArmed(_armed);
}

static void _setupMagnetometerCalibrator(void)
{
  delete _magCalibrator;

  float expectedFieldMagnitudeGauss = 0.0f;
  Matrix<float, 3, 1> magRefVector = MAGNETIC_REFERENCE_VECTOR;
  for (int i = 0; i < 3; i++) {
    expectedFieldMagnitudeGauss += magRefVector(i, 0) * magRefVector(i, 0);  // Sum of squares
  }
  expectedFieldMagnitudeGauss = std::sqrt(expectedFieldMagnitudeGauss);  // Proper magnitude calculation
  MagnetometerCalibrator::Config config = {
      .min_points = 200,
      .max_points = 0,  // unlimited
      .num_seconds_for_calibration = 30,
      .expected_field_magnitude_gauss = expectedFieldMagnitudeGauss};
  _magCalibrator = new MagnetometerCalibrator(config, &_persistentKvStore);
}

static void _handleMagnetometerCalibration(CalibrationResponse response)
{
  switch (response) {
    case CalibrationResponse::Start: {
      LOG_INFO("Starting magnetometer calibration");
      _bluetoothController.sendCalibrationUpdate(CalibrationType::Magnetometer, CalibrationRequest::Roll360);
      break;
    }
    case CalibrationResponse::Continue: {
      LOG_INFO("Beginning compass calibration");
      _magCalibrator->startCalibration([&](bool success) {
        if (!success) {
          LOG_ERROR("Failed to calibrate compass");
          _bluetoothController.sendCalibrationUpdate(CalibrationType::Magnetometer, CalibrationRequest::Failed);
          return;
        }
        LOG_INFO(
            "Successfully calibrated compass with hard iron matrix: %s, "
            "soft iron matrix: %s",
            _magCalibrator->getHardIronOffset().description().c_str(),
            _magCalibrator->getSoftIronMatrix().description().c_str());
        // The motor-interference table was measured through the previous
        // soft/hard-iron correction and no longer matches the new one
        _motorMagCompensationHandler->invalidateCalibration();
        LOG_INFO("New compass calibration invalidated the motor-mag compensation table - re-run Calibrate Mag-Motor");
        _bluetoothController.sendCalibrationUpdate(CalibrationType::Magnetometer, CalibrationRequest::Complete);
      });
      break;
    }
    default: {
      LOG_ERROR("Received unexpected calibration response: %d", response);
      _bluetoothController.sendCalibrationUpdate(CalibrationType::Magnetometer, CalibrationRequest::Failed);
      break;
    }
  }
}

static void _beginMagneticMotorInterferenceCalibration(void)
{
  if (!_armed) {
    LOG_ERROR(
        "Cannot start magnetometer-motors-compensation calibration when "
        "not armed");
    _bluetoothController.sendCalibrationUpdate(
        CalibrationType::MagnetometerMotorsCompensation,
        CalibrationRequest::NotArmed);
    return;
  }
  _motorDebugEnabled = true;
  _motorMagCompensationHandler->beginCalibration(
      [&](motor_outputs_t outputs) {
        LOG_INFO(
            "Updating motor outputs for calibration %f, %f, %f, %f",
            outputs[0],
            outputs[1],
            outputs[2],
            outputs[3]);
        for (int i = 0; i < NUM_MOTORS; i++) {
          _motorDebugValues[i] = outputs[i];
        }
      },
      [&](bool success) {
        // completion callback
        _motorDebugEnabled = false;
        // Don't leave the last step's full-throttle values behind for the
        // next motor-debug session
        for (int i = 0; i < NUM_MOTORS; i++) {
          _motorDebugValues[i] = 1000.0f;
        }
        updateMotors({1000.0f, 1000.0f, 1000.0f, 1000.0f});
        // The automated ramp is over - always leave the quad disarmed. The
        // main loop's arm-change check picks this up and sends the
        // ArmStatusChange telemetry that keeps the app's arm UI in sync.
        _armProcedure(false);
        if (!success) {
          LOG_ERROR(
              "Failed to complete magnetometer motors compensation "
              "calibration");
          _bluetoothController.sendCalibrationUpdate(
              CalibrationType::MagnetometerMotorsCompensation,
              CalibrationRequest::Failed);
          return;
        }
        _bluetoothController.sendCalibrationUpdate(
            CalibrationType::MagnetometerMotorsCompensation,
            CalibrationRequest::Complete);
      });
}

static void _handleCalibration(CalibrationType type, CalibrationResponse response)
{
  switch (type) {
    case CalibrationType::AccelerometerGyro: {
      std::map<CalibrationResponse, std::function<void(void)>> handlers =
          _imu->calibrationHandlers([](CalibrationRequest request) {
            if (request == CalibrationRequest::Complete) {
              // New hardware accel offsets invalidate the stored fine level
              // trim; zero it so it re-captures on the next level-surface boot
              _persistentKvStore.setValue(
                  PersistentKeysCommon::LEVEL_TRIM_GRAVITY, std::vector<float>{0.0f, 0.0f, 0.0f});
              LOG_INFO("Accel offsets recalibrated - stored level trim cleared");
            }
            _bluetoothController.sendCalibrationUpdate(CalibrationType::AccelerometerGyro, request);
          });
      LOG_INFO("Handling calibration response %d", response);
      handlers[response]();
      break;
    }
    case CalibrationType::Magnetometer: {
      _handleMagnetometerCalibration(response);
      break;
    }
    case CalibrationType::MagnetometerMotorsCompensation: {
      _beginMagneticMotorInterferenceCalibration();
    }
  }
}

static controller_values_t _controllerValues = {
    .leftStickInput = {.x = INPUT_MAX_CONTROLLER_INPUT / 2.0, .y = 0.0f                            },
    .rightStickInput = {.x = INPUT_MAX_CONTROLLER_INPUT / 2.0, .y = INPUT_MAX_CONTROLLER_INPUT / 2.0}
};

static const Matrix<float, 3, 3> _misalignmentMatrix = {
    {0.7071f, -0.7071f, 0.0f},
    {0.7071f, 0.7071f,  0.0f},
    {0.0f,    0.0f,     1.0f}
};

static Vector3f _applyMisalignment(const Vector3f &v, const Matrix<float, 3, 3> &mat)
{
  return {
      .x = mat(0, 0) * v.x + mat(0, 1) * v.y + mat(0, 2) * v.z,
      .y = mat(1, 0) * v.x + mat(1, 1) * v.y + mat(1, 2) * v.z,
      .z = mat(2, 0) * v.x + mat(2, 1) * v.y + mat(2, 2) * v.z};
}

// Fine level trim: cancels accelerometer bias / residual mounting error,
// which otherwise shifts the estimator's idea of "level" by a degree or two
// and makes the controller hold a real tilt (a constant sideways drift).
//
// IMPORTANT: at a single resting orientation, sensor bias and genuine
// surface tilt are indistinguishable — and this vehicle usually rests
// tilted on its battery connector. So the trim is captured ONCE from a
// boot on a credibly level surface (measured rest tilt <= 2.5 degrees) and
// persisted; field boots load the stored trim and never let the takeoff
// surface redefine "level". Resting tilt at the field is then correctly
// *reported* by the estimator, and the controller's takeoff attitude blend
// handles lifting off from it.
static Matrix<float, 3, 3> _levelTrimMatrix = Matrix<float, 3, 3>::identity();
static bool _computedLevelTrim = false;
static Vector3f _preTakeoffAccelSum = {0.0f, 0.0f, 0.0f};
static uint32_t _preTakeoffAccelSampleCount = 0;
static constexpr uint32_t kMinLevelTrimSamples = 500;
static constexpr float kMaxAutoCaptureTrimDegrees = 2.5f;

// Builds the rotation taking the measured rest-gravity direction onto
// (0, 0, 1) via Rodrigues' formula. Returns false for implausible inputs.
static bool _computeLevelTrimMatrix(
    const Vector3f &avgAccelG, Matrix<float, 3, 3> &outTrim, float &outTiltDeg)
{
  const float norm =
      std::sqrt(avgAccelG.x * avgAccelG.x + avgAccelG.y * avgAccelG.y + avgAccelG.z * avgAccelG.z);
  if (norm < 0.5f || norm > 1.5f) {
    return false;  // not a plausible 1g rest vector
  }
  const float ax = avgAccelG.x / norm;
  const float ay = avgAccelG.y / norm;
  const float az = avgAccelG.z / norm;

  const float c = az;                    // cos(tilt)
  const float s_sq = ax * ax + ay * ay;  // sin^2(tilt)
  outTiltDeg = RAD_TO_DEGS(std::atan2(std::sqrt(s_sq), c));

  if (s_sq < 1e-12f) {
    outTrim = Matrix<float, 3, 3>::identity();
    return true;
  }
  if (c <= 0.0f) {
    return false;  // sitting on its head — refuse
  }

  // Rotation axis v = a x z = (ay, -ax, 0); R = I + [v]x + [v]x^2 (1-c)/s^2
  const float k = (1.0f - c) / s_sq;
  outTrim(0, 0) = 1.0f - k * ax * ax;
  outTrim(0, 1) = -k * ax * ay;
  outTrim(0, 2) = -ax;
  outTrim(1, 0) = -k * ax * ay;
  outTrim(1, 1) = 1.0f - k * ay * ay;
  outTrim(1, 2) = -ay;
  outTrim(2, 0) = ax;
  outTrim(2, 1) = ay;
  outTrim(2, 2) = c;
  return true;
}

static float _heightMetersRangefinderEstimate = 0.0f;
// 32-bit like micros() itself, so the difference below stays correct when
// micros() wraps (every 71.6 minutes of uptime)
static uint32_t _previousMicros = 0;
static bool _receivedFirstImuUpdate = false;
static bool _computedEuler = false;

static uint64_t _imuUpdateCounter = 0;

// Largest IMU sample interval fed to the EKF since the last EKFHealthStatus
// report - makes main-loop stalls visible in flight
static float _maxImuDtSecondsSinceReport = 0.0f;

// EKF health counters for the app (1 Hz from loop(), plus immediately when the
// filter had to recover). The EKF's gates and recoveries only matter in the
// air, where serial logging is useless.
static void _emitEkfHealthStatus()
{
  const auto &diag = _extendedKalmanFilter.getDiagnostics();
  struct __attribute__((packed))
  {
    uint32_t stateResets;
    uint32_t rejectedInputs;
    uint32_t longDtPredicts;
    uint32_t accelVibrationSkips;
    uint32_t accelNormSkips;
    uint32_t magStrengthRejects;
    uint32_t magInnovationRejects;
    uint32_t magRealigns;
    uint32_t baroRejects;
    uint32_t rangeRejects;
    uint32_t rangeReanchors;
    float maxImuDtMs;
    uint8_t flags;
    // Appended after the flags byte, so that the first 49 bytes keep the
    // layout an older app build reads
    uint32_t baroReanchors;
    uint32_t yawHolds;
    uint32_t magForcedFusions;
  } payload;
  // The app reads this layout by offset (QuadStatus.swift, EKFHealthStatus)
  static_assert(sizeof(payload) == 61, "EKFHealthStatus payload layout changed: update TelemetryEvent.h and the app");
  payload.stateResets = diag.state_resets;
  payload.rejectedInputs = diag.rejected_inputs;
  payload.longDtPredicts = diag.long_dt_predicts;
  payload.accelVibrationSkips = diag.accel_vibration_skips;
  payload.accelNormSkips = diag.accel_norm_skips;
  payload.magStrengthRejects = diag.mag_strength_rejects;
  payload.magInnovationRejects = diag.mag_innovation_rejects;
  payload.magRealigns = diag.mag_realigns;
  payload.baroRejects = diag.baro_rejects;
  payload.rangeRejects = diag.range_rejects;
  payload.rangeReanchors = diag.range_reanchors;
  payload.maxImuDtMs = _maxImuDtSecondsSinceReport * 1000.0f;
  uint8_t flags = 0;
  if (_extendedKalmanFilter.isYawAligned()) flags |= EKFHealthFlagYawAligned;
  if (diag.mag_reject_streak > 0) flags |= EKFHealthFlagMagRejecting;
  if (_extendedKalmanFilter.isMagGateForcedOpen()) flags |= EKFHealthFlagMagForced;
  if (diag.range_reject_streak > 0) flags |= EKFHealthFlagRangeRejecting;
  if (diag.baro_reject_streak > 0) flags |= EKFHealthFlagBaroRejecting;
  payload.flags = flags;
  payload.baroReanchors = diag.baro_reanchors;
  payload.yawHolds = diag.yaw_holds;
  payload.magForcedFusions = diag.mag_forced_fusions;
  _telemetryController->updateTelemetryEvent(TelemetryEvent::EKFHealthStatus, &payload, sizeof(payload));
  _maxImuDtSecondsSinceReport = 0.0f;
}

static void _receivedIMUUpdate(imu_update_t update)
{
  // The first sample has no predecessor: give it the nominal 1 kHz interval
  // instead of the time since boot (which the EKF would count as a loop stall)
  const uint32_t nowMicros = micros();
  const float deltaTimeSeconds =
      _receivedFirstImuUpdate ? (float)(uint32_t)(nowMicros - _previousMicros) / 1000000.0f : 0.001f;
  _previousMicros = nowMicros;
  _receivedFirstImuUpdate = true;

  Vector3f gyroscope = {update.gyro_x, update.gyro_y, update.gyro_z};
  Vector3f accelerometer = {update.accel_x, update.accel_y, update.accel_z};
  Vector3f mag = {_magValues.x, _magValues.y, _magValues.z};

  gyroscope = _applyMisalignment(gyroscope, _misalignmentMatrix);
  accelerometer = _applyMisalignment(accelerometer, _misalignmentMatrix);
  mag = _applyMisalignment(mag, _misalignmentMatrix);

  // Fed unconditionally (not just pre-calibration): the ZUPT on-ground check
  // reads isInMotion in flight, and a stale boot-time value would clamp
  // velocity to zero while the drone is hand-carried with throttle down
  _motionDetector.imuUpdate(update, micros());

  if (!_imu->completedQuickCalibration) {
    // Accumulate the resting gravity direction (only over a contiguous
    // still-and-upright window) for the level trim computed below
    if (!_motionDetector.isInMotion && _motionDetector.isUpright) {
      _preTakeoffAccelSum.x += accelerometer.x;
      _preTakeoffAccelSum.y += accelerometer.y;
      _preTakeoffAccelSum.z += accelerometer.z;
      _preTakeoffAccelSampleCount++;
    } else {
      _preTakeoffAccelSum = {0.0f, 0.0f, 0.0f};
      _preTakeoffAccelSampleCount = 0;
    }
    return;
  }

  if (!_computedLevelTrim) {
    _computedLevelTrim = true;

    // Load the persisted trim (captured on a known-level surface)
    bool haveStoredTrim = false;
    Vector3f storedAvg = {0.0f, 0.0f, 0.0f};
    if (_persistentKvStore.hasValueForKey(PersistentKeysCommon::LEVEL_TRIM_GRAVITY)) {
      std::vector<float> g = _persistentKvStore.getValue<float>(PersistentKeysCommon::LEVEL_TRIM_GRAVITY, 3);
      storedAvg = {g[0], g[1], g[2]};
      float storedTiltDeg = 0.0f;
      if (_computeLevelTrimMatrix(storedAvg, _levelTrimMatrix, storedTiltDeg)) {
        haveStoredTrim = true;
        LOG_INFO("Loaded stored level trim: %.2f degrees", storedTiltDeg);
      }
    }

    // If this boot's resting measurement is credibly a level surface, use it
    // to refresh the stored trim so it tracks accel bias drift (temperature,
    // aging). Blended 50/50 with the previous value so a single odd boot
    // cannot poison it. A large rest tilt (battery connector, slope) is
    // never trusted to define "level".
    float tiltDeg = 0.0f;
    const float sampleCount = (float)MAX(_preTakeoffAccelSampleCount, 1u);
    Vector3f avgAccel = {
        _preTakeoffAccelSum.x / sampleCount,
        _preTakeoffAccelSum.y / sampleCount,
        _preTakeoffAccelSum.z / sampleCount};
    Matrix<float, 3, 3> measuredTrim;
    const bool measurementCredible = _preTakeoffAccelSampleCount >= kMinLevelTrimSamples &&
                                     _computeLevelTrimMatrix(avgAccel, measuredTrim, tiltDeg) &&
                                     tiltDeg <= kMaxAutoCaptureTrimDegrees;

    if (measurementCredible) {
      Vector3f newAvg = avgAccel;
      if (haveStoredTrim) {
        newAvg = {
            0.5f * (storedAvg.x + avgAccel.x),
            0.5f * (storedAvg.y + avgAccel.y),
            0.5f * (storedAvg.z + avgAccel.z)};
      }
      float appliedTiltDeg = 0.0f;
      if (_computeLevelTrimMatrix(newAvg, _levelTrimMatrix, appliedTiltDeg)) {
        _persistentKvStore.setValue(
            PersistentKeysCommon::LEVEL_TRIM_GRAVITY, std::vector<float>{newAvg.x, newAvg.y, newAvg.z});
        LOG_INFO(
            "Level trim %s: %.2f degrees (this boot measured %.2f)",
            haveStoredTrim ? "refreshed" : "captured",
            appliedTiltDeg,
            tiltDeg);
      }
    } else if (!haveStoredTrim) {
      _levelTrimMatrix = Matrix<float, 3, 3>::identity();
      LOG_WARN(
          "Rest tilt %.1f degrees looks like a tilted surface - no level trim applied. "
          "Boot once on a level surface to calibrate.",
          tiltDeg);
    }
  }
  gyroscope = _applyMisalignment(gyroscope, _levelTrimMatrix);
  accelerometer = _applyMisalignment(accelerometer, _levelTrimMatrix);

  if (deltaTimeSeconds > _maxImuDtSecondsSinceReport) {
    _maxImuDtSecondsSinceReport = deltaTimeSeconds;
  }

  _extendedKalmanFilter.predict(
      gyroscope.x,
      gyroscope.y,
      gyroscope.z,
      accelerometer.x * STANDARD_GRAVITY,
      accelerometer.y * STANDARD_GRAVITY,
      accelerometer.z * STANDARD_GRAVITY,
      deltaTimeSeconds);

  if (_baroSampleFresh) {
    _baroSampleFresh = false;
    // Note: negative relative altitude is a legitimate reading (baro noise
    // spans zero at ground level), so only non-finite values are rejected
    if (std::isfinite(_relativeAltitudeMeters)) {
      _extendedKalmanFilter.updateBarometer(_relativeAltitudeMeters);
    }
  }

  if (_rangefinderSampleFresh) {
    _rangefinderSampleFresh = false;
    // NaN means the rangefinder has no valid reading right now (out of range,
    // bad signal, excessive tilt) and the barometer is the sole altitude source
    if (std::isfinite(_heightMetersRangefinderEstimate)) {
      const uint32_t heldBackBefore = _extendedKalmanFilter.getDiagnostics().range_rejects;
      const uint32_t altitudeSetsBefore = _extendedKalmanFilter.getDiagnostics().range_reanchors;
      const bool fused = _extendedKalmanFilter.updateRangefinder(_heightMetersRangefinderEstimate);
      const bool altitudeSet = _extendedKalmanFilter.getDiagnostics().range_reanchors != altitudeSetsBefore;
      const bool heldBack = _extendedKalmanFilter.getDiagnostics().range_rejects != heldBackBefore;
      if (_controller != NULL) {
        // When the reading jumps, the EKF holds the sample back, or it SETS
        // the altitude from it (a change of level under the vehicle, or the
        // rangefinder coming back after a dropout). Either way the altitude
        // estimate is then not evidence of where the ground is - it may read
        // "low and not moving" with the vehicle in the air - so the landing
        // detector is told what became of every sample: it stays off after a
        // jump, and after the altitude was set until later samples have
        // confirmed the new level.
        _controller->noteRangefinderSample(micros(), fused, heldBack, altitudeSet);
      }
    }
  }

  if (_magSampleFresh) {
    _magSampleFresh = false;
    // Motor current distorts the compass field, so the EKF is told whether the
    // motors are commanded off: disarmed and not in motor-debug mode. (That is
    // the commanded state, not a measurement.) It decides one thing. A sample
    // whose field strength is off is not fused, and after 10 s of those the
    // EKF accepts the new strength either way; but it sets yaw straight from
    // the compass only if the motors were off for all of that time. Otherwise
    // yaw is pulled there gradually, like any other compass correction.
    const bool motorsStopped = !_armed && !_motorDebugEnabled;
    _extendedKalmanFilter.updateMagnetometer(_magValues.x, _magValues.y, _magValues.z, motorsStopped);
  }

  // NOTE: Due to all the matrix allocations, we cannot combine this with
  // predict() because of the limited stack size on the ESP32
  _extendedKalmanFilter.updateAccelerometer(
      accelerometer.x * STANDARD_GRAVITY,
      accelerometer.y * STANDARD_GRAVITY,
      accelerometer.z * STANDARD_GRAVITY);

  // GPS position/velocity fusion (sample staged by the GPS callback, which
  // runs on this same loop task - no locking needed)
  if (_gpsFusionSampleFresh) {
    _gpsFusionSampleFresh = false;
    if (_extendedKalmanFilter.updateGPSPosition(_gpsFusionX, _gpsFusionY, _gpsFusionHdop)) {
      _lastAcceptedGpsPosUpdateMs = millis();
    }
    // RMC course is garbage at walking-pace speeds and below - fuse velocity
    // only when moving; hover velocity observability comes via position
    _gpsVelGateOpen = _gpsFusionSpeed >= GPS_VEL_FUSION_MIN_SPEED_M_S;
    if (_gpsVelGateOpen) {
      const float velSigma = MAX(0.3f, 0.1f * _gpsFusionHdop);
      _extendedKalmanFilter.updateGPSVelocity(_gpsFusionVX, _gpsFusionVY, velSigma);
    }
  }

  // ZUPT: while on the ground, pin horizontal velocity at 10 Hz so drift
  // stays bounded even with no GPS. Throttle-cut alone is wrong while being
  // hand-carried; stillness alone is wrong at a perfect hover - require both.
  {
    static int zuptCycleCounter = 0;
    const bool onGround = (_throttleDemandIsIdle() || !_armed) && !_motionDetector.isInMotion;
    if (onGround) {
      if (++zuptCycleCounter >= ZUPT_INTERVAL_IMU_CYCLES) {
        zuptCycleCounter = 0;
        _extendedKalmanFilter.updateZeroHorizontalVelocity();
      }
    } else {
      zuptCycleCounter = 0;
    }
  }

  // The EKF restores itself when its state goes invalid; that must never
  // happen silently, so report it as soon as the counter moves instead of
  // waiting for the 1 Hz report. At most ten of these a second: a fault that
  // recurs on every cycle must not load this 1 kHz callback. (The filter logs
  // recoveries itself: the first three, then every power of two.)
  {
    static uint32_t lastReportedEkfStateResets = 0;
    static uint32_t lastImmediateReportMillis = 0;
    const uint32_t ekfStateResets = _extendedKalmanFilter.getDiagnostics().state_resets;
    const uint32_t nowMillis = millis();
    if (ekfStateResets != lastReportedEkfStateResets && (uint32_t)(nowMillis - lastImmediateReportMillis) >= 100) {
      lastReportedEkfStateResets = ekfStateResets;
      lastImmediateReportMillis = nowMillis;
      _emitEkfHealthStatus();
    }
  }

  const auto ekfAttitudeQuaternion = _extendedKalmanFilter.getAttitudeQuaternion();
  const auto ekfYawPitchRoll = _extendedKalmanFilter.getYawPitchRollDegrees();
  auto ekfAltitude = MAX(_extendedKalmanFilter.getAltitude(), 0.0f);
  auto ekfVerticalVelocity = _extendedKalmanFilter.getVerticalVelocity();

  // The EKF can change its yaw estimate in a step that is not rotation: it
  // SETS yaw from the compass (normally once, with the first compass sample
  // after boot - but that sample may only come after arming), and a recovery
  // from an invalid state puts back an earlier state or, at worst, starts the
  // attitude again. The heading the yaw loop is holding then steps by up to
  // 180 degrees while the vehicle has not turned at all, and the setpoint has
  // to take the same step or the yaw loop answers it with a spin. Whenever
  // one of the two counters has moved since the last cycle, the setpoint is
  // shifted by the whole change of the yaw estimate over that cycle. (Taken
  // over the cycle rather than around the compass update, so that a recovery
  // which undoes an alignment undoes its shift as well. The cycle's own
  // rotation is in that difference too: a fraction of a degree, unless the
  // loop stalled in just that cycle - then the heading that is held ends up
  // off by what the vehicle turned during the stall.)
  {
    static bool haveLastCycle = false;
    static float yawOfLastCycleDegrees = 0.0f;
    static uint32_t yawAlignmentsSeen = 0;
    static uint32_t stateResetsSeen = 0;
    const uint32_t yawAlignments = _extendedKalmanFilter.getDiagnostics().mag_realigns;
    const uint32_t stateResets = _extendedKalmanFilter.getDiagnostics().state_resets;
    const float yawNowDegrees = ekfYawPitchRoll(0, 0);
    if (haveLastCycle && (yawAlignments != yawAlignmentsSeen || stateResets != stateResetsSeen) &&
        _controller != NULL) {
      _controller->shiftYawSetpoint(yawNowDegrees - yawOfLastCycleDegrees);
    }
    // A recovery also means that altitude and vertical velocity are an
    // earlier state's or, at worst, start again from zero: not something to
    // detect a landing from (see the rangefinder update above)
    if (haveLastCycle && stateResets != stateResetsSeen && _controller != NULL) {
      _controller->holdOffLandingDetection(micros(), LANDING_DETECT_HOLDOFF_SECONDS);
    }
    haveLastCycle = true;
    yawOfLastCycleDegrees = yawNowDegrees;
    yawAlignmentsSeen = yawAlignments;
    stateResetsSeen = stateResets;
  }

  _euler = {.yaw = ekfYawPitchRoll(0, 0), .pitch = ekfYawPitchRoll(1, 0), .roll = ekfYawPitchRoll(2, 0)};

  const auto ekfHorizontalPosition = _extendedKalmanFilter.getHorizontalPosition();
  const auto ekfHorizontalVelocity = _extendedKalmanFilter.getHorizontalVelocity();

  _imuValues = {
      .gyroOutput = {gyroscope.z, gyroscope.y,  gyroscope.x},
      .yawPitchRollDegrees = {_euler.yaw,  _euler.pitch, _euler.roll},
      .altitudeMeters = ekfAltitude,
      .verticalVelocityMetersPerSec = ekfVerticalVelocity,
      .horizontalPositionMeters = {ekfHorizontalPosition(0, 0), ekfHorizontalPosition(1, 0)},
      .horizontalVelocityMetersPerSec = {ekfHorizontalVelocity(0, 0), ekfHorizontalVelocity(1, 0)},
  };

  // 5 Hz horizontal-estimate telemetry for the iOS app. Hand-rolled timing:
  // EXECUTE_PERIODIC is a macro, and the struct's commas would be parsed as
  // macro arguments
  static uint64_t lastHorizEstimateTelemMillis = 0;
  const uint64_t nowMillisForHorizTelem = millis();
  if (nowMillisForHorizTelem - lastHorizEstimateTelemMillis >= 200) {
    lastHorizEstimateTelemMillis = nowMillisForHorizTelem;
    const auto &P = _extendedKalmanFilter.getCovariance();
    struct __attribute__((packed)) horiz_estimate_telem_t
    {
      float px;
      float py;
      float vx;
      float vy;
      float posStd;
      float velStd;
    };
    horiz_estimate_telem_t horizPayload;
    horizPayload.px = ekfHorizontalPosition(0, 0);
    horizPayload.py = ekfHorizontalPosition(1, 0);
    horizPayload.vx = ekfHorizontalVelocity(0, 0);
    horizPayload.vy = ekfHorizontalVelocity(1, 0);
    horizPayload.posStd = sqrtf(MAX(P(PN_IDX, PN_IDX), P(PE_IDX, PE_IDX)));
    horizPayload.velStd = sqrtf(MAX(P(VN_IDX, VN_IDX), P(VE_IDX, VE_IDX)));
    _telemetryController->updateTelemetryEvent(
        TelemetryEvent::EKFHorizontalEstimate,
        &horizPayload,
        sizeof(horizPayload));
  }

  _vl53Manager.updatedAttitude(_euler);

  LOG_INFO_PERIODIC_MILLIS(
      1000,
      "EKF ypr = (%.1f, %.1f, %.1f) deg, alt = %.2f m, velz = %.2f m/s",
      _euler.yaw,
      _euler.pitch,
      _euler.roll,
      ekfAltitude,
      ekfVerticalVelocity);

  _computedEuler = true;

  _helper->accelFiltered[0] = accelerometer.x;
  _helper->accelFiltered[1] = accelerometer.y;
  _helper->accelFiltered[2] = accelerometer.z;
  _helper->accelRaw[0] = update.accel_x;
  _helper->accelRaw[1] = update.accel_y;
  _helper->accelRaw[2] = update.accel_z;
  _helper->gyroFiltered[0] = gyroscope.x;
  _helper->gyroFiltered[1] = gyroscope.y;
  _helper->gyroFiltered[2] = gyroscope.z;
  _helper->gyroRaw[0] = update.gyro_x;
  _helper->gyroRaw[1] = update.gyro_y;
  _helper->gyroRaw[2] = update.gyro_z;
  _helper->ypr[0] = _euler.yaw;
  _helper->ypr[1] = _euler.pitch;
  _helper->ypr[2] = _euler.roll;
  _helper->ekfQuaternion[0] = ekfAttitudeQuaternion(0, 0);
  _helper->ekfQuaternion[1] = ekfAttitudeQuaternion(1, 0);
  _helper->ekfQuaternion[2] = ekfAttitudeQuaternion(2, 0);
  _helper->ekfQuaternion[3] = ekfAttitudeQuaternion(3, 0);
  _helper->ekfYawPitchRoll[0] = ekfYawPitchRoll(0, 0);
  _helper->ekfYawPitchRoll[1] = ekfYawPitchRoll(1, 0);
  _helper->ekfYawPitchRoll[2] = ekfYawPitchRoll(2, 0);
  _helper->ekfAltitude = ekfAltitude;
  _helper->ekfVerticalVelocity = ekfVerticalVelocity;

  _imuUpdateCounter++;
  EXECUTE_PERIODIC(1000, {
    _telemetryController->updateTelemetryEvent(TelemetryEvent::IMUUpdateRate, &_imuUpdateCounter, sizeof(uint64_t));
    _telemetryController->updateTelemetryEvent(TelemetryEvent::EKFAltitudeEstimate, &ekfAltitude, sizeof(float));
    _telemetryController->updateTelemetryEvent(
        TelemetryEvent::EKFVerticalVelocityEstimate,
        &ekfVerticalVelocity,
        sizeof(float));
    _imuUpdateCounter = 0;
    // loopTask stack headroom: the 14-state EKF's matrix temporaries are the
    // deepest frames on this task; flag if the margin ever gets thin
    const UBaseType_t stackHighWaterWords = uxTaskGetStackHighWaterMark(nullptr);
    const uint32_t stackHeadroomBytes = (uint32_t)stackHighWaterWords * sizeof(StackType_t);
    if (stackHeadroomBytes < 4096) {
      LOG_WARN("loopTask stack headroom LOW: %lu bytes", (unsigned long)stackHeadroomBytes);
    } else {
      LOG_INFO_PERIODIC_MILLIS(10000, "loopTask stack headroom: %lu bytes", (unsigned long)stackHeadroomBytes);
    }
  });
}

static void _armProcedure(bool arm)
{
  _armed = arm;
  if (_controller != NULL) {
    _controller->setArmed(arm);
  }
}

// --- GPS estimate health + flight mode arbitration ---

// The throttle stick means two different things depending on the active mode,
// so every "is the pilot commanding thrust / are we on the ground" check has
// to be asked mode-aware. In Stabilize the stick IS the thrust command and
// the bottom of its travel means idle. In Alt-Hold / GPS the stick is a climb
// RATE command that rests at center (hover), so stick position says nothing
// about being grounded - the controller's vertical state machine does.

// Has the pilot actively commanded thrust/climb? Latches the flight loop on
// (and only ever transitions the vehicle out of its grounded state); it must
// be answerable from stick input alone, because the controller cannot reach
// its Airborne state until the flight loop is running.
static bool _throttleStickCommandsThrust(void)
{
  if (!_armed) {
    return false;
  }
  if (_activeFlightMode == FlightModeStabilize) {
    return _controllerValues.leftStickInput.y > DIRECT_THROTTLE_ACTIVE_THRESHOLD;
  }
  return normalizeVerticalStickInput(_controllerValues.leftStickInput.y) > TAKEOFF_CLIMB_STICK_THRESHOLD;
}

// Should the motors be held at idle right now? Used after calculateOutputs()
// has run, so the vertical state machine's answer is current.
static bool _throttleDemandIsIdle(void)
{
  if (!_armed) {
    return true;
  }
  if (_activeFlightMode == FlightModeStabilize) {
    return _controllerValues.leftStickInput.y <= DIRECT_THROTTLE_ACTIVE_THRESHOLD;
  }
  return _controller == NULL || _controller->verticalState() == VerticalState::Landed;
}

// Alt-Hold needs a usable altitude/vertical-velocity estimate; GPS mode needs
// that too, since it runs the same vertical loop underneath.
static bool _altitudeEstimateHealthy(void)
{
  return _receivedAltitudeUpdate && std::isfinite(_imuValues.altitudeMeters) &&
         std::isfinite(_imuValues.verticalVelocityMetersPerSec);
}

static const char *_flightModeName(FlightMode mode)
{
  switch (mode) {
    case FlightModeGPS:
      return "GPS";
    case FlightModeAltitudeHold:
      return "Alt-Hold";
    default:
      return "Stabilize";
  }
}

static void _emitFlightModeStatus()
{
  struct __attribute__((packed))
  {
    uint8_t activeMode;
    uint8_t requestedMode;
    uint8_t flags;
    uint8_t consecutiveRejects;
  } payload;
  payload.activeMode = (uint8_t)_activeFlightMode;
  payload.requestedMode = (uint8_t)_requestedFlightMode;
  uint8_t flags = 0;
  if (_estimateHealthy) flags |= FlightModeFlagEstimateHealthy;
  if (_gpsLocalFrame.hasOrigin()) flags |= FlightModeFlagOriginSet;
  if (_lastAcceptedGpsPosUpdateMs != 0 && millis() - _lastAcceptedGpsPosUpdateMs < 1000) {
    flags |= FlightModeFlagGpsFresh;
  }
  if (_gpsVelGateOpen) flags |= FlightModeFlagVelGateOpen;
  if (_altitudeEstimateHealthy()) flags |= FlightModeFlagAltitudeHealthy;
  if (_controller != NULL && _controller->verticalState() == VerticalState::Airborne) {
    flags |= FlightModeFlagVerticalAirborne;
  }
  payload.flags = flags;
  const int rejects = _extendedKalmanFilter.consecutiveGpsRejects();
  payload.consecutiveRejects = (uint8_t)MIN(rejects, 255);
  _telemetryController->updateTelemetryEvent(TelemetryEvent::FlightModeStatus, &payload, sizeof(payload));
}

// Alt-Hold / GPS vertical loop state, at 5 Hz while an assisted mode is
// active. The altitude loops can only be exercised airborne, where serial
// logging is useless - this is the only way to see what the loop is doing.
static void _emitAltitudeHoldState()
{
  if (_activeFlightMode == FlightModeStabilize || _controller == NULL) {
    return;
  }
  struct __attribute__((packed))
  {
    float targetAltitudeMeters;
    float altitudeMeters;
    float climbCommandMetersPerSec;
    float verticalVelocityMetersPerSec;
    float hoverThrottle;
    float baseThrottle;
    uint8_t flags;
  } payload;
  payload.targetAltitudeMeters = (float)_controller->altitudeTargetMeters();
  payload.altitudeMeters = (float)_imuValues.altitudeMeters;
  payload.climbCommandMetersPerSec = (float)_controller->lastClimbCommandMetersPerSec();
  payload.verticalVelocityMetersPerSec = (float)_imuValues.verticalVelocityMetersPerSec;
  payload.hoverThrottle = (float)_controller->hoverThrottle();
  payload.baseThrottle = (float)_controller->lastBaseThrottle();
  uint8_t flags = 0;
  if (_controller->verticalState() == VerticalState::Airborne) flags |= AltitudeHoldFlagAirborne;
  if (_controller->hasAltitudeTarget()) flags |= AltitudeHoldFlagTargetValid;
  if (_controller->landingDetectionHeldOff(micros())) flags |= AltitudeHoldFlagLandingDetectionOff;
  payload.flags = flags;
  _telemetryController->updateTelemetryEvent(TelemetryEvent::AltitudeHoldState, &payload, sizeof(payload));
}

// Runs at ~10 Hz from loop(). Health requires the predicate to hold for 2s
// before granting (no flapping); hard failures demote immediately, soft
// failures after 0.5s. GPS mode is only active while healthy - otherwise the
// vehicle flies Stabilize regardless of the requested mode.
static void _updateFlightModeAndHealth()
{
  const uint32_t nowMs = millis();
  const auto &P = _extendedKalmanFilter.getCovariance();
  const int rejects = _extendedKalmanFilter.consecutiveGpsRejects();
  const bool gpsFresh = _lastAcceptedGpsPosUpdateMs != 0 && (nowMs - _lastAcceptedGpsPosUpdateMs) < 1000;

  const bool healthyRaw = _gpsLocalFrame.hasOrigin() && gpsFresh &&               //
                          P(PN_IDX, PN_IDX) < 25.0f && P(PE_IDX, PE_IDX) < 25.0f  // sigma_pos < 5 m
                          && P(VN_IDX, VN_IDX) < 1.0f && P(VE_IDX, VE_IDX) < 1.0f  // sigma_vel < 1 m/s
                          && rejects < 10;

  const bool gpsVeryStale = _lastAcceptedGpsPosUpdateMs == 0 || (nowMs - _lastAcceptedGpsPosUpdateMs) > 2000;
  const bool hardFail = gpsVeryStale || P(VN_IDX, VN_IDX) > 4.0f || P(VE_IDX, VE_IDX) > 4.0f || rejects >= 20;

  if (!healthyRaw) {
    _healthyRawSinceMs = 0;
  } else if (_healthyRawSinceMs == 0) {
    _healthyRawSinceMs = nowMs;
  }

  if (_estimateHealthy) {
    if (hardFail) {
      _estimateHealthy = false;
      _softFailSinceMs = 0;
      LOG_WARN("GPS estimate UNHEALTHY (hard failure: stale=%d, rejects=%d)", (int)gpsVeryStale, rejects);
    } else if (!healthyRaw) {
      if (_softFailSinceMs == 0) _softFailSinceMs = nowMs;
      if (nowMs - _softFailSinceMs > 500) {
        _estimateHealthy = false;
        _softFailSinceMs = 0;
        LOG_WARN("GPS estimate UNHEALTHY (sustained soft failure)");
      }
    } else {
      _softFailSinceMs = 0;
    }
  } else {
    _softFailSinceMs = 0;
    if (_healthyRawSinceMs != 0 && nowMs - _healthyRawSinceMs > 2000) {
      _estimateHealthy = true;
      LOG_INFO("GPS estimate HEALTHY (sigma_pos %.1f m, sigma_vel %.2f m/s)",
               sqrtf(P(PN_IDX, PN_IDX)),
               sqrtf(P(VN_IDX, VN_IDX)));
    }
  }

  // Mode arbitration, degrading one step at a time rather than dropping
  // straight to Stabilize: GPS -> Alt-Hold keeps the throttle stick's meaning
  // (centered = hold altitude) intact, which matters because the app's stick
  // layout follows the REQUESTED mode.
  const bool altHealthy = _altitudeEstimateHealthy();

  // 1 Hz trace of every arbitration input. The transition log below only fires
  // on a CHANGE, which tells us nothing when the question is why a requested
  // mode is never granted in the first place.
  LOG_INFO_PERIODIC_MILLIS(
      1000,
      "Mode arb: req=%d active=%d | altHealthy=%d (baroSeen=%d alt=%.2f vv=%.2f) gpsHealthy=%d emergency=%d "
      "vertState=%d",
      (int)_requestedFlightMode,
      (int)_activeFlightMode,
      (int)altHealthy,
      (int)_receivedAltitudeUpdate,
      _imuValues.altitudeMeters,
      _imuValues.verticalVelocityMetersPerSec,
      (int)_estimateHealthy,
      (int)_enteredEmergencyMode,
      _controller != NULL ? (int)_controller->verticalState() : -1);

  FlightMode newActive = FlightModeStabilize;
  if (!_enteredEmergencyMode) {
    if (_requestedFlightMode == FlightModeGPS && _estimateHealthy && altHealthy) {
      newActive = FlightModeGPS;
    } else if (_requestedFlightMode != FlightModeStabilize && altHealthy) {
      newActive = FlightModeAltitudeHold;
    }
  }
  if (newActive != _activeFlightMode) {
    _activeFlightMode = newActive;
    LOG_INFO(
        "Flight mode: active=%s (requested=%s, gpsHealthy=%d, altHealthy=%d)",
        _flightModeName(_activeFlightMode),
        _flightModeName(_requestedFlightMode),
        (int)_estimateHealthy,
        (int)altHealthy);
    _bluetoothController.notifyActiveFlightMode(_activeFlightMode);
    _emitFlightModeStatus();  // immediate app notification on any transition
  }
}

static uint64_t _firstStageSetupCompletionTimeMillis = 0;

// Time Synchronization Function
double _currentTimestamp(void)
{
  if (!_hasReceivedTimestamp) {
    return 0.0;  // Or some other indicator of invalid time
  }
  // Calculate elapsed time in seconds since the initial timestamp was received
  double elapsedSeconds = (double)(micros() - _initialMicros) / 1000000.0;
  return _initialTimestampSeconds + elapsedSeconds;
}

// Initial setup
void setup()
{
  esp_log_level_set("rmt", ESP_LOG_DEBUG);
  const unsigned long initializationTime = millis();
  Wire.setClock(400000);
  Wire.begin(18, 17);
  Serial.begin(115200);
  LOG_INFO("BEGAN APP");

  _helper = new DebugHelper();

  // Wait for serial to become available
  while (!Serial);

  LOG_INFO("Initializing bluetooth connection");

  _bluetoothController.setControlsUpdateHandler([&](controls_update_t update) {
    _controllerValues = {
        .leftStickInput = {.x = update.yaw,   .y = update.throttle},
        .rightStickInput = {.x = update.pitch, .y = update.roll    }
    };
  });

  _bluetoothController.setArmStatusUpdateHandler([&](bool armStatus) { _armProcedure(armStatus); });

  _bluetoothController.setResetStatusUpdateHandler([&]() { _resetFlag = true; });
  _bluetoothController.setFlightModeUpdateHandler([&](FlightMode mode) {
    _requestedFlightMode = mode;
    // Arbitration (health gating) happens in _updateFlightModeAndHealth();
    // emit immediately so the app sees requested-vs-active without delay
    _emitFlightModeStatus();
  });

  _bluetoothController.setMotorDebugEnabledUpdateHandler([&](bool motorDebug) { _motorDebugEnabled = motorDebug; });

  _bluetoothController.setMotorDebugUpdateHandler([&](motor_debug_update_t motorDebugUpdate) {
    _motorDebugValues[motorDebugUpdate.motorNum] = motorDebugUpdate.motorWriteValue;
  });

  _bluetoothController.setCalibrationUpdateHandler([&](CalibrationType type, CalibrationResponse response) {
    AsyncController::main.executePossiblySync([type, response]() {
      _handleCalibration(type, response);
      LOG_INFO("Calibration update received: type = %d, response = %d", type, response);
    });
  });

  _bluetoothController.setDebugDataUpdateHandler([&](debug_recording_update_t debugDataUpdate) {
    AsyncController::main.executePossiblySync([debugDataUpdate]() {
      LOG_INFO(
          "Received debug data update: sendDebugData = %d, "
          "recordDebugData = %d",
          debugDataUpdate.sendDebugData,
          debugDataUpdate.recordDebugData);
    });
    _sendDebugData = debugDataUpdate.sendDebugData;
    _recordDebugData = debugDataUpdate.recordDebugData;
    _startedRecordingDebugDataTimeMillis = millis();
  });

  // Set the handler for when we receive a timestamp from the iOS app
  _bluetoothController.setTimeUpdateHandler([&](double timestamp) {
    if (!_hasReceivedTimestamp) {
      _initialTimestampSeconds = timestamp;
      _initialMicros = micros();
      _hasReceivedTimestamp = true;
      LOG_INFO_ASYNC_ON_MAIN("Received initial timestamp from iOS: %.3f", _initialTimestampSeconds);
      LOG_INFO_ASYNC_ON_MAIN("Initial micros: %llu", _initialMicros);
    } else {
      // Optional: handle subsequent time updates for resynchronization
      LOG_INFO_ASYNC_ON_MAIN("Received subsequent timestamp update: %.3f", timestamp);
    }
  });

  // Setup BLE Server
  _bluetoothController.beginBluetooth();

  // Initialize last connected time to current time to prevent immediate
  // emergency mode
  _lastBluetoothConnectedTimeMillis = millis();

  LOG_INFO("Initializing PID preferences");
  _pidPreferences = new PIDPreferences(&_bluetoothController, &_persistentKvStore);
  _bluetoothController.setPIDPreferences(_pidPreferences);

  LOG_INFO("Initializing quadcopter controller");
  initController();

  LOG_INFO("Initializing telemetry controller");
  _telemetryController = new TelemetryController(&_bluetoothController);

  LOG_INFO("Initializing barometric sensor");
  _barometer.begin(
      [](float relativeAltMeters) {
        _receivedAltitudeUpdate = true;
        _baroSampleFresh = true;
        _relativeAltitudeMeters = relativeAltMeters;
        _helper->relativeAltitudeBarometer = _relativeAltitudeMeters;
      },
      _telemetryController,
      0x76,
      &Wire);

  LOG_INFO("Initializing VL53L1X sensor");
  _vl53Manager.begin(
      [&](float distance) {
        if (std::isfinite(distance)) {
          LOG_INFO("VL53L1X distance: %fm", distance);
        }
        _rangefinderSampleFresh = true;
        _heightMetersRangefinderEstimate = distance;
        _helper->relativeAltitudeVL53 = distance;
      },
      _telemetryController,
      0x29 /* i2c bus address */,
      &Wire);

  LOG_INFO("Initializing GPS service");
  _gpsService = new GPSService(GPS_RX_PIN, GPS_TX_PIN, [&](const gps_fix_info_t &fix) {
    // GPS fix callback - called for all GPS updates, even without valid fix
    static uint32_t lastGPSLogMs = 0;
    uint32_t currentMs = millis();

    // Count RMC-commit callbacks so the 1 Hz log proves the 10 Hz rate config
    // took effect (and that per-sentence update flags behave)
    static uint32_t rmcUpdatesInWindow = 0;
    if (fix.velocity_updated) {
      rmcUpdatesInWindow++;
    }

    // 1 Hz bench log: rate + velocity source data for fusion verification
    if (currentMs - lastGPSLogMs > 1000) {
      lastGPSLogMs = currentMs;
      if (fix.position_valid) {
        LOG_INFO(
            "GPS Fix: Lat=%.6f, Lon=%.6f, Alt=%.1fm, Sats=%d, HDOP=%.1f, speed=%.2fm/s, course=%.1fdeg, rmc/s=%u",
            fix.latitude,
            fix.longitude,
            fix.altitude,
            fix.satellites,
            fix.hdop,
            fix.speed,
            fix.course,
            (unsigned)rmcUpdatesInWindow);
      } else {
        LOG_INFO(
            "GPS Status: No fix, Sats=%d, HDOP=%.1f, rmc/s=%u",
            fix.satellites,
            fix.hdop,
            (unsigned)rmcUpdatesInWindow);
      }
      rmcUpdatesInWindow = 0;
    }

    // GPS -> EKF fusion staging. Only RMC-commit fixes (velocity_updated)
    // are staged: RMC and GGA both fire this callback each epoch, and fusing
    // both would double-count the same position measurement.
    if (fix.velocity_updated && fix.position_valid) {
      if (!_gpsLocalFrame.hasOrigin()) {
        if (fix.hdop <= GPS_ORIGIN_MAX_HDOP && fix.satellites >= GPS_ORIGIN_MIN_SATS) {
          // Session origin: captured ONCE - re-capturing later would teleport
          // the estimate underneath a position-hold controller
          _gpsLocalFrame.setOrigin(fix.latitude, fix.longitude);
          _extendedKalmanFilter.resetHorizontalStates();
          LOG_INFO(
              "GPS origin captured: %.6f, %.6f (HDOP %.1f, %d sats)",
              fix.latitude,
              fix.longitude,
              fix.hdop,
              fix.satellites);
        }
      } else {
        _gpsLocalFrame.positionWorld(fix.latitude, fix.longitude, _gpsFusionX, _gpsFusionY);
        _gpsLocalFrame.velocityWorld(fix.speed, fix.course, _gpsFusionVX, _gpsFusionVY);
        _gpsFusionHdop = fix.hdop;
        _gpsFusionSpeed = fix.speed;
        _gpsFusionSampleFresh = true;

        // Frame-alignment cross-check: while moving, the angle between the
        // converted GPS velocity and the EKF velocity estimates any residual
        // WORLD_FRAME_YAW_OFFSET_DEG error (see Constants.h calibration)
        if (fix.speed > 1.5f) {
          auto vEst = _extendedKalmanFilter.getHorizontalVelocity();
          const float dot = _gpsFusionVX * vEst(0, 0) + _gpsFusionVY * vEst(1, 0);
          const float cross = _gpsFusionVX * vEst(1, 0) - _gpsFusionVY * vEst(0, 0);
          const float angleDeg = atan2f(cross, dot) * (180.0f / (float)M_PI);
          static float angleEma = 0.0f;
          angleEma += 0.1f * (angleDeg - angleEma);
          LOG_INFO_PERIODIC_MILLIS(
              2000,
              "Frame cross-check: GPS-vs-EKF velocity angle %.1f deg (ema %.1f)",
              angleDeg,
              angleEma);
          if (fabsf(angleEma) > 20.0f) {
            LOG_WARN_PERIODIC_MILLIS(
                5000,
                "World-frame misalignment suspected (ema %.1f deg) - re-run the yaw calibration in Constants.h",
                angleEma);
          }
        }
      }
    }

    // Always send telemetry data - this allows iOS app to show GPS status
    // even when there's no valid position fix
    gps_telem_event_t telemData = _gpsService->getTelemetryData();
    _telemetryController->updateTelemetryEvent(TelemetryEvent::GPSFixData, &telemData, sizeof(gps_telem_event_t));
  });
  // Forward EPO upload progress to the iOS app (drives the QEPO status UI)
  _gpsService->setEPOStatusCallback([](uint8_t status, uint8_t ackedRecords, uint8_t totalRecords) {
    struct __attribute__((packed))
    {
      uint8_t status;
      uint8_t ackedRecords;
      uint8_t totalRecords;
    } payload = {status, ackedRecords, totalRecords};
    _telemetryController->updateTelemetryEvent(TelemetryEvent::EPOUploadStatus, &payload, sizeof(payload));
  });

  if (!_gpsService->begin()) {
    LOG_ERROR("GPS init failed - see preceding GPS logs for the wiring-vs-baud diagnosis");
  }

  LOG_INFO("Initializing GPS quick startup controller");
  _gpsQuickStartupController = new GPSQuickStartupController(&_bluetoothController, _gpsService);

  LOG_INFO("Initializing battery controller");
  _batteryController = new BatteryController(_telemetryController, _helper);

  LOG_INFO("Configuring magnetometer");
  _configureMagnetometer();
  LOG_INFO("Successfully initialized magnetometer");

  LOG_INFO("Initializing magnetometer calibrator");
  _setupMagnetometerCalibrator();

  LOG_INFO("Initializing magnetometer motors compensation handler");
  _motorMagCompensationHandler = new MotorMagCompensationHandler(&_persistentKvStore);

  LOG_INFO("Initializing IMU");
  bool setupSuccess = false;
  _imu = new IMU(
      SPI0_CS_PIN,
      SPI0_MISO_PIN,
      SPI0_MOSI_PIN,
      SPI0_SCLK_PIN,
      IMU_INT_PIN,
      [](imu_update_t update) { _receivedIMUUpdate(update); },
      &_persistentKvStore,
      &setupSuccess);

  if (!setupSuccess) {
    LOG_ERROR("IMU Setup Failure");
  } else {
    LOG_INFO("Successfully set up IMU");
  }

  while (!setupSuccess) {
  };

  LOG_INFO("Initializing Arming Signal LED");
  _updateLED(0, 255, 0);

  LOG_INFO("SETUP FIRST STAGE COMPLETE AFTER %lu ms", millis() - initializationTime);

  _firstStageSetupCompletionTimeMillis = millis();
}

static void uploadDebugData()
{
  DebugDataManager manager = _helper->dataManager;
  uint8_t *data = manager.data;
  uint64_t dataSize = manager.numSamples * DEBUG_PACKET_SIZE;
  _bluetoothController.uploadDebugData(data, dataSize);
}

static void sendTelemData()
{
  _telemetryController->updateTelemetryEvent(
      TelemetryEvent::MotorValues,
      _previousMotorOutputs.data(),
      NUM_MOTORS * sizeof(float));

  if (_computedEuler) {
    _telemetryController->updateTelemetryEvent(TelemetryEvent::EulerYawPitchRoll, &_euler, sizeof(float) * 3);
  }

  multi_heap_info_t info;
  heap_caps_get_info(&info, MALLOC_CAP_8BIT);
  _memory_usage_telemetry_packet_t memoryStats = {
      .freeHeap = info.total_free_bytes,
      .minFreeHeap = info.minimum_free_bytes,
      .totalHeapSize = heap_caps_get_total_size(MALLOC_CAP_8BIT),
  };
  _telemetryController->updateTelemetryEvent(
      TelemetryEvent::MemoryStats,
      &memoryStats,
      sizeof(_memory_usage_telemetry_packet_t));
}

static void updateClientTelemetryIfNeeded()
{
  if (!_bluetoothController.isConnected) {
    return;
  }

  EXECUTE_PERIODIC(TELEM_UPDATE_INTERVAL_MILLIS, { sendTelemData(); });
}

static uint64_t _loopCounter = 1;

#define FIRST_STAGE_ARM_LED_BLINK_INTERVAL_MILLIS 100

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static constexpr uint32_t _kPulsePeriodMs = 2000;
static constexpr uint8_t _kMaxWhiteBrightness = 255;  // Use less than 255 if full brightness is too intense
static constexpr uint8_t _kMinWhiteBrightness = 5;
static constexpr float _kBrightnessRange = (float)_kMaxWhiteBrightness - (float)_kMinWhiteBrightness;
static constexpr float _kBrightnessScale = _kBrightnessRange / 2.0f;
static constexpr float _kBrightnessMidpoint = (float)_kMinWhiteBrightness + _kBrightnessScale;
static constexpr float _kRadsPerMs = (2.0f * M_PI) / (float)_kPulsePeriodMs;
static bool _previousQuickGyroCalibrationState = false;
// How many milliseconds after startup should we wait before we allow gyro quick
// calibration to occur
static constexpr uint64_t _kMinMillisAfterFirstStage = 2000;

// If quick gyro calibration is in progress and the user moves the device,
// we will cancel the calibration and blink the LED red to signify that
// the calibration was interrupted
static constexpr uint64_t _quickGyroCalibrationInterruptedLEDFlashIntervalMillis = 100;
static constexpr uint64_t _quickGyroCalibrationInterruptedLEDFlashDurationMillis = 2000;
static uint64_t _quickGyroCalibrationInterruptedTimeMillis = INT64_MIN;
static uint64_t _quickGyroCalibrationInterruptedLEDUpdateTimeMillis = 0;
static bool _quickGyroCalibrationInterruptionLEDState = false;

static void _handleFirstStagePreCalibrationIfNeeded(void)
{
  const uint64_t currentMillis = millis();
  // If we already completed quick calibration, there's no need to proceed any
  // further
  if (_imu->completedQuickCalibration) {
    if (!_previousQuickGyroCalibrationState) {
      _previousQuickGyroCalibrationState = true;
      LOG_INFO("Completed quick gyro calibration");

      // show green LED
      _ledController.showRGB(0, 255, 0);
      // Give the LED a bit of time to display the color
      AsyncController::main.executeAfter(10, []() {
        _ledController.disconnectRMT();
        // Since the first ESC shares the RMT channel with the RGB LED, time to
        // set up the motors now
        _setupMotors();
        _updateArmStatus();
      });
    }
    return;
  }

  // If this code passes it means the quick calibration was interrupted,
  // we should flash the LED red to let the user know
  if (currentMillis - _quickGyroCalibrationInterruptedTimeMillis <
      _quickGyroCalibrationInterruptedLEDFlashDurationMillis) {
    if (currentMillis - _quickGyroCalibrationInterruptedLEDUpdateTimeMillis >
        _quickGyroCalibrationInterruptedLEDFlashIntervalMillis) {
      _quickGyroCalibrationInterruptedLEDUpdateTimeMillis = currentMillis;
      _ledController.showRGB(_quickGyroCalibrationInterruptionLEDState ? 255 : 20, 0, 0);
      _quickGyroCalibrationInterruptionLEDState = !_quickGyroCalibrationInterruptionLEDState;
    }
    return;
  }

  /*
    If this check passes, it means that several conditions have been met and we
    can proceed with a 'quick gyro calibration':
      1. The device has been stationary
      2. The device is upright
      3. It has been at least _kMinMillisAfterFirstStage since the first stage
    setup completed
      4. The quick gyro calibration is not already in progress
  */
  if (!_imu->isQuickGyroCalibrationInProgress && !_motionDetector.isInMotion && _motionDetector.isUpright &&
      _receivedFirstImuUpdate && _firstStageSetupCompletionTimeMillis > _kMinMillisAfterFirstStage) {
    _imu->beginQuickGyroCalibration();
    LOG_INFO("Beginning quick gyro calibration");
  }  // check if we need to cancel an ongoing quick calib due to device movement
  else if (_imu->isQuickGyroCalibrationInProgress && (_motionDetector.isInMotion || !_motionDetector.isUpright)) {
    LOG_WARN("Quick gyro calibration interrupted");
    _imu->cancelQuickGyroCalibration();
    _quickGyroCalibrationInterruptedTimeMillis = currentMillis;
  } else {
    // While we are waiting for quick gyro calibration - gently flash the white
    // LED
    const float whiteValue = _kBrightnessMidpoint + (sinf((float)currentMillis * _kRadsPerMs) * _kBrightnessScale);
    // Keep within the min and max brightness range
    const float clampedwhiteValue = std::clamp(whiteValue, (float)_kMinWhiteBrightness, (float)_kMaxWhiteBrightness);
    _ledController.showRGB(clampedwhiteValue, clampedwhiteValue, clampedwhiteValue);
  }
}

// Coarse stage reported to the app via DeviceStatusUpdate telemetry
static uint8_t _currentDeviceStatus(void)
{
  if (_enteredEmergencyMode) {
    return DeviceStatusEmergency;
  }
  if (_speedControllers.size() > 0) {
    return DeviceStatusReady;
  }
  if (millis() - _quickGyroCalibrationInterruptedTimeMillis < _quickGyroCalibrationInterruptedLEDFlashDurationMillis) {
    return DeviceStatusCalibrationInterrupted;
  }
  if (_imu->isQuickGyroCalibrationInProgress) {
    return DeviceStatusGyroCalibrating;
  }
  if (_imu->completedQuickCalibration) {
    // Motor attach runs ~10ms after calibration completes via async callback
    return DeviceStatusReady;
  }
  return DeviceStatusWaitingForStillness;
}

void loop()
{
  TIMERG0.wdtwprotect.val = 0x50D83AA1;
  TIMERG0.wdtfeed.val = 1;
  TIMERG0.wdtwprotect.val = 0;
  uint64_t timestampMillis = millis();
  if (_bluetoothController.isProcessingBluetoothTransaction) {
    return;
  }

  _loopCounter++;
  EXECUTE_PERIODIC(1000, {
    _telemetryController->updateTelemetryEvent(TelemetryEvent::LoopUpdateRate, &_loopCounter, sizeof(uint64_t));
    _loopCounter = 0;
  });

  // Report the flight controller's coarse stage: immediately on change, and
  // re-sent every second so a client that connects late still gets it
  static uint8_t _lastSentDeviceStatus = 0xFF;
  static uint64_t _lastDeviceStatusEmitMillis = 0;
  uint8_t deviceStatus = _currentDeviceStatus();
  if (deviceStatus != _lastSentDeviceStatus || timestampMillis - _lastDeviceStatusEmitMillis > 1000) {
    _lastSentDeviceStatus = deviceStatus;
    _lastDeviceStatusEmitMillis = timestampMillis;
    _telemetryController->updateTelemetryEvent(TelemetryEvent::DeviceStatusUpdate, &deviceStatus, sizeof(deviceStatus));
  }

  // GPS-estimate health + flight-mode arbitration at ~10 Hz, status telemetry
  // refresh at 1 Hz (transitions also emit immediately)
  EXECUTE_PERIODIC(100, { _updateFlightModeAndHealth(); });
  EXECUTE_PERIODIC(1000, { _emitFlightModeStatus(); });
  EXECUTE_PERIODIC(200, { _emitAltitudeHoldState(); });
  EXECUTE_PERIODIC(1000, { _emitEkfHealthStatus(); });

  _telemetryController->loopHandler();
  _compass->loopHandler();
  _bluetoothController.loopHandler();
  _batteryController->loopHandler();
  _barometer.loopHandler();
  _vl53Manager.loopHandler();

  EXECUTE_PERIODIC(2000, {
    if (_hasReceivedTimestamp) {
      LOG_INFO("Current estimated timestamp: %.3f", _currentTimestamp());
    } else {
      LOG_INFO("Waiting for initial timestamp from iOS app...");
    }
  });

  if (_gpsService) {
    _gpsService->loopHandler();

    // Periodic GPS status check
    static uint32_t lastGPSStatusCheckMs = 0;
    uint32_t currentMs = millis();
    if (currentMs - lastGPSStatusCheckMs > 10000) {  // Check every 10 seconds
      lastGPSStatusCheckMs = currentMs;

      if (!_gpsService->isConnected()) {
        LOG_ERROR(
            "GPS not connected! Time since last data: %lu ms",
            (unsigned long)_gpsService->getTimeSinceLastData());
      } else if (!_gpsService->hasValidFix()) {
        LOG_WARN("GPS connected but no valid fix. Satellites: %d", _gpsService->getSatelliteCount());
      }
    }
  }

  _handleFirstStagePreCalibrationIfNeeded();

  if (_receivedAltitudeUpdate) {
    LOG_INFO_PERIODIC_MILLIS(1000, "Altitude: %fm", _relativeAltitudeMeters);
  }

  if (_armed != _previousArmStatus) {
    LOG_INFO("Updating arm LED");
    _updateArmStatus();
    LOG_INFO("Updated arm LED");
    _previousArmStatus = _armed;
    LOG_INFO("Updated previous arm status");
  }

  if (_sendDebugData) {
    LOG_INFO("Beginning debug data transmission");
    _sendDebugData = false;
    uploadDebugData();
    LOG_INFO("Completed debug data transmission");
    return;
  }

  if (_resetFlag) {
    LOG_INFO("Resetting");
    _resetFlag = false;
    initController();
  }

  updateClientTelemetryIfNeeded();

  if (!_startMonitoringPid && _throttleStickCommandsThrust()) {
    _startMonitoringPid = true;
  }

  _imu->loopHandler();

  if (_motorDebugEnabled) {
    LOG_INFO_PERIODIC_MILLIS(1000, "Motor debug mode enabled");
    motor_outputs_t motors = {_motorDebugValues[0], _motorDebugValues[1], _motorDebugValues[2], _motorDebugValues[3]};
    updateMotors(motors);
    if (_recordDebugData) {
      _helper->saveValues(micros());
    }
    return;
  }

  if (!_receivedFirstImuUpdate || !_receivedMagUpdate) {
    // Wait until we have both an IMU and magnetometer read before
    // proceeding
    return;
  }

  if (!_startMonitoringPid) {
    // The flight controller does not run until the first throttle input
    // above 20 arrives — make that wait (and the live stick value) visible
    LOG_INFO_PERIODIC_MILLIS(
        2000,
        "Flight loop waiting for throttle input (left stick y = %.1f)",
        _controllerValues.leftStickInput.y);
    if (_recordDebugData) {
      _helper->saveValues(micros());
    }
    return;
  }

  // Check Bluetooth connection status and update last connected time
  if (_bluetoothController.isConnected) {
    _lastBluetoothConnectedTimeMillis = millis();
  } else if (
      _armed && !_enteredEmergencyMode &&
      (millis() - _lastBluetoothConnectedTimeMillis) > _bluetoothDisconnectEmergencyTimeoutMillis) {
    // Bluetooth has been disconnected for too long while armed - enter
    // emergency mode
    _enteredEmergencyMode = true;
    _armProcedure(false);
    _updateArmStatus();
    LOG_ERROR("ENTERED EMERGENCY MODE due to Bluetooth disconnection timeout");
  }

#ifdef ENABLE_EMERGENCY_MODE
  // Check if we need to enter into emergency mode
  if (!_enteredEmergencyMode && (fabs(_euler.pitch) > 80.0f || fabs(_euler.roll) > 80.0f)) {
    // The drone has entered into an unacceptable orientation - this kills
    // the motors
    _enteredEmergencyMode = true;
    _armProcedure(false);
    _updateArmStatus();
    LOG_ERROR("ENTERED EMERGENCY MODE, killing motors: pitch = %f, roll = %f", _euler.pitch, _euler.roll);
  }
#endif

  if (_enteredEmergencyMode) {
    if (_recordDebugData) {
      _helper->saveValues(micros());
    }
    motor_outputs_t motors = {1000.0f, 1000.0f, 1000.0f, 1000.0f};
    updateMotors(motors);

    // Flash LED orange to indicate we entered into emergency mode
    static bool lightOn = false;
    EXECUTE_PERIODIC(100, {
      if (!lightOn) {
        _updateLED(255, 165, 0);
      } else {
        _updateLED(0, 0, 0);
      }
      lightOn = !lightOn;
    });
    return;
  }

  // Fresh PID state at every liftoff: error integrated while sitting on the
  // ground (or garbage from a stale yaw setpoint) would otherwise kick the
  // vehicle sideways the moment it becomes airborne.
  //
  // Stabilize only. In the assisted modes the equivalent reset is owned by the
  // controller's Landed -> Airborne transition: calling reset() from out here
  // would drive the vertical state back to Landed and undo the very takeoff
  // that triggered it.
  static bool throttleActive = false;
  const bool throttleNowActive = _controllerValues.leftStickInput.y > DIRECT_THROTTLE_ACTIVE_THRESHOLD;
  if (throttleNowActive && !throttleActive && _activeFlightMode == FlightModeStabilize) {
    LOG_INFO("Throttle activated - resetting flight PID state");
    _controller->reset();
  }
  throttleActive = throttleNowActive;

  static bool beganRun = false;
  if (!beganRun && !_throttleStickCommandsThrust()) {
    if (_recordDebugData) {
      _helper->saveValues(micros());
    }
    return;
  } else if (!beganRun) {
    beganRun = true;
  }

  motor_outputs_t outputs =
      _controller->calculateOutputs(
          _pidPreferences->gains,
          _imuValues,
          _controllerValues,
          micros(),
          _recordDebugData,
          _activeFlightMode);

  _previousMotorOutputs = outputs;

  if (_throttleDemandIsIdle()) {
    motor_outputs_t motors = {1000.0f, 1000.0f, 1000.0f, 1000.0f};
    updateMotors(motors);
  } else {
    // Update motors only at 300hz
    static unsigned long lastMotorUpdateMillis = 0;
    if (timestampMillis - lastMotorUpdateMillis >= 3) {
      lastMotorUpdateMillis = timestampMillis;
      updateMotors(outputs);
    }
  }
  _setMotorOutputs = true;

  if (_recordDebugData) {
    _helper->saveValues(micros());
  }

  if (_recordDebugData && !_recordDebugDataLEDStateChanged &&
      timestampMillis - _startedRecordingDebugDataTimeMillis < RECORD_DEBUG_DATA_LED_FLASH_INTERVAL_MILLIS) {
    // Switch LED to emit blue light
    _recordDebugDataLEDStateChanged = true;
    _updateLED(0, 0, 254);
    LOG_INFO("Flashing LED blue");
  } else if (
      _recordDebugData && _recordDebugDataLEDStateChanged &&
      timestampMillis - _startedRecordingDebugDataTimeMillis > RECORD_DEBUG_DATA_LED_FLASH_INTERVAL_MILLIS) {
    // Switch LED back to emit red light
    _updateLED(254, 0, 0);
    _recordDebugDataLEDStateChanged = false;
    LOG_INFO("Switched LED back to red");
  }
}

#endif  // MATLAB_SIM
