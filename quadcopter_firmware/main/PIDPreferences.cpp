#include "PIDPreferences.h"

#ifndef MATLAB_SIM

#include <AsyncController.h>
#include <Logger.h>

#include "BLEController.h"
#include "PersistentKeyValueStore.h"
#include "PersistentKeysCommon.h"

static quadcopter_config_t _defaultGains = {
    .angleGains =
        {{// yaw
          .kP = 2.0f,
          .kI = 0.01f,
          .kD = 0.0f},
                     {// pitch
          .kP = 3.0f,
          .kI = 0.02f,
          .kD = 0.01f},
                     {// roll
          .kP = 3.0f,
          .kI = 0.02f,
          .kD = 0.01f}},
    .rateGains =
        {{// yaw
          .kP = 2.1f,
          .kI = 0.01f,
          .kD = 0.0005f},
                     {// pitch
          .kP = 4.0f,
          .kI = 0.02f,
          .kD = 0.01f},
                     {// roll
          .kP = 4.0f,
          .kI = 0.02f,
          .kD = 0.01f}},
    .verticalVelocityGains =
        {
                     .kP = 8.0f,
                     .kI = 0.10f,
                     .kD = 2.0f,
                     },
 // GPS-mode outer loops (velocity PI -> m/s^2, position P -> m/s)
    .horizontalVelocityGains =
        {
                     .kP = 1.5f,
                     .kI = 0.4f,
                     .kD = 0.05f,
                     },
    .positionGains =
        {
                     .kP = 0.9f,
                     .kI = 0.0f,
                     .kD = 0.0f,
                     },
 // Assisted-mode vertical loops (Alt-Hold + GPS).
  // altitudeRate: m/s error -> throttle counts on the 0-255 scale, so kP is
  // "throttle counts per m/s of climb-rate error" and hover sits near 93.
  // kP=20 is roughly right on physics: thrust ~ throttle^2, so +9 counts off a
  // 93 hover is ~2 m/s^2, which arrests a 0.5 m/s sink in a quarter second.
  // kD is deliberately ZERO - this is already a velocity loop, so a derivative
  // term differentiates to acceleration and mostly amplifies airframe
  // vibration straight into the motors.
  // altitude: m error -> m/s climb command, clamped to MAX_CLIMB_RATE_M_S.
    .altitudeRateGains =
        {
                     .kP = 20.0f,
                     .kI = 10.0f,
                     .kD = 0.0f,
                     },
    .altitudeGains = {
                     .kP = 1.0f,
                     .kI = 0.0f,
                     .kD = 0.0f,
                     }
};

PIDPreferences::PIDPreferences(BLEController *controller, PersistentKeyValueStore *kvStore)
{
  this->_kvStore = kvStore;
  this->gains = _initializeGains();

  controller->setPIDConstantsUpdateHandler(
      [this](ControlAxis axis, PIDType type, gains_t gains) { this->_updateGains(axis, type, gains); });
}

const std::string _getAxisKey(ControlAxis axis)
{
  switch (axis) {
    case ControlAxis::Yaw:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "YAW";
    case ControlAxis::Pitch:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "PITCH";
    case ControlAxis::Roll:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "ROLL";
    case ControlAxis::Vertical:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "VERT";
    case ControlAxis::Horizontal:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "HORIZ";
    case ControlAxis::Altitude:
      return PersistentKeysCommon::PID_CONSTANTS_PREFIX + "ALT";
    default:
      LOG_ERROR("Invalid axis\n");
      abort();
  }
}

void PIDPreferences::_updateGains(ControlAxis axis, PIDType type, gains_t gains)
{
  LOG_INFO("Updating gains, axis = %i, type = %i, kP = %f", axis, type, gains.kP);
  switch (type) {
    case PIDType::Angle:
      this->gains.angleGains[(int)axis] = gains;
      break;
    case PIDType::Rate:
      this->gains.rateGains[(int)axis] = gains;
      break;
    case PIDType::VerticalVelocity:
      this->gains.verticalVelocityGains = gains;
      break;
    case PIDType::HorizontalVelocity:
      this->gains.horizontalVelocityGains = gains;
      break;
    case PIDType::Position:
      this->gains.positionGains = gains;
      break;
    case PIDType::AltitudeRate:
      this->gains.altitudeRateGains = gains;
      break;
    case PIDType::AltitudePosition:
      this->gains.altitudeGains = gains;
      break;
  }
  if (axis == ControlAxis::Altitude) {
    // Both assisted vertical loops persist under one key: rate P,I,D +
    // altitude P,I,D
    std::vector<float> newGains = {
        (float)this->gains.altitudeRateGains.kP,
        (float)this->gains.altitudeRateGains.kI,
        (float)this->gains.altitudeRateGains.kD,
        (float)this->gains.altitudeGains.kP,
        (float)this->gains.altitudeGains.kI,
        (float)this->gains.altitudeGains.kD,
    };
    _kvStore->setValue(_getAxisKey(axis), newGains);
  } else if (axis == ControlAxis::Horizontal) {
    // Both horizontal loops persist under one key: velocity P,I,D + position P,I,D
    std::vector<float> newGains = {
        (float)this->gains.horizontalVelocityGains.kP,
        (float)this->gains.horizontalVelocityGains.kI,
        (float)this->gains.horizontalVelocityGains.kD,
        (float)this->gains.positionGains.kP,
        (float)this->gains.positionGains.kI,
        (float)this->gains.positionGains.kD,
    };
    _kvStore->setValue(_getAxisKey(axis), newGains);
  } else if (axis != ControlAxis::Vertical) {
    std::vector<float> newGains = {
        (float)this->gains.angleGains[(int)axis].kP,
        (float)this->gains.angleGains[(int)axis].kI,
        (float)this->gains.angleGains[(int)axis].kD,
        (float)this->gains.rateGains[(int)axis].kP,
        (float)this->gains.rateGains[(int)axis].kI,
        (float)this->gains.rateGains[(int)axis].kD,
    };
    _kvStore->setValue(_getAxisKey(axis), newGains);
  } else {
    std::vector<float> newGains = {
        (float)this->gains.verticalVelocityGains.kP,
        (float)this->gains.verticalVelocityGains.kI,
        (float)this->gains.verticalVelocityGains.kD,
    };
    _kvStore->setValue(_getAxisKey(axis), newGains);
  }
}

quadcopter_config_t PIDPreferences::_initializeGains()
{
  // Start with the default configuration
  quadcopter_config_t config = _defaultGains;

  // Check if KeyValue store is available
  if (!_kvStore) {
    LOG_ERROR("KeyValue store is null, cannot load PID gains. Using defaults.");
    return config;  // Returns default gains
  }

  LOG_INFO("Loading PID gains from persistent storage...");

  // --- Try to load Yaw gains ---
  const std::string yawKey = _getAxisKey(ControlAxis::Yaw);
  if (_kvStore->hasValueForKey(yawKey)) {
    const std::vector<float> yawGains =
        _kvStore->getValue<float>(yawKey, 6);  // Expect 6 floats (angle P,I,D, rate P,I,D)
    if (yawGains.size() == 6) {
      config.angleGains[0] = {.kP = yawGains[0], .kI = yawGains[1], .kD = yawGains[2]};  // Index 0 assumed Yaw
      config.rateGains[0] = {.kP = yawGains[3], .kI = yawGains[4], .kD = yawGains[5]};   // Index 0 assumed Yaw
      LOG_INFO("Loaded custom Yaw PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Yaw PID gains found in KV store (size %zu, expected 6), using defaults for Yaw.",
          yawGains.size());
      // No action needed, config already holds defaults for Yaw
    }
  } else {
    LOG_WARN("No Yaw PID gains found in KV store, using defaults for Yaw.");
    // No action needed, config already holds defaults for Yaw
  }

  // --- Try to load Pitch gains ---
  const std::string pitchKey = _getAxisKey(ControlAxis::Pitch);
  if (_kvStore->hasValueForKey(pitchKey)) {
    const std::vector<float> pitchGains = _kvStore->getValue<float>(pitchKey, 6);  // Expect 6 floats
    if (pitchGains.size() == 6) {
      config.angleGains[1] = {.kP = pitchGains[0], .kI = pitchGains[1], .kD = pitchGains[2]};  // Index 1 assumed Pitch
      config.rateGains[1] = {.kP = pitchGains[3], .kI = pitchGains[4], .kD = pitchGains[5]};   // Index 1 assumed Pitch
      LOG_INFO("Loaded custom Pitch PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Pitch PID gains found in KV store (size %zu, expected 6), using defaults for Pitch.",
          pitchGains.size());
      // No action needed, config already holds defaults for Pitch
    }
  } else {
    LOG_WARN("No Pitch PID gains found in KV store, using defaults for Pitch.");
    // No action needed, config already holds defaults for Pitch
  }

  // --- Try to load Roll gains ---
  const std::string rollKey = _getAxisKey(ControlAxis::Roll);
  if (_kvStore->hasValueForKey(rollKey)) {
    const std::vector<float> rollGains = _kvStore->getValue<float>(rollKey, 6);  // Expect 6 floats
    if (rollGains.size() == 6) {
      config.angleGains[2] = {.kP = rollGains[0], .kI = rollGains[1], .kD = rollGains[2]};  // Index 2 assumed Roll
      config.rateGains[2] = {.kP = rollGains[3], .kI = rollGains[4], .kD = rollGains[5]};   // Index 2 assumed Roll
      LOG_INFO("Loaded custom Roll PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Roll PID gains found in KV store (size %zu, expected 6), using defaults for Roll.",
          rollGains.size());
      // No action needed, config already holds defaults for Roll
    }
  } else {
    LOG_WARN("No Roll PID gains found in KV store, using defaults for Roll.");
    // No action needed, config already holds defaults for Roll
  }

  // --- Try to load Vertical gains ---
  const std::string verticalKey = _getAxisKey(ControlAxis::Vertical);
  if (_kvStore->hasValueForKey(verticalKey)) {
    const std::vector<float> verticalGains = _kvStore->getValue<float>(verticalKey, 3);  // Expect 3 floats (P,I,D)
    if (verticalGains.size() == 3) {
      config.verticalVelocityGains = {.kP = verticalGains[0], .kI = verticalGains[1], .kD = verticalGains[2]};
      LOG_INFO("Loaded custom Vertical PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Vertical PID gains found in KV store (size %zu, expected 3), using defaults for Vertical.",
          verticalGains.size());
      // No action needed, config already holds defaults for Vertical
    }
  } else {
    LOG_WARN("No Vertical PID gains found in KV store, using defaults for Vertical.");
    // No action needed, config already holds defaults for Vertical
  }

  // --- Try to load Horizontal (GPS-mode outer loop) gains ---
  const std::string horizKey = _getAxisKey(ControlAxis::Horizontal);
  if (_kvStore->hasValueForKey(horizKey)) {
    const std::vector<float> horizGains =
        _kvStore->getValue<float>(horizKey, 6);  // velocity P,I,D + position P,I,D
    if (horizGains.size() == 6) {
      config.horizontalVelocityGains = {.kP = horizGains[0], .kI = horizGains[1], .kD = horizGains[2]};
      config.positionGains = {.kP = horizGains[3], .kI = horizGains[4], .kD = horizGains[5]};
      LOG_INFO("Loaded custom Horizontal PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Horizontal PID gains found in KV store (size %zu, expected 6), using defaults for Horizontal.",
          horizGains.size());
    }
  } else {
    LOG_WARN("No Horizontal PID gains found in KV store, using defaults for Horizontal.");
  }

  // --- Try to load Altitude (Alt-Hold / GPS vertical loop) gains ---
  const std::string altKey = _getAxisKey(ControlAxis::Altitude);
  if (_kvStore->hasValueForKey(altKey)) {
    const std::vector<float> altGains = _kvStore->getValue<float>(altKey, 6);  // rate P,I,D + altitude P,I,D
    if (altGains.size() == 6) {
      config.altitudeRateGains = {.kP = altGains[0], .kI = altGains[1], .kD = altGains[2]};
      config.altitudeGains = {.kP = altGains[3], .kI = altGains[4], .kD = altGains[5]};
      LOG_INFO("Loaded custom Altitude PID gains from KV store.");
    } else {
      LOG_ERROR(
          "Invalid Altitude PID gains found in KV store (size %zu, expected 6), using defaults for Altitude.",
          altGains.size());
    }
  } else {
    LOG_WARN("No Altitude PID gains found in KV store, using defaults for Altitude.");
  }

  // Return the config, which contains defaults potentially overwritten by loaded values
  return config;
}

std::vector<uint8_t> PIDPreferences::serializeGains() const
{
  // Serialize all PID gains in the following order:
  // - angleGains: yaw(P,I,D), pitch(P,I,D), roll(P,I,D) = 9 floats
  // - rateGains: yaw(P,I,D), pitch(P,I,D), roll(P,I,D) = 9 floats
  // - verticalVelocityGains: (P,I,D) = 3 floats
  // - horizontalVelocityGains: (P,I,D) = 3 floats
  // - positionGains: (P,I,D) = 3 floats
  // - altitudeRateGains: (P,I,D) = 3 floats
  // - altitudeGains: (P,I,D) = 3 floats
  // Total: 33 floats = 132 bytes (iOS deserializer must match)

  std::vector<uint8_t> data;
  data.reserve(33 * sizeof(float));

  // Helper lambda to append a float as bytes
  auto appendFloat = [&data](float value) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&value);
    data.insert(data.end(), bytes, bytes + sizeof(float));
  };

  // Serialize angleGains (indices: 0=yaw, 1=pitch, 2=roll)
  for (int i = 0; i < 3; i++) {
    appendFloat(gains.angleGains[i].kP);
    appendFloat(gains.angleGains[i].kI);
    appendFloat(gains.angleGains[i].kD);
  }

  // Serialize rateGains (indices: 0=yaw, 1=pitch, 2=roll)
  for (int i = 0; i < 3; i++) {
    appendFloat(gains.rateGains[i].kP);
    appendFloat(gains.rateGains[i].kI);
    appendFloat(gains.rateGains[i].kD);
  }

  // Serialize verticalVelocityGains
  appendFloat(gains.verticalVelocityGains.kP);
  appendFloat(gains.verticalVelocityGains.kI);
  appendFloat(gains.verticalVelocityGains.kD);

  // Serialize the GPS-mode outer loop gains
  appendFloat(gains.horizontalVelocityGains.kP);
  appendFloat(gains.horizontalVelocityGains.kI);
  appendFloat(gains.horizontalVelocityGains.kD);
  appendFloat(gains.positionGains.kP);
  appendFloat(gains.positionGains.kI);
  appendFloat(gains.positionGains.kD);

  // Serialize the assisted-mode vertical loops (Alt-Hold + GPS)
  appendFloat(gains.altitudeRateGains.kP);
  appendFloat(gains.altitudeRateGains.kI);
  appendFloat(gains.altitudeRateGains.kD);
  appendFloat(gains.altitudeGains.kP);
  appendFloat(gains.altitudeGains.kI);
  appendFloat(gains.altitudeGains.kD);

  return data;
}

#endif  // MATLAB_SIM
