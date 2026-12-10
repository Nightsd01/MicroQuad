#include "TelemetryController.h"

#ifndef MATLAB_SIM

#include <Arduino.h>
#include <Logger.h>

#include <vector>

#include "BLEControllerLargeDataTransmissionHandler.h"
#include "BLELargeDataBlobType.h"
static const char *_eventTypeToString(TelemetryEvent event)
{
  switch (event) {
    case ArmStatusChange:
      return "ArmStatusChange";
    case BatteryStatusUpdate:
      return "BatteryStatusUpdate";
    case EulerYawPitchRoll:
      return "EulerYawPitchRoll";
    case AccelerometerXYZRaw:
      return "AccelerometerXYZRaw";
    case AccelerometerXYZFiltered:
      return "AccelerometerXYZFiltered";
    case GyroXYZRaw:
      return "GyroXYZRaw";
    case GyroXYZFiltered:
      return "GyroXYZFiltered";
    case MemoryStats:
      return "MemoryStats";
    case MotorValues:
      return "MotorValues";
    case LoopUpdateRate:
      return "LoopUpdateRate";
    case IMUUpdateRate:
      return "IMUUpdateRate";
    case MagnetometerXYZRaw:
      return "MagnetometerXYZRaw";
    case VL53L1XRawDistance:
      return "VL53L1XRawDistance";
    case VL53L1XEstimatedAltitudeUpdate:
      return "VL53L1XEstimatedAltitudeUpdate";
    case EKFAltitudeEstimate:
      return "EKFAltitudeEstimate";
    case EKFVerticalVelocityEstimate:
      return "EKFVerticalVelocityEstimate";
    case GPSFixData:
      return "GPSFixData";
    case EPOUploadStatus:
      return "EPOUploadStatus";
    case DeviceStatusUpdate:
      return "DeviceStatusUpdate";
    default: {
      LOG_ERROR_PERIODIC_MILLIS(500, "Unknown telemetry event %i", event);
      return "Unknown";
    }
  }
}

TelemetryController::TelemetryController(BLEController *controller)
{
  _bleController = controller;
  _eventCount = 0;
  _lastTransmissionMillis = 0;
}

// telem packet structure:
// [0] - event type
// [1:] - data
void TelemetryController::updateTelemetryEvent(TelemetryEvent event, void *data, size_t size)
{
  if (disableTransmission) {
    return;
  }

  uint8_t *copy = (uint8_t *)malloc(size + 1);
  if (copy == NULL) {
    LOG_ERROR_PERIODIC_MILLIS(500, "Failed to allocate memory for telemetry event %s", _eventTypeToString(event));
    return;
  }

  // Store just the raw payload. We'll serialize event id during batch send
  memcpy(copy, data, size);

  // If an entry already exists for this event, free its memory before replacing
  auto it = _eventMap.find(event);
  if (it != _eventMap.end()) {
    if (it->second.data) {
      free(it->second.data);
    }
  }

  _eventMap[event] = {event, (void *)copy, size};
  _eventCount++;
}

void TelemetryController::loopHandler(void)
{
  // Transmit at most once every 30 ms
  static const uint64_t kBatchIntervalMs = 30;
  if (!_bleController->isConnected || _eventMap.empty()) {
    return;
  }

  if (millis() - _lastTransmissionMillis < kBatchIntervalMs) {
    return;
  }

  // Use the dedicated telemetry L2CAP channel (smaller MTU, lower latency)
  auto *l2cap = _bleController->getTelemetryL2CAPHandler();
  if (!l2cap || !l2cap->isReadyToSend()) {
    // A skipped batch is normal during a brief flow-control stall, but if it
    // persists this is exactly how telemetry silently dies - make it visible
    LOG_WARN_PERIODIC_MILLIS(
        5000,
        "Telemetry batch skipped: L2CAP telemetry channel %s",
        !l2cap ? "not created" : "not ready (stalled or disconnected)");
    return;
  }

  // Serialize the pending events into a single buffer: [event,u16 size,bytes] x N
  //
  // The batch has to fit, together with the blob header, in ONE L2CAP SDU. A
  // larger blob is sent as two SDUs; if the first one stalls on flow control,
  // the rest waits in the handler's TX queue and is sent from the NimBLE host
  // task when the stall clears - while this task may already be queueing the
  // next batch into the same, unlocked, queue. Events that do not fit stay in
  // the map and go out in the next slot (30 ms later). That batch starts with
  // the first event left out of this one, so no event can be starved.
  const size_t maxBatchBytes = l2cap->maxSingleSduPayloadBytes();

  std::vector<uint8_t> buffer;
  buffer.reserve(256);
  std::vector<TelemetryEvent> batched;
  batched.reserve(_eventMap.size());
  bool deferredAny = false;
  TelemetryEvent firstDeferred = _resumeEvent;

  const auto appendIfItFits = [&](TelemetryEvent evType, const _telem_event_t &ev) {
    // Size (little-endian 16-bit). Clamp to 65535 if larger.
    const uint16_t sz = static_cast<uint16_t>(ev.size > 0xFFFF ? 0xFFFF : ev.size);

    // (an event too large for any batch still goes out, alone, as it always has)
    if (!buffer.empty() && buffer.size() + 3 + (size_t)sz > maxBatchBytes) {
      if (!deferredAny) {
        deferredAny = true;
        firstDeferred = evType;
      }
      return;
    }

    // Event id
    buffer.push_back(static_cast<uint8_t>(evType));
    buffer.push_back(static_cast<uint8_t>(sz & 0xFF));
    buffer.push_back(static_cast<uint8_t>((sz >> 8) & 0xFF));

    // Data
    const uint8_t *bytes = static_cast<const uint8_t *>(ev.data);
    buffer.insert(buffer.end(), bytes, bytes + sz);
    batched.push_back(evType);
  };

  const auto resume = _eventMap.lower_bound(_resumeEvent);
  for (auto it = resume; it != _eventMap.end(); ++it) {
    appendIfItFits(it->first, it->second);
  }
  for (auto it = _eventMap.begin(); it != resume; ++it) {
    appendIfItFits(it->first, it->second);
  }

  // Send as a single L2CAP CoC transaction with TelemetryData type
  if (!buffer.empty()) {
    bool ok = l2cap->sendData(BLELargeDataBlobType::TelemetryData, buffer.data(), buffer.size());
    if (!ok) {
      LOG_ERROR("Failed to send telemetry batch over L2CAP; dropping batch to avoid memory growth");
      // Free stored entries and clear the map to avoid memory growth on repeated failures
      for (auto &kv : _eventMap) {
        if (kv.second.data) {
          free(kv.second.data);
        }
      }
      _eventMap.clear();
      _resumeEvent = static_cast<TelemetryEvent>(0);
      _lastTransmissionMillis = millis();
      return;
    }
  }

  // Free and remove the entries that were sent; the rest wait for the next slot
  for (const TelemetryEvent evType : batched) {
    auto it = _eventMap.find(evType);
    if (it == _eventMap.end()) {
      continue;
    }
    if (it->second.data) {
      free(it->second.data);
    }
    _eventMap.erase(it);
  }
  _resumeEvent = deferredAny ? firstDeferred : static_cast<TelemetryEvent>(0);
  _lastTransmissionMillis = millis();
}

#endif  // MATLAB_SIM