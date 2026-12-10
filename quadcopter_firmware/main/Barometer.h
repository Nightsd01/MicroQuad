#pragma once

#ifndef MATLAB_SIM

#include <Adafruit_BME280.h>
#include <Arduino.h>
#include <Wire.h>

#include <cstddef>
#include <cstdint>
#include <functional>

class TelemetryController;

// BME280 barometer driver.
//
// The altitude handler is called once for every new pressure conversion the
// driver reads and never twice for the same one, with the altitude in meters
// relative to a reference captured at startup. Every call is therefore one
// independent measurement, which is what the EKF's barometer update assumes:
// nothing here filters, repeats or interpolates readings. About 21 calls per
// second; the sensor converts a little faster than it is read (see
// kPollPeriodMillis in Barometer.cpp).
//
// The handler is NOT called:
//  - while the startup reference is being captured (the first
//    kReferenceReadings readings, roughly 2 s of loop time),
//  - for a poll that returns the conversion already seen,
//  - for a reading that is not physically plausible (see Barometer.cpp).
// A consumer that needs to know the barometer has gone quiet must time the
// gaps between calls itself: silence is the only failure signal.
//
// A reading that is wrong but plausible (a bit flipped on the I2C bus, which
// has no checksum) is passed on if it is within 3 hPa of the previous one.
// The consumer must check each reading against its own estimate.
class Barometer
{
 public:
  // Counters since begin(). They wrap after 2^32 events and are only meant for
  // logs / telemetry.
  struct Stats
  {
    uint32_t delivered = 0;          // readings passed to the altitude handler
    uint32_t referenceReadings = 0;  // readings consumed by the startup reference (never delivered)
    uint32_t duplicates = 0;         // polls that returned the conversion already seen
    uint32_t invalid = 0;            // non-finite / out-of-range pressure, or impossible temperature
    uint32_t stepRejects = 0;        // readings withheld by the pressure step gate
    uint32_t stepAccepts = 0;        // pressure level changes the step gate let through after confirmation
    uint32_t sensorRestarts = 0;     // sampling configuration re-applied after the sensor went quiet
  };

  Barometer();
  bool begin(
      std::function<void(float)> altitudeHandler,
      TelemetryController *telemController,
      uint8_t address = 0x76,
      TwoWire *theWire = &Wire);
  void loopHandler(void);

  const Stats &stats(void) const { return _stats; }

 private:
  // Number of readings whose median defines the startup reference
  static constexpr size_t kReferenceReadings = 40;

  // Adafruit_BME280 does not report I2C errors: a failed register read comes
  // back as garbage (the register address followed by whatever was on the
  // stack) and is compensated as if it were data. The temperature it used for
  // the last pressure compensation is the best evidence of that, and it is
  // only kept in a protected member. This adds a read-only view of it; nothing
  // in the vendored driver is modified or overridden.
  class Sensor : public Adafruit_BME280
  {
   public:
    int32_t lastTemperatureFine(void) const { return t_fine; }
  };

  void _configureSensor(void);
  void _noteNoNewReading(void);
  void _addReferenceReading(float pressurePa);
  bool _passesStepGate(float pressurePa);

  Sensor _bme;
  TelemetryController *_telemController = nullptr;
  std::function<void(float)> _altitudeHandler;
  bool _isInitialized = false;

  // Polling. Timestamps are 32-bit like millis() and are only ever compared
  // through an unsigned difference, which stays correct across the wrap.
  uint32_t _lastPollMillis = 0;          // when the last sensor read (or configuration) finished
  uint32_t _pollDelayMillis = 0;         // required gap after _lastPollMillis before the next read
  uint32_t _pollsWithoutNewReading = 0;  // consecutive polls that were duplicate or invalid

  // Duplicate suppression: the last plausible reading, exactly as read
  bool _hasLastReading = false;
  float _lastReadingPa = 0.0f;

  // Startup reference
  bool _referenceReady = false;
  size_t _referenceCount = 0;
  uint32_t _referenceStartMillis = 0;
  float _referenceReadingsPa[kReferenceReadings] = {};
  float _referenceAltitudeMeters = 0.0f;

  // Pressure step gate
  float _lastGoodPressurePa = 0.0f;
  float _stepCandidatePa = 0.0f;
  uint32_t _stepCandidateCount = 0;

  Stats _stats;
};

#endif  // MATLAB_SIM
