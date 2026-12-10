#include "Barometer.h"

#ifndef MATLAB_SIM

#include <Logger.h>

#include <algorithm>
#include <cmath>

namespace
{
// ---------------------------------------------------------------------------
// Sensor configuration: normal mode, pressure x16, temperature x2, humidity
// off, IIR filter off, 0.5 ms standby.
//  - Humidity is unused and only lengthens every conversion.
//  - IIR off: the EKF treats each reading as an independent sample, and the
//    sensor's IIR would correlate consecutive readings.
//  - Pressure x16 is the lowest-noise setting without the IIR: 1.3 Pa RMS,
//    about 0.11 m per reading. x8 would give 1.8 times as many readings at
//    1.6 Pa, some 15% more information per second, for 1.8 times the I2C
//    transactions and EKF updates: not worth the loop time.
//  - Temperature x2 because the pressure compensation leans on it: one step
//    of the x1 temperature code (0.005 degC) moves the compensated pressure by
//    about 0.75 Pa (with the datasheet's example calibration), over half the
//    pressure noise. x2 halves the step for 2 ms more per conversion.
//
// Conversion time in ms (BME280 datasheet, "Measurement time"):
//   typical 1    + 2.0 * 2 + (2.0 * 16 + 0.5)   = 37.5
//   maximum 1.25 + 2.3 * 2 + (2.3 * 16 + 0.575) = 43.225
// plus the standby (0.5 ms, at most 25% longer): a new conversion every
// 38.0 ms typically and every 43.85 ms at worst, i.e. 26.3 to 22.8 per second.
// The noise and timing figures are datasheet values, not measurements of this
// board.
// ---------------------------------------------------------------------------
constexpr Adafruit_BME280::sensor_sampling kTemperatureOversampling = Adafruit_BME280::SAMPLING_X2;
constexpr Adafruit_BME280::sensor_sampling kPressureOversampling = Adafruit_BME280::SAMPLING_X16;

// Gap between the END of one sensor read and the start of the next.
//
// It is deliberately longer than the worst-case conversion cycle (43.85 ms):
// millis() counts whole milliseconds, so a gap of 46 counts is more than
// 45.0 ms of real time, and every poll then finds a conversion that finished
// after the previous poll read the registers. Polling at the typical cycle
// would read some conversions twice on a slow sensor, and the duplicate check
// in loopHandler() cannot catch all of those: readPressure() fetches
// temperature and pressure in two separate transactions, so if a conversion
// completes between them, the next poll returns the SAME pressure sample
// compensated with a NEW temperature, which is a different number.
// The price is that roughly one conversion in five is never read.
constexpr uint32_t kPollPeriodMillis = 46;

// No reads for this long after writing the sampling configuration: a
// conversion already running under the old settings may still complete (up to
// 113.4 ms with the library defaults that Adafruit_BME280::begin() leaves
// running), and one full conversion under the new settings has to follow it
// (up to 43.85 ms).
constexpr uint32_t kSettleAfterConfigMillis = 200;

// Consecutive polls without a new plausible reading before the sensor is
// taken to have stopped converting, and its sampling configuration is written
// again. Two ways to get there:
//  - a supply dip reset the sensor, which then sits in sleep mode;
//  - the datasheet says a mode change requested during a conversion is carried
//    out when that conversion ends and that further mode writes are ignored
//    until then. Adafruit's setSampling() writes "sleep" and then the new
//    settings back to back, so a part that behaves exactly as documented ends
//    up asleep after the first call. The repeat lands on a sleeping sensor,
//    where every write is accepted.
// Counted in polls rather than time so that a stalled main loop cannot trip it.
constexpr uint32_t kStallPolls = 10;

// Operating range of the sensor. Also catches the two error values of
// readPressure(): NaN (no conversion in the registers) and 0 (its
// divide-by-zero guard), which the altitude formula would turn into ~44 km.
constexpr float kMinPressurePa = 30000.0f;   // 300 hPa
constexpr float kMaxPressurePa = 110000.0f;  // 1100 hPa

// Temperature the sensor used to compensate the pressure, in 1/5120 degC.
// Outside the -40..+85 degC operating range it is not a measurement but a
// failed temperature read (which decodes as roughly +180 degC), and the
// pressure compensated with it is wrong by tens of hPa while still looking
// like a pressure.
constexpr int32_t kMinTemperatureFine = -40 * 5120;
constexpr int32_t kMaxTemperatureFine = 85 * 5120;

// Step gate: a reading further than this from the last accepted one is
// withheld. 3 hPa is about 25 m of altitude between two readings 50 ms apart.
// Flight cannot do that, and neither can the propellers: the static pressure
// they add around the frame is bounded by their disc loading, on the order of
// 1 hPa for a quad of this size (an estimate, not a measurement). A corrupted
// read can. If kStepConfirmReadings consecutive readings agree with each other
// at the new level it is real (the sensor was away for a while, say) and
// readings flow again, so the gate cannot lock the barometer out; a false
// alarm costs four readings, about 0.2 s.
// This only catches gross errors. A corrupted reading within 3 hPa of the
// truth passes, and nothing here can tell it from a real one: the consumer
// has to check readings against its own estimate to be safe from those.
constexpr float kMaxStepPa = 300.0f;
constexpr uint32_t kStepConfirmReadings = 5;

// Rare events are logged the 1st, 2nd, 4th, 8th... time they happen: a fault
// that persists must not flood the log from the flight loop
bool isPowerOfTwo(const uint32_t count) { return (count & (count - 1)) == 0; }

// International barometric formula; only differences of it are ever reported
float altitudeMeters(const float pressurePa)
{
  const float pressureHpa = pressurePa / 100.0f;
  return 44330.0f * (1.0f - powf(pressureHpa / 1013.25f, 0.1903f));
}
}  // namespace

Barometer::Barometer() {}

bool Barometer::begin(
    std::function<void(float)> altitudeHandler, TelemetryController *telemController, uint8_t address, TwoWire *theWire)
{
  _isInitialized = false;

  if (!_bme.begin(address, theWire)) {
    LOG_ERROR("Could not find a valid BME280 sensor, check wiring!");
    return false;
  }

  _altitudeHandler = altitudeHandler;
  _telemController = telemController;

  // Nothing is read here. Adafruit_BME280::begin() leaves the sensor converting
  // with the library defaults, and whatever is in its registers right now is
  // either that or nothing at all: the first read happens in loopHandler(),
  // after the settle time that _configureSensor() starts.
  _hasLastReading = false;
  _lastReadingPa = 0.0f;
  _referenceReady = false;
  _referenceCount = 0;
  _referenceStartMillis = 0;
  _referenceAltitudeMeters = 0.0f;
  _lastGoodPressurePa = 0.0f;
  _stepCandidatePa = 0.0f;
  _stepCandidateCount = 0;
  _stats = Stats();

  _configureSensor();

  LOG_INFO(
      "Connected to barometer - BME280 sensor (pressure x16, temperature x2, humidity off, IIR off; read at most "
      "every %u ms)",
      (unsigned)kPollPeriodMillis);
  _isInitialized = true;
  return true;
}

void Barometer::loopHandler(void)
{
  if (!_isInitialized) {
    return;
  }

  // Unsigned difference: correct across the 32-bit millis() wrap
  if ((uint32_t)(millis() - _lastPollMillis) < _pollDelayMillis) {
    return;
  }

  const float pressurePa = _bme.readPressure();
  const int32_t temperatureFine = _bme.lastTemperatureFine();

  // The gap to the next poll is timed from the END of this read (see
  // kPollPeriodMillis), so a read that was slow or preempted cannot shorten it
  _lastPollMillis = millis();
  _pollDelayMillis = kPollPeriodMillis;

  const bool plausible = std::isfinite(pressurePa) && pressurePa >= kMinPressurePa && pressurePa <= kMaxPressurePa &&
                         temperatureFine >= kMinTemperatureFine && temperatureFine <= kMaxTemperatureFine;
  if (!plausible) {
    _stats.invalid++;
    _noteNoNewReading();
    return;
  }

  // The same conversion read twice gives exactly the same number, because the
  // compensation is deterministic. A genuinely new conversion can also come
  // out identical (same raw pressure AND temperature codes as the previous
  // one: about 1% of conversions at the datasheet noise level, more on a
  // quieter part); dropping it loses one reading that carried the value the
  // EKF was just given.
  if (_hasLastReading && pressurePa == _lastReadingPa) {
    _stats.duplicates++;
    _noteNoNewReading();
    return;
  }
  _hasLastReading = true;
  _lastReadingPa = pressurePa;
  _pollsWithoutNewReading = 0;

  if (!_referenceReady) {
    _addReferenceReading(pressurePa);
    return;
  }

  if (!_passesStepGate(pressurePa)) {
    _stats.stepRejects++;
    return;
  }

  _stats.delivered++;
  if (_altitudeHandler) {
    _altitudeHandler(altitudeMeters(pressurePa) - _referenceAltitudeMeters);
  }
}

// Writes the sampling configuration and holds off reading until the first
// conversion made with it is in the registers
void Barometer::_configureSensor(void)
{
  _bme.setSampling(
      Adafruit_BME280::MODE_NORMAL,
      kTemperatureOversampling,
      kPressureOversampling,
      Adafruit_BME280::SAMPLING_NONE,
      Adafruit_BME280::FILTER_OFF,
      Adafruit_BME280::STANDBY_MS_0_5);

  _lastPollMillis = millis();
  _pollDelayMillis = kSettleAfterConfigMillis;
  _pollsWithoutNewReading = 0;
  _stepCandidateCount = 0;

  // A reference still being captured starts over, so that it is built only
  // from conversions made with this configuration. A finished reference is
  // kept: re-zeroing in flight would step the reported altitude.
  if (!_referenceReady) {
    _referenceCount = 0;
  }

  // _lastReadingPa is kept on purpose: if the sensor is still not converting
  // after this, its frozen registers must keep counting as a duplicate.
}

void Barometer::_noteNoNewReading(void)
{
  if (++_pollsWithoutNewReading < kStallPolls) {
    return;
  }

  _stats.sensorRestarts++;
  if (isPowerOfTwo(_stats.sensorRestarts)) {
    LOG_WARN(
        "BME280: no new reading in %u polls, re-applying the sampling configuration (restart %lu; %lu duplicate, %lu "
        "invalid polls so far)",
        (unsigned)kStallPolls,
        (unsigned long)_stats.sensorRestarts,
        (unsigned long)_stats.duplicates,
        (unsigned long)_stats.invalid);
  }
  _configureSensor();
}

// The reference is the median of the first kReferenceReadings readings: a
// median ignores the odd wild reading, and over 40 readings its noise is a
// fifth of a single reading's. Nothing is delivered while it is being
// captured, so the first altitude the handler sees is already relative to the
// final reference and there is no step when it is fixed.
void Barometer::_addReferenceReading(const float pressurePa)
{
  if (_referenceCount == 0) {
    _referenceStartMillis = millis();
  }
  _stats.referenceReadings++;
  _referenceReadingsPa[_referenceCount++] = pressurePa;
  if (_referenceCount < kReferenceReadings) {
    return;
  }

  std::sort(_referenceReadingsPa, _referenceReadingsPa + kReferenceReadings);
  const float medianPa =
      0.5f * (_referenceReadingsPa[(kReferenceReadings - 1) / 2] + _referenceReadingsPa[kReferenceReadings / 2]);
  const float spreadPa = _referenceReadingsPa[kReferenceReadings - 1 - kReferenceReadings / 10] -
                         _referenceReadingsPa[kReferenceReadings / 10];

  _referenceAltitudeMeters = altitudeMeters(medianPa);
  _lastGoodPressurePa = medianPa;
  _stepCandidateCount = 0;
  _referenceReady = true;

  // One line that shows on the bench whether the sensor runs as configured:
  // the 40 readings should span about 1.9 s (39 gaps of ~48 ms) with at most
  // a few duplicate polls. About 4 s and some 40 duplicates mean the sensor is
  // still converting with the library defaults.
  LOG_INFO(
      "BME280 reference set: %.2f hPa (%.2f m), median of %u readings taken over %lu ms, 10-90%% spread %.1f Pa; "
      "polls so far: %lu duplicate, %lu invalid; sensor restarts: %lu",
      medianPa / 100.0f,
      _referenceAltitudeMeters,
      (unsigned)kReferenceReadings,
      (unsigned long)(uint32_t)(millis() - _referenceStartMillis),
      spreadPa,
      (unsigned long)_stats.duplicates,
      (unsigned long)_stats.invalid,
      (unsigned long)_stats.sensorRestarts);
}

bool Barometer::_passesStepGate(const float pressurePa)
{
  if (fabsf(pressurePa - _lastGoodPressurePa) <= kMaxStepPa) {
    _lastGoodPressurePa = pressurePa;
    _stepCandidateCount = 0;
    return true;
  }

  // Far from the last accepted reading: count how many in a row agree with
  // each other
  if (_stepCandidateCount > 0 && fabsf(pressurePa - _stepCandidatePa) <= kMaxStepPa) {
    _stepCandidateCount++;
  } else {
    _stepCandidateCount = 1;
  }
  _stepCandidatePa = pressurePa;

  if (_stepCandidateCount < kStepConfirmReadings) {
    return false;
  }

  _stats.stepAccepts++;
  if (isPowerOfTwo(_stats.stepAccepts)) {
    LOG_WARN(
        "BME280: pressure moved %.1f hPa and stayed there for %u readings, accepting the new level (level change "
        "number %lu)",
        (pressurePa - _lastGoodPressurePa) / 100.0f,
        (unsigned)kStepConfirmReadings,
        (unsigned long)_stats.stepAccepts);
  }
  _lastGoodPressurePa = pressurePa;
  _stepCandidateCount = 0;
  return true;
}

#endif  // MATLAB_SIM
