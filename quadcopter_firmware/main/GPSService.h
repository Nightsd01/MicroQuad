#pragma once

#ifndef MATLAB_SIM

#include <Arduino.h>
#include <TinyGPSPlus.h>

#include <cstdint>
#include <functional>
#include <vector>

// GPS fix information structure
struct gps_fix_info_t
{
  double latitude;
  double longitude;
  double altitude;  // meters
  float speed;      // m/s
  float course;     // degrees
  uint8_t satellites;
  float hdop;
  uint8_t fix_quality;  // 0=no fix, 1=GPS fix, 2=DGPS fix
  bool position_valid;
  uint32_t timestamp_ms;  // millis() when fix was obtained
  // Which fields this NMEA sentence actually committed. RMC and GGA BOTH fire
  // the callback each fix epoch - fusing position on every callback would
  // double-count the same measurement. velocity_updated marks the RMC commit
  // (position + speed + course arrive atomically there): stage EKF fusion
  // samples only from those.
  bool location_updated;
  bool velocity_updated;
};

// Telemetry event structure (subset for BLE transmission)
struct gps_telem_event_t
{
  float latitude;
  float longitude;
  float altitude;
  float hdop;
  uint8_t satellites;
  uint8_t fix_quality;
} __attribute__((packed));

// Callback type for GPS fix updates
using GPSCallback = std::function<void(const gps_fix_info_t&)>;

// Callback for EPO upload progress: (status = EPOUploadTelemetryStatus,
// ackedRecords, totalRecords)
using EPOStatusCallback = std::function<void(uint8_t, uint8_t, uint8_t)>;

class GPSService
{
 public:
  // Constructor
  // rxPin: ESP32 pin connected to GPS TX
  // txPin: ESP32 pin connected to GPS RX
  // callback: Function called when GPS fix is updated (optional)
  GPSService(int rxPin, int txPin, GPSCallback callback = nullptr);

  // Destructor
  ~GPSService();

  // Initialize the GPS module
  bool begin();

  // Process incoming GPS data (call this regularly from main loop)
  void loopHandler();

  // Get the last known position
  gps_fix_info_t getLastFix() const { return _lastFix; }

  // Get telemetry event data
  gps_telem_event_t getTelemetryData() const;

  // Check if GPS has a valid fix
  bool hasValidFix() const { return _lastFix.position_valid; }

  // Get the number of satellites in view
  uint8_t getSatelliteCount() const { return _lastFix.satellites; }

  // Check if GPS module is responding
  bool isConnected() const { return _isConnected; }

  // Get time since last GPS data received (milliseconds)
  uint32_t getTimeSinceLastData() const;

  // Apply quick startup ephemeris and seed location/time to the GPS module
  // ephemerisBytes: raw EPO/AGPS payload, heap-allocated with malloc()
  // latitude/longitude in degrees, currentTimestampSecs in seconds since 1970
  // Returns true if the upload was accepted - GPSService then owns the buffer
  // and will free() it when the upload finishes. Returns false if rejected;
  // the caller keeps ownership.
  bool applyQuickStartupEphemeris(
      uint8_t* ephemerisBytes, size_t ephemerisSize, double latitude, double longitude, double currentTimestampSecs);

  // Register for EPO upload progress (drives the app's QEPO status UI).
  // Succeeded fires only after the GPS module ACKed every sent record.
  void setEPOStatusCallback(EPOStatusCallback callback) { _epoStatusCallback = callback; }

 private:
  // GPS module configuration
  const int _rxPin;
  const int _txPin;
  static constexpr int GPS_BAUD_RATE = 115200;
  static constexpr int GPS_FALLBACK_BAUD_RATE = 9600;  // L96 factory default
  int _activeBaudRate = 0;
  bool _serialStarted = false;

  // Effective pins actually used for the UART. Normally == _rxPin/_txPin,
  // but detection can adopt swapped pins for the boot if it finds the module
  // wired backwards.
  int _effRxPin;
  int _effTxPin;
  bool _pinsSwapped = false;

  // Hardware serial for GPS communication
  HardwareSerial _gpsSerial;

  // TinyGPS++ object for NMEA parsing
  TinyGPSPlus _gps;

  // Satellites-in-view (GSV term 3), per constellation. This is the sky-view
  // search health signal - GGA's satellite count stays 0 until a full fix.
  TinyGPSCustom _gpsSatsInView;
  TinyGPSCustom _glonassSatsInView;

  // Callback for fix updates
  GPSCallback _callback;

  // Connection status. "Connected" means checksum-valid NMEA is arriving -
  // raw UART bytes alone don't count, since a wrong-baud stream still
  // delivers (garbage) bytes.
  bool _isConnected;
  bool _loggedConnectionStatus = false;
  uint32_t _lastDataReceivedMs;
  uint32_t _connectionCheckIntervalMs;
  static constexpr uint32_t CONNECTION_TIMEOUT_MS = 10000;         // 10 seconds
  static constexpr uint32_t INITIAL_CONNECTION_TIMEOUT_MS = 5000;  // 5 seconds for initial connection

  // RX stream accounting (for wiring-vs-baud diagnosis)
  uint64_t _rawByteCount = 0;
  uint32_t _validSentenceCount = 0;
  uint32_t _garbledLineCount = 0;

  // Last known fix
  gps_fix_info_t _lastFix = {};

  // EPO upload state machine
  enum class EPOUploadState
  {
    IDLE,
    CLEAR_EPO,
    SEND_CHUNKS,
    ENABLE_EPO,
    SEND_POSITION,
    SEND_TIME,
    COMPLETE
  };

  struct EPOUploadContext
  {
    uint8_t* data = nullptr;
    size_t dataSize = 0;
    size_t currentOffset = 0;
    double latitude = 0;
    double longitude = 0;
    double timestampSecs = 0;
    EPOUploadState state = EPOUploadState::IDLE;
    uint64_t lastActionTimeMs = 0;
    uint32_t delayBetweenActions = 50;  // ms
  };

  EPOUploadContext _epoUpload;

  // EPO upload progress accounting. The state machine finishes when the last
  // record is SENT; ACKs trail behind in the command queue, so the final
  // verdict is emitted from the ACK path once every sent record resolved.
  EPOStatusCallback _epoStatusCallback;
  uint8_t _epoRecordsSent = 0;
  uint8_t _epoRecordsAcked = 0;
  uint8_t _epoRecordsFailed = 0;
  uint8_t _epoTotalRecords = 0;
  bool _epoAwaitingFinalAcks = false;

  void _emitEPOStatus(uint8_t status);
  void _epoCountAckResult(bool success);
  void _maybeEmitEPOFinal();

  // Command queue management
  struct GPSCommand
  {
    String command;
    bool waitForAck;
    uint32_t timeoutMs;
    bool retriedOnce = false;
  };

  std::vector<GPSCommand> _commandQueue;
  bool _waitingForAck = false;
  uint32_t _ackWaitStartMs = 0;
  uint32_t _currentAckTimeout = 1000;  // Default 1 second timeout
  String _lastSentCommand;
  bool _lastSentRetried = false;

  // Process EPO upload state machine
  void _processEPOUpload();

  // Send initialization commands to GPS
  void _sendInitCommands();

  // Detect and configure GPS baud rate
  bool _detectAndConfigureBaudRate();

  // (Re)open the UART at the given baud and listen for up to listenMs for a
  // checksum-valid NMEA sentence. Returns true as soon as one is seen.
  // rawBytesOut (optional) receives the raw byte count observed.
  // attachTx=false leaves the TX pad unassigned (RX-only listen; safe to use
  // on a pin that might be driven by the module).
  bool _listenForValidNMEA(int baudRate, uint32_t listenMs, uint32_t* rawBytesOut, bool attachTx = true);

  // Sample a pin against both internal pulls and log whether it is driven
  // HIGH (live UART idle), floating (nothing connected/powered), or held LOW
  // (unpowered device clamping / short)
  void _logPinLevelDiagnostic(int pin);

  // Command the module (currently communicating at the active serial baud)
  // to switch to GPS_BAUD_RATE, then verify valid NMEA at the new rate
  bool _switchModuleToTargetBaud();

  // Validate "$....*XX" NMEA checksum
  static bool _nmeaChecksumOk(const char* line, size_t len);

  // Process parsed GPS data
  void _processGPSData();

  // Send GPS command with optional ACK wait
  void _sendGPSCommand(const char* command, bool waitForAck = false, uint32_t timeoutMs = 1000);

  // Process command queue
  void _processCommandQueue();

  // Check for PMTK001 acknowledgment
  void _checkForAck(const char* nmeaSentence);
};

#endif  // MATLAB_SIM