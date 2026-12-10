//
//  QuadStatus.swift
//  QuadController
//
//  Created by Brad Hesse on 1/23/21.
//

import Foundation

public struct MemoryStatus {
  // Represents how much space (in bytes) is currently free
  let freeHeapByteCount : UInt32
  
  // Represents the current lowest/worst amount of heap space since boot
  let minFreeHeapByteCount : UInt32
  
  // Represents the total allocated capacity of the heap
  let totalHeapSizeByteCount : UInt32
}

// GPS telemetry data structure matching gps_telem_event_t
public struct GPSData {
  let latitude: Float32       // 4 bytes
  let longitude: Float32      // 4 bytes
  let altitude: Float32       // 4 bytes
  let hdop: Float32          // 4 bytes
  let satellites: UInt8      // 1 byte
  let fixQuality: UInt8      // 1 byte
}

// Battery status event structure matching battery_status_event_t
public struct BatteryStatusData {
  let voltage: Float32        // 4 bytes
  let status: BatteryStatus   // 1 byte (UInt8)
}

// Coarse flight-controller stage, decoded from the DeviceStatusUpdate
// telemetry event (raw values match DeviceTelemetryStatus in TelemetryEvent.h)
public enum DroneStage: UInt8 {
  case initializing = 0
  case waitingForStillness = 1
  case gyroCalibrating = 2
  case calibrationInterrupted = 3
  case ready = 4
  case emergency = 5
}

// Decoded FlightModeStatus telemetry: the firmware's active mode (which may
// differ from the requested mode when health forces Stabilize) plus the GPS
// estimate health picture
public struct FlightModeStatusData {
  let activeMode: FlightMode
  let requestedMode: FlightMode
  let estimateHealthy: Bool
  let originSet: Bool
  let gpsFresh: Bool
  let velGateOpen: Bool
  // Altitude estimate usable - gates Alt-Hold, and GPS mode too since it runs
  // the same vertical loop underneath
  let altitudeHealthy: Bool
  // The assisted-mode vertical state machine has taken off. While false the
  // motors stay idle no matter where the (center-resting) throttle stick is.
  let verticalAirborne: Bool
  let consecutiveGpsRejects: UInt8
}

extension FlightMode {
  var displayName: String {
    switch self {
    case .GPS: return "GPS"
    case .altitudeHold: return "Alt-Hold"
    default: return "Stabilize"
    }
  }

  var shortDisplayName: String {
    switch self {
    case .GPS: return "GPS"
    case .altitudeHold: return "ALT"
    default: return "STAB"
    }
  }

  // Alt-Hold and GPS both put the throttle stick on the vertical-velocity
  // loop, so the on-screen stick springs back to center in both.
  var usesCenteredThrottleStick: Bool {
    return self != .stabilize
  }
}

// Decoded AltitudeHoldState telemetry - the Alt-Hold / GPS vertical loop's
// live inputs and outputs. The altitude loops can only be exercised airborne,
// so this is the only way to see whether the loop is tracking or fighting.
public struct AltitudeHoldStateData {
  let targetAltitude: Float32
  let altitude: Float32
  let climbCommand: Float32
  let verticalVelocity: Float32
  let hoverThrottle: Float32
  let baseThrottle: Float32
  let airborne: Bool
  let targetValid: Bool
  // The firmware's landing detector is not counting (the altitude estimate
  // stepped, or an altitude set from the rangefinder is unconfirmed): no
  // automatic motor stop after a touchdown while this is set
  let landingDetectionOff: Bool

  // Signed altitude error, positive when the vehicle is BELOW its target
  var altitudeError: Float32 { targetAltitude - altitude }
}

// Decoded EKFHorizontalEstimate telemetry (world-frame meters / m/s)
public struct HorizontalEstimateData {
  let px: Float32
  let py: Float32
  let vx: Float32
  let vy: Float32
  let posStd: Float32
  let velStd: Float32
}

// Per-second rates of the EKF's per-sample gate counters, measured between two
// consecutive EKFHealthStatus reports
public struct EKFHealthRates {
  let accelVibrationSkips: Double
  let accelNormSkips: Double
  let magStrengthRejects: Double
  let magInnovationRejects: Double
  let baroRejects: Double
  let rangeRejects: Double
}

// Decoded EKFHealthStatus telemetry: how often the attitude/altitude estimator
// had to recover from a fault or refused a sensor. Sent at 1 Hz, plus
// immediately whenever the filter recovers from a non-finite state. Every
// counter is monotonic since the drone booted. These gates and recoveries only
// matter in the air, where the serial log is invisible.
public struct EKFHealthData {
  // 11x u32 + 1x float + 1x flags byte, packed: all that older firmware sends
  static let payloadByteCount = 49
  // ...followed by 3x u32 in current firmware
  static let extendedPayloadByteCount = 61

  // The estimator hit a non-finite state and restored itself - the attitude
  // estimate may have been wrong for a moment
  let stateResets: UInt32
  // Sensor samples refused because they were non-finite or absurd
  let rejectedInputs: UInt32
  // Main-loop stalls longer than 20 ms
  let longDtPredicts: UInt32
  // Accelerometer attitude corrections skipped because of vibration / because
  // the drone was accelerating. Counted per 1 kHz sample, so they grow fast
  // and are informative mainly as a rate.
  let accelVibrationSkips: UInt32
  let accelNormSkips: UInt32
  // Compass samples ignored because the field strength / direction disagreed
  // with the estimate (motor current, for example)
  let magStrengthRejects: UInt32
  let magInnovationRejects: UInt32
  // Times the heading was set directly from the compass (1 after a normal boot)
  let magRealigns: UInt32
  // Outlier samples ignored
  let baroRejects: UInt32
  let rangeRejects: UInt32
  // Times the altitude was set straight from the rangefinder: its reading
  // jumped and stayed there (a new surface underneath), or it came back after
  // a dropout somewhere else than the estimate
  let rangeReanchors: UInt32
  // Largest IMU sample interval since the previous report
  let maxImuDtMs: Float32
  // Yaw is aligned to the compass. Until it is, the heading is not a real
  // heading (it reads 0 at boot whichever way the drone points)
  let yawAligned: Bool
  // The most recent sample from that sensor was rejected
  let magRejecting: Bool
  let rangeRejecting: Bool
  let baroRejecting: Bool
  // The compass heading has disagreed with the estimate for so long that the
  // estimator is fusing it anyway, with limited authority (the heading is
  // being pulled towards the compass)
  let magForced: Bool
  // The three below are 0 with firmware that does not send them yet
  // (`hasExtendedCounters` tells the two apart).
  // Times a jump of the barometer reading that stayed was taken up by the
  // barometer's offset instead of moving the altitude
  let baroReanchors: UInt32
  // Times the heading uncertainty was kept from shrinking because no compass
  // sample was fused (about 50 per second while the compass is being ignored)
  let yawHolds: UInt32
  // Compass samples fused with limited authority (see magForced)
  let magForcedFusions: UInt32
  let hasExtendedCounters: Bool

  // Not on the wire: QuadStatus measures these against the previous report,
  // and leaves them nil whenever two reports cannot give an honest rate
  var rates: EKFHealthRates? = nil
}

extension EKFHealthData {
  // nil unless `payload` holds the whole record. Every field is read with an
  // unaligned load and an explicit byte order: the fields sit at multiples of
  // 4 from the payload's first byte, but Data does not promise that byte is
  // 4-aligned (a slice starts wherever it was cut, and a short Data keeps its
  // bytes inline in the value itself). Offsets count from the payload's first
  // byte, whatever its startIndex.
  init?(payload: Data) {
    guard payload.count >= EKFHealthData.payloadByteCount else {
      return nil
    }
    func u32(at offset: Int) -> UInt32 {
      return UInt32(littleEndian: payload.withUnsafeBytes {
        $0.loadUnaligned(fromByteOffset: offset, as: UInt32.self)
      })
    }
    stateResets = u32(at: 0)
    rejectedInputs = u32(at: 4)
    longDtPredicts = u32(at: 8)
    accelVibrationSkips = u32(at: 12)
    accelNormSkips = u32(at: 16)
    magStrengthRejects = u32(at: 20)
    magInnovationRejects = u32(at: 24)
    magRealigns = u32(at: 28)
    baroRejects = u32(at: 32)
    rangeRejects = u32(at: 36)
    rangeReanchors = u32(at: 40)
    maxImuDtMs = Float32(bitPattern: u32(at: 44))
    let flags = payload[payload.startIndex + 48]
    yawAligned = (flags & EKFHealthFlags.yawAligned.rawValue) != 0
    magRejecting = (flags & EKFHealthFlags.magRejecting.rawValue) != 0
    rangeRejecting = (flags & EKFHealthFlags.rangeRejecting.rawValue) != 0
    baroRejecting = (flags & EKFHealthFlags.baroRejecting.rawValue) != 0
    magForced = (flags & EKFHealthFlags.magForced.rawValue) != 0
    hasExtendedCounters = payload.count >= EKFHealthData.extendedPayloadByteCount
    baroReanchors = hasExtendedCounters ? u32(at: 49) : 0
    yawHolds = hasExtendedCounters ? u32(at: 53) : 0
    magForcedFusions = hasExtendedCounters ? u32(at: 57) : 0
  }

  // Per-second rates of the gate counters since `previous`, which arrived
  // `elapsed` seconds earlier. nil if any counter went backwards: they only
  // ever grow, so that means the drone rebooted in between and restarted them
  // from zero - there is no rate to show, least of all a negative one.
  func rates(since previous: EKFHealthData, elapsed: TimeInterval) -> EKFHealthRates? {
    let counters: [KeyPath<EKFHealthData, UInt32>] = [
      \.stateResets, \.rejectedInputs, \.longDtPredicts, \.accelVibrationSkips,
      \.accelNormSkips, \.magStrengthRejects, \.magInnovationRejects, \.magRealigns,
      \.baroRejects, \.rangeRejects, \.rangeReanchors,
      \.baroReanchors, \.yawHolds, \.magForcedFusions,
    ]
    guard elapsed > 0,
          counters.allSatisfy({ self[keyPath: $0] >= previous[keyPath: $0] }) else {
      return nil
    }
    // Subtract as Double - UInt32 subtraction traps on underflow, and a trap
    // here would take the pilot's controls down with it
    func rate(_ counter: KeyPath<EKFHealthData, UInt32>) -> Double {
      return (Double(self[keyPath: counter]) - Double(previous[keyPath: counter])) / elapsed
    }
    return EKFHealthRates(
      accelVibrationSkips: rate(\.accelVibrationSkips),
      accelNormSkips: rate(\.accelNormSkips),
      magStrengthRejects: rate(\.magStrengthRejects),
      magInnovationRejects: rate(\.magInnovationRejects),
      baroRejects: rate(\.baroRejects),
      rangeRejects: rate(\.rangeRejects)
    )
  }
}

public class QuadStatus : ObservableObject {
  @Published var rssi : Double?
  @Published var connected = false
  @Published var armed = false
  @Published var motorValues : [Float32]?
  @Published var batteryVoltage : Float32?
  @Published var batteryPercent : Float32?
  @Published var batteryStatus : BatteryStatus?
  @Published var euler : YawPitchRoll?
  @Published var accelRaw : XYZ?
  @Published var accelFiltered : XYZ?
  @Published var gyroRaw : XYZ?
  @Published var gyroFiltered : XYZ?
  @Published var magRaw : MagRawValues?
  @Published var altitudeEstimate : Double?
  @Published var verticalVelocityEstimate : Double?
  @Published var rangefinderRawDistanceEstimate : Double?
  @Published var rangefinderAltitudeEstimate : Double?
  @Published var memoryStatus : MemoryStatus?
  @Published var loopUpdateRateHz : UInt64?
  @Published var imuUpdateRateHz : UInt64?
  @Published var gpsData : GPSData?
  @Published var droneStage : DroneStage?
  @Published var flightModeStatus : FlightModeStatusData?
  @Published var horizontalEstimate : HorizontalEstimateData?
  @Published var altitudeHoldState : AltitudeHoldStateData?
  @Published var ekfHealth : EKFHealthData?

  public weak var armStatusListener : ArmStatusListener?

  // When `ekfHealth` arrived, and whether it arrived on the firmware's
  // reporting cadence. ContinuousClock because it cannot be stepped by a time
  // sync (Date) and keeps counting while the phone sleeps (systemUptime does
  // not, which would make a long gap look like a short one).
  private var ekfHealthArrival : ContinuousClock.Instant?
  private var ekfHealthOnCadence = false
  // EKFHealthStatus is sent at 1 Hz (TelemetryEvent.h). A report counts as on
  // cadence when it arrives this long after the one before it; the upper bound
  // still admits one lost report.
  private static let ekfHealthCadence : ClosedRange<TimeInterval> = 0.5...3.0

  // Publishes an EKFHealthStatus report, with the rates of its gate counters
  // since the previous report when those can be measured honestly.
  //
  // The payload carries no timestamp, so the only time base is when each
  // report arrived here - and that is only trustworthy for a report that
  // arrived on cadence. One that lands early (the extra report sent right
  // after a recovery), in a burst, or after a gap (reconnect, stalled link,
  // app suspended) was held up somewhere, or is not the regular report at all;
  // differencing against it puts seconds or minutes of counts over the wrong
  // interval. So a rate needs two consecutive on-cadence reports, and anything
  // else shows no rate rather than a wrong one.
  //
  // The caller supplies the arrival time so this rule can be exercised
  // without waiting on a real clock.
  func updateEKFHealth(_ report : EKFHealthData, receivedAt now : ContinuousClock.Instant) {
    var health = report
    var onCadence = false
    if let previous = ekfHealth, let previousArrival = ekfHealthArrival {
      let elapsed : TimeInterval = previousArrival.duration(to: now) / .seconds(1)
      onCadence = QuadStatus.ekfHealthCadence.contains(elapsed)
      if onCadence && ekfHealthOnCadence {
        health.rates = report.rates(since: previous, elapsed: elapsed)
      }
    }
    ekfHealthArrival = now
    ekfHealthOnCadence = onCadence
    ekfHealth = health
  }
  
  private func parseNumericArray<T : Numeric>(withData data : Data, count: Int) -> [T]?
  {
    let totalBytes = count * MemoryLayout<T>.size

    // Ensure the data has enough bytes
    guard data.count >= totalBytes else {
        print("Insufficient data. Expected \(totalBytes) bytes, got \(data.count).")
        return nil
    }

    var numArray: [T] = []
    data.withUnsafeBytes { (pointer: UnsafeRawBufferPointer) in
      var offset = 0
      for _ in 0..<count {
        // Load T value from the current offset
        let value = pointer.load(fromByteOffset: offset, as: T.self)
        numArray.append(value)
        offset += MemoryLayout<T>.size
      }
    }
    return numArray
  }
  
  private func parseXYZ(withData data : Data, type : TelemetryEvent) -> XYZ?
  {
    guard let values : [Float32] = parseNumericArray(withData: data, count: 3) else {
      print("ERROR: Received invalid \(type) update")
      return nil
    }
    return XYZ(x: values[0], y: values[1], z: values[2])
  }
  
  private func parseYawPitchRoll(withData data : Data, type : TelemetryEvent) -> YawPitchRoll?
  {
    guard let values : [Float32] = parseNumericArray(withData: data, count: 3) else {
      print("ERROR: Received invalid \(type) update")
      return nil
    }
    return YawPitchRoll(yaw: values[0], pitch: values[1], roll: values[2])
  }

  public func updateTelemetry(withData data : Data) {
    // Ensure the data is not empty
    guard !data.isEmpty else {
        print("Received empty data.")
        return
    }
    
    // Extract the first byte
    let firstByte: UInt8 = data[0]
    
    guard let type = TelemetryEvent(rawValue: firstByte) else {
      print("ERROR: Received invalid telemetry packet")
      return
    }
    
    let payload = data.advanced(by: 1) // Skip the first byte
    
    switch (type) {
      case .ArmStatusChange:
        guard !payload.isEmpty else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        let byte = payload[0]
        let armUpdate = byte == 1 ? true : false
        if (self.armed != armUpdate) {
          // we don't want to set sendUpdateToQuadcopter to true as that would
          // result in an infinite loop
          armStatusListener?.handleArmStatusChange(sendUpdateToQuadcopter: false)
        }
        self.armed = armUpdate
        break
      case .BatteryStatusUpdate:
        // Parse battery status structure (float voltage + uint8 status)
        guard payload.count >= 5 else {
          print("ERROR: Received invalid \(type) update - insufficient data")
          return
        }
        
        payload.withUnsafeBytes { (pointer: UnsafeRawBufferPointer) in
          let voltage = pointer.load(fromByteOffset: 0, as: Float32.self)
          let statusRaw = pointer.load(fromByteOffset: 4, as: UInt8.self)
          
          self.batteryVoltage = voltage
          self.batteryStatus = BatteryStatus(rawValue: statusRaw)
          
          // Calculate battery percentage based on voltage
          // Assuming 3.0V = 0%, 4.2V = 100% for a typical LiPo cell
          let minVoltage: Float32 = 3.0
          let maxVoltage: Float32 = 4.2
          let percentage = (voltage - minVoltage) / (maxVoltage - minVoltage)
          self.batteryPercent = min(max(percentage, 0.0), 1.0)
        }
        break
      case .EulerYawPitchRoll:
        self.euler = parseYawPitchRoll(withData: payload, type: type)
        break
      case .AccelerometerXYZRaw:
        self.accelRaw = parseXYZ(withData: payload, type: type)
        break
      case .AccelerometerXYZFiltered:
        self.accelFiltered = parseXYZ(withData: payload, type: type)
        break
      case .GyroXYZRaw:
        self.gyroRaw = parseXYZ(withData: payload, type: type)
        break
      case .GyroXYZFiltered:
        self.gyroFiltered = parseXYZ(withData: payload, type: type)
        break
      case .MemoryStats:
        guard let values : [UInt32] = parseNumericArray(withData: payload, count: 3) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.memoryStatus = MemoryStatus(freeHeapByteCount: values[0], minFreeHeapByteCount: values[1], totalHeapSizeByteCount: values[2])
        break
      case .MotorValues:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 4) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.motorValues = values
        break
      case .LoopUpdateRate:
        guard let values : [UInt64] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.loopUpdateRateHz = values[0]
        break
      case .IMUUpdateRate:
        guard let values : [UInt64] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.imuUpdateRateHz = values[0]
        break
      case .MagnetometerXYZRaw:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 4) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.magRaw = MagRawValues(xyz: XYZ(x: values[0], y: values[1], z: values[2]), heading: values[3])
        break
      case .VL53L1XRawDistance:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.rangefinderRawDistanceEstimate = Double(values[0])
        break
      case .VL53L1XEstimatedAltitudeUpdate:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.rangefinderAltitudeEstimate = Double(values[0])
        break
      case .EKFAltitudeEstimate:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.altitudeEstimate = Double(values[0])
        break
      case .EKFVerticalVelocityEstimate:
        guard let values : [Float32] = parseNumericArray(withData: payload, count: 1) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.verticalVelocityEstimate = Double(values[0])
        break
      case .GPSFixData:
        // Parse GPS data structure with mixed types
        guard payload.count >= 18 else {
          print("ERROR: Received invalid \(type) update - insufficient data")
          return
        }
        
        payload.withUnsafeBytes { (pointer: UnsafeRawBufferPointer) in
          let latitude = pointer.load(fromByteOffset: 0, as: Float32.self)
          let longitude = pointer.load(fromByteOffset: 4, as: Float32.self)
          let altitude = pointer.load(fromByteOffset: 8, as: Float32.self)
          let hdop = pointer.load(fromByteOffset: 12, as: Float32.self)
          let satellites = pointer.load(fromByteOffset: 16, as: UInt8.self)
          let fixQuality = pointer.load(fromByteOffset: 17, as: UInt8.self)
          
          self.gpsData = GPSData(
            latitude: latitude,
            longitude: longitude,
            altitude: altitude,
            hdop: hdop,
            satellites: satellites,
            fixQuality: fixQuality
          )
        }
        break
      case .EPOUploadStatus:
        // {status: u8 (EPOUploadTelemetryStatus), ackedRecords: u8, totalRecords: u8}
        guard payload.count >= 3 else {
          print("ERROR: Received invalid \(type) update - insufficient data")
          return
        }
        let statusByte = payload[payload.startIndex]
        let acked = payload[payload.startIndex + 1]
        let total = payload[payload.startIndex + 2]
        GPSController.shared.handleFirmwareEPOStatus(statusByte: statusByte, ackedRecords: acked, totalRecords: total)
        break
      case .DeviceStatusUpdate:
        guard !payload.isEmpty else {
          print("ERROR: Received invalid \(type) update - insufficient data")
          return
        }
        self.droneStage = DroneStage(rawValue: payload[payload.startIndex])
        break
      case .FlightModeStatus:
        // {activeMode: u8, requestedMode: u8, flags: u8, consecutiveRejects: u8}
        guard payload.count >= 4 else {
          print("ERROR: Received invalid \(type) update - insufficient data")
          return
        }
        let active = FlightMode(rawValue: payload[payload.startIndex]) ?? .stabilize
        let requested = FlightMode(rawValue: payload[payload.startIndex + 1]) ?? .stabilize
        let flags = payload[payload.startIndex + 2]
        self.flightModeStatus = FlightModeStatusData(
          activeMode: active,
          requestedMode: requested,
          estimateHealthy: (flags & 0x01) != 0,
          originSet: (flags & 0x02) != 0,
          gpsFresh: (flags & 0x04) != 0,
          velGateOpen: (flags & 0x08) != 0,
          altitudeHealthy: (flags & 0x10) != 0,
          verticalAirborne: (flags & 0x20) != 0,
          consecutiveGpsRejects: payload[payload.startIndex + 3]
        )
        break
      case .EKFHorizontalEstimate:
        // {px, py, vx, vy, posStd, velStd} - 6 little-endian floats
        guard let values: [Float32] = parseNumericArray(withData: payload, count: 6) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        self.horizontalEstimate = HorizontalEstimateData(
          px: values[0],
          py: values[1],
          vx: values[2],
          vy: values[3],
          posStd: values[4],
          velStd: values[5]
        )
        break
      case .AltitudeHoldState:
        // {targetAlt, alt, climbCmd, verticalVel, hoverThrottle, baseThrottle}
        // as 6 little-endian floats, then a flags byte
        guard payload.count >= 25,
              let values: [Float32] = parseNumericArray(withData: payload.prefix(24), count: 6) else {
          print("ERROR: Received invalid \(type) update")
          return
        }
        let flags = payload[payload.startIndex + 24]
        self.altitudeHoldState = AltitudeHoldStateData(
          targetAltitude: values[0],
          altitude: values[1],
          climbCommand: values[2],
          verticalVelocity: values[3],
          hoverThrottle: values[4],
          baseThrottle: values[5],
          airborne: (flags & 0x01) != 0,
          targetValid: (flags & 0x02) != 0,
          landingDetectionOff: (flags & 0x04) != 0
        )
        break
      case .EKFHealthStatus:
        // {11x u32 counters}{maxImuDtMs: float}{flags: u8 (EKFHealthFlags)}
        // {3x u32 counters, absent in older firmware},
        // packed and little-endian
        guard let health = EKFHealthData(payload: payload) else {
          print("ERROR: Received invalid \(type) update - expected \(EKFHealthData.payloadByteCount) bytes, got \(payload.count)")
          return
        }
        updateEKFHealth(health, receivedAt: ContinuousClock.now)
        break
      default:
        print("ERROR: Received invalid \(type) update case")
        break
    }
  }
}
