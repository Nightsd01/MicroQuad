//
//  BLEController.swift
//  QuadController
//
//  Created by Brad Hesse on 11/3/20.
//

import Foundation
import CoreBluetooth
import Combine

protocol BLEControllerDelegate {
  func didConnect()
  func didDisconnect()
}

@objc protocol BLESensorCalibrationDelegate : AnyObject {
  func didGetCalibrationRequest(_ request : CalibrationRequest)
}

// MARK: - BLE Connection State
enum BLEConnectionState {
  case disconnected
  case scanning
  case connecting
  case connected
  case ready  // Connected and all characteristics discovered
}

class BLEController : NSObject, CBCentralManagerDelegate, CBPeripheralDelegate, ObservableObject {
  static let serviceUUID = "ab0828b1-198e-4351-b779-901fa0e0371e"
  static let controlCharacteristicUUID = "4ac8a682-9736-4e5d-932b-e9b31405049c"
  static let telemetryCharacteristicUUID = "e35f992e-5e7c-11eb-ae93-0242ac130002"
  static let armCharacteristicUUID = "baf0bcca-634f-11eb-ae93-0242ac130002"
  static let resetCharacteristicUUID = "489d3a76-6fdf-11eb-9439-0242ac130002"
  static let motorDebugCharacteristicUUID = "dec9fad6-0cf9-11ec-82a8-0242ac130003"
  static let calibrateCharacteristicUUID = "498e876e-0dd2-11ec-82a8-0242ac130003"
  static let debugInfoCharacteristicUUID = "f0a0afee-0983-4691-adc5-02ee803f5418"
  static let pidTuningCharacteristicUUID = "58471750-7394-4659-bc69-09331eed05a3"
  static let l2capPSMCharacteristicUUID = "6c6892bc-7ade-4721-bc33-f71c245bb24a"
  static let flightModeCharacteristicUUID = "7d1a44a6-2c33-4a4f-8f6b-1c9d3a2e5b70"
  
  // Current Time Service (CTS)
  static let CTS_SERVICE_UUID = "1805"
  static let CTS_CURRENT_TIME_CHARACTERISTIC_UUID = "2A2B"
  
  static let maxUpdateFrequencySeconds = 0.1
  
  static let terminationString = "==TERMINATE=="
  
  var manager : CBCentralManager!
  var device : CBPeripheral?
  var connected = false
  var service : CBService?

  var controlCharacteristic : CBCharacteristic?
  var telemetryCharacteristic : CBCharacteristic?
  var armCharacteristic : CBCharacteristic?
  var resetCharacteristic : CBCharacteristic?
  var motorDebugCharacteristic : CBCharacteristic?
  var calibrationCharacteristic : CBCharacteristic?
  var debugInfoCharacteristic : CBCharacteristic?
  var pidTuningCharacteristic : CBCharacteristic?
  var currentTimeCharacteristic: CBCharacteristic?
  var l2capPSMCharacteristic: CBCharacteristic?
  var flightModeCharacteristic: CBCharacteristic?

  var lastUpdateTime : TimeInterval?
  var timer : Timer?
  var armStatus = false
  var debugData : Data?
  var debugDataExpectedBytes = 0
  var receivingGyroCalibrationData = false
  var debugPacketResponseTimer : Timer?
  var connectionMonitorTimer : Timer?
  var lastTelemetryReceivedDate : Date?
  // True while telemetry batches are actively arriving (received within the
  // last 2s) - distinct from the telemetry characteristic merely existing
  @Published var telemetryLive = false
  @Published var receivingDebugData = false
  @Published var transferProgress = 0.0
  
  // L2CAP Support
  var l2capManager: L2CAPChannelManager?
  var l2capChannelOpenCompletion: ((Error?) -> Void)?
  // Separate telemetry CoC manager (smaller MTU / lower latency)
  var telemetryManager: L2CAPChannelManager?
  
  public var quadStatus = QuadStatus()
  public var pidController: PIDController?
  @Published var bleStatus = "None"
  public var lastReceivedPIDConfig: PIDsContainer?
  @Published var debugDataString : String?
  @Published var connectionState: BLEConnectionState = .disconnected
  
  private var calibrationDelegates : [CalibrationType : BLESensorCalibrationDelegate] = [:]
  private var cancellables = Set<AnyCancellable>()
  
  var delegate : BLEControllerDelegate? {
    didSet {
      updateDelegateState()
    }
  }
  
  public func updateArmStatusListener(_ listener : ArmStatusListener)
  {
    quadStatus.armStatusListener = listener
  }
  
  public func scan() {
    manager = CBCentralManager(delegate: nil, queue: nil)
    manager.delegate = self
  }
  
  public func sendControlUpdate(_ params : StickUpdateParams, endGesture : Bool) {
    if let lastTime = self.lastUpdateTime,
       !endGesture,
       Date().timeIntervalSince1970 - lastTime < BLEController.maxUpdateFrequencySeconds {
      if timer == nil {
        timer = Timer(timeInterval: BLEController.maxUpdateFrequencySeconds - (Date().timeIntervalSince1970 - lastTime), repeats: false, block: { [weak self] (updateTimer) in
          self?.timerFired(params)
        })
      }
    } else {
      sendUpdate(params)
    }
  }

  func recordDebugStateChange(record : Bool) {
    if let characteristic = debugInfoCharacteristic {
      device?.writeValue("record:\(record ? "1" : "0")".data(using: .utf8)!, for: characteristic, type:.withoutResponse)
    }
  }

  func getDebugInfo() {
    if let characteristic = debugInfoCharacteristic {
      device?.writeValue("request".data(using: .utf8)!, for: characteristic, type:.withoutResponse)
      device?.setNotifyValue(true, for: characteristic)
    }
  }
  
  func sendCalibrationUpdate(forSensorType type : CalibrationType, response : CalibrationResponse) {
    if let characteristic = calibrationCharacteristic {
      device?.writeValue("\(type.rawValue):\(response.rawValue)".data(using: .utf8)!, for: characteristic, type: .withoutResponse)
    }
  }

  func updateMotorDebugStatus(inProgress: Bool) {
    if let characteristic = motorDebugCharacteristic, armStatus == true {
      let motorDebugUpdate = "motordebug_enabled:\(inProgress ? 1 : 0)".data(using: .utf8)!
      device?.writeValue(motorDebugUpdate, for: characteristic, type: .withoutResponse)
    }
  }

  func manualMotorDebugSpeed(motor: Int, speed : Double) {
    assert(motor >= 1 && motor <= 4)
    if let characteristic = motorDebugCharacteristic, armStatus == true {
      let scaledValue = Int(255 * speed)
      let motorDebugUpdate = "motordebug_value:\(motor):\(scaledValue)".data(using: .utf8)!
      device?.writeValue(motorDebugUpdate, for: characteristic, type: .withoutResponse)
    }
  }
  
  func updateArmStatus(armed : Bool) {
    if let characteristic = armCharacteristic, armed != armStatus {
      armStatus = armed
      let armData = Data(bytes: &armStatus, count: MemoryLayout.size(ofValue: armStatus))
      device?.writeValue(armData, for: characteristic, type: .withoutResponse)
    }
  }
  
  func resetQuad() {
    var val = true
    if let characteristic = resetCharacteristic {
      let resetData = Data(bytes: &val, count: MemoryLayout.size(ofValue: val))
      device?.writeValue(resetData, for: characteristic, type: .withoutResponse)
    }
  }
  
  func timerFired(_ params : StickUpdateParams) {
    timer = nil
    sendUpdate(params)
  }
  
  private func sendUpdate(_ params : StickUpdateParams) {
    guard let characteristic = controlCharacteristic else {
      print("Unable to send update, not connected!")
      return
    }
    do {
      lastUpdateTime = Date().timeIntervalSince1970
      // Invert the roll command (right stick X axis) before sending
      // Since values are 0-255 with 127.5 as center, we reflect around the center
      let invertedParams = StickUpdateParams(
        throttle: params.throttle,
        yaw: params.yaw,
        pitch: params.pitch,
        roll: 255.0 - params.roll  // Invert roll by reflecting around the 0-255 range
      )
      let data = try invertedParams.toData()
      device?.writeValue(data, for: characteristic, type: .withoutResponse)
    } catch {
      print("Encountered an error encoding JSON for control update: \(error)")
    }
  }
  
  // CBCentralManagerDelegate
  func centralManagerDidUpdateState(_ central: CBCentralManager) {
    updateDelegateState()
  }
  
  func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
    connected = true
    connectionState = .connected
    updateDelegateState()
    device = peripheral

    device?.delegate = self
    device?.discoverServices([CBUUID(string: BLEController.serviceUUID)])
    startConnectionMonitor()
  }

  func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral, error: Error?) {
    connected = false
    connectionState = .disconnected
    stopConnectionMonitor()
    quadStatus.droneStage = nil
    // The EKF health counters are since-boot values and the drone may come
    // back rebooted - or running firmware that never sends them - so the last
    // report must not linger as if it were live
    quadStatus.ekfHealth = nil
    // Nothing is flying an assisted mode once the link is gone; fall the
    // throttle stick back to its Stabilize layout
    activeFlightMode = .stabilize
    updateDelegateState()
    device = nil

    // Ensure any open L2CAP streams are torn down to avoid stale streams after reconnects
    l2capManager?.disconnect()
    telemetryManager?.disconnect()
    l2capManager = nil
    telemetryManager = nil
  }
  
  func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral, advertisementData: [String : Any], rssi RSSI: NSNumber) {
    updateDelegateState()
    device = peripheral
    manager.stopScan()
    connectionState = .connecting
    manager.connect(peripheral, options: nil)
  }
  
  func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
    connectionState = .disconnected
    stopConnectionMonitor()
    updateDelegateState()
  }

  var deviceName: String {
    device?.name ?? "Drone"
  }

  // Flight mode requested by the user. The firmware's ACTIVE mode may differ
  // (it health-gates the assisted modes) and arrives via FlightModeStatus
  // telemetry.
  @Published var requestedFlightMode: FlightMode = .stabilize

  // Mirror of the firmware's ACTIVE mode, republished here so views observing
  // this controller can react (QuadStatus is a nested ObservableObject and its
  // changes do not propagate through BLEController on their own).
  //
  // The throttle stick's layout MUST follow this rather than the requested
  // mode: a centered stick means "hold altitude" only if the firmware actually
  // granted an assisted mode. If it is still flying Stabilize, that same
  // centered stick is a direct thrust command of roughly hover.
  @Published var activeFlightMode: FlightMode = .stabilize

  func setRequestedFlightMode(_ mode: FlightMode) {
    requestedFlightMode = mode
    writeRequestedFlightMode()
  }

  func writeRequestedFlightMode() {
    guard let characteristic = flightModeCharacteristic, let device = device else {
      return
    }
    var byte = requestedFlightMode.rawValue
    device.writeValue(Data(bytes: &byte, count: 1), for: characteristic, type: .withoutResponse)
    print("Wrote requested flight mode: \(requestedFlightMode.rawValue)")
  }

  // Polls RSSI (didReadRSSI only fires per explicit readRSSI() call) and
  // derives telemetry liveness from the last batch arrival time
  private func startConnectionMonitor() {
    connectionMonitorTimer?.invalidate()
    device?.readRSSI()
    connectionMonitorTimer = Timer.scheduledTimer(withTimeInterval: 1.0, repeats: true) { [weak self] _ in
      guard let self = self else { return }
      self.device?.readRSSI()
      let live: Bool
      if let last = self.lastTelemetryReceivedDate {
        live = Date().timeIntervalSince(last) < 2.0
      } else {
        live = false
      }
      if live != self.telemetryLive {
        self.telemetryLive = live
      }
    }
  }

  private func stopConnectionMonitor() {
    connectionMonitorTimer?.invalidate()
    connectionMonitorTimer = nil
    quadStatus.rssi = nil
    lastTelemetryReceivedDate = nil
    telemetryLive = false
  }
  
  // CBPeripheralDelegate
  func peripheralDidUpdateName(_ peripheral: CBPeripheral) {
    updateDelegateState()
  }
  
  func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
    if let error = error {
      print(error)
      bleStatus = "Failure"
      return
    }
    
    guard let services = peripheral.services else {
      bleStatus = "Cannot use device"
      return
    }
    
    for service in services {
      if service.uuid.uuidString.lowercased() == BLEController.serviceUUID.lowercased() {
        peripheral.discoverCharacteristics(nil, for: service)
      }
    }
  }
  
  func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
    if let error = error {
      print(error)
      bleStatus = "Failure"
      return
    }
    
    guard let characteristics = service.characteristics else {
      bleStatus = "Failure"
      print("No characteristics for service")
      return;
    }
    
    for characteristic in characteristics {
      print("Got characteristic: \(characteristic.uuid.uuidString)")
      if characteristic.uuid.uuidString.lowercased() == BLEController.controlCharacteristicUUID.lowercased() {
        controlCharacteristic = characteristic
        bleStatus = "Ready"
        print("Registering quadcopter")
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.telemetryCharacteristicUUID.lowercased() {
        telemetryCharacteristic = characteristic
        device?.setNotifyValue(true, for: characteristic)
        bleStatus = "Telemetry ready"
        print("Telemetry ready")
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.armCharacteristicUUID.lowercased() {
        armCharacteristic = characteristic
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.resetCharacteristicUUID.lowercased() {
        resetCharacteristic = characteristic
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.motorDebugCharacteristicUUID.lowercased() {
        motorDebugCharacteristic = characteristic
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.calibrateCharacteristicUUID.lowercased() {
        calibrationCharacteristic = characteristic
        device?.setNotifyValue(true, for: characteristic)
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.debugInfoCharacteristicUUID.lowercased() {
        debugInfoCharacteristic = characteristic
        device?.setNotifyValue(true, for: characteristic)
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.pidTuningCharacteristicUUID.lowercased() {
        pidTuningCharacteristic = characteristic
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.CTS_CURRENT_TIME_CHARACTERISTIC_UUID.lowercased() {
        currentTimeCharacteristic = characteristic
        // Once we discover this characteristic, write the current time.
        writeCurrentTime()
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.l2capPSMCharacteristicUUID.lowercased() {
        l2capPSMCharacteristic = characteristic
      } else if characteristic.uuid.uuidString.lowercased() == BLEController.flightModeCharacteristicUUID.lowercased() {
        flightModeCharacteristic = characteristic
        device?.setNotifyValue(true, for: characteristic)
        // Re-assert the requested mode on (re)connect so a drone reboot
        // doesn't silently leave the app and firmware out of sync
        writeRequestedFlightMode()
      }
    }
    
    // All characteristics discovered, we're ready
    connectionState = .ready
    
    // Open L2CAP channel immediately after connection is ready
    // This ensures we can receive PID configuration from ESP32
    if l2capPSMCharacteristic != nil {
      openL2CAPChannel { error in
        if let error = error {
          print("Failed to open L2CAP channel after connection: \(error)")
        } else {
          print("L2CAP channel opened successfully after connection")
        }
      }
    }
  }

  func writeCurrentTime() {
      guard let characteristic = currentTimeCharacteristic else {
          print("ERROR: Current Time Characteristic not found.")
          return
      }
      
      var timestamp = Date().timeIntervalSince1970
      let data = Data(bytes: &timestamp, count: MemoryLayout<Double>.size)
      
      print("Writing current time to quadcopter: \(timestamp)")
      device?.writeValue(data, for: characteristic, type: .withResponse) // Use .withResponse for important one-off writes
  }

  func processDebugData(_ data : Data) {
    print("Got debug data with MD5 = \(data.md5Hash) total bytes = \(data.count)")
    // 8 bytes: timestamp
    // 24 bytes: yaw pitch roll[3]
    // 24 bytes: accel raw[3]
    // 24 bytes: gyro raw[3]
    // 24 bytes: accel filtered[3]
    // 24 bytes: gyro filtered[3]
    // 24 bytes: angle PID outputs[3]
    // 24 bytes: rate PID outputs[3]
    // 32 bytes: motor values[4]
    // 32 bytes: mag raw values[4]
    // 32 bytes: mag post-sof/hard matrix calibration values[4]
    // 32 bytes: mag post motor-mag calibration values[4]
    // 8 bytes: throttle
    // 8 bytes: voltage
    // 24 bytes: set points[3]
    // 32 bytes: EKF quaternion
    // 24 bytes: EKF yaw pitch roll
    // 8 bytes: EKF altitude
    // 8 bytes: EKF vertical velocity
    // 8 bytes: barometer relative altitude
    // 8 bytes: laser rangefinder relative altitude
    var result = ""
    let valuesPerPacket = 54
    let byteCount = data.count / 8
    for i in 0..<byteCount {
      let value = data.withUnsafeBytes { buffer in
        return buffer.load(fromByteOffset: i * 8, as: Double.self)
      }
      if (i == (valuesPerPacket - 1) || (i + 1) % valuesPerPacket == 0) && i > 0 {
        result += String(format: "%.2f", value) + "\n"
      } else {
        result += String(format: "%.2f", value) + ", "
      }
    }

    debugDataString = result
  }

  func debugUpdate(_ characteristic : CBCharacteristic) {
    guard let data = characteristic.value else {
      print("Got invalid packet")
      return
    }

    if !receivingDebugData {
      guard let dataString = String(data: data, encoding: .utf8) else {
        print("Got invalid first packet (1)")
        return
      }
      let components = dataString.components(separatedBy: ":")
      guard components.count > 1,
            let num = Int(components[1]) else {
        print("Got invalid first packet (2)")
        return
      }
      debugDataExpectedBytes = num
      debugData = Data()
      if (!receivingDebugData) {
        receivingDebugData = true
      }
    } else {
      guard debugData != nil else {
        fatalError("debug data was not initialized")
      }
      if receivingDebugData && String(data: data, encoding: .utf8) == BLEController.terminationString {
        processDebugData(debugData!)
        receivingDebugData = false
        return
      }
      
      transferProgress = Double(debugData!.count) / Double(debugDataExpectedBytes)
      debugData = debugData! + data
      device?.setNotifyValue(true, for: characteristic)
      debugPacketResponseTimer?.invalidate()
      debugPacketResponseTimer = Timer.scheduledTimer(withTimeInterval: 0.3, repeats: false, block: { [weak self] timer in
        self?.device?.setNotifyValue(true, for: characteristic)
        print("Timer notified")
      })
      print("Debug data length: \(debugData!.count), expecting: \(debugDataExpectedBytes)")
      if (debugData!.count == debugDataExpectedBytes) {
        print("Finished data transmission")
        processDebugData(debugData!)
        receivingDebugData = false
      }
      
    }
  }
  
  func addCalibrationDelegate(forSensorType type : CalibrationType, calibrationDelegate : BLESensorCalibrationDelegate) {
    calibrationDelegates[type] = calibrationDelegate
  }

  // we unfortunately transmit 10 bytes at a time due to iOS BLE packet size limits....
  func calibrationUpdate(_ characteristic : CBCharacteristic) {
    guard let data = characteristic.value else {
      print("Got invalid calibration packet")
      return
    }
    
    if let str = String(data: data, encoding: .utf8) {
      let components = str.components(separatedBy: ":")
      guard components.count == 2,
            let sensorTypeCase = UInt8(components[0]),
            let sensorType = CalibrationType(rawValue: sensorTypeCase),
            let updateCase = UInt8(components[1]),
            let request = CalibrationRequest(rawValue: updateCase) else {
        print("Got invalid accel+gyro calibration update")
        return
      }
      
      calibrationDelegates[sensorType]?.didGetCalibrationRequest(request)
    } else {
      print("Unable to handle calibration update")
    }
  }
  
  func peripheral(_ peripheral: CBPeripheral, didReadRSSI RSSI: NSNumber, error: Error?) {
    // 127 is the BLE spec's "RSSI unavailable" sentinel
    guard error == nil, RSSI.intValue < 0 else { return }
    quadStatus.rssi = RSSI.doubleValue
  }
  
  func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
    if characteristic.uuid.uuidString.lowercased() == BLEController.debugInfoCharacteristicUUID.lowercased() {
      debugUpdate(characteristic)
      return
    } else if characteristic.uuid.uuidString.lowercased() == BLEController.calibrateCharacteristicUUID.lowercased() {
      calibrationUpdate(characteristic)
      return
    } else if characteristic.uuid.uuidString.lowercased() == BLEController.l2capPSMCharacteristicUUID.lowercased() {
      // Handle L2CAP PSM value
      if let data = characteristic.value {
        handlePSMValue(data)
      }
      return
    }

    guard characteristic.uuid.uuidString.lowercased() == BLEController.telemetryCharacteristicUUID.lowercased() else {
      print("Unrecognized characteristic wrote value")
      return
    }
    
    guard let data = characteristic.value else {
      print("Received no telemetry data from device")
      return
    }
    
    quadStatus.updateTelemetry(withData: data)
  }
  
  func updatePIDValues(axis : ControlAxis, type : PIDType, values : inout PIDValues)
  {
    guard let characteristic = pidTuningCharacteristic else {
      print("Error updating PIDs: No characteristic")
      return
    }
    var controlAxis = axis.rawValue
    var pidType = type.rawValue
    var buffer = Data()
    withUnsafeBytes(of: &controlAxis) {
      buffer.append(contentsOf: $0)
    }
    withUnsafeBytes(of: &pidType) {
      buffer.append(contentsOf: $0)
    }
    withUnsafeBytes(of: &values) {
      buffer.append(contentsOf: $0)
    }
    device?.writeValue(buffer, for: characteristic, type: .withoutResponse)
  }
  
  func updatePID(axis : ControlAxis, type : PIDType, gains : PIDGains)
  {
    var values : PIDValues
    switch (axis) {
    case .Yaw:
      values = gains.yawGains
    case .Pitch:
      values = gains.pitchGains
    case .Roll:
      values = gains.rollGains
    default:
      fatalError("Unsupported axis \(axis)")
    }
    
    updatePIDValues(axis: axis, type: type, values: &values)
  }
  

  
  private func updateDelegateState() {
    if (connected) {
      bleStatus = "Connected to " + (device?.name ?? "Unknown")
      return
    }

    switch manager.state {
      case .poweredOff:
        bleStatus = "Disconnected"
        connectionState = .disconnected
        break
      case .poweredOn:
        bleStatus = "Scanning"
        connectionState = .scanning
        manager.scanForPeripherals(withServices: [CBUUID(string: BLEController.serviceUUID)], options: nil)
        break
      case .unknown:
        bleStatus = "Unknown"
        connectionState = .disconnected
        break
      case .unauthorized:
        bleStatus = "Unauthorized"
        connectionState = .disconnected
        break
      case .resetting:
        bleStatus = "Resetting"
        connectionState = .disconnected
        break
      case .unsupported:
        bleStatus = "Unsupported"
        connectionState = .disconnected
        break
      @unknown default:
        bleStatus = "Unsupported State"
        connectionState = .disconnected
        break
    }
  }
}
