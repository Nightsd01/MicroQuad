//
//  ContentView.swift
//  QuadController
//
//  Created by Brad Hesse on 10/24/20.
//

import SwiftUI

private class PreviousControlValues {
  var x = 0.0
  var y = 0.0

  init(x : Double, y : Double) {
    self.x = x
    self.y = y
  }
}

// Forwards stick updates to the connected BLEController.
//
// This must be a reference type: ControllerView stores its delegate as a
// copied existential, and routing through the ContentView struct captured a
// copy made in init — before the view was installed — whose @StateObject
// `controller` resolved to a fresh, disconnected BLEController instead of the
// connected one, silently dropping every control packet (motors armed but
// never responded to throttle). The real controller is injected in .onAppear,
// the same pattern used by the other controller objects.
private class StickUpdateForwarder: ControllerViewDelegate {
  var bleController: BLEController?
  var leftStickControllerId = -1

  // Throttle starts at the bottom of its travel, matching Stabilize's stick
  // default and the firmware's own boot value. Seeding this at 127.5 would
  // send a hover-throttle command the first time the RIGHT stick was touched,
  // before the throttle stick had been moved at all.
  private let leftStickValues = PreviousControlValues(x : 127.5, y : 0.0)
  private let rightStickValues = PreviousControlValues(x : 127.5, y : 127.5)

  private func scaled(_ value : Double) -> Double {
    return (value * 255.0)
  }

  func updatedStickLocation(_ sender : ControllerView, x : Double, y : Double, endGesture : Bool) {
    if (sender.controllerId == leftStickControllerId) {
      leftStickValues.x = scaled(x)
      leftStickValues.y = scaled(y)
    } else {
      rightStickValues.x = scaled(x)
      rightStickValues.y = scaled(y)
    }
    guard let controller = bleController else {
      print("Stick update dropped: BLEController not injected yet")
      return
    }
    controller.sendControlUpdate(
      StickUpdateParams(
        throttle: leftStickValues.y,
        yaw: leftStickValues.x,
        pitch: rightStickValues.y,
        roll: rightStickValues.x
      ),
      endGesture: endGesture
    )
  }
}

struct ContentView: View, BLEControllerDelegate {

  private enum SettingsPane: String, Identifiable {
    case pidTuning
    case motorDebug
    case debugMenu

    var id: String { rawValue }
  }

  @StateObject private var controller = BLEController()
  @ObservedObject var joystickController = BluetoothStickController()
  @ObservedObject var armStatusController = ArmStatusController()
  @ObservedObject var accelGyroCalibrationController = CalibrationController(calibrationType: .AccelerometerGyro)
  @ObservedObject var magnetometerCalibrationController = CalibrationController(calibrationType: .Magnetometer)
  @ObservedObject var magnetometerMotorCalibrationController = CalibrationController(calibrationType: .MagnetometerMotorsCompensation)
  @State private var activeSettingsPane: SettingsPane?
  private let stickForwarder = StickUpdateForwarder()
  @State private var recordingDebugData = false
  
  @State private var motor1 = 0.0
  @State private var motor2 = 0.0
  @State private var motor3 = 0.0
  @State private var motor4 = 0.0
  
  
  var leftStick : ControllerView!
  var rightStick : ControllerView!

  // Shared so the throttle stick's mode-dependent behavior survives ContentView
  // being re-created by SwiftUI. Starts in Stabilize's layout (bottom-anchored,
  // non-springing) and is retargeted whenever the requested mode changes.
  private static let leftStickConfiguration = StickConfiguration(
    identifier: 0,
    returnsToDefaultForAxes: Set([.horizontal]),
    vibrates: true,
    axis: .vertical,
    stickType: .left,
    horizontalDefaultStickLocation: .center,
    verticalDefaultStickLocation: .begin)

  init() {
    self.init(bleDisabled: false)
  }
  
  private let bleDisabledFlag: Bool
  
  init(bleDisabled : Bool = false) {
    self.bleDisabledFlag = bleDisabled
    
    // Initialize sticks without accessing controller
    leftStick = ControllerView(ContentView.leftStickConfiguration, joystickController)
    rightStick = ControllerView(
      StickConfiguration(
        identifier: 1,
        returnsToDefaultForAxes: Set([.vertical, .horizontal]),
        vibrates: true,
        axis: .none,
        stickType: .right),
      joystickController)
    leftStick.controlDelegate = stickForwarder
    rightStick.controlDelegate = stickForwarder
    stickForwarder.leftStickControllerId = leftStick.controllerId
    joystickController.armStatusListener = armStatusController
  }
  
  // Zero-size host for a calibration controller's alert. The alerts can't
  // share a single view (multiple .alert modifiers on one view don't coexist)
  // and can't live on the menu items (menu content is out of the hierarchy
  // whenever the menu is closed), so each controller gets its own host.
  func calibrationAlertHost(_ calibrationController : CalibrationController) -> some View
  {
    Color.clear
      .frame(width: 0, height: 0)
      .alert(
        calibrationController.currentAlert?.title ?? "None",
        isPresented: Binding(
          get: { calibrationController.currentAlert != nil },
          // Clear the alert on dismissal — the old .constant binding left
          // currentAlert set forever after Complete/Failed, since the terminal
          // "Done" button's action is empty. Mid-calibration steps still work:
          // the button actions only send BLE responses, and the next step's
          // alert arrives over BLE and re-sets currentAlert.
          set: { isPresented in
            if !isPresented {
              calibrationController.currentAlert = nil
            }
          }
        )
      ) {
        if let buttons = calibrationController.currentAlert?.buttons {
          ForEach(buttons, id: \.text) { button in
              Button(button.text) {
                  button.action()
              }
          }
        } else {
          Button("Done") {
            calibrationController.currentAlert = nil
          }
        }
      }
  }

  private var settingsMenu: some View {
    Menu {
      Section("Tuning") {
        Button("🎛️ PID Tuning") {
          activeSettingsPane = .pidTuning
        }
        Button("🔧 Motor Debug") {
          activeSettingsPane = .motorDebug
        }
      }
      Section("Calibration") {
        Button("📐 Calibrate Accel + Gyro") {
          controller.sendCalibrationUpdate(forSensorType: .AccelerometerGyro, response: .Start)
        }
        Button("🧭 Calibrate Magnetometer") {
          controller.sendCalibrationUpdate(forSensorType: .Magnetometer, response: .Start)
        }
        Button("🧲 Calibrate Mag-Motor") {
          controller.sendCalibrationUpdate(forSensorType: .MagnetometerMotorsCompensation, response: .Start)
        }
      }
      Section("Diagnostics") {
        Button(recordingDebugData ? "⏹️ Stop Recording" : "🎥 Start Recording") {
          toggleRecording()
        }
        Button("🐞 Debug Menu") {
          activeSettingsPane = .debugMenu
        }
      }
    } label: {
      Label("Settings", systemImage: "gearshape.fill")
        // The Menu's tap target is its label's bounds, so grow the label —
        // the .frame on the bar outside the Menu doesn't extend it.
        .padding(.horizontal, 20)
        .frame(minHeight: 44)
        .contentShape(Rectangle())
    }
    // Keep the declared top-to-bottom order; the default .automatic order
    // reverses the items when the menu opens upward from the bottom edge.
    .menuOrder(.fixed)
    .popover(item: $activeSettingsPane) { pane in
      switch pane {
      case .pidTuning:
        PIDPopoverView(bleController: controller)
      case .motorDebug:
        motorDebugPane
      case .debugMenu:
        DebuggerView(controller: controller) {
          activeSettingsPane = nil
        }
      }
    }
    .onChange(of: activeSettingsPane) { oldValue, newValue in
      if newValue == .motorDebug {
        changeMotorDebugState(editing: true)
      } else if oldValue == .motorDebug {
        changeMotorDebugState(editing: false)
      }
    }
  }

  private var motorDebugPane: some View {
    VStack {
      HStack {
        Text("Motor 1: ")
        Slider(value: $motor1, in: 0.0...1.0) { editing in
          if !editing {
            motor1 = 0.0
          }
        }.onChange(of: motor1, { oldValue, newValue in
          updated(motor: 1, value: motor1)
        })
      }
      HStack {
        Text("Motor 2: ")
        Slider(value: $motor2, in: 0.0...1.0) { editing in
          if !editing {
            motor2 = 0.0
          }
        }.onChange(of: motor2, { oldValue, newValue in
          updated(motor: 2, value: motor2)
        })
      }
      HStack {
        Text("Motor 3: ")
        Slider(value: $motor3, in: 0.0...1.0) { editing in
          if !editing {
            motor3 = 0.0
          }
        }.onChange(of: motor3, { oldValue, newValue in
          updated(motor: 3, value: motor3)
        })
      }
      HStack {
        Text("Motor 4: ")
        Slider(value: $motor4, in: 0.0...1.0) { editing in
          if !editing {
            motor4 = 0.0
          }
        }.onChange(of: motor4, { oldValue, newValue in
          updated(motor: 4, value: motor4)
        })
      }
      Button("Done") {
        activeSettingsPane = nil
      }
    }
  }

  var body: some View {
    ZStack {
      VStack {
        StatusBarView(controller)
          .padding(.top, 4)
        HStack {
          Spacer()
          leftStick
          Spacer()
          BLEStatusView(controller, armStatusController: armStatusController)
          Spacer()
          rightStick
          Spacer()
        }
        HStack(spacing: 24) {
          settingsMenu
          // Always-visible recording indicator + one-tap stop. Without it the
          // only sign that recording is active is the menu item's label, which
          // is hidden whenever the menu is closed.
          if recordingDebugData {
            Button("🔴 Stop Recording") {
              toggleRecording()
            }
            .tint(.red)
            .frame(minHeight: 44)
            .contentShape(Rectangle())
          }
        }
        .frame(maxWidth: .infinity, maxHeight: 44, alignment: .center)
      }
      .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .center)
      // Floats in the ZStack rather than taking a row in the VStack above.
      // The middle column (motor bars + pickers) and the stick controls are
      // both flexible-height and already consume the full screen, so giving
      // the preview real layout space squeezes the motor bars flat and
      // overflows the VStack past the top of the display.
      // 48pt clears the status bar capsule (~37pt incl. its top padding).
      CameraPreview()
        .frame(width: 120, height: 67.5)
        .cornerRadius(12)
        .clipped()
        .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .topTrailing)
        .padding(.top, 48)
        .padding(.trailing, 16)
      // EKF health read-out, mirrored into the opposite corner and floating
      // for the same reason as the preview: the middle column has no height
      // left to give it. Capped in width so it stays clear of that column,
      // and never hit-testable - the throttle knob travels up underneath it.
      EKFHealthReadoutView(status: controller.quadStatus)
        .frame(maxWidth: 200, alignment: .leading)
        .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .topLeading)
        .padding(.top, 48)
        .padding(.leading, 16)
        .allowsHitTesting(false)
      calibrationAlertHost(accelGyroCalibrationController)
      calibrationAlertHost(magnetometerCalibrationController)
      calibrationAlertHost(magnetometerMotorCalibrationController)
    }
    // The throttle stick is a thrust command in Stabilize and a vertical
    // velocity command in Alt-Hold/GPS, so its layout must follow the mode the
    // firmware is ACTUALLY flying - not the one the pilot asked for. Following
    // the request meant that selecting Alt-Hold snapped the stick to center
    // and transmitted 127.5 while the firmware was still in Stabilize, where
    // that value is a direct thrust command of roughly hover.
    .onChange(of: controller.activeFlightMode) { _, newValue in
      ContentView.leftStickConfiguration.applyThrottleBehavior(for: newValue)
    }
    .onAppear {
      ContentView.leftStickConfiguration.applyThrottleBehavior(for: controller.activeFlightMode)
      // Set up all controller connections when view appears
      if !bleDisabledFlag {
        controller.scan()
        GPSController.shared.provideBLEController(controller)
      }
      controller.delegate = self
      accelGyroCalibrationController.provideBLEController(controller)
      magnetometerCalibrationController.provideBLEController(controller)
      magnetometerMotorCalibrationController.provideBLEController(controller)
      armStatusController.provideBLEController(controller)
      joystickController.provideBLEController(controller)
      controller.updateArmStatusListener(armStatusController)
      // Inject the installed controller into the stick forwarder — accessing
      // the @StateObject is only safe once the view is installed
      stickForwarder.bleController = controller
    }
  }
  
  private func changeMotorDebugState(editing: Bool) {
    controller.updateMotorDebugStatus(inProgress: editing)
  }

  private func toggleRecording() {
    recordingDebugData = !recordingDebugData
    controller.recordDebugStateChange(record: recordingDebugData)
    if (recordingDebugData) {
      CameraController.shared.startRecording()
    } else {
      CameraController.shared.stopRecording()
    }
  }
  
  private func updated(motor: Int, value: Double) {
    controller.manualMotorDebugSpeed(motor: motor, speed: value)
  }
  
  // TODO: do something with these
  func didDisconnect() {
    
  }
  
  func didConnect() {
    
  }
}

struct ContentView_Previews: PreviewProvider {
  static var previews: some View {
    Group {
      ContentView(bleDisabled: true)
        .previewLayout(.fixed(width: 1000, height: 500))
    }
  }
}
