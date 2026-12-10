//
//  CalibrationController.swift
//  QuadController
//
//  Created by Brad Hesse on 11/30/24.
//

import Foundation

import SwiftUI

class CalibrationController : ObservableObject, BLESensorCalibrationDelegate {
  private weak var bleController : BLEController?
  
  public let calibrationSensorType : CalibrationType
  
  @Published public var currentAlert : AlertData?
  
  init(calibrationType : CalibrationType) {
    calibrationSensorType = calibrationType
  }
  
  func provideBLEController(_ controller : BLEController) {
    self.bleController = controller
    self.bleController?.addCalibrationDelegate(forSensorType: calibrationSensorType, calibrationDelegate: self)
  }
  
  private func updateAlertData(_ title : String, _ request : CalibrationRequest) {
    switch request {
      case .PlaceFlat,
          .PitchUp,
          .PitchDown,
          .UpsideDown,
          .RollRight,
          .RollLeft,
          .Roll360:
          self.currentAlert = AlertData(title: title, buttons: [
            AlertButton(text: "Next", action: { [weak self] in
              guard let sensorType = self?.calibrationSensorType else {
                return
              }
              self?.bleController?.sendCalibrationUpdate(forSensorType: sensorType, response: .Continue)
            }),
            AlertButton(text: "Cancel", action: { [weak self] in
              guard let sensorType = self?.calibrationSensorType else {
                return
              }
              self?.bleController?.sendCalibrationUpdate(forSensorType: sensorType, response: .Cancel)
            })
          ])
          break
        case .Complete, .Failed:
          self.currentAlert = AlertData(title: title, buttons: [AlertButton(text: "Done", action: {})])
        case .NotArmed:
          self.currentAlert = AlertData(title: title, buttons: [
            AlertButton(text: "Arm & Proceed", action: { [weak self] in
              guard let self = self, let controller = self.bleController else {
                return
              }
              // Both writes are handled in order on the firmware's BLE task,
              // so the calibration start sees the quad armed
              controller.updateArmStatus(armed: true)
              controller.sendCalibrationUpdate(forSensorType: self.calibrationSensorType, response: .Start)
            }),
            // No BLE response on cancel: the firmware isn't waiting on one,
            // and its mag-motor handler restarts the calibration for ANY
            // response it receives
            AlertButton(text: "Cancel", action: {})
          ])
        default:
          fatalError("Received unacceptable CalibrationRequest case")
    }
  }
  
  // MARK: BLESensorCalibrationDelegate Functions
  func didGetCalibrationRequest(_ request: CalibrationRequest) {
    var alert : String!
    switch request {
      case .PlaceFlat:
        alert = "Place flat"
        break
      case .PitchUp:
        alert = "Pitch up 90 degrees"
        break
      case .PitchDown:
        alert = "Pitch down 90 degrees"
        break
      case .UpsideDown:
        alert = "Upside down"
        break
      case .RollRight:
        alert = "Roll right 90 degrees"
        break
      case .RollLeft:
        alert = "Roll left 90 degrees"
        break
      case .Roll360:
        alert = "Roll the device across all orientations"
        break
      case .Complete:
        alert = "Calibration completed successfully"
        break
      case .Failed:
        alert = "Calibration failed"
        break
      case .NotArmed:
        alert = "Not armed - this calibration will spin all motors. Secure the quad, then proceed"
        break
      default:
        fatalError("Received unacceptable CalibrationRequest case")
    }
    updateAlertData(alert, request)
    print("Showing calibration alert: \(alert ?? "Invalid")")

  }
}
