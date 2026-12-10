//
//  PIDDebuggerView.swift
//  QuadController
//
//  Created by Brad Hesse on 3/18/25.
//

import SwiftUI

func axisName(axis : ControlAxis) -> String
{
  switch (axis) {
    case .Yaw:
      return "Yaw"
    case .Pitch:
      return "Pitch"
    case .Roll:
      return "Roll"
    case .Vertical:
      return "Vertical"
    case .Horizontal:
      return "Horizontal"
    case .Altitude:
      return "Altitude"
    default:
      fatalError("Undefined control axis \(axis)")
  }
}

func pidTypeName(pidType: PIDType) -> String
{
  switch (pidType) {
    case .Angle:
      return "Angle"
    case .Rate:
      return "Rate"
    case .VerticalVelocity:
        return "Vertical Velocity"
    case .HorizontalVelocity:
        return "Horizontal Velocity (GPS)"
    case .Position:
        return "Position Hold (GPS)"
    case .AltitudeRate:
        return "Climb Rate (Alt-Hold / GPS)"
    case .AltitudePosition:
        return "Altitude Hold (Alt-Hold / GPS)"
    default:
        fatalError("Undefined PID type \(pidType)")
  }
}

struct PIDSlidersView: View {
  // Title shown at the top of the view (e.g. "Angle PID" or "Rate PID")
  let axis : ControlAxis
  let pidType : PIDType
  let changeHandler : (PIDType, ControlAxis, PIDValues) -> Void
  
  // Bindings to the actual values for P, I, and D
  @State var pValue: Double
  @State var iValue: Double
  @State var dValue: Double
  
  init(
    axis: ControlAxis,
    pidType: PIDType,
    changeHandler: @escaping (PIDType, ControlAxis, PIDValues) -> Void,
    initialValues: PIDValues,
    pRange: ClosedRange<Double> = 0.0...10.0,
    iRange : ClosedRange<Double> = 0.0...1.0,
    dRange : ClosedRange<Double> = 0.0...0.1,
    titleOverride : String? = nil
  ) {
    self.axis = axis
    self.pidType = pidType
    self.changeHandler = changeHandler
    self.pValue = Double(initialValues.proportional)
    self.iValue = Double(initialValues.integral)
    self.dValue = Double(initialValues.derivative)
    self.pRange = pRange
    self.iRange = iRange
    self.dRange = dRange
    self.titleOverride = titleOverride
  }

  // Each slider can have its own adjustable value range
  let pRange : ClosedRange<Double>
  let iRange : ClosedRange<Double>
  let dRange : ClosedRange<Double>
  // The axis name alone is ambiguous when one axis carries several loops
  // (Horizontal has velocity + position; Altitude has rate + hold)
  let titleOverride : String?
  
  func getValues() -> PIDValues {
    PIDValues(proportional: Float32(pValue), integral: Float32(iValue), derivative: Float32(dValue))
  }
  
  var body: some View {
    VStack(alignment: .leading, spacing: 16) {
      // Title at the top
      Text(titleOverride ?? axisName(axis: axis))
        .font(.headline)
      
      // Sliders for P, I, D
      VStack(alignment: .leading, spacing: 12) {
        
        // P
        Text("P: \(pValue, specifier: "%.3f")")
        Slider(value: $pValue, in: pRange)
          .onChange(of: pValue) { oldValue, newValue in
            changeHandler(pidType, axis, getValues())
          }
        
        // I
        Text("I: \(iValue, specifier: "%.3f")")
        Slider(value: $iValue, in: iRange)
          .onChange(of: iValue) { oldValue, newValue in
            changeHandler(pidType, axis, getValues())
          }
        
        // D
        Text("D: \(dValue, specifier: "%.3f")")
        Slider(value: $dValue, in: dRange)
          .onChange(of: dValue) { oldValue, newValue in
            changeHandler(pidType, axis, getValues())
          }
      }
    }
    .padding()
  }
}

struct PIDDebuggerView: View {
  let pidType : PIDType
  let changeHandler : (PIDType, ControlAxis, PIDValues) -> Void
  let gains : PIDGains
  
  init(pidType: PIDType, changeHandler: @escaping (PIDType, ControlAxis, PIDValues) -> Void, initialGains: PIDGains) {
    self.pidType = pidType
    self.changeHandler = changeHandler
    self.gains = initialGains
  }
  
  var body: some View {
    VStack {
      Text(pidTypeName(pidType: pidType))
        .font(.title3)
      PIDSlidersView(
        axis: .Yaw,
        pidType: pidType,
        changeHandler: changeHandler,
        initialValues: gains.yawGains
      )
      PIDSlidersView(
        axis: .Pitch,
        pidType: pidType,
        changeHandler: changeHandler,
        initialValues: gains.pitchGains
      )
      PIDSlidersView(
        axis: .Roll,
        pidType: pidType,
        changeHandler: changeHandler,
        initialValues: gains.rollGains
      )
    }
  }
}

// Wrapper view to handle PID controller initialization
struct PIDPopoverView: View {
  let bleController: BLEController
  @State private var pidController: PIDController?
  
  var body: some View {
    Group {
      if let pidController = pidController {
        PIDAllAxisView(controller: pidController, initialGains: pidController.gains)
      } else {
        Text("Initializing...")
          .onAppear {
            let newController = PIDController(controller: bleController)
            bleController.pidController = newController
            pidController = newController
          }
      }
    }
  }
}

struct PIDAllAxisView: View {
  @ObservedObject var controller : PIDController
  let initialGains : PIDsContainer
  @State var pids : PIDsContainer
  
  init(controller: PIDController, initialGains: PIDsContainer) {
    self.controller = controller
    self.initialGains = initialGains
    self.pids = initialGains
  }
  
  func updateGains(existing : inout PIDGains, newValues : PIDValues, type : PIDType, axis : ControlAxis)
  {
    switch (axis) {
    case .Yaw:
      existing.yawGains = newValues
      break
    case .Pitch:
      existing.pitchGains = newValues
      break
    case .Roll:
      existing.rollGains = newValues
      break
    default:
      fatalError("Invalid gains axis: \(axis)")
    }
  }
  
  var body: some View {
    let changeHandler : (PIDType, ControlAxis, PIDValues) -> Void = { type, axis, values in
      switch (type) {
        case .Angle:
          self.updateGains(existing: &self.pids.angleValues, newValues: values, type: .Angle, axis: axis)
          controller.updatePids(axis: axis, type: type, newGains: self.pids.angleValues)
          break
        case .Rate:
          self.updateGains(existing: &self.pids.rateValues, newValues: values, type: .Rate, axis: axis)
          controller.updatePids(axis: axis, type: type, newGains: self.pids.rateValues)
          break
      case .VerticalVelocity:
        self.pids.verticalGains = values
        controller.updatePidValues(axis: axis, type: type, newValues: self.pids.verticalGains)
      case .HorizontalVelocity:
        self.pids.horizontalVelocityGains = values
        controller.updatePidValues(axis: axis, type: type, newValues: self.pids.horizontalVelocityGains)
      case .Position:
        self.pids.positionGains = values
        controller.updatePidValues(axis: axis, type: type, newValues: self.pids.positionGains)
      case .AltitudeRate:
        self.pids.altitudeRateGains = values
        controller.updatePidValues(axis: axis, type: type, newValues: self.pids.altitudeRateGains)
      case .AltitudePosition:
        self.pids.altitudeGains = values
        controller.updatePidValues(axis: axis, type: type, newValues: self.pids.altitudeGains)
      default:
        fatalError("Unknown PID type \(type)")
      }
    }
    ScrollView {
      VStack {
        HStack {
          PIDDebuggerView(pidType: .Angle, changeHandler: changeHandler, initialGains: initialGains.angleValues)
          PIDDebuggerView(pidType: .Rate, changeHandler: changeHandler, initialGains: initialGains.rateValues)
        }
        PIDSlidersView(
          axis: .Vertical,
          pidType: .VerticalVelocity,
          changeHandler: changeHandler,
          initialValues: initialGains.verticalGains,
          dRange: 0.0...3.0,
          titleOverride: "Vertical (Stabilize throttle)"
        )
        // The climb-rate loop's error is in true m/s and its output is in
        // throttle counts (hover ≈ 93 of 255), so kP reads as "throttle counts
        // per m/s" - a far larger scale than the Stabilize loop above.
        Text("Alt-Hold / GPS Vertical Loops")
          .font(.title3)
        HStack {
          PIDSlidersView(
            axis: .Altitude,
            pidType: .AltitudeRate,
            changeHandler: changeHandler,
            initialValues: initialGains.altitudeRateGains,
            pRange: 0.0...60.0,
            iRange: 0.0...20.0,
            dRange: 0.0...10.0,
            titleOverride: "Climb Rate (counts per m/s)"
          )
          PIDSlidersView(
            axis: .Altitude,
            pidType: .AltitudePosition,
            changeHandler: changeHandler,
            initialValues: initialGains.altitudeGains,
            pRange: 0.0...3.0,
            iRange: 0.0...0.5,
            dRange: 0.0...0.5,
            titleOverride: "Altitude Hold (m/s per m)"
          )
        }
        Text("GPS Mode Outer Loops")
          .font(.title3)
        HStack {
          PIDSlidersView(
            axis: .Horizontal,
            pidType: .HorizontalVelocity,
            changeHandler: changeHandler,
            initialValues: initialGains.horizontalVelocityGains,
            pRange: 0.0...5.0,
            iRange: 0.0...2.0,
            dRange: 0.0...0.5,
            titleOverride: "Horizontal Velocity"
          )
          PIDSlidersView(
            axis: .Horizontal,
            pidType: .Position,
            changeHandler: changeHandler,
            initialValues: initialGains.positionGains,
            pRange: 0.0...3.0,
            iRange: 0.0...0.5,
            dRange: 0.0...0.5,
            titleOverride: "Position Hold"
          )
        }
        Button("Reset to defaults") {
          pids = controller.resetToDefaults()
        }
      }
    }
  }
}
