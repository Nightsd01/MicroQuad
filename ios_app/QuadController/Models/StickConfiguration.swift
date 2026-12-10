//
//  StickConfiguration.swift
//  QuadController
//
//  Created by Brad Hesse on 10/25/20.
//

import Foundation

public enum PrimaryStickLocation {
  case begin
  case center
  case end
}

public enum StickType {
  case left
  case right
}

public class StickConfiguration : ObservableObject {
  let identifier : Int
  let stickAxis : Axis
  let vibrates : Bool
  let tolerance : Double
  let stickType : StickType
  let horizontalDefaultStickLocation : PrimaryStickLocation

  // Mutable because the throttle stick's behavior follows the flight mode: a
  // thrust command in Stabilize (rests at the bottom, holds where you leave
  // it) versus a climb-rate command in Alt-Hold/GPS (springs back to center,
  // which is hover). See applyThrottleBehavior(for:).
  @Published var returnsToDefaultForAxes : Set<Axis>
  @Published var verticalDefaultStickLocation : PrimaryStickLocation

  init(identifier : Int,
       returnsToDefaultForAxes : Set<Axis> = Set<Axis>(),
       vibrates : Bool,
       axis : Axis = .none,
       tolerance : Double = 20.0,
       stickType: StickType,
       horizontalDefaultStickLocation : PrimaryStickLocation = .center,
       verticalDefaultStickLocation : PrimaryStickLocation = .center) {
    self.identifier = identifier
    self.returnsToDefaultForAxes = returnsToDefaultForAxes
    self.stickAxis = axis
    self.vibrates = vibrates
    self.tolerance = tolerance
    self.stickType = stickType
    self.horizontalDefaultStickLocation = horizontalDefaultStickLocation
    self.verticalDefaultStickLocation = verticalDefaultStickLocation
  }

  // Stabilize: the stick IS the thrust command, so it starts at the bottom
  // (motors idle) and stays wherever the pilot leaves it - exactly how a
  // physical throttle behaves.
  //
  // Alt-Hold / GPS: the stick is a vertical-velocity command, so it springs
  // back to center where the vehicle holds its captured altitude. Yaw (the
  // horizontal axis) springs back in every mode.
  func applyThrottleBehavior(for mode: FlightMode) {
    guard stickType == .left else { return }
    let centered = mode.usesCenteredThrottleStick
    let newDefault: PrimaryStickLocation = centered ? .center : .begin
    let newAxes: Set<Axis> = centered ? [.vertical, .horizontal] : [.horizontal]
    if verticalDefaultStickLocation != newDefault {
      verticalDefaultStickLocation = newDefault
    }
    if returnsToDefaultForAxes != newAxes {
      returnsToDefaultForAxes = newAxes
    }
  }
}

extension PrimaryStickLocation: Equatable {}
