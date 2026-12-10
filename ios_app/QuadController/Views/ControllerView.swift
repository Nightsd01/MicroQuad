//
//  ControllerView.swift
//  QuadController
//
//  Created by Brad Hesse on 10/25/20.
//

import AudioToolbox
import SwiftUI

public protocol ControllerViewDelegate {
  func updatedStickLocation(_ sender : ControllerView, x : Double, y : Double, endGesture : Bool);
}

public struct ControllerView : View {
  @ObservedObject var bluetoothStickController: BluetoothStickController
  
  private static var currentId = 0
  
  public var controllerId : Int
  
  public var controlDelegate : ControllerViewDelegate? {
    didSet {
      print("Set control delegate!")
    }
  }
  
  private var kSize : CGSize {
    return bluetoothStickController.isConnected ? CGSize(width: 100, height: 100) : CGSize(width: 200, height: 200)
  }
  
  @State private var dragOffset : CGPoint?
  
  @State private var withinMagneticTolerance = true

  @ObservedObject private var configuration : StickConfiguration

  private var lastDragDate : Date?
  
  private let impactGenerator = UIImpactFeedbackGenerator(style: .medium)
  
  init(_ configuration : StickConfiguration, _ bluetoothStickController: BluetoothStickController) {
    self.configuration = configuration
    self.controllerId = ControllerView.currentId
    self.bluetoothStickController = bluetoothStickController
    ControllerView.currentId += 1
  }
  
  public var body : some View {
    let controlColor = Color(red: 0.5, green: 0.5, blue: 0.5, opacity: 1.0);
    
    GeometryReader(content: { geometry in
      let btStickValues = configuration.stickType == .left ? bluetoothStickController.leftStickValues : bluetoothStickController.rightStickValues
      
      ZStack {
        RoundedRectangle(cornerRadius: 5.0, style: .continuous)
          .fill(controlColor)
          .frame(width: kSize.width / 5.0, height: kSize.height, alignment: .center)
          .animation(.linear, value: dragOffset)
          .animation(.linear, value: btStickValues)
        RoundedRectangle(cornerRadius: 5.0, style: .continuous)
          .fill(controlColor)
          .frame(width: kSize.width, height: kSize.height / 5.0, alignment: .center)
          .animation(.linear, value: dragOffset)
          .animation(.linear, value: btStickValues)
        Circle()
          .frame(width: kSize.width / 2.0, height: kSize.height / 2.0, alignment: /*@START_MENU_TOKEN@*/.center/*@END_MENU_TOKEN@*/)
          .position(offsetToCoordinate(geometry))
          .animation(.linear, value: dragOffset)
          .animation(.linear, value: btStickValues)
          .gesture(
            DragGesture(minimumDistance: 0.0)
              .onChanged { handleDrag($0, geometry) }
              .onEnded { handleDragEnd($0, geometry) }
          )
      }
      .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .center)
      // A flight mode switch changes what the throttle stick MEANS. A stick
      // parked at 70% travel in Stabilize would read as "climb at max rate"
      // the instant Alt-Hold engages, so snap it to center and transmit that
      // immediately. Going the other way we deliberately keep the current
      // position: Stabilize's center is ~hover throttle, and snapping to the
      // bottom would cut thrust mid-air.
      .onChange(of: configuration.verticalDefaultStickLocation) { _, newValue in
        guard newValue == .center else { return }
        dragOffset = defaultDragOffset()
        handlePositionUpdate(endGesture: true)
      }
    })
  }

  private func offsetToCoordinate(_ geometry : GeometryProxy) -> CGPoint {
    guard bluetoothStickController.isConnected,
            let stickPosition = configuration.stickType == .left ? bluetoothStickController.leftStickValues : bluetoothStickController.rightStickValues else {
      // Bluetooth joystick not connected
      let offset = dragOffset ?? defaultDragOffset()
      return CGPoint(x: geometry.frame(in: .local).minX + (geometry.size.width / 2.0) + offset.x,
                     y: geometry.frame(in: .local).minY + (geometry.size.height / 2.0) + offset.y)
    }
    
    let offset = CGPoint(x: kSize.width * Double(stickPosition.x) / 2.0, y: kSize.height * Double(stickPosition.y) / -2.0)
    return CGPoint(x: geometry.frame(in: .local).minX + (geometry.size.width / 2.0) + offset.x,
                   y: geometry.frame(in: .local).minY + (geometry.size.height / 2.0) + offset.y)
  }
  
  // Offsets are in the control's own coordinate space, where the travel limit
  // is half the control's size - the same clamp handleDrag applies. It has to
  // track kSize, which halves when a physical gamepad is connected; a
  // hardcoded 100 put `.begin` off the bottom of the small control and
  // produced a negative (below-zero) throttle value.
  private func defaultDragOffset() -> CGPoint {
    var horizontal = 0.0
    var vertical = 0.0

    switch configuration.verticalDefaultStickLocation {
      case .begin:
        vertical = kSize.height / 2.0
        break
      case .center:
        vertical = 0.0
        break
      case .end:
        vertical = -(kSize.height / 2.0)
        break
    }
    switch configuration.horizontalDefaultStickLocation {
    case .begin:
      horizontal = kSize.width / 2.0
      break
    case .center:
      horizontal = 0.0
      break
    case .end:
      horizontal = -(kSize.width / 2.0)
      break
    }
    return CGPoint(x: horizontal, y: vertical)
  }

  private func handleDragEnd(_ gesture : DragGesture.Value, _ geometry : GeometryProxy) {
    guard !configuration.returnsToDefaultForAxes.isEmpty else { return }
    let defaultOffset = defaultDragOffset()
    var newOffset = dragOffset ?? defaultOffset

    // Per-axis, whether or not the gesture ended inside the control. Resetting
    // both axes on a drag-off (as this used to) would slam Stabilize's
    // non-spring throttle to the bottom and cut thrust the moment a thumb
    // slid off the pad.
    if (configuration.returnsToDefaultForAxes.contains(.horizontal)) {
      newOffset.x = defaultOffset.x
    }
    if (configuration.returnsToDefaultForAxes.contains(.vertical)) {
      newOffset.y = defaultOffset.y
    }
    dragOffset = newOffset
    handlePositionUpdate(endGesture: true)
  }
  
  private func handleDrag(_ gesture : DragGesture.Value, _ geometry : GeometryProxy) {
    let frame = geometry.frame(in: .local)
    let loc = gesture.location
    let center = CGPoint(x: frame.width / 2, y: frame.height / 2)
    let centerOffset = CGPoint(x: loc.x - center.x, y: loc.y - center.y)
    
    var newOffset = CGPoint.zero
    
    if (configuration.stickAxis == .vertical
        && Double(abs(centerOffset.x)) <= configuration.tolerance) {
      newOffset = CGPoint(x: 0.0, y: centerOffset.y)
    } else if (configuration.stickAxis == .horizontal
               && Double(abs(centerOffset.y)) <= configuration.tolerance) {
      newOffset = centerOffset
    } else if (loc.x >= frame.minX
               && loc.x <= frame.maxX
               && loc.y >= frame.minY
               && loc.y <= frame.maxY) {
      newOffset = centerOffset
    }
    
    let offset = Double(abs(configuration.stickAxis == .vertical
                              ? centerOffset.x
                              : centerOffset.y))
    
    if (configuration.vibrates && offset <= configuration.tolerance && !withinMagneticTolerance) {
      withinMagneticTolerance = true
      vibrate()
    } else if (configuration.vibrates && offset >= configuration.tolerance && withinMagneticTolerance) {
      withinMagneticTolerance = false
      vibrate()
    }
    
    newOffset.x = max(0 - (kSize.width / 2), newOffset.x)
    newOffset.x = min(kSize.width / 2, newOffset.x)
    newOffset.y = max(0 - (kSize.height / 2), newOffset.y)
    newOffset.y = min(kSize.height / 2, newOffset.y)
    dragOffset = newOffset

    handlePositionUpdate(endGesture: false)
  }

  private func handlePositionUpdate(endGesture : Bool) {
    guard let dragOffset = dragOffset else { return }
    let offset = CGPoint(x: (dragOffset.x + (kSize.width / 2)) / kSize.width,
                         y: 1.0 - ((dragOffset.y + (kSize.height / 2)) / kSize.height))
    controlDelegate?.updatedStickLocation(self, x: Double(offset.x), y: Double(offset.y), endGesture: endGesture)
  }
  
  private func vibrate() {
    impactGenerator.impactOccurred(intensity: 1.0)
  }
}

struct ControllerView_Previews: PreviewProvider {
  static var previews: some View {
    let bluetoothJoystickController = BluetoothStickController()
    ControllerView(
      StickConfiguration(
        identifier: 0,
        returnsToDefaultForAxes: Set<Axis>([.horizontal]),
        vibrates: true,
        axis: .vertical,
        stickType: .left,
        verticalDefaultStickLocation: .begin),
      bluetoothJoystickController /* bluetoothStickController */)
  }
}
