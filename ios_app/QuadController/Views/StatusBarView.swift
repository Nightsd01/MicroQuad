//
//  StatusBarView.swift
//  QuadController
//
//  Created by Brad Hesse on 7/7/26.
//

import SwiftUI

// Top-of-screen status bar: BLE connection + signal strength, GPS satellite
// count, and QEPO assist status.
struct StatusBarView: View {
  @ObservedObject var controller: BLEController
  @ObservedObject var status: QuadStatus
  @ObservedObject var gpsController = GPSController.shared

  init(_ controller: BLEController) {
    self.controller = controller
    self.status = controller.quadStatus
  }

  private var isConnected: Bool {
    switch controller.connectionState {
    case .connected, .ready:
      return true
    default:
      return false
    }
  }

  // Map RSSI (dBm) to the variable-fill level of the signal bars symbol
  private var signalLevel: Double {
    guard let rssi = status.rssi else { return 0.0 }
    switch rssi {
    case (-55.0)...:
      return 1.0
    case (-67.0)...:
      return 0.75
    case (-80.0)...:
      return 0.5
    case (-90.0)...:
      return 0.25
    default:
      return 0.1
    }
  }

  // Status text hierarchy while connected: telemetry must actually be
  // flowing (batches within 2s), then the drone's own reported stage -
  // "Telemetry ready" as a GATT-discovery milestone told us nothing
  private var connectionDetail: (text: String, color: Color) {
    switch controller.connectionState {
    case .disconnected:
      return (controller.bleStatus, .secondary)
    case .scanning:
      return ("Scanning…", .secondary)
    case .connecting:
      return ("Connecting…", .secondary)
    case .connected, .ready:
      guard controller.telemetryLive else {
        if controller.lastTelemetryReceivedDate == nil {
          return ("\(controller.deviceName) · waiting for telemetry…", .orange)
        }
        return ("\(controller.deviceName) · TELEMETRY LOST", .red)
      }
      switch status.droneStage {
      case .initializing:
        return ("\(controller.deviceName) · booting…", .secondary)
      case .waitingForStillness:
        return ("\(controller.deviceName) · hold still for gyro cal", .orange)
      case .gyroCalibrating:
        return ("\(controller.deviceName) · calibrating gyro…", .orange)
      case .calibrationInterrupted:
        return ("\(controller.deviceName) · moved — cal restarting", .orange)
      case .ready:
        return ("\(controller.deviceName) · ready", .primary)
      case .emergency:
        return ("EMERGENCY · power cycle drone", .red)
      case nil:
        return ("\(controller.deviceName) · connected", .primary)
      }
    }
  }

  @ViewBuilder
  private var connectionIcon: some View {
    switch controller.connectionState {
    case .connected, .ready:
      if status.droneStage == .emergency {
        Image(systemName: "exclamationmark.triangle.fill")
          .foregroundColor(.red)
      } else {
        Image(systemName: "cellularbars", variableValue: signalLevel)
          .foregroundColor(controller.telemetryLive ? .green : .orange)
      }
    case .scanning, .connecting:
      Image(systemName: "antenna.radiowaves.left.and.right")
        .foregroundColor(.orange)
        .symbolEffect(.variableColor.iterative, options: .repeating)
    case .disconnected:
      Image(systemName: "antenna.radiowaves.left.and.right.slash")
        .foregroundColor(.red)
    }
  }

  private var connectionSection: some View {
    let detail = connectionDetail
    return HStack(spacing: 6) {
      connectionIcon
      Text(detail.text)
        .foregroundColor(detail.color)
        .fontWeight(status.droneStage == .emergency ? .bold : .regular)
        .lineLimit(1)
    }
  }

  @ViewBuilder
  private var satelliteSection: some View {
    HStack(spacing: 4) {
      Text("🛰️")
      if isConnected, let gps = status.gpsData {
        Text("\(gps.satellites)")
          .bold()
          .foregroundColor(gps.fixQuality > 0 ? .green : .secondary)
      } else {
        Text("–")
          .foregroundColor(.secondary)
      }
    }
  }

  // Active flight mode + GPS estimate health (from FlightModeStatus telemetry)
  @ViewBuilder
  private var flightModeSection: some View {
    if let fm = status.flightModeStatus {
      if fm.requestedMode != fm.activeMode {
        // Requested but not granted (unhealthy or still engaging). The
        // firmware degrades one step at a time, so show what we actually got.
        Text("\(fm.activeMode.shortDisplayName)→\(fm.requestedMode.shortDisplayName)")
          .bold()
          .foregroundColor(.orange)
      } else if fm.activeMode == .stabilize {
        Text(fm.activeMode.shortDisplayName)
          .foregroundColor(.secondary)
      } else {
        Text(fm.activeMode.shortDisplayName)
          .bold()
          .foregroundColor(.green)
      }
      if fm.estimateHealthy, let est = status.horizontalEstimate {
        Text(String(format: "±%.1fm", est.posStd))
          .font(.caption)
          .foregroundColor(.secondary)
      }
    } else {
      Text("STAB")
        .foregroundColor(.secondary)
    }
  }

  // QEPO assist status: green check only when the drone's GPS module
  // acknowledged every uploaded record (firmware-confirmed via telemetry)
  @ViewBuilder
  private var qepoSection: some View {
    switch gpsController.qepoState {
    case .undetermined:
      Text("QEPO ⚪️")
    case .downloading:
      Text("QEPO ⬇️")
    case .uploading:
      HStack(spacing: 2) {
        Text("QEPO")
        ProgressView()
          .scaleEffect(0.6)
      }
    case .confirmed:
      Text("QEPO ✅")
    case .failed:
      Text("QEPO ❌")
    }
  }

  private var sectionDivider: some View {
    Divider()
      .frame(height: 16)
      .padding(.horizontal, 12)
  }

  var body: some View {
    HStack(spacing: 0) {
      connectionSection
      sectionDivider
      flightModeSection
      sectionDivider
      satelliteSection
      sectionDivider
      qepoSection
      sectionDivider
      BatteryStatusView(status)
        .frame(width: 90, height: 20)
    }
    .font(.callout)
    .padding(.horizontal, 16)
    .padding(.vertical, 6)
    .background(.ultraThinMaterial, in: Capsule())
  }
}


struct StatusBarView_Previews: PreviewProvider {
  static var previews: some View {
    let controller = BLEController()
    controller.connectionState = .connected
    controller.telemetryLive = true
    controller.quadStatus.rssi = -62
    controller.quadStatus.droneStage = .ready
    return StatusBarView(controller)
      .previewLayout(.fixed(width: 700, height: 80))
  }
}
