//
//  BLEStatusView.swift
//  QuadController
//
//  Created by Brad Hesse on 1/23/21.
//

import SwiftUI

struct BLEStatusView: View {
  var controller : BLEController
  @ObservedObject var status : QuadStatus
  @ObservedObject var armStatusController : ArmStatusController
  @State private var localArmedState: Bool = false
  @State private var localFlightMode: FlightMode = .stabilize
  
  init(_ controller : BLEController, armStatusController : ArmStatusController) {
    self.controller = controller
    self.status = controller.quadStatus
    self.armStatusController = armStatusController
  }
  
  // Explains why the firmware is flying something other than what was asked
  // for. It degrades one step at a time - GPS falls back to Alt-Hold when only
  // the GPS estimate is bad, and all the way to Stabilize when the altitude
  // estimate is unusable too.
  private func flightModeDegradationMessage(_ fm: FlightModeStatusData) -> String {
    if !fm.altitudeHealthy {
      return "\(fm.requestedMode.displayName) unavailable — flying Stabilize (no altitude estimate)"
    }
    if fm.requestedMode == .GPS && !fm.estimateHealthy {
      return "GPS unavailable — flying Alt-Hold (position estimate unhealthy)"
    }
    return "\(fm.requestedMode.displayName) engaging…"
  }

  // The estimator hit a non-finite state and restored itself, so the attitude
  // it fed the controller may have been wrong for a moment. The count is since
  // the drone booted, so this stays up until it is power-cycled.
  private func ekfResetWarning(_ ekf: EKFHealthData) -> String {
    return "⚠️ EKF RESET ×\(ekf.stateResets) — attitude may have glitched"
  }

  // Convert decimal degrees to degrees/minutes/seconds format
  private func formatCoordinate(_ decimal: Float32, isLatitude: Bool) -> String {
    let absDecimal = abs(decimal)
    let degrees = Int(absDecimal)
    let minutesDecimal = (absDecimal - Float32(degrees)) * 60
    let minutes = Int(minutesDecimal)
    let secondsDecimal = (minutesDecimal - Float32(minutes)) * 60
    let seconds = Int(secondsDecimal)
    
    let direction = if isLatitude {
      decimal >= 0 ? "N" : "S"
    } else {
      decimal >= 0 ? "E" : "W"
    }
    
    return "\(direction)\(degrees)°\(minutes)'\(seconds)\""
  }
  
  // Get appropriate emoji for HDOP quality
  private func hdopEmoji(_ hdop: Float32, fixQuality: UInt8) -> String {
    if fixQuality == 0 {
      return "❌"  // No fix
    } else if hdop <= 2.0 {
      return "✅"  // Excellent
    } else if hdop <= 5.0 {
      return "⚠️"  // Good/moderate
    } else {
      return "❌"  // Poor
    }
  }
  
  var body: some View {
    VStack {
      VStack {
        Spacer()
        VStack(spacing: 14.0) {
          HStack(spacing: 14.0) {
            MotorStatusView(status: status, motorId: 3)
              .foregroundColor(.clear)
            MotorStatusView(status: status, motorId: 1)
              .foregroundColor(.clear)
          }
          HStack(spacing: 14.0) {
            MotorStatusView(status: status, motorId: 2)
              .foregroundColor(.clear)
            MotorStatusView(status: status, motorId: 4)
              .foregroundColor(.clear)
          }
        }
        Picker(selection: $localArmedState, label: Text("Arm Status"), content: {
          Text("Disarmed").tag(false)
          Text("Armed").tag(true)
        }).pickerStyle(SegmentedPickerStyle())
        .onChange(of: localArmedState) { oldValue, newValue in
          if newValue != armStatusController.armed {
            armStatusController.armed = newValue
            // Send update to quadcopter directly without toggling
            controller.updateArmStatus(armed: newValue)
          }
        }
        .onAppear {
          localArmedState = armStatusController.armed
        }
        .onChange(of: armStatusController.armed) { oldValue, newValue in
          // Sync external changes to local state
          if localArmedState != newValue {
            localArmedState = newValue
          }
          // Also sync to QuadStatus for UI consistency
          status.armed = newValue
        }
        // Flight mode selector. The firmware health-gates the assisted modes
        // and degrades one step at a time (GPS -> Alt-Hold -> Stabilize), so
        // the active mode can differ from the request; the status text below
        // shows the discrepancy.
        Picker(selection: $localFlightMode, label: Text("Flight Mode"), content: {
          Text("Stabilize").tag(FlightMode.stabilize)
          Text("Alt-Hold").tag(FlightMode.altitudeHold)
          Text("GPS").tag(FlightMode.GPS)
        }).pickerStyle(SegmentedPickerStyle())
        .onChange(of: localFlightMode) { oldValue, newValue in
          controller.setRequestedFlightMode(newValue)
        }
        if let fm = status.flightModeStatus, fm.requestedMode != fm.activeMode {
          Text(flightModeDegradationMessage(fm))
            .font(.caption)
            .foregroundColor(.orange)
            .lineLimit(1)
            .minimumScaleFactor(0.6)
        }
        MemoryStatusView(status: status)
          .frame(height: 64)
          // Nothing else shows an EKF recovery in the air, so this is filled
          // red. It is drawn OVER the memory view instead of taking a row of
          // its own: this column has no height to spare, and a row that
          // appears in mid-flight would move the Arm and flight-mode pickers
          // above it.
          .overlay(alignment: .top) {
            if let ekf = status.ekfHealth, ekf.stateResets > 0 {
              Text(ekfResetWarning(ekf))
                .font(.caption)
                .bold()
                .foregroundColor(.white)
                .lineLimit(1)
                .minimumScaleFactor(0.6)
                .padding(.horizontal, 8)
                .background(Color.red, in: Capsule())
                .allowsHitTesting(false)
            }
          }
      }
      Spacer()
      VStack{
        if let euler = status.euler {
          HStack {
            Text("IMU: ").bold()
            Text(String(format: "%.2f°  %.2f°  %.2f°  %.2fm ⇅%.2fm/s \(status.imuUpdateRateHz ?? 0)Hz",
                        euler.yaw,
                        euler.pitch,
                        euler.roll,
                        status.altitudeEstimate ?? 0.0,
                        status.verticalVelocityEstimate ?? 0.0))
              .lineLimit(1)
              .minimumScaleFactor(0.5)
          }
        } else {
          Text("No IMU").bold()
        }
        if let mag = status.magRaw {
          HStack {
            Text("Mag: ").bold()
            Text(String(format: "(%.2f°) %.2f  %.2f  %.2f, %.2f Gauss", mag.heading, mag.xyz.x, mag.xyz.y, mag.xyz.z, sqrt(pow(mag.xyz.x, 2) + pow(mag.xyz.y, 2) + pow(mag.xyz.z, 2))))
              .lineLimit(1)
              .minimumScaleFactor(0.5)
          }
        } else {
          Text("No Mag").bold()
        }
        if let gps = status.gpsData {
          HStack {
            Text("GPS: ").bold()
            if gps.fixQuality > 0 && (gps.latitude != 0.0 || gps.longitude != 0.0) {
              // Valid fix with coordinates
              Text("\(formatCoordinate(gps.latitude, isLatitude: true)) \(formatCoordinate(gps.longitude, isLatitude: false))  \(hdopEmoji(gps.hdop, fixQuality: gps.fixQuality))\(String(format: "%.1fm", gps.hdop))")
                .lineLimit(1)
                .minimumScaleFactor(0.5)
            } else {
              // No valid fix but GPS is responding
              Text("Searching...  \(hdopEmoji(gps.hdop, fixQuality: gps.fixQuality))\(gps.fixQuality != 0 ? String(format: "%.1fm", gps.hdop) : "")")
                .lineLimit(1)
                .minimumScaleFactor(0.5)
            }
          }
        } else {
          HStack {
            Text("GPS: ").bold()
            Text("No GPS")
          }
        }
        // Alt-Hold / GPS vertical loop. Only meaningful once airborne in an
        // assisted mode, and it is the only in-flight view of whether the
        // loop is tracking its target or fighting it.
        if let alt = status.altitudeHoldState, alt.airborne {
          HStack {
            Text("Alt: ").bold()
            Text(String(format: "%.2fm →%.2fm (%+.2f)  cmd %+.2f act %+.2f m/s  thr %.0f/%.0f",
                        alt.altitude,
                        alt.targetAltitude,
                        alt.altitudeError,
                        alt.climbCommand,
                        alt.verticalVelocity,
                        alt.baseThrottle,
                        alt.hoverThrottle))
              .lineLimit(1)
              .minimumScaleFactor(0.5)
              .foregroundColor(abs(alt.altitudeError) > 0.5 ? .orange : .primary)
          }
          // Why the motors may keep running after a touchdown: the firmware
          // does not trust "low and not moving" right now
          if alt.landingDetectionOff {
            HStack {
              Text("Land: ").bold()
              Text("auto-stop held off (altitude estimate stepped) - disarm by hand")
                .lineLimit(1)
                .minimumScaleFactor(0.5)
                .foregroundColor(.orange)
            }
          }
        }
      }
      Spacer()
    }
  }
  
}

// Compact read-out of the rest of the EKFHealthStatus telemetry: what the
// estimator is skipping or gating out right now, per second, and what it has
// had to do since the drone booted. stateResets is not repeated here -
// BLEStatusView raises it as a warning.
struct EKFHealthReadoutView: View {
  @ObservedObject var status : QuadStatus

  // "–" until QuadStatus can measure a rate (the first reports after a connect
  // or reboot, and around a gap in telemetry). Rounded up so that a single
  // rejection in the interval never reads as zero.
  private func perSecond(_ rate: Double?) -> String {
    guard let rate = rate else { return "–" }
    return String(format: "%.0f", rate.rounded(.up))
  }

  // Accelerometer attitude corrections skipped for vibration / because the
  // drone was accelerating, and the longest IMU sample interval of the last
  // report period
  private func accelSummary(_ ekf: EKFHealthData) -> String {
    return "vib \(perSecond(ekf.rates?.accelVibrationSkips))/s · norm \(perSecond(ekf.rates?.accelNormSkips))/s"
      + String(format: " · max dt %.1fms", ekf.maxImuDtMs)
  }

  // Sensor samples being gated out. REJ marks a sensor whose most recent
  // sample was rejected; FRC (compass only) means it has disagreed for so
  // long that it is being fused anyway, with limited authority. The two mag
  // figures are field-strength + direction (innovation) rejects.
  private func gateSummary(_ ekf: EKFHealthData) -> String {
    return "mag\(ekf.magForced ? " FRC" : (ekf.magRejecting ? " REJ" : "")) \(perSecond(ekf.rates?.magStrengthRejects))+\(perSecond(ekf.rates?.magInnovationRejects))/s"
      + " · baro\(ekf.baroRejecting ? " REJ" : "") \(perSecond(ekf.rates?.baroRejects))/s"
      + " · rng\(ekf.rangeRejecting ? " REJ" : "") \(perSecond(ekf.rates?.rangeRejects))/s"
  }

  // Totals since boot: times the heading was set straight from the compass (1
  // after a normal boot), level changes taken up without a correction of the
  // vertical speed (rangefinder + barometer; the barometer's only with
  // firmware that reports it), non-finite or absurd sensor samples refused,
  // and main-loop stalls over 20 ms
  private func totalsSummary(_ ekf: EKFHealthData) -> String {
    let reanchors = ekf.hasExtendedCounters ? "\(ekf.rangeReanchors)+\(ekf.baroReanchors)" : "\(ekf.rangeReanchors)"
    return "align \(ekf.magRealigns) · re-anchor \(reanchors) · bad in \(ekf.rejectedInputs) · stall \(ekf.longDtPredicts)"
  }

  // Compass totals since boot: samples fused with limited authority after the
  // heading disagreed for too long, and times the heading uncertainty was
  // held because no compass sample was fused
  private func compassTotalsSummary(_ ekf: EKFHealthData) -> String {
    return "mag forced \(ekf.magForcedFusions) · yaw hold \(ekf.yawHolds)"
  }

  var body: some View {
    if let ekf = status.ekfHealth {
      VStack(alignment: .leading, spacing: 1) {
        HStack(spacing: 4) {
          Text("EKF").bold()
          Text(accelSummary(ekf))
        }
        Text(gateSummary(ekf))
          .foregroundColor(ekf.magRejecting || ekf.magForced || ekf.baroRejecting || ekf.rangeRejecting ? .orange : .secondary)
        Text(totalsSummary(ekf))
        if ekf.hasExtendedCounters {
          Text(compassTotalsSummary(ekf))
        }
        // Until the compass has set the yaw, the heading shown is not one
        if !ekf.yawAligned {
          Text("YAW NOT ALIGNED — heading invalid")
            .foregroundColor(.orange)
        }
      }
      .font(.caption2)
      .foregroundColor(.secondary)
      .lineLimit(1)
      .minimumScaleFactor(0.65)
      // Stays readable when the stick knob slides underneath
      .background(.background.opacity(0.85), in: RoundedRectangle(cornerRadius: 4))
    }
  }
}


struct BLEStatusView_Previews: PreviewProvider {
  static var previews: some View {
    let controller = BLEController()
    let armStatusController = ArmStatusController()
    controller.bleStatus = "Test Status"
    controller.quadStatus.updateTelemetry(withData: "1,1150.98,1600.4,1999.0,1000.0,3.9,70".data(using: .utf8)!)
    return BLEStatusView(controller, armStatusController: armStatusController).previewLayout(.fixed(width: 1000, height: 500))
  }
}
