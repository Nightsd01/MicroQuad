// Landing simulator (closed loop, vertical axis only). See README.md in this directory.
//
// The real filter and the real controller, wired as main.cpp wires them (the calls around updateRangefinder() and
// the state-reset hook are copied from _receivedIMUUpdate), and a 1-D vehicle whose thrust is what the controller
// commands:
//   thrust / weight = (mean motor command / true hover command)^thr_exp, first-order motor lag, linear drag, a solid
//   surface underneath (floor, or a platform that appears under the vehicle at surf_t0).
// Attitude is level and not simulated; there is no wind, no ground effect on the thrust and no battery sag. One loop
// iteration per millisecond: IMU callback (predict, baro, range + hook, accel, state-reset hook), then
// calculateOutputs, then the idle decision of main.cpp (_throttleDemandIsIdle).
//
// IF main.cpp CHANGES HOW IT CALLS THE FILTER OR THE CONTROLLER, CHANGE IT HERE AS WELL: the copy is by hand.
//
// hook=2 (default): as main.cpp is (noteRangefinderSample). hook=1: time hold-offs only. hook=0: none.
// -DORIGINAL_FILTER builds against a filter from before 2026-12-08 (see build.sh): the barometer is then fed as the
// firmware fed it at that time (a conversion every 99 ms, polled at 100 Hz, the median of the last ten polls fused
// with every poll) and there is no hook.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "ExtendedKalmanFilter.h"
#include "QuadcopterController.h"

static std::map<std::string, double> A;
static double P(const char *k, double def)
{
  auto it = A.find(k);
  return it == A.end() ? def : it->second;
}

int main(int argc, char **argv)
{
  std::string dumpPath;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto eq = a.find('=');
    if (eq == std::string::npos) continue;
    if (a.substr(0, eq) == "dump") dumpPath = a.substr(eq + 1);
    else A[a.substr(0, eq)] = atof(a.substr(eq + 1).c_str());
  }
  const int nseeds = (int)P("nseeds", 16), seed0 = (int)P("seed", 1);
  const double T = P("T", 40.0);
  const int hook = (int)P("hook", 2);  // 2: as main.cpp is now (noteRangefinderSample); 1: as it was at review round 5 (time hold-offs only); 0: none
  const int fix = (int)P("fix", 0);                // review_w: suggested fix - a SET altitude holds the detector off until fix_n later samples were fused without a gate event
  const int fixN = (int)P("fix_n", 10);
  const int fixNoReset = (int)P("fix_noreset", 0);  // review_v: a held-back sample does not restart the count
  const double heldBackS = P("held_back_s", LANDING_DETECT_HOLDOFF_HELD_BACK_SECONDS), setS = P("set_s", LANDING_DETECT_HOLDOFF_SECONDS);
  // vehicle
  const double g = 9.81, hoverTrue = P("hover_true", 93.0), thrExp = P("thr_exp", 2.0), tauM = P("tau_m", 0.06), kdz = P("drag_z", 0.3);
  const double mount = P("mount", 0.03);
  // pilot
  const double tArm = P("t_arm", 1.0), tTo = P("t_to", 2.0), alt0 = P("alt", 1.5), stickUp = P("stick_up", 200.0);
  const double tDesc = P("t_desc", 20.0), stickDesc = P("stick_desc", 110.0);
  const double centerAfterTouch = P("center_after_touch", -1.0);  // >= 0: the pilot centres the stick this long after touchdown
  const double tCenter2 = P("t_center2", 1e9);                    // the pilot centres the stick again at this time
  const double tEase = P("t_ease", 1e9), stickEase = P("stick_ease", 110.0);  // from t_ease the stick is at stick_ease
  // sensors
  const double baroNoise = P("baro_noise", 0.11), baroGE = P("baro_ge", 0.0), rangeNoise = P("range_noise", 0.01);
  const double blind = P("blind", 0.0), rangeMax = P("range_max", 4.0);
  const double accNoise = P("acc_noise", 0.03), accVib = P("acc_vib", 0.3);
  const double rangeOn = P("range_on", 1.0);
  // rangefinder faults
  const double badT0 = P("bad_t0", 1e9), badDur = P("bad_dur", 0.0), badVal = P("bad_val", 0.20), badP = P("bad_p", 1.0);
  const double outP = P("out_p", 0.0), outM = P("out_m", 1.0);
  const double outGroundOnly = P("out_ground_only", 0.0);  // outliers only while standing on the ground
  const double dropP = P("drop_p", 0.0);                   // random invalid samples
  const double dropT0 = P("drop_t0", 1e9), dropDur = P("drop_dur", 0.0);
  // surface: from surf_t0 a platform of height surf_h is under the vehicle (the rangefinder sees it, and it is solid)
  const double surfT0 = P("surf_t0", 1e9), surfH = P("surf_h", 0.0), surfDur = P("surf_dur", 1e9);
  const double surfMixP = P("surf_mix_p", 0.0), surfMixDur = P("surf_mix_dur", 0.0);  // for surf_mix_dur after surf_t0 a sample still shows the old surface with this probability
  const double surfEndMixP = P("surf_end_mix_p", 0.0), surfEndMixDur = P("surf_end_mix_dur", 0.0);  // after the platform has gone a sample still shows it with this probability
  const double us0 = P("us0", 0.0);  // microsecond clock at t = 0 (to place the 32-bit wrap)
  const double touchBump = P("touch_bump", 3.0);
  // review_v additions: barometer drift (m/s from baro_drift_t0, up to baro_drift_max), a second take-off command,
  // and a variant of the confirmation rule
  const double baroDrift = P("baro_drift", 0.0), baroDriftT0 = P("baro_drift_t0", 0.0), baroDriftMax = P("baro_drift_max", 1e9);
  const double tUp2 = P("t_up2", 1e9), stickUp2 = P("stick_up2", 200.0);  // from t_up2 the stick is at stick_up2
  const double tDown2 = P("t_down2", 1e9), stickDown2 = P("stick_down2", 60.0);
  const double downAfterCenter = P("down_after_center", -1.0);  // >=0: this long after centring (center_after_touch) the stick goes back to stick_desc
  const double tDisarm = P("t_disarm", 1e9), tRearm = P("t_rearm", 1e9);
  const double tCenter3 = P("t_center3", 1e9);  // second flight: stick centred at this time (after t_up2)
  const double alt2 = P("alt2", -1.0);          // second flight: stick centred when this height is reached (instead of t_center3)

  const int quiet = (int)P("quiet", 0);

  int nLanded = 0, nLandedAir = 0, nNever = 0, nRelaunch = 0;
  double zReMaxAll = 0, impactReAll = 0, tAirReMax = 0; int nRe10 = 0, nRe30 = 0;
  int nReached2 = 0, nGround2 = 0; double zMin2All = 1e9, zMin2Sum = 0, vMin2All = 0, hov2Min = 1e9, hov2Max = -1e9;
  int nFall = 0; int nUnconfTouch = 0, nUnconfEnd = 0; double hovMin = 1e9, hovMax = -1e9, zEndMax = 0; int nAirEnd = 0; double tUp2LiftMin = 1e9, tUp2LiftMax = -1e9; int nUp2Lift = 0;

  double dMin = 1e9, dMax = -1e9, zAirMax = 0, dSum = 0;
  double evSum = 0, zMaxAll = 0, impactMax = 0;
  for (int seed = seed0; seed < seed0 + nseeds; ++seed) {
    std::mt19937 rng(seed * 7919 + 13);
    std::normal_distribution<double> nd(0, 1);
    std::uniform_real_distribution<double> ud(0, 1);
    ExtendedKalmanFilter::Config cfg;
    if (A.count("cfg_range_gate")) {
#ifndef ORIGINAL_FILTER
      cfg.range_innovation_gate_chi2 = (float)P("cfg_range_gate", 25.0);
#endif
    }
    ExtendedKalmanFilter ekf(cfg);
    DebugHelper helper{};
    QuadcopterController controller{&helper, 0};
    quadcopter_config_t gains{};
    gains.angleGains[0] = {2.0, 0.01, 0.0};
    gains.angleGains[1] = {3.0, 0.02, 0.01};
    gains.angleGains[2] = {3.0, 0.02, 0.01};
    gains.rateGains[0] = {2.1, 0.01, 0.0005};
    gains.rateGains[1] = {4.0, 0.02, 0.01};
    gains.rateGains[2] = {4.0, 0.02, 0.01};
    gains.altitudeRateGains = {P("rate_kp", 20.0), P("rate_ki", 10.0), 0.0};
    gains.altitudeGains = {P("alt_kp", 1.0), 0.0, 0.0};
    imu_output_t imu{};

    FILE *dump = nullptr;
    if (!dumpPath.empty() && seed == seed0) {
      dump = fopen(dumpPath.c_str(), "w");
      fprintf(dump, "t,z,v,alt_e,vel_e,thr,base,state,stick,range,holdev,climbcmd,hover,unconf,heldoff\n");
    }

    double z = 0, v = 0, thrEff = 0, cmdCounts = 0;
    bool onGround = true, armed = false, reachedAlt = false;
    double tTouch = -1, tLanded = -1, zAtLanded = -1, zMax = 0, impact = 0;
    bool relaunch = false;
    long events = 0;
    // barometer chains
    double baroConvNext = 0.037, baroConvVal = mount;
    std::vector<double> baroWin;
    bool haveLast = false;
    uint32_t stateResetsSeen = 0;
    float lastRange = NAN;
    int holdev = 0;
    bool setUnconfirmed = false; int confirming = 0;
    double zReMax = 0, impactRe = 0, tAirRe = 0; bool wasLandedAfterDesc = false; bool unconfAtTouch = false; double tLift2 = -1; bool reached2 = false; double tReached2 = -1, zMin2 = 1e9, vMin2 = 0, zMax2 = 0; bool ground2 = false; double hov2 = -1;

    const long N = (long)std::llround(T * 1000.0);
    for (long k = 1; k <= N; ++k) {
      const double t = k * 0.001, dt = 0.001;
      const unsigned long nowUs = (unsigned long)(uint32_t)((uint64_t)us0 + (uint64_t)k * 1000ULL);  // 32-bit micros()
      // ---------------- pilot
      if (!armed && t >= tArm && t < tDisarm) { armed = true; controller.setArmed(true); }
      double stick = 127.5;
      if (t >= tTo && !reachedAlt) {
        stick = stickUp;
        if (z >= alt0 - 0.25 * std::max(0.0, v)) reachedAlt = true;
      }
      if (t >= tDesc) stick = stickDesc;
      if (t >= tEase) stick = stickEase;
      if (centerAfterTouch >= 0 && tTouch >= 0 && t >= tTouch + centerAfterTouch) stick = 127.5;
      if (downAfterCenter >= 0 && centerAfterTouch >= 0 && tTouch >= 0 && t >= tTouch + centerAfterTouch + downAfterCenter) stick = stickDesc;

      if (t >= tCenter2) stick = 127.5;
      if (t >= tUp2) stick = stickUp2;
      if (t >= tUp2 && alt2 > 0 && !reached2 && z - ((t >= surfT0 && t < surfT0 + surfDur) ? surfH : 0.0) >= alt2 - 0.25 * std::max(0.0, v)) { reached2 = true; tReached2 = t; }
      if (t >= tCenter3 || reached2) stick = 127.5;
      if (t >= tDown2) stick = stickDown2;
      if (armed && t >= tDisarm && t < tRearm) { armed = false; controller.setArmed(false); }
      if (!armed && t >= tRearm) { armed = true; controller.setArmed(true); }

      // ---------------- surface under the vehicle
      const bool platform = t >= surfT0 && t < surfT0 + surfDur;
      const double solid = platform ? surfH : 0.0;
      // ---------------- truth
      thrEff += (cmdCounts - thrEff) * (dt / tauM);
      const double Tg = std::pow(std::max(0.0, thrEff) / hoverTrue, thrExp);
      double f;  // specific force along body z
      if (onGround) {
        if (z < solid) z = solid;  // (a platform that appears under a standing vehicle: not used)
        v = 0;
        f = std::max(g, g * Tg);
        if (Tg > 1.0) { onGround = false; if (tTouch >= 0 && t > tTouch + 0.2) relaunch = true; }
      }
      if (!onGround) {
        const double a = g * (Tg - 1.0) - kdz * v;
        f = g * Tg - kdz * v;
        z += v * dt + 0.5 * a * dt * dt;
        v += a * dt;
        if (z <= solid && v <= 0) {
          if (t > tTo + 1.0) {
            if (tTouch < 0 && t >= tDesc) { tTouch = t; unconfAtTouch = controller.altitudeLevelUnconfirmed(); }
            impact = std::max(impact, -v); if (tTouch >= 0 && t > tTouch + 0.2) impactRe = std::max(impactRe, -v);
            f += touchBump;
          }
          z = solid;
          v = 0;
          onGround = true;
        }
      }
      if (t >= tDesc) zMax = std::max(zMax, z);
      if (tTouch >= 0 && t > tTouch + 0.2 && !onGround && tLanded < 0) { zReMax = std::max(zReMax, z - solid); tAirRe += dt; }
      if (t >= tUp2 && tLift2 < 0 && !onGround) { tLift2 = t; hov2 = controller.hoverThrottle(); }
      if (reached2) { zMin2 = std::min(zMin2, z - solid); vMin2 = std::min(vMin2, v); zMax2 = std::max(zMax2, z - solid); if (onGround && t > tReached2 + 0.2) ground2 = true; }
      if (tTouch >= 0 && t > tTouch + 0.5) { hovMin = std::min(hovMin, controller.hoverThrottle()); hovMax = std::max(hovMax, controller.hoverThrottle()); }
      // ---------------- IMU callback (_receivedIMUUpdate)
      const double sa = std::sqrt(accNoise * accNoise + accVib * Tg * accVib * Tg);
      const float ax = (float)(sa * nd(rng)), ay = (float)(sa * nd(rng)), az = (float)(f + sa * nd(rng));
      ekf.predict(0.02f * (float)nd(rng), 0.02f * (float)nd(rng), 0.02f * (float)nd(rng), ax, ay, az, 0.001f);
      const double baroOff = t >= baroDriftT0 ? std::max(-baroDriftMax, std::min(baroDriftMax, baroDrift * (t - baroDriftT0))) : 0.0;
      const double baroTrue = z + mount + baroOff + baroGE * std::min(Tg, 1.5) * std::exp(-std::max(0.0, z - solid) / 0.2);
#ifdef ORIGINAL_FILTER
      while (t >= baroConvNext) { baroConvVal = baroTrue + baroNoise * nd(rng); baroConvNext += 0.099; }
      if (k % 10 == 0) {
        baroWin.push_back(baroConvVal);
        if (baroWin.size() > 10) baroWin.erase(baroWin.begin());
        std::vector<double> c = baroWin;
        std::sort(c.begin(), c.end());
        const double med = (c.size() % 2) ? c[c.size() / 2] : 0.5 * (c[c.size() / 2 - 1] + c[c.size() / 2]);
        ekf.updateBarometer((float)med);
      }
#else
      (void)baroConvNext; (void)baroConvVal;
      if (k % 48 == 0) ekf.updateBarometer((float)(baroTrue + baroNoise * nd(rng)));
#endif
      holdev = 0;
      if (k % 50 == 0 && rangeOn > 0) {
        // what the beam sees
        double under = solid;
        if (platform && t < surfT0 + surfMixDur && ud(rng) < surfMixP) under = 0.0;  // still the old surface
        if (!platform && t >= surfT0 + surfDur && t < surfT0 + surfDur + surfEndMixDur && ud(rng) < surfEndMixP) under = surfH;  // the table is still in the beam
        double d = z + mount - under;
        float reading = (float)(d + rangeNoise * nd(rng));
        bool valid = d >= blind && d <= rangeMax && reading > 0.0f;
        if (dropP > 0 && ud(rng) < dropP) valid = false;
        if (t >= dropT0 && t < dropT0 + dropDur) valid = false;
        if (valid && outP > 0 && (outGroundOnly <= 0 || onGround) && ud(rng) < outP) reading += (float)outM;
        if (t >= badT0 && t < badT0 + badDur && ud(rng) < badP) { reading = (float)(badVal + 0.003 * nd(rng)); valid = true; }
        lastRange = valid ? reading : NAN;
        if (valid) {
#ifdef ORIGINAL_FILTER
          ekf.updateRangefinder(reading);
#else
          // --- as in main.cpp ---
          const uint32_t heldBackBefore = ekf.getDiagnostics().range_rejects;
          const uint32_t altitudeSetsBefore = ekf.getDiagnostics().range_reanchors;
          const bool fused = ekf.updateRangefinder(reading);
          const bool altitudeSet = ekf.getDiagnostics().range_reanchors != altitudeSetsBefore;
          const bool heldBack = ekf.getDiagnostics().range_rejects != heldBackBefore;
          if (hook == 2) controller.noteRangefinderSample(nowUs, fused, heldBack, altitudeSet);  // main.cpp
          // (the reviewer's emulation of the suggested fix, hook=1 fix=1)
          if (altitudeSet) { setUnconfirmed = true; confirming = 0; }
          else if (heldBack) { if (!fixNoReset) confirming = 0; }
          else if (setUnconfirmed && ++confirming >= fixN) setUnconfirmed = false;
          if (altitudeSet || heldBack) {
            events++;
            holdev = altitudeSet ? 2 : 1;
            if (hook == 1) controller.holdOffLandingDetection(nowUs, altitudeSet ? (float)setS : (float)heldBackS);
          }
          // ----------------------
#endif
        }
      }
      ekf.updateAccelerometer(ax, ay, az);
#ifndef ORIGINAL_FILTER
      if (fix && hook == 1 && setUnconfirmed) controller.holdOffLandingDetection(nowUs, 0.1f);
      {
        const uint32_t stateResets = ekf.getDiagnostics().state_resets;
        if (haveLast && stateResets != stateResetsSeen && hook) controller.holdOffLandingDetection(nowUs, LANDING_DETECT_HOLDOFF_SECONDS);
        haveLast = true;
        stateResetsSeen = stateResets;
      }
#else
      (void)haveLast; (void)stateResetsSeen;
#endif
      const auto ypr = ekf.getYawPitchRollDegrees();
      imu.yawPitchRollDegrees[0] = ypr(0, 0);
      imu.yawPitchRollDegrees[1] = ypr(1, 0);
      imu.yawPitchRollDegrees[2] = ypr(2, 0);
      imu.altitudeMeters = ekf.getAltitude() > 0.0f ? ekf.getAltitude() : 0.0f;
      imu.verticalVelocityMetersPerSec = ekf.getVerticalVelocity();
      // ---------------- loop(): controller and motors
      const controller_values_t sticks = {.leftStickInput = {.x = 127.5, .y = stick}, .rightStickInput = {.x = 127.5, .y = 127.5}};
      const motor_outputs_t m = controller.calculateOutputs(gains, imu, sticks, nowUs, false, FlightModeAltitudeHold);
      const bool idle = !armed || controller.verticalState() == VerticalState::Landed;  // _throttleDemandIsIdle()
      if (idle) cmdCounts = 0.0;
      else {
        double sum = 0;
        for (float o : m) sum += (o - THROTTLE_MIN) * 255.0 / (THROTTLE_MAX - THROTTLE_MIN);
        cmdCounts = sum / 4.0;
      }
      if (t >= tDesc && tLanded < 0 && controller.verticalState() == VerticalState::Landed) {
        tLanded = t;
        zAtLanded = z - solid;
        wasLandedAfterDesc = true;
      }
      if (dump && k % 10 == 0)
        fprintf(dump, "%.3f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%d,%.1f,%.3f,%d,%.3f,%.2f,%d,%d\n", t, z, v, (double)imu.altitudeMeters, (double)imu.verticalVelocityMetersPerSec, thrEff,
                controller.lastBaseThrottle(), (int)controller.verticalState(), stick, (double)lastRange, holdev, controller.lastClimbCommandMetersPerSec(), controller.hoverThrottle(),
                (int)controller.altitudeLevelUnconfirmed(), (int)controller.landingDetectionHeldOff(nowUs));
    }
    if (dump) fclose(dump);
    (void)wasLandedAfterDesc;
    evSum += events;
    zMaxAll = std::max(zMaxAll, zMax);
    impactMax = std::max(impactMax, impact);
    if (relaunch) { nRelaunch++; zReMaxAll = std::max(zReMaxAll, zReMax); impactReAll = std::max(impactReAll, impactRe); tAirReMax = std::max(tAirReMax, tAirRe); if (zReMax > 0.10) nRe10++; if (zReMax > 0.30) nRe30++; }
    if (unconfAtTouch) nUnconfTouch++;
    if (reached2) { nReached2++; zMin2All = std::min(zMin2All, zMin2); zMin2Sum += zMin2; vMin2All = std::min(vMin2All, vMin2); if (ground2) nGround2++; hov2Min = std::min(hov2Min, hov2); hov2Max = std::max(hov2Max, hov2); }
    if (controller.altitudeLevelUnconfirmed()) nUnconfEnd++;
    if (!onGround) { nAirEnd++; } zEndMax = std::max(zEndMax, z);
    if (tLift2 >= 0) { nUp2Lift++; tUp2LiftMin = std::min(tUp2LiftMin, tLift2 - tUp2); tUp2LiftMax = std::max(tUp2LiftMax, tLift2 - tUp2); }

    if (tLanded < 0) nNever++;
    else {
      nLanded++;
      if (zAtLanded > 0.05) { nLandedAir++; zAirMax = std::max(zAirMax, zAtLanded); }
      if (zAtLanded > 0.30) nFall++;
      const double ref = (zAtLanded > 0.05 || tTouch < 0) ? tDesc : tTouch;
      const double d = tLanded - ref;
      dMin = std::min(dMin, d); dMax = std::max(dMax, d); dSum += d;
    }
    if (!quiet)
      printf("  seed %d: touchdown %.2f s, LANDED %.2f s (height above the surface then %.2f m), max height after t_desc %.2f m, impact %.2f m/s, gate events %ld%s\n", seed, tTouch, tLanded,
             zAtLanded, zMax, impact, events, relaunch ? ", LIFTED OFF AGAIN" : "");
    if (!quiet) printf("      unconfirmed at touchdown %d, at the end %d; hover feed-forward at the end %.1f; height at the end %.2f m%s\n", (int)unconfAtTouch, (int)controller.altitudeLevelUnconfirmed(), controller.hoverThrottle(), z, tLift2 >= 0 ? (", left the ground " + std::to_string(tLift2 - tUp2) + " s after t_up2").c_str() : "");
  }
#ifdef ORIGINAL_FILTER
  const char *name = "ORIGINAL";
#else
  const char *name = hook == 2 ? "new" : hook == 1 ? (fix ? "time+fixN" : "time only") : "no hook";
#endif
  printf("%-11s LANDED in %2d of %d runs", name, nLanded, nseeds);
  if (nLanded) printf(" (%.2f..%.2f s, mean %.2f, after %s)", dMin, dMax, dSum / nLanded, nLandedAir ? "t_desc or touchdown" : "touchdown");
  printf("; MORE THAN 0.30 m UP in %d", nFall);
  printf("; IN THE AIR in %d (up to %.2f m); never %d; lifted off again %d; max height %.2f m; hardest impact %.2f m/s; gate events/run %.1f\n", nLandedAir, zAirMax, nNever, nRelaunch,
         zMaxAll, impactMax, evSum / nseeds);
  printf("            level unconfirmed at touchdown in %d, at the end in %d; hover feed-forward after touchdown %.1f..%.1f; in the air at the end in %d (highest %.2f m)", nUnconfTouch, nUnconfEnd, hovMin, hovMax, nAirEnd, zEndMax);
  if (tUp2 < 1e8) printf("; after t_up2 left the ground in %d (%.2f..%.2f s later)", nUp2Lift, tUp2LiftMin, tUp2LiftMax);
  printf("\n");
  if (nRelaunch) printf("            AFTER THE FIRST TOUCHDOWN, before LANDED: left the ground again in %d runs, higher than 0.10 m in %d, higher than 0.30 m in %d (highest %.2f m, hardest impact afterwards %.2f m/s, longest time off the ground %.1f s)\n", nRelaunch, nRe10, nRe30, zReMaxAll, impactReAll, tAirReMax);
  if (alt2 > 0) printf("            SECOND FLIGHT: hover feed-forward at lift-off %.1f..%.1f; reached %.2f m in %d runs; after the stick was centred: lowest height %.2f m (mean %.2f), fastest sink %.2f m/s, back on the ground in %d\n", hov2Min, hov2Max, alt2, nReached2, zMin2All, nReached2 ? zMin2Sum / nReached2 : 0.0, -vMin2All, nGround2);
  return 0;
}
