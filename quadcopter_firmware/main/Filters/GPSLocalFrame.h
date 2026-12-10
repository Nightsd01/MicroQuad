#pragma once

// Converts GPS fixes (lat/lon degrees, speed/course) into the EKF's world
// frame: meters from a session-local origin, rotated through the calibrated
// world-frame alignment matrix
//   C = [[cos B, sin B], [-s*sin B, s*cos B]]
// where B = WORLD_FRAME_YAW_OFFSET_DEG and s = -1 when WORLD_FRAME_MIRRORED
// (see Constants.h for the bench calibration procedure). Keeping this OUTSIDE
// the EKF keeps the filter linear in its own frame and host-testable.
//
// No Arduino/ESP dependencies - compiles in the native test build.
class GPSLocalFrame
{
 public:
  GPSLocalFrame(float worldYawOffsetDeg, bool mirrored);

  bool hasOrigin() const { return _hasOrigin; }

  // Capture the session origin. Caller gates on fix quality (HDOP/sats);
  // never re-capture within a session - it would teleport the estimate.
  void setOrigin(double latDeg, double lonDeg);

  // lat/lon -> world-frame meters from the origin (equirectangular; sub-cm
  // error within any realistic flight radius). Requires hasOrigin().
  void positionWorld(double latDeg, double lonDeg, float& xOut, float& yOut) const;

  // NMEA speed (m/s) + course (degrees clockwise from true north) ->
  // world-frame velocity. Valid without an origin (pure rotation).
  void velocityWorld(float speedMps, float courseDeg, float& vxOut, float& vyOut) const;

 private:
  bool _hasOrigin = false;
  double _lat0 = 0.0;
  double _lon0 = 0.0;
  double _metersPerDegLon = 0.0;  // METERS_PER_DEG_LAT * cos(lat0)

  // World-frame alignment matrix C (row-major)
  float _c00, _c01, _c10, _c11;
};
