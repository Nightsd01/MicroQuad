#include "GPSLocalFrame.h"

#include <cmath>

namespace
{
constexpr double kMetersPerDegLat = 111319.49;
constexpr double kDegToRad = M_PI / 180.0;
}  // namespace

GPSLocalFrame::GPSLocalFrame(float worldYawOffsetDeg, bool mirrored)
{
  const float b = worldYawOffsetDeg * (float)kDegToRad;
  const float s = mirrored ? -1.0f : 1.0f;
  const float cb = std::cos(b);
  const float sb = std::sin(b);
  // [x_w; y_w] = C * [n; e]
  _c00 = cb;
  _c01 = sb;
  _c10 = -s * sb;
  _c11 = s * cb;
}

void GPSLocalFrame::setOrigin(double latDeg, double lonDeg)
{
  _lat0 = latDeg;
  _lon0 = lonDeg;
  _metersPerDegLon = kMetersPerDegLat * std::cos(latDeg * kDegToRad);
  _hasOrigin = true;
}

void GPSLocalFrame::positionWorld(double latDeg, double lonDeg, float& xOut, float& yOut) const
{
  // Equirectangular projection around the origin: north/east displacement in
  // meters (double precision until the final subtraction - float would
  // truncate lat/lon at the ~meter level)
  const float n = (float)((latDeg - _lat0) * kMetersPerDegLat);
  const float e = (float)((lonDeg - _lon0) * _metersPerDegLon);
  xOut = _c00 * n + _c01 * e;
  yOut = _c10 * n + _c11 * e;
}

void GPSLocalFrame::velocityWorld(float speedMps, float courseDeg, float& vxOut, float& vyOut) const
{
  // NMEA course is degrees clockwise from true north: vn = v*cos, ve = v*sin
  const float c = courseDeg * (float)kDegToRad;
  const float vn = speedMps * std::cos(c);
  const float ve = speedMps * std::sin(c);
  vxOut = _c00 * vn + _c01 * ve;
  vyOut = _c10 * vn + _c11 * ve;
}
