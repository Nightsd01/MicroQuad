#!/bin/bash
# Builds the two simulators against the firmware sources of this repository.
#   ./build.sh                     -> bin/filter_sim, bin/landing_sim
#   ./build.sh <name> <filter-dir> -> bin/filter_sim_<name>, bin/landing_sim_<name> against another copy of
#                                     ExtendedKalmanFilter.{h,cpp} (a modified copy, for example); every other
#                                     source comes from this repository
# Nothing outside test/sim/bin is written.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$(cd "$HERE/../.." && pwd)"
NAME="${1:+_$1}"
FDIR="${2:-$FW/main/Filters}"
mkdir -p "$HERE/bin"
CXX="c++ -std=c++20 -O2 -DMATLAB_SIM -w"
INC="-I $FDIR -I $FW/main/Filters -I $FW/test -I $FW/main -I $FW/components/Matrix/include -I $FW/components/MicroQuad/include"
$CXX -DEKF_AFTER -DEKF_V3 -DEKF_R4 -fno-access-control $INC "$HERE/filter_sim.cpp" "$FDIR/ExtendedKalmanFilter.cpp" \
  "$FW/main/Filters/GPSLocalFrame.cpp" -o "$HERE/bin/filter_sim$NAME" &
$CXX $INC "$HERE/landing_sim.cpp" "$FDIR/ExtendedKalmanFilter.cpp" "$FW/main/Filters/GPSLocalFrame.cpp" \
  "$FW/components/MicroQuad/src/QuadcopterController.cpp" "$FW/components/MicroQuad/src/PIDController.cpp" \
  -o "$HERE/bin/landing_sim$NAME" &
wait
echo "built $HERE/bin/filter_sim$NAME and $HERE/bin/landing_sim$NAME"
