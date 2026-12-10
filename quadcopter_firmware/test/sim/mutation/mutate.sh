#!/bin/bash
# mutate.sh controller|filter <name> <old text> <new text> [gtest filter]
#   Copies QuadcopterController.cpp (or ExtendedKalmanFilter.cpp), replaces <old text> (which must occur exactly
#   once) by <new text>, builds the unit tests against the copy and prints the tests that fail. A mutant that no
#   test fails for is a defect the tests would not notice. Works in mutation/work/; the repository's sources and
#   build directory are not written. Needs the gtest libraries of test/build (build the tests once first).
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$(cd "$HERE/../../.." && pwd)"
kind=$1; name=$2; old=$3; new=$4; filter=${5:-*}
W="$HERE/work/${kind}_$name"
GT="$FW/test/build"
[ -f "$GT/lib/libgtest.a" ] || { echo "no $GT/lib/libgtest.a: build the unit tests first"; exit 1; }
rm -rf "$W"; mkdir -p "$W"
CXX="c++ -std=c++20 -DMATLAB_SIM -w -isystem $GT/_deps/googletest-src/googletest/include"
if [ "$kind" = controller ]; then
  cp "$FW"/components/MicroQuad/include/*.h "$FW/components/MicroQuad/src/QuadcopterController.cpp" "$W/"
  target="$W/QuadcopterController.cpp"
  build() { $CXX -I "$FW/test" -I "$W" "$FW/test/test_quadcopter_controller.cpp" "$target" "$FW/components/MicroQuad/src/PIDController.cpp" \
    "$GT/lib/libgtest.a" "$GT/lib/libgtest_main.a" -o "$W/t"; }
else
  cp "$FW"/main/Filters/*.h "$FW/main/Filters/ExtendedKalmanFilter.cpp" "$W/"
  target="$W/ExtendedKalmanFilter.cpp"
  build() { $CXX -I "$W" -I "$FW/test" -I "$FW/main" -I "$FW/components/Matrix/include" "$FW/test/test_extended_kalman_filter.cpp" "$target" \
    "$FW/main/Filters/GPSLocalFrame.cpp" "$GT/lib/libgtest.a" "$GT/lib/libgtest_main.a" -o "$W/t"; }
fi
python3 - "$target" "$old" "$new" <<'PY' || { echo "mutant $name: TEXT NOT FOUND EXACTLY ONCE (the source changed: update the mutant)"; exit 1; }
import sys
p, old, new = sys.argv[1:4]
s = open(p).read()
assert s.count(old) == 1
open(p, 'w').write(s.replace(old, new))
PY
build 2> "$W/build.err"
[ -x "$W/t" ] || { echo "mutant $name: BUILD FAILED"; head -3 "$W/build.err"; exit 1; }
failed=$("$W/t" --gtest_filter="$filter" 2>&1 | grep -E '^\[  FAILED  \] [A-Za-z]' | sed 's/\[  FAILED  \] //' | cut -d' ' -f1 | sort -u | tr '\n' ' ')
if [ -n "$failed" ]; then echo "mutant $name: caught by $failed"; else echo "mutant $name: SURVIVED (no test fails)"; fi
