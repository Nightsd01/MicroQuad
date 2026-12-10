#!/bin/bash
# Mutants of the rangefinder jump gate's bookkeeping in ExtendedKalmanFilter.cpp. Every one has to be caught by
# the EKFAltitudeGateTests (each build takes about half a minute).
M="$(cd "$(dirname "$0")" && pwd)/mutate.sh"
F='EKFAltitudeGateTests.*'
"$M" filter clock_before_accept_set $'    if (!_acceptUpdatedState("range re-anchor")) return false;\n    _us_since_range_fused = 0;' $'    _us_since_range_fused = 0;\n    if (!_acceptUpdatedState("range re-anchor")) return false;' "$F"
"$M" filter clock_before_accept_fuse $'  if (!_acceptUpdatedState("range update")) return false;\n  _us_since_range_fused = 0;' $'  _us_since_range_fused = 0;\n  if (!_acceptUpdatedState("range update")) return false;' "$F"
"$M" filter set_clock_never $'    if (!_acceptUpdatedState("range re-anchor")) return false;\n    _us_since_range_fused = 0;' $'    if (!_acceptUpdatedState("range re-anchor")) return false;' "$F"
"$M" filter fuse_clock_never $'  if (!_acceptUpdatedState("range update")) return false;\n  _us_since_range_fused = 0;' $'  if (!_acceptUpdatedState("range update")) return false;' "$F"
"$M" filter reinit_keeps_clock $'{\n  _us_since_range_fused = FILTER_TIME_LIMIT_US;' $'{' "$F"
"$M" filter inf_gate_on 'if (!(gate_chi2 > 0.0f) || !std::isfinite(gate_chi2)) {' 'if (!(gate_chi2 > 0.0f)) {' "$F"
"$M" filter nan_gate_on 'if (!(gate_chi2 > 0.0f) || !std::isfinite(gate_chi2)) {' 'if (gate_chi2 <= 0.0f) {' "$F"
