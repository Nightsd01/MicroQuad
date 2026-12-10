# Flight simulators for the filter and the landing detector

Two host programs that compile the firmware's real sources (`ExtendedKalmanFilter`, `QuadcopterController`,
`PIDController`) and step them 1000 times per simulated second. Only the vehicle and the sensors are models.
Noise is seeded: every scenario is repeated with several noise sequences and gives the same result each time.

They complement the unit tests in `test/`: the unit tests check single behaviours, these check whole flights.

## Quick start

```sh
cd quadcopter_firmware/test/sim
./build.sh                      # bin/filter_sim, bin/landing_sim (a few seconds)
./run_filter_sim.py --check     # 327 scenarios, about 2 minutes; compares with reference/
./run_landing_sim.py --check    # 68 scenarios x 2 builds; about 4 minutes of CPU time
```

`--check` reports every scenario whose result differs from `reference/`. After a change to the filter or the
controller a difference is expected wherever the change acts; look at those scenarios, and when the new results
are what you want, store them with `--update-reference`. A change that should not alter behaviour (a refactor)
must give no difference at all.

## Filter simulator (`filter_sim.cpp`): is the estimate right?

- **Vehicle:** 3-D rigid body flying a scripted flight. Attitude follows the scripted attitude as a second-order
  system; thrust along the body z axis; linear drag on the velocity through the air; wind gusts (0.5 m/s, time
  constant 3 s) and turbulence torques as low-pass-filtered noise. The filter's output does not steer it, so two
  versions of the filter see exactly the same flight.
- **Sensors:** derived from the true motion and fed to the filter in the order `main.cpp` uses. The accelerometer
  reads thrust plus drag, the gyro the true rate, each with bias, drift, noise that grows with thrust, and
  clipping; compass with an optional motor field; barometer, rangefinder and GPS at their own rates and delays.
  Loop stalls drop IMU samples as on the vehicle.
- **Score:** estimate minus truth for tilt, yaw, altitude and vertical speed (RMS and maximum per scoring window),
  and the filter's own counters.
- **Scenarios:** `scenarios/*.txt`, one per line as `name | scoring window | parameters`.

| Set | Scenarios | What is varied |
|---|---|---|
| `a_boot` | 19 | Boot heading, compass late or noisy at boot |
| `b_basic`, `c_vib` | 35 | Ordinary flying at several noise and vibration levels |
| `d_mag`, `d2_gyroyaw` | 49 | Motor field, changes of the field, silent or stuck compass |
| `e_range` | 29 | Steps in the ground, spikes, dropouts, stuck readings |
| `f_baro`, `f2_barostep` | 58 | Barometer steps, spikes, bursts, stuck readings |
| `g_timing` | 26 | Loop stalls of 30-400 ms, slow loops, jitter |
| `h_faults`, `i_poke` | 50 | Invalid inputs, corrupted filter state |
| `j_aggr`, `j2_turn` | 34 | Banked turns, flips, spins, flights of 20-30 minutes |
| `k_misc`, `l_final` | 27 | GPS, carrying by hand, take-off and landing with ground effect |

```sh
./run_filter_sim.py e_range f_baro                       # some sets only
./run_filter_sim.py e_range -- range_noise=0.03          # a parameter changed in every scenario
./summarize_filter_sim.py e_range alt_max,velz_max,D:range_rejects,D:range_reanchors
bin/filter_sim tag=x nseeds=1 T=40 t_arm=1e9 yaw0_deg=135   # one scenario by hand
```

Every model parameter can be given as `name=value`; the names and their defaults are at the top of `Sim::run()`
and in `main()` of `filter_sim.cpp`.

## Landing simulator (`landing_sim.cpp`): do the motors stop at the right moment?

- **Loop closed:** the filter and the controller are wired as in `main.cpp`, and the motor commands drive the
  vehicle. Only this simulator can show a motor stop in the air. The wiring is a copy made by hand: when
  `main.cpp` changes how it calls `updateRangefinder()`, `noteRangefinderSample()` or
  `holdOffLandingDetection()`, change `landing_sim.cpp` too.
- **Vehicle:** vertical motion only. Thrust / weight = (motor command / 93)^2, 60 ms motor lag, drag, a solid
  floor, optionally a platform that appears underneath. A scripted pilot arms, climbs and descends with a fixed
  stick position.
- **Faults:** false rangefinder readings, dropouts, a table edge, a blind zone near the ground, outliers,
  barometer drift.
- **Score:** in how many runs LANDED was declared, how high the vehicle was at that moment (more than 0.30 m
  counts as a motor stop in the air), the time from touchdown to the stop, whether it left the ground again.
- **Scenarios:** in `run_landing_sim.py` (sections A-H). `hook=1` runs the same binary with the landing detector
  held off for a time only, as it was before the confirmation rule (`LANDING_DETECT_CONFIRM_SAMPLES`).

```sh
./run_landing_sim.py G,H                                  # some sections only
bin/landing_sim T=45 stick_desc=60 blind=0.04             # one scenario, a line per noise sequence
bin/landing_sim nseeds=1 dump=/tmp/run.csv T=45 stick_desc=60   # time series of the first run
```

`reference/landing_sim_2026-12-08_with_original.txt` is the table of 2026-12-08 with a third column: the firmware
as it was before the filter work of December 2026 (its sources are not in the repository; the numbers in the
comment above `LANDING_DETECT_HOLDOFF_SECONDS` come from this table).

## Comparing two versions of the filter

```sh
git worktree add /tmp/old <commit>
./build.sh old /tmp/old/quadcopter_firmware/main/Filters   # bin/filter_sim_old, bin/landing_sim_old
./run_filter_sim.py --bin filter_sim_old --out out/old
./summarize_filter_sim.py e_range alt_max,velz_max out/filter out/old
```

This works for a filter with the present interface. For one from before 2026-12-06, build `filter_sim.cpp`
without the three `-DEKF_...` flags and `landing_sim.cpp` with `-DORIGINAL_FILTER`.

## Mutation checks (`mutation/`)

`mutation/controller_mutants.sh` (34) and `mutation/filter_mutants.sh` (7) each break one line in a copy of the
controller or the filter and list the unit tests that fail. A mutant that survives is a defect the tests would
not notice. They need the unit tests to have been built once (`test/build`), and write only to `mutation/work/`.
When a mutated line has been edited, the script says so; update or delete that mutant.

## What the simulators cannot tell

- The sensor and vehicle models are assumptions, not measurements of this vehicle. Results compare two versions
  of the code under the same assumed conditions; they do not predict how the vehicle flies.
- Wind is light and horizontal only; strong wind has not been simulated. There are no rotor aerodynamics.
- The landing simulator has no tilt, no wind, no ground effect on the thrust and no battery sag, and its
  rangefinder reads on the ground unless `blind=` is set.
- `bin/`, `out/` and `mutation/work/` are build products and are ignored by git.
