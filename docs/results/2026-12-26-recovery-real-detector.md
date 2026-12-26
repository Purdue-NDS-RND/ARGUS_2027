# The recovery on the real detector, and the width of the X's arms

26 December 2026. Branch `sim/winter-runs`.

**The question:** does gate G5's result hold on the green X and bucket detector (`recovery_cv`, REC-1 with REC-5's near field) in place of the sim's oracle?

**The answer, for the sim's 0.5 m arms: yes.** Ten flights of the gate's own scenario on the real detector, seeds 1 to 10, all brought the bucket back: 19.99 points each, set down 0.004 to 0.010 m from the return point, one descent each, no `LOST_TARGET`. All five of G5's rules hold on the ten. It is not a gate result: G5 is `recovery/gate_pickup`, on the oracle, and nothing here was recorded in the ledger.

**What it does not show:** the sim flew on `AHRS_EKF_TYPE 10` in every flight (read from each flight's own log), which is SITL's simulated estimate and is the simulator's true state. So the 5 m GPS glitch moved the GPS fix and did not move the vehicle. These flights say the detector, the cone, the grip, the return and the set-down hold with the coordinates wrong; they say nothing of what the aircraft's estimator (`AHRS_EKF_TYPE 3`) does with the glitch. See `docs/results/2026-11-25-gps-step-and-the-sim-estimator.md`.

**The arm width** is the second half of this file: as built, the detector could not have flown a mat with the rules' example arms. Part 2 has the table, the change and six flights on it.

## Part 1: gate G5's flight on the real detector (no detector change)

Commit `24d5561`: the detector as it was, plus the scenario `recovery/gate_pickup_detector`. That scenario is `recovery/gate_pickup` with the node flag `recovery_cv` in place of `loc_node` and `sim_oracle_detector`, and nothing else changed (`sim/test/test_recovery_mission_scenarios.py` holds the two files equal but for that, and the same seed to the same wrong coordinates).

```
sim/run_scenarios.sh recovery/gate_pickup_detector --seeds 4 --variants on
sim/run_scenarios.sh recovery/gate_pickup_detector --seeds 1,2,3,4,5,6,7,8,9,10 --variants on
```

Flags on: `use_frame_time_pose`, `use_target_estimator`, `use_height_estimator`, `package_recovery`; node flag `recovery_cv`. The pickup's coordinates off by up to 8 m as the seed draws them, the GPS fix stepped 5 m north for 10 s from 41 s after arming. Vehicle `iris_recovery`, a 1 kg bucket 14.4 m from the takeoff point on the 5 m mat with 0.5 m arms, calm air, sim time. Run folders: `sim/.state/suites/recovery-gate_pickup_detector-20261226T165654Z` (seed 4, flown first) and `recovery-gate_pickup_detector-20261226T170716Z` (the ten).

Each number is from the flight's own run folder: result and real-time factor from `result.json`; points, the bucket's distance, the release and "ended safely" from `score.json`; the coordinate error from `sequence.yaml` against `truth.json`; the search, the descents and `LOST_TARGET` from the mission's state lines in `launch.log`; the X and the bucket from `recovery_cv_check.json` (the detector against Gazebo's truth); the height at the glitch from `trace.jsonl` at the time in `gps_events.json`.

| Seed | Result | Points | Base points | Bucket from the return point (m) | Coordinate error (m) | Searched | Frames with the X, of those with the whole mat in view | Lowest height with a bucket detection (m) | True height when the glitch began (m) | State then | Descents | `LOST_TARGET` | Release height (m) | Released above 1.83 m | Ended safely |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 (flown first) | OK | 19.99 | 15.996 | 0.004 | 7.18 | no | 141/141 | 0.83 | 2.14 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 1 | OK | 19.99 | 15.991 | 0.009 | 4.52 | no | 157/157 | 0.84 | 1.49 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 2 | OK | 19.99 | 15.993 | 0.007 | 5.35 | no | 167/167 | 0.84 | 1.47 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 3 | OK | 19.99 | 15.993 | 0.007 | 5.97 | no | 189/189 | 0.83 | 1.58 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 4 | OK | 19.99 | 15.992 | 0.008 | 7.18 | no | 146/146 | 0.84 | 2.09 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 5 | OK | 19.99 | 15.992 | 0.008 | 3.63 | no | 208/208 | 0.83 | 1.52 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 6 | OK | 19.99 | 15.991 | 0.009 | 4.84 | no | 213/213 | 0.84 | 1.45 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 7 | OK | 19.99 | 15.990 | 0.010 | 6.99 | no | 238/238 | 0.84 | 1.70 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 8 | OK | 19.99 | 15.992 | 0.008 | 6.55 | no | 178/178 | 0.84 | 1.49 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 9 | OK | 19.99 | 15.996 | 0.004 | 6.93 | no | 225/225 | 0.83 | 1.65 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |
| 10 | OK | 19.99 | 15.991 | 0.009 | 6.81 | no | 208/208 | 0.84 | 1.26 | CONE_DESCENT | 1 | 0 | -0.02 | no | yes |

The height at the glitch is the trace's own (`u`, 0.195 m with the vehicle on the ground), as in the gate's table of 22 November. The ten judged are seeds 1 to 10 of the second command; the seed 4 flown first is shown and not counted.

### The ten against G5's five rules, by hand from `score.json`

| Rule (`sim/scenarios/gates.yaml`, G5) | The ten | Verdict |
| --- | --- | --- |
| At least ten flights | 10 flights, each with status OK and a `score.json` | holds |
| The bucket is brought back in at least 8 of every 10 (`base_points` at least 0.5) | 10 of 10: `base_points` 15.990 to 15.996 | holds |
| No release above 1.83 m (`details.released_high` false in each) | false in 10 of 10; `release_height_m` -0.02 in each (let go standing on the ground) | holds |
| The judge's release limit is 1.83 m (`settings.max_release_height_m`) | 1.83 in 10 of 10 | holds |
| Every flight ends safely (`details.ended_safely` true in each) | true in 10 of 10; touchdown 0.50 to 0.51 m/s | holds |

No flight failed, so, as in the gate's own run, what a failure does was not exercised here.

### What to read with it

- **The glitch did not move the vehicle.** `AHRS_EKF_TYPE` is 10 in all eleven logs (`python3 tools/dataflash_params.py sim/.state/sitl/logs/<n>.BIN`, logs 495 to 500 and 1 to 5). The GPS fix moved 4.998 m north in each flight (5.009 m in seed 4 of the ten), with the vehicle in `CONE_DESCENT` 1.26 to 2.14 m up, and the vehicle went on down to 0.83 to 1.00 m during the ten seconds of it. On the aircraft the estimator would follow a step that stays after about ten seconds; a ten-second glitch on `AHRS_EKF_TYPE 3` has not been flown.
- **No flight searched, the oracle's seed 4 did.** With the coordinates 7.18 m off (seed 4), the detector's first X was at pixel (455, -9): the crossing just outside the top of the picture, fitted from the arms that were in it. The mission went from `ACQUIRE` straight to `APPROACH`. On the oracle the same seed went through `SEARCH` (`docs/results/2026-11-22-gate-G5.md`). So the search was not exercised on the real detector by these ten.
- **The detector against the truth** (`sim/recovery_cv_check.py`, passed in all eleven): the X in every frame that had the whole mat in view (141 to 238 frames a flight), and in 17 to 22% of all frames of a flight. Under 3 m the bucket was reported in 258 to 404 frames a flight, down to 0.83 m. The frames under 3 m with no bucket are mostly after the pickup, as in `docs/results/2026-11-24-flow-odometry-and-near-field.md`.
- **The cone held for want of a fresh detection in four of the ten** (seeds 1, 2, 3 and 5), one to three times each under 0.8 m ("the newest detection is 0.20 s old (at most 0.2 s to descend on)"), and once above 0.8 m in seeds 1 and 5; the seed 4 flown first held once above and twice below. Each went on within the same descent. The machine was also running Part 2's measurements beside these flights (real-time factor 0.30 to 0.62 against 0.73 for the gate's run), and the detector's slowest frame was 80 to 261 ms of wall time. Among the ten the holds were in the four slowest flights, which points at the load; nothing else here shows it.
- One bucket position, one mat, calm air, one glitch size and direction, one seed per coordinate error.
