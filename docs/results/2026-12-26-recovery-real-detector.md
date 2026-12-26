# The recovery on the real detector, and the width of the X's arms

26 December 2026. Branch `sim/winter-runs`.

**The question:** does gate G5's result hold on the green X and bucket detector (`recovery_cv`, REC-1 with REC-5's near field) in place of the sim's oracle?

**The answer, for the sim's 0.5 m arms: yes.** Ten flights of the gate's own scenario on the real detector, seeds 1 to 10, all brought the bucket back: 19.99 points each, set down 0.004 to 0.010 m from the return point, one descent each, no `LOST_TARGET`. All five of G5's rules hold on the ten. It is not a gate result: G5 is `recovery/gate_pickup`, on the oracle, and nothing here was recorded in the ledger.

**What it does not show:** the sim flew on `AHRS_EKF_TYPE 10` in every flight (read from each flight's own log), which is SITL's simulated estimate and is the simulator's true state. So the 5 m GPS glitch moved the GPS fix and did not move the vehicle. These flights say the detector, the cone, the grip, the return and the set-down hold with the coordinates wrong; they say nothing of what the aircraft's estimator (`AHRS_EKF_TYPE 3`) does with the glitch. See `docs/results/2026-11-25-gps-step-and-the-sim-estimator.md`.

**The arm width** is the second half of this file. As built, the detector could not have flown a mat with the rules' example arms: on 0.1 m arms it found the X in at most 11 of 40 renders from 4 m up and the bucket in none. After the change (still behind `features.recovery_cv`) it finds the X in every render from 3 to 25 m on arms of 0.1, 0.2, 0.3 and 0.5 m, with nothing lost at 0.5 m and no false alarm on the 200 negatives, and six sim flights on it, three on 0.1 m arms and three on 0.5 m, all brought the bucket back. The first flight on 0.1 m arms failed, and is recorded with what it showed. Two things are for the lead to confirm: the detector now remembers the arm's width within a node's life, and that width rests on the mat being 5 m.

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

## Part 2: the width of the X's arms

The rules' example X (page 12) has arms about 2% of the mat's width: 0.1 m on a 5 m mat. The detector, the sim's mat and the synthetic renders all had 0.5 m arms. On 0.1 m arms the 0.2 m bucket is twice the arm's width and covers the crossing.

### As built: recall by arm width and height

```
python3 tools/green_x_try.py --arm-sweep --per-cell 40 --seed 1
```

Run on the detector as it was at commit `24d5561` (the tool is from `7719268`; the detector's file there is the one to put back to repeat this). For each arm width and height, 40 renders with a bucket and 20 without, at 1280 x 720 with a focal length of 778 px: any rotation, up to 180 px off centre, tilted up to 8 degrees each way, blurred, noisy, darker and brighter, on a noisy green field, every fifth mat round. The renders are the same for every arm width but for the arms. The X counts when its centre is within max(2 px, 1% of the X's span) and its angle within 3 degrees (the spec's lines); the bucket when its centre is within max(2 px, a quarter of its width). Each picture is looked at by itself. No bucket was reported on any of the 1040 mats that had none.

| Height (m) | 0.1 m arms: X | 0.1 m arms: bucket | 0.2 m arms: X | 0.2 m arms: bucket | 0.3 m arms: X | 0.3 m arms: bucket | 0.5 m arms: X | 0.5 m arms: bucket |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 40/40 | 0/40 | 36/40 | 0/40 | 0/40 | 40/40 | 0/40 | 40/40 |
| 1.5 | 40/40 | 0/40 | 40/40 | 0/40 | 39/40 | 40/40 | 0/40 | 40/40 |
| 2 | 40/40 | 0/40 | 40/40 | 0/40 | 40/40 | 40/40 | 2/40 | 40/40 |
| 3 | 22/40 | 0/40 | 38/40 | 1/40 | 39/40 | 40/40 | 40/40 | 40/40 |
| 4 | 3/40 | 0/40 | 10/40 | 0/40 | 26/40 | 26/40 | 40/40 | 40/40 |
| 5 | 3/40 | 0/40 | 9/40 | 0/40 | 21/40 | 21/40 | 40/40 | 40/40 |
| 6 | 6/40 | 0/40 | 18/40 | 0/40 | 27/40 | 27/40 | 40/40 | 40/40 |
| 8 | 7/40 | 0/40 | 37/40 | 0/40 | 36/40 | 36/40 | 40/40 | 40/40 |
| 10 | 8/40 | 0/40 | 33/40 | 0/40 | 39/40 | 39/40 | 40/40 | 40/40 |
| 12 | 10/40 | 0/40 | 33/40 | 7/40 | 38/40 | 38/40 | 40/40 | 40/40 |
| 15 | 11/40 | 0/40 | 37/40 | 22/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 20 | 1/40 | 0/40 | 40/40 | 18/40 | 40/40 | 30/40 | 40/40 | 29/40 |
| 25 | 0/40 | 0/40 | 40/40 | 17/40 | 40/40 | 9/40 | 40/40 | 5/40 |

- **0.5 m arms:** the X in every render from 3 m up; under 3 m the mat fills the picture and the bucket is found by itself (the near field). The bucket falls off from 20 m, where it is under 4 px across in the picture as the detector shrinks it.
- **0.1 m arms: the X in at most 11 of 40 from 4 m up, and the bucket in none at any height.** 0.2 m arms: the X lost at 4 to 6 m, the bucket almost never. 0.3 m arms: a third to a half of the X lost at 4 to 6 m.
- A flight on the rules' example arms would have had no bucket track, and no pickup.

Why, from single renders taken apart:

1. **The bucket cuts a narrow X into four.** The X was looked for as one blob of green shut in by white. With arms under 0.14 m the bucket covers the crossing, and the four pieces were judged one at a time.
2. **The grass at the mat's rim outweighs narrow arms.** With the mat running out of the picture, the X was the green inside the hull of the white, and the closing that joins the white across the arms lets wedges of grass in where the mat meets the picture's edge. Wide arms outvote that grass (87 to 91% of the green on the two lines, against a line of 80%); narrow ones do not (52 to 77%).
3. **An arm two pixels wide does not survive the opening of the green mask** (0.1 m from 20 m up).
4. **The bucket's size was held to a 0.5 m arm:** 0.2 to 0.8 arm widths. On 0.1 m arms it is 2 widths.

### The change

Commits `7719268`, `3dda66e`, `4b81c86` and `435b2f8`, all in `src/drone_target_cv/drone_target_cv/green_x.py` and behind the node's own flag `features.recovery_cv`; no new flag, no parameter, nothing in the mission, the cone, the grip or the abort.

- **The arm's width in metres is read off the X:** its width against its length, taking the length as the 5 m mat's (6.57 m tip to tip). The X's span, the bucket's size and how near the crossing the bucket must be all go by it.
- **Arms that read 0.4 m or wider are the 0.5 m mat's, and every size is exactly as it was.** Narrower ones are "narrow".
- **Narrow arms are looked for in two more ways:** all the green one mat shuts in taken together, in a green mask with only its specks removed; and, with the mat running out of the picture, the green inside the mat's patch drawn to the pixel, without its rim.
- **The width is remembered** (`ArmRuler`, one per node life): the median of the last 15 frames with the whole X in them, once there are 5. From close by no picture can say how wide the arms are in metres, so the bucket's size cannot be held to them without it. A frame counts as whole only when each of the four arms ends in the picture with mat beyond its tip.
- **Once the width is known, only the searches that fit it run,** so a frame costs about what it did. A wrong memory is outvoted by the next frames that show a whole X, whichever width is remembered.
- **On narrow arms the bucket is its coloured pixels** (as the near field already had it), closed over its handle's bar, and the mat's white in shade counts as mat round it.
- The node says once in its log what it read: `the X's arms read 0.09 m wide`.

**Decision taken here, for the lead to confirm** (not written to `PROGRESS.md`, which this run was told to leave alone): the detector is now stateful within a node's life, and the arm's width in metres rests on the mat being 5 m. A node that starts below about 5 m over a narrow-armed mat, or an approach that never shows the whole X, reads close-in frames as the 0.5 m mat's and reports no bucket on narrow arms. That fails towards "no detection": the cone holds, and after three lost descents the mission fails to RTL. A parameter for the arm's width would be the other way to do it (`FEATURES.md`, open question 12).

### After: the same sweep

Commit `435b2f8`. Each picture by itself, as the first frame of a flight would be:

```
python3 tools/green_x_try.py --arm-sweep --per-cell 40 --seed 1
```

| Height (m) | 0.1 m arms: X | 0.1 m arms: bucket | 0.2 m arms: X | 0.2 m arms: bucket | 0.3 m arms: X | 0.3 m arms: bucket | 0.5 m arms: X | 0.5 m arms: bucket |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 40/40 | 0/40 | 37/40 | 0/40 | 0/40 | 40/40 | 0/40 | 40/40 |
| 1.5 | 40/40 | 5/40 | 40/40 | 6/40 | 39/40 | 40/40 | 0/40 | 40/40 |
| 2 | 40/40 | 36/40 | 40/40 | 36/40 | 40/40 | 40/40 | 3/40 | 40/40 |
| 3 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 4 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 5 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 6 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 8 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 10 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 12 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 15 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 20 | 40/40 | 34/40 | 40/40 | 29/40 | 40/40 | 29/40 | 40/40 | 29/40 |
| 25 | 40/40 | 11/40 | 40/40 | 5/40 | 40/40 | 5/40 | 40/40 | 5/40 |

With the arm's width given to the detector with each picture, as it has it on the way down (`--known-arm`: the true width, not the ruler's reading of it):

```
python3 tools/green_x_try.py --arm-sweep --per-cell 40 --seed 1 --known-arm
```

| Height (m) | 0.1 m arms: X | 0.1 m arms: bucket | 0.2 m arms: X | 0.2 m arms: bucket | 0.3 m arms: X | 0.3 m arms: bucket | 0.5 m arms: X | 0.5 m arms: bucket |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 40/40 | 40/40 | 23/40 | 40/40 | 0/40 | 40/40 | 0/40 | 40/40 |
| 1.5 | 40/40 | 40/40 | 34/40 | 40/40 | 23/40 | 40/40 | 0/40 | 40/40 |
| 2 | 40/40 | 40/40 | 40/40 | 40/40 | 30/40 | 40/40 | 2/40 | 40/40 |
| 3 | 40/40 | 40/40 | 40/40 | 40/40 | 33/40 | 40/40 | 40/40 | 40/40 |
| 4 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 5 | 40/40 | 40/40 | 40/40 | 40/40 | 39/40 | 40/40 | 40/40 | 40/40 |
| 6 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 8 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 10 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 12 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 15 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| 20 | 40/40 | 25/40 | 40/40 | 29/40 | 40/40 | 29/40 | 40/40 | 29/40 |
| 25 | 40/40 | 11/40 | 40/40 | 5/40 | 40/40 | 5/40 | 40/40 | 5/40 |

- **Each picture by itself: the X in 40 of 40 on every arm width at every height from 3 to 25 m,** and on 0.1 m arms down to 1 m (0.2 m arms: 37 of 40 at 1 m). The bucket is found wherever the 0.5 m mat's is: every render from 3 to 15 m, falling off from 20 m for the same reason on every width.
- **With the width known: the bucket in 40 of 40 on every arm width at every height from 1 to 15 m.**
- **No loss at 0.5 m:** its two columns are the same as before in the second table, and in the first but for one more X at 2 m.
- **Under 2 m on 0.1 and 0.2 m arms the bucket is found only with the width known.** A picture from there, by itself, cannot say the width; it is read as the 0.5 m mat's and the bucket fails its size. That is the decision above.
- **With the width known, the X itself is found less often close in on 0.2 and 0.3 m arms** than by a picture by itself (0.3 m: 33 of 40 at 3 m and 30 at 2 m, against 40 and 40; 0.2 m: 34 at 1.5 m against 40). Only the narrow arms' two searches run once the width is known, and arms that fill the picture are the wide searches' ground. The bucket is found in all of those renders; the mission takes the bucket's track for the cone. Not fixed here.
- No bucket was reported on any of the 1040 mats that had none, in either table.

The spec's own run (300 mats from 3 to 30 m, 200 bullseye, marker and green-noise negatives; lines: recall at least 98%, no false alarm), on commit `435b2f8`:

| Command (`python3 tools/green_x_try.py --n 300 --negatives 200 --seed 1` and) | Recall | False alarms on the 200 | Bucket found, of the 150 mats with one | Bucket on the 150 with none |
| --- | --- | --- | --- | --- |
| nothing more (the 0.5 m mat, each picture by itself) | 99.7% (299 of 300), meets | 0 | 103 | 0 |
| `--arm-width 0.1` | 97.7% (293 of 300), **under the line** | 0 | 108 | 0 |
| `--arm-width 0.1 --known-arm` | 97.7% (293 of 300), **under the line** | 0 | 104 | 0 |
| `--arm-width 0.2 --known-arm` | 100.0% (300 of 300), meets | 0 | 103 | 0 |
| `--arm-width 0.3 --known-arm` | 100.0% (300 of 300), meets | 0 | 103 | 0 |

- **The 0.5 m mat's run is the detector as built's, line for line:** the same hits, misses and buckets (the two reports compared as JSON, the times apart).
- **No false alarm on the 200 negatives in any of the five runs,** the three with a narrow width given to the detector on every negative among them.
- **On 0.1 m arms the spec's line is not met over 3 to 30 m: 97.7% against 98%.** All seven misses are above 24 m (24.4 to 29.7 m), where a 0.1 m arm is little over a pixel wide in the picture as the detector shrinks it; from 3 to 25 m the sweep above has every render. Working on the picture at its full size from that height would be the way to the last 5 m. Not done here.

Time a frame, on this machine with nothing else running, on renders of the sim camera's size (640 x 360) from 15, 4, 2 and 1 m (the median of 15 looks at each): on the 0.5 m mat with the width known, 13 to 23 ms where the detector as built took 12 to 21 ms; on 0.1 m arms with the width known, 8 to 21 ms. With nothing known yet it is dearer where the wide searches find nothing: 36 ms against 18 ms on the 0.5 m mat from 2 m. Over the 997 frames saved from a sim flight on 0.1 m arms, on the commit before the last: median 18 ms, 95th percentile 33 ms.

### The first flight on 0.1 m arms failed, and what it showed

```
sim/run_scenarios.sh recovery/gate_pickup_detector_narrow --seeds 1,2,4 --variants on
```

`recovery/gate_pickup_detector_narrow` is Part 1's scenario with the mat's `arm_width_m` 0.1. On commit `3dda66e` (the change as first written) seed 1 did not bring the bucket back: the X and the bucket were held from 15 m down to 1.01 m, then nothing; the cone lost the handle under 0.8 m three times, the mission failed, the abort was RTL and the vehicle came home and landed (0 points, bucket not lifted, ended safely). The run was also marked INVALID: the time check beside it crashed in `rclpy`. The other flights of that command were stopped. Run folder `sim/.state/suites/recovery-gate_pickup_detector_narrow-20261226T184135Z`.

A second flight of the same seed with a node beside it saving every third frame (INVALID by design: that node is on wall time; `recovery-gate_pickup_detector_narrow-20261226T185125Z`) gave 997 frames, and the detector run over them gave the two causes:

- **Hovering over the crossing at 3.4 to 4.6 m, the picture cut all four tips alike and the frames passed for a whole X.** The arms read 0.13 to 0.15 m in them and the remembered width rose from 0.085 m to 0.14 m. Close in, the bucket is also a quarter to a third bigger against the arms than its 0.2 m (its rim stands 0.2 m over the mat), and from 1.0 m down it failed its size against the 0.14 m arm.
- **The bucket's shadow.** On 0.5 m arms it falls on the arm's green and is not seen. On 0.1 m arms it lies on the white beside the bucket, and the far search, which is still the one used close in on narrow arms because the X is still fitted there, took everything that was neither white nor green: the bucket's centre was a median 10.4 px off the truth under 3 m (4.7 cm on the ground), against 0.9 px on 0.5 m arms.

Both are unit tests now, on renders (`test_hovering_over_the_crossing_with_every_tip_cut_alike_teaches_the_ruler_nothing`, `test_on_narrow_arms_the_buckets_shadow_and_handle_do_not_move_its_centre`); six of their cases fail on `3dda66e`. On the 997 saved frames the final detector finds the X and the bucket in all 499 frames under 8 m of the three descents, all 82 under 1.2 m, with the remembered width between 0.090 and 0.094 m. The frames are not in the repo.

### Six flights on the changed detector

Commit `435b2f8`. Seeds 1, 2 and 4: 4 is the largest coordinate error of the ten (7.18 m).

```
sim/run_scenarios.sh recovery/gate_pickup_detector_narrow --seeds 1,2,4 --variants on
sim/run_scenarios.sh recovery/gate_pickup_detector --seeds 1,2,4 --variants on
```

Run folders `sim/.state/suites/recovery-gate_pickup_detector_narrow-20261226T192741Z` and `recovery-gate_pickup_detector-20261226T194408Z`. `AHRS_EKF_TYPE` 10 in all six logs, as in Part 1: the glitch did not move the vehicle.

| Arms | Seed | Result | Points | Base points | Bucket from the return point (m) | Coordinate error (m) | Searched | Arms read by the node (m) | Frames with the X, of those with the whole mat in view | Lowest height with a bucket detection (m) | Bucket's centre off the truth under 3 m, median and largest (px) | True height when the glitch began (m) | Descents | `LOST_TARGET` | Release height (m) | Released above 1.83 m | Ended safely |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.1 m | 1 | OK | 19.99 | 15.992 | 0.008 | 4.52 | no | 0.09 | 226/226 | 0.83 | 0.9, 3.0 | 1.46 | 1 | 0 | -0.02 | no | yes |
| 0.1 m | 2 | OK | 19.99 | 15.992 | 0.008 | 5.35 | no | 0.08 | 199/199 | 0.83 | 0.8, 2.9 | 1.49 | 1 | 0 | -0.02 | no | yes |
| 0.1 m | 4 | OK | 19.99 | 15.993 | 0.007 | 7.18 | no | 0.08 | 172/172 | 0.84 | 0.9, 3.1 | 1.53 | 1 | 0 | -0.02 | no | yes |
| 0.5 m | 1 | OK | 19.99 | 15.992 | 0.008 | 4.52 | no | 0.49 | 223/223 | 0.84 | 0.9, 3.2 | 1.48 | 1 | 0 | -0.02 | no | yes |
| 0.5 m | 2 | OK | 20.00 | 15.999 | 0.001 | 5.35 | no | 0.47 | 228/228 | 0.83 | 0.9, 3.2 | 1.48 | 1 | 0 | -0.02 | no | yes |
| 0.5 m | 4 | OK | 19.99 | 15.990 | 0.010 | 7.18 | no | 0.49 | 165/165 | 0.82 | 1.0, 3.1 | 2.09 | 1 | 0 | -0.02 | no | yes |

The glitch began in `CONE_DESCENT` in all six.

- **All six brought the bucket back in one descent, with no `LOST_TARGET`.** On G5's five rules the six stand as Part 1's ten do: `base_points` 15.990 to 15.999, no release above 1.83 m (the limit 1.83 in each), every flight ended safely. Six flights are not ten, and this is not a gate.
- **On 0.1 m arms** the node read the arms as 0.08 to 0.09 m at the transit height and kept that to the ground; the bucket was reported down to 0.83 to 0.84 m, as on 0.5 m arms. Against Gazebo's truth, under 3 m the bucket's centre was a median 0.8 to 0.9 px off and never more than 3.1 px (about 1.3 cm on the ground at the 95th percentile) in 360 to 379 frames a flight: no bucket was reported anywhere but on the bucket.
- **On 0.5 m arms** the node read 0.47 to 0.49 m, which is handled as the 0.5 m mat's. The flights are as Part 1's: the X in every frame with the whole mat in view, the bucket down to 0.82 to 0.84 m, its centre a median 0.9 to 1.0 px off under 3 m.
- The cone held once for a stale detection in one flight of the six (0.1 m, seed 1, under 0.8 m). The detector's slowest frame was 98 to 111 ms of wall time, with a sweep of Part 2 running beside the flights at low priority (real-time factor 0.58 to 0.60).

### The reviews, and what still stands

The flight-safety reviewer (two rounds, no blocker) and the spec reviewer read the change. Fixed after them: a wrong memory of the width could not be put right (two commits); dark ground counted as shade. Standing, for the lead:

- **Only renders and the sim stand behind the narrow arms' near field.** With a narrow width remembered, less green is asked of a close-in picture (2.4% on 0.1 m arms against 12%), and the arms are told from grass in the picture's corners by two circles round the bucket. No recorded frame of a real mat has been through it.
- **A hook with a brightly coloured part** of about a bucket's size could pass for the bucket on narrow arms, where the bucket is now its coloured pixels at every height (the near field already had that on 0.5 m arms). The sim's hook is a dark rod. The real mechanism's colour is not in the repo.
- **A bucket that is not coloured** (white, grey, black, galvanised) or is green is not reported on narrow arms at any height. On 0.5 m arms it was already not reported under 3 m.
- **From 20 m up the whole X may not pass for whole** (the 0.25 m of mat past a tip is under 5 px), so the width is learned between about 15 m and 5.5 m with the sim's camera. The flights learned it at the 15 m transit height.

### Not shown

- A mat that is not 5 m: the width in metres is the mat's proportions times 6.57 m.
- Arms between 0.3 and 0.5 m in a flight, or 0.2 and 0.3 m in a flight at all: the sweep and the unit tests have them, the sim flew 0.1 and 0.5 m.
- The search on narrow arms: no flight searched.
- A failure after the gripper has closed, on any arm width: no flight here failed with the bucket on the hook.
- The aircraft's camera, real grass beside a real mat, sun and real shadows.
- What the aircraft's estimator does with the glitch (see the top of this file).
