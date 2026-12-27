# The three flight-safety fixes of pull request 22, flown in the sim (2026-12-27)

Pull request 22 (`3fae6ec`) fixed three flight-safety faults behind flags that are off, and tested them in code only. Here each is flown in the case it was made for. The flight code is `main` at `b6462cf`; no flight code, limit, gain or tuned value was changed. Line numbers below are that commit's. Pull request 30 (`position_step_guard`) reached `main` after these flights; with its flag off, as it is by default, the recovery's commands were compared with the code before it and were the same (`docs/results/2026-12-27-position-step-guard.md`). Every number below is from the simulator's own records (true poses from Gazebo in `trace.jsonl`, the gripper bridge's release, MAVProxy's MAVLink log), read by `sim/safety_marks.py`; the mission's log is quoted for what it said, not for the verdict.

## Verdicts

| Fix | Verdict | What decided it |
| --- | --- | --- |
| `survey_search`: losing the rangefinder may raise the survey, never lower it | **HOLDS** | 2 of 2 flights: lost at 14.39 m, lowest 14.39 m in the 33 s of survey that followed (fell 0.00 m; mark 0.3 m). The survey flew its 3 tracks |
| `package_recovery`: the budget out with the bucket on | **HOLDS for the landing; the hold was not shown** | 4 of 4 counted flights: the bucket set down and not moved (0.00 m), the landing 2.02 to 2.03 m from it (mark 1.5 m), on both estimators. With the rangefinder lost after the release the vehicle did not hold: it flew the same retreat on the barometer's height (finding 1) |
| `time_trial_auto`: AUTO is asked for only from GUIDED | **HOLDS** | 3 of 3 cases (4 flights): the upload answered in RTL, LOITER and LOITER, and no request for AUTO in any MAVLink log. With GUIDED back the trial went on in GUIDED, 7 of 7 waypoints |

## Every flight

Fourteen flights, in three groups; the count is under the last table. Times are seconds after arming, in sim time. "Runner" is the status `sim/run_scenarios.sh` gave.

### 1. `survey_search` (`waypoint_navigation/survey_range_lost`)

The rangefinder reads 0.75 of the range from 40 s (the ground 2.7 m higher); the survey climbs back. From 52 s it reads twice the range for 25 s, over 28 m: lost.

| Flight | Runner | Height at the loss | Lowest after it | Highest | Fell (mark 0.3 m) | Judged for | Survey | Mark |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| seed 1 | OK, 6 of 6 track ends | 14.391 m | 14.390 m | 14.421 m | 0.001 m | 32.6 s, to the RTL | 3 of 3 tracks in 72 s | **met** |
| seed 2 | OK, 6 of 6 track ends | 14.395 m | 14.395 m | 14.422 m | 0.000 m | 32.8 s, to the RTL | 3 of 3 tracks in 72 s | **met** |

The reading was lost to the mission, not only in the sensor: the height check beside the flight counted 1419 and 1452 answers of the height estimator on the barometer for "out of range", and none of the 963 and 978 samples above the sensor's 12 m was the rangefinder's. When the fault ended the reading was the true 14.4 m, still over 12 m, so it stayed lost to the survey's end; the survey went on at its height and ended by its own rule, the tracks flown. Before the fix the same loss was followed by a descent: in the flight of `survey_dip` of 2026-11-20 the vehicle climbed to 14.39 m and, with the reading out of range, came down to 10.86 m. The two seeds fly the same world (the scenario has nothing random in it).

### 2. `package_recovery` (`recovery/budget_out_carrying`, `recovery/budget_out_range_lost`)

`time_budget_s: 55`: the mission begins 13 s after arming, the gripper closes at 47 s, and the budget runs out at 68 s, on the way back (RETURN from 59 to 75 s; seed 1's times, and the others are within a second of them).

| Flight | Runner | Release | Bucket moved after it | Lowest within 1 m of the bucket after it | Landed from the bucket (mark 1.5 m) | Mark |
| --- | --- | --- | --- | --- | --- | --- |
| seed 1, default estimator | OK | 92.6 s | 0.000 m | 0.816 m (the release's own height) | 2.031 m | **met** |
| seed 2, default estimator | INVALID: the rate check beside the flight crashed (`rate_check.json` not written) | 91.8 s | 0.000 m | 0.817 m | 2.034 m | not counted |
| seed 2, default estimator, again | OK | 91.8 s | 0.000 m | 0.816 m | 2.032 m | **met** |
| seed 1, EKF3 (`AHRS_EKF_TYPE 3` read back) | OK | 92.3 s | 0.000 m | 0.821 m | 2.033 m | **met** |
| seed 1, default, rangefinder lost 2.0 s after the release for 20 s | FAIL: the log has no "no height above the ground: holding" | 92.5 s | 0.000 m | 0.811 m | 2.024 m | landing **met**; "it must hold" **not met** (finding 1) |

In every flight the judge has the bucket 0.01 m from the return point (0.05 m on EKF3), and the mission said, with its own times:

```
[package_recovery] State: RETURN -> SET_DOWN
[package_recovery] State: SET_DOWN -> CLEAR
[package_recovery] State: CLEAR -> RETREAT (the time budget of 55 s ran out in CLEAR)
[package_recovery] State: RETREAT -> FAILED (the time budget of 55 s ran out in CLEAR)
[package_recovery] failed: the time budget of 55 s ran out in CLEAR
Mission failure policy triggered abort via LAND
```

The budget ran out in RETURN and nothing was said or done about it until the bucket was let go: no `CARRYING_FAULT`, no landing with the bucket. The climb away began 5.9 s after the release (3.2 s with the rangefinder lost), the retreat took 8 to 9 s, and the landing was asked for 12.4 to 14.4 s after the release.

### 3. `time_trial_auto` (`time_trial/auto_upload_rtl`, `auto_upload_loiter`, `auto_upload_loiter_guided`)

Mode requests and upload answers are from MAVProxy's log of each flight; "mode" is the flight controller's heartbeat. MAVROS is (1, 191), the injector's switch (246, 194).

| Flight | Runner | The switch | Upload answered | Requests for AUTO | Other requests in flight | Mark |
| --- | --- | --- | --- | --- | --- | --- |
| reference: `time_trial/circuit_auto`, undisturbed | OK, 7 of 7, 63.0 s | none | 14.222 s, mode GUIDED | 1: at 14.250 s from GUIDED, by MAVROS; AUTO followed | GUIDED 86.8 s, RTL 87.1 s (MAVROS) | the reader sees a request when one is made |
| RTL, switch 12.7 s after arming | OK | RTL at 12.723 s | 13.012 s, mode RTL | 0 | none | **met** |
| LOITER, switch 12.7 s after arming | INVALID (the later LAND was never sent: the vehicle was down) | LOITER at 12.702 s, at 12.1 m | never: the takeoff did not end (peak 13.16 m of 13.72 m) | 0 | none | case not produced |
| LOITER then GUIDED, switch 12.7 s after arming | FAIL (no line of the case in the log) | LOITER at 12.714 s, at 12.5 m; GUIDED at 22.7 s, on the ground | never (peak 13.51 m) | 0 | none | case not produced |
| LOITER, switch at a climb of 13.4 m | OK | LOITER at 13.938 s | 14.110 s, mode LOITER | 0 | none | **met** |
| LOITER then GUIDED, switch at a climb of 13.4 m | OK, 7 of 7, 71.6 s | LOITER at 13.721 s, GUIDED at 17.661 s | 13.838 s, mode LOITER | 0 | RTL at 97.6 s from GUIDED (MAVROS: the sequence's return) | **met**, and the trial went on |
| RTL, switch at a climb of 13.4 m | OK | RTL at 13.139 s | 13.265 s, mode RTL | 0 | none | **met** |

What the mission said, in the RTL flight and (with LOITER for RTL) in the two LOITER flights:

```
[circuit_time_trial] Route: PREPARE -> AUTO_UPLOAD
[circuit_time_trial] The mode is RTL, not GUIDED, now that the upload is over: AUTO is not asked for: taken by the pilot or a failsafe. The mission commands nothing
[circuit_time_trial] Route: AUTO_UPLOAD -> AUTO_PAUSED
```

and with GUIDED given back, 3.9 s later:

```
[circuit_time_trial] AUTO not flown (the mode is GUIDED again): the rest of the route in GUIDED
[circuit_time_trial] Route: AUTO_PAUSED -> GUIDED
[circuit_time_trial] Route flown by GUIDED: 7 of 7 waypoints reached
```

In RTL the vehicle returned and was down and disarmed 56 s after arming; in LOITER it came down by itself and disarmed at 33 s (the sim's throttle stick is at the bottom). The mission commanded nothing in either: the only requests in those logs are the switch's own.

Fourteen flights in all: nine count for the three cases (two, four and three), one is the reference, one more is the RTL case flown a second time on the retimed scenario, one was INVALID and flown again, and two did not produce their case. Three invalid flights never came in a row: the two LOITER misses came together, and the flight after them counted.

## Findings

1. **With the rangefinder lost after the release, the recovery does not hold. It retreats on the barometer's height.** The fix holds over the released bucket when there is no height at all (`recovery_flight.py:561`, `_need_height`). A lost rangefinder does not make that so: with `use_height_estimator` on, which `package_recovery` needs, the estimator answers with the height above home (581 such answers for "out of range" in this flight), and the mission takes it (`package_recovery_mission.py:320`). The retreat then flies the branch the fix wrote for exactly this, a climb in the local frame by what CENTRE's height is above the set-down's (`recovery_flight.py:972`). In the flight the reading was lost from 2.0 s to 22.0 s after the release, in the set-down's confirming climb; the climb away began 1.2 s later, so the whole retreat was flown without it. In that time the vehicle climbed from 0.92 m to 4.04 m true, moved 2.04 m to the side and landed, 2.02 m from a bucket that had not moved. It never came lower than the release's height while within a metre of the bucket. So nothing came down on the bucket, but the hold itself has not been flown: the sim's tools cannot take the height away altogether without taking the position too. The scenario keeps the hold's log line and FAILs on it.
2. **The time trial's upload is answered within a quarter of a second of the takeoff's end, and lift-off comes 6.3 to 7.5 s after arming.** A switch timed from arming hit the case once (RTL) and missed twice (LOITER, 0.7 and 1.0 s early: the vehicle stopped short of the takeoff's 13.7 m and no upload was made). `sim/inject.py` now takes `after_climb_m` on a mode event: its `at_s` counts from the moment the raw GPS fix shows that climb. All three scenarios use it, and all three hit on the first flight.
3. **In LOITER the sim's vehicle comes down**, because nothing holds its throttle stick at the middle. That ends the LOITER flight without a second event, and it is why GUIDED is given back after 4 s, not 10.
4. **The rangefinder fault's `scale` went down from 0.1 to 0.01**, so that a reading can be lost near the ground: at 0.02 every height under 5 m reads under 0.1 m.

## How it was flown

```bash
sim/run_scenarios.sh waypoint_navigation/survey_range_lost --seeds 1,2 --variants on
sim/run_scenarios.sh recovery/budget_out_carrying --seeds 1 --variants on        # and --seeds 2
sim/run_scenarios.sh recovery/budget_out_carrying --seeds 1 --variants on --estimator ekf3
sim/run_scenarios.sh recovery/budget_out_range_lost --seeds 1 --variants on
sim/run_scenarios.sh time_trial/circuit_auto --seeds 1 --variants on             # the reference
sim/run_scenarios.sh time_trial/auto_upload_rtl --seeds 1 --variants on          # and auto_upload_loiter, auto_upload_loiter_guided

python3 sim/safety_marks.py survey <run folder>
python3 sim/safety_marks.py recovery <run folder>
# after each time-trial flight, before the next flight replaces the log:
docker run --rm -v "$PWD:$PWD" -w "$PWD" argus-sim:humble python3 sim/safety_marks.py mode <run folder> sim/.state/logs/latest/mavlink.tlog
```

Each run folder is `sim/.state/suites/<scenario>-<time>/runs/<scenario>-s<seed>-on`; the marks are in its `safety_marks_<name>.json`. The survey and the time trial flew at 0.98 to 1.00 of real time, the recovery (on sim time) at 0.67 to 0.80.

## Not done, or not shown

- The hold over the released bucket, and the landing where it is when height or position never comes back (pull request 22's own stated limit), have not been flown.
- `time_trial_auto`: a mode change in the 0.03 s between the upload's answer and the request for AUTO, and one just after the request, were not flown; pull request 22 lists the second as open.
- `survey_search`: ground that falls away after the loss (the survey then stays higher than it needs to) was not flown.
- The three flags stay off. Nothing here turns one on.
