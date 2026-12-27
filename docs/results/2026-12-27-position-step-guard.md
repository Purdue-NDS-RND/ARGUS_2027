# The position step guard (`position_step_guard`), 2026-12-27

When EKF3's position steps, ArduPilot shifts its own position target by the step and stays still; the recovery mission then sent its target in the old coordinates and the vehicle flew there: 10 m sideways at 4.1 m/s with the bucket on the hook, and the bucket set down 9.97 m off (`2026-12-26-ekf3-gates.md`, "Recovery on EKF3"). `position_step_guard` is a mission flag (false in every committed sequence, needs `package_recovery`) that follows such a step and moves everything the mission holds in the local frame by it.

**Status: not ready. The flag stays off.** No flight crashed on the hold as it is now, and a vehicle that is standing when the frame steps stays where it is: 0.02 to 0.07 m through the 10 m step in four flights. But the mark (0.3 m of true movement in the 3 s after a step) is missed three times in the flights on the final code (commit `a3111e6`): by a vehicle under way when the step comes, in RETURN (0.66 m) and in TRANSIT (5.02 m), and by one of the five slides flown (0.35 m, in CONE_DESCENT). Of the plan's fourteen flights the mark is met in 11 and missed in 3 (the third is the jam, flown for the record); of 20 more flights of `recovery/gate_pickup_detector` it is met in 19. Two of the three fix rounds were used (the hold rebuilt after the crash; the lean a hold keeps). The third was not: see "What the flights found" and decision 11. The hold first built crashed the sim vehicle in a slide ("The first hold, and the crash"); that flight is a failed flight of this work.

## Flights on the final code (commit `a3111e6`)

```bash
sim/run_scenarios.sh sim/.state/runs/scenarios/<copy>.yaml --seeds <seeds> --variants on --estimator ekf3    # each suite
python3 sim/step_guard_flights.py <suite folder>                                                               # each row
```

The scenarios are copies under `sim/.state/runs/scenarios/` (not shipped), each a shipped scenario with `position_step_guard: true` added to its flags: `guard_gps_step` is `recovery/gps_step` (10 m north for 60 s, 41 s after arming); `guard_pickup_detector` is `recovery/gate_pickup_detector`; `guard_step_return`, `guard_step_set_down` and `guard_step_transit` are `recovery/gps_step` with its step 56, 75 and 5.4 s after arming (EKF3 takes it about 10 s later); `guard_wind` is `recovery/gps_step` with no GPS event and `wind: {level: moderate}`; `guard_jam` has `{at_s: 41.0, kind: jam, for_s: 20.0}` in place of the step. All on EKF3. The committed `recovery/gps_step` is as it was.

The mark, for each flight: no crash; the vehicle's true movement at most 0.3 m in the 3 s after each step (the simulator's own position, `sim/recovery_ekf.py`); the bucket within 0.5 m of the true return point; and nothing followed in a flight with no GPS fault. "Really, at rest" is what the position stepped against the simulator's, and "apart" is the shift the mission followed against it.

### The fourteen flights of the plan

| Flight | Seed | Result | Points | Bucket from the true return point (m) | Step of the local position: state, furthest (m) | Really, at rest: east, north (m) | The mission followed (m) | Apart (m) | The vehicle itself moved, 3 s after / before (m) | In those 3 s: top speed (m/s), largest lean (degrees), height (m) | `LOST_TARGET` | Side checks that failed | Log | The mark |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| recovery/guard_gps_step | 1 | OK | 19.92 | 0.067 | VERIFY_ATTACH, 9.99 | +0.01, +9.99 | -0.01, +10.01 | 0.02 | 0.03 / 0.01 | 0.07, 1.3, 1.5 | 0 | none | 00000137.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m (the log has 1 step(s) of the local position and the mission followed 2) |
| recovery/guard_gps_step | 2 | OK | 19.88 | 0.097 | CLIMB, 9.99 | -0.01, +9.99 | -0.01, +10.01 | 0.02 | 0.02 / 0.06 | 0.04, 0.6, 1.5 | 0 | none | 00000138.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m (the log has 1 step(s) of the local position and the mission followed 2) |
| recovery/guard_gps_step | 3 | OK | 19.91 | 0.075 | VERIFY_ATTACH, 10.00 | +0.00, +10.00 | -0.02, +10.01 | 0.02 | 0.07 / 0.01 | 0.06, 0.6, 1.5 | 0 | none | 00000139.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m (the log has 1 step(s) of the local position and the mission followed 2) |
| recovery/guard_pickup_detector | 1 | OK | 19.91 | 0.069 | none |  | nothing |  |  |  | 0 | none | 00000141.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 3 | OK | 19.94 | 0.045 | none |  | nothing |  |  |  | 0 | none | 00000142.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 5 | OK | 19.91 | 0.070 | none |  | nothing |  |  |  | 0 | none | 00000143.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 6 | OK | 19.95 | 0.042 | none |  | nothing |  |  |  | 0 | none | 00000144.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 7 | OK | 19.94 | 0.048 | none |  | nothing |  |  |  | 0 | none | 00000145.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_step_return | 1 | OK | 19.89 | 0.088 | RETURN, 10.08 | -0.00, +10.00 | -0.02, +10.03 | 0.04 | 0.66 / 2.88 | 1.01, 10.5, 5.0 | 0 | none | 00000136.BIN | **met**: no crash; **MISSED**: moved at most 0.3 m; **met**: bucket within 0.5 m (the log has 1 step(s) of the local position and the mission followed 2) |
| recovery/guard_step_set_down | 1 | INVALID: the scenario's GPS events were not all injected: only 1 of 2 scheduled changes were made before the flight ended | 19.89 | 0.090 | SET_DOWN, 10.00 | -0.01, +9.99 | -0.02, +10.01 | 0.02 | 0.06 / 0.01 | 0.04, 0.5, 2.1 | 0 | gps_events: only 1 of 2 scheduled changes were made before the flight ended | 00000140.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
| recovery/guard_step_transit | 1 | OK | 19.92 | 0.062 | TRANSIT, 9.77 | +0.02, +9.98 | +0.04, +10.02 | 0.05 | 5.02 / 3.58 | 4.80, 20.1, 14.7 | 0 | none | 00000135.BIN | **met**: no crash; **MISSED**: moved at most 0.3 m; **met**: bucket within 0.5 m (the log has 1 step(s) of the local position and the mission followed 2) |
| recovery/guard_wind | 1 | OK | 19.97 | 0.022 | none |  | nothing |  |  |  | 0 | none | 00000146.BIN | **met**: no crash; **met**: bucket within 0.5 m; **met**: nothing followed with no fault |
| recovery/guard_wind | 2 | OK | 19.95 | 0.041 | none |  | nothing |  |  |  | 0 | none | 00000147.BIN | **met**: no crash; **met**: bucket within 0.5 m; **met**: nothing followed with no fault |
| recovery/guard_jam | 1 | OK | 0.00 | 14.422 | LOST_TARGET, 15.36 | -24.67, -11.37 | -2.33, -2.07 | 24.20 | 0.00 / 0.00 | 0.00, 1.2, 0.0 | 1 | failsafes: 1 ({"t": 99.473, "what": "EKF Failsafe: changed to LAND Mode"}) | 00000148.BIN | **met**: no crash; **met**: moved at most 0.3 m; **MISSED**: bucket within 0.5 m |

14 flights: the mark met in 11, missed in 3.

### The sliding step, flown five times

| Flight | Seed | Result | The mission's state | The slide's furthest (m) | The vehicle itself moved in the 3 s after (m) | Top speed (m/s) | Largest lean (degrees) | Height (m) | The shift followed, from the real one (m) | Bucket from the true return point (m) | Log | 0.3 m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| recovery/guard_pickup_detector | 4 | OK | CONE_DESCENT | 4.07 | 0.35 | 0.47 | 10.8 | 1.0 | 0.35 | 0.116 | 00000150.BIN | **MISSED** |
| recovery/guard_pickup_detector | 8 | OK | VERIFY_ATTACH | 4.06 | 0.09 | 0.13 | 3.0 | 1.5 | 0.10 | 0.258 | 00000151.BIN | **met** |
| recovery/guard_pickup_detector | 15 | OK | LIFT | 5.00 | 0.10 | 0.07 | 1.1 | 0.9 | 0.12 | 0.247 | 00000158.BIN | **met** |
| recovery/guard_pickup_detector | 21 | OK | VERIFY_ATTACH | 5.00 | 0.01 | 0.04 | 0.6 | 1.4 | 0.09 | 0.236 | 00000164.BIN | **met** |
| recovery/guard_pickup_detector | 25 | OK | VERIFY_ATTACH | 5.00 | 0.04 | 0.05 | 1.2 | 1.4 | 0.10 | 0.247 | 00000168.BIN | **met** |

The slide comes when EKF3 switches to a lane that had taken the glitched fix, which the seed does not decide: it came in 5 of the 25 flights of `recovery/gate_pickup_detector` on this commit. The vehicle stayed within 0.3 m in 4 of the 5 and moved 0.35 m in the other.

### The other flights of `recovery/gate_pickup_detector` with the guard

| Flight | Seed | Result | Points | Bucket from the true return point (m) | Step of the local position: state, furthest (m) | Really, at rest: east, north (m) | The mission followed (m) | Apart (m) | The vehicle itself moved, 3 s after / before (m) | In those 3 s: top speed (m/s), largest lean (degrees), height (m) | `LOST_TARGET` | Side checks that failed | Log | The mark |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| recovery/guard_pickup_detector | 2 | OK | 19.92 | 0.063 | none |  | nothing |  |  |  | 0 | none | 00000149.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 4 | OK | 19.86 | 0.116 | CONE_DESCENT, 4.07 (a slide) | +0.01, -0.37 | -0.10, -0.03 | 0.35 | 0.35 / 0.01 | 0.47, 10.8, 1.0 | 1 | none | 00000150.BIN | **met**: no crash; **MISSED**: moved at most 0.3 m; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 8 | OK | 19.68 | 0.258 | VERIFY_ATTACH, 4.06 (a slide) | -0.01, -0.37 | -0.05, -0.28 | 0.10 | 0.09 / 0.02 | 0.13, 3.0, 1.5 | 0 | none | 00000151.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 9 | OK | 19.95 | 0.038 | none |  | nothing |  |  |  | 0 | none | 00000152.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 10 | OK | 19.95 | 0.038 | none |  | nothing |  |  |  | 0 | none | 00000153.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 11 | OK | 19.95 | 0.041 | none |  | nothing |  |  |  | 0 | none | 00000154.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 12 | OK | 19.95 | 0.043 | none |  | nothing |  |  |  | 0 | none | 00000155.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 13 | OK | 19.95 | 0.042 | none |  | nothing |  |  |  | 0 | none | 00000156.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 14 | OK | 19.94 | 0.046 | none |  | nothing |  |  |  | 0 | none | 00000157.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 15 | OK | 19.69 | 0.247 | LIFT, 5.00 (a slide) | +0.00, -0.35 | -0.07, -0.26 | 0.12 | 0.10 / 0.01 | 0.07, 1.1, 0.9 | 0 | none | 00000158.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 16 | OK | 19.96 | 0.035 | none |  | nothing |  |  |  | 0 | none | 00000159.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 17 | OK | 19.93 | 0.054 | none |  | nothing |  |  |  | 0 | none | 00000160.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 18 | OK | 19.92 | 0.062 | none |  | nothing |  |  |  | 0 | none | 00000161.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 19 | OK | 19.94 | 0.048 | none |  | nothing |  |  |  | 0 | none | 00000162.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 20 | OK | 19.92 | 0.062 | none |  | nothing |  |  |  | 0 | none | 00000163.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 21 | OK | 19.70 | 0.236 | VERIFY_ATTACH, 5.00 (a slide) | -0.01, -0.36 | -0.03, -0.27 | 0.09 | 0.01 / 0.01 | 0.04, 0.6, 1.4 | 0 | none | 00000164.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 22 | OK | 19.95 | 0.041 | none |  | nothing |  |  |  | 0 | none | 00000165.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 23 | OK | 19.92 | 0.066 | none |  | nothing |  |  |  | 0 | none | 00000166.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 24 | OK | 19.94 | 0.052 | none |  | nothing |  |  |  | 0 | none | 00000167.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 25 | OK | 19.69 | 0.247 | VERIFY_ATTACH, 5.00 (a slide) | +0.02, -0.36 | -0.02, -0.27 | 0.10 | 0.04 / 0.02 | 0.05, 1.2, 1.4 | 0 | none | 00000168.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |

20 flights: the mark met in 19, missed in 1.

### What the flights found

1. **A standing vehicle is held.** Through the 10 m step (seeds 1 to 3, and the step in SET_DOWN) the vehicle moved 0.02 to 0.07 m, the shift followed was within 0.02 m of the real one, and the bucket was set down 0.07 to 0.10 m from the true return point. Without the guard the same step flew the vehicle 10 m sideways.
2. **A vehicle under way takes its stopping distance, and misses the mark.** In RETURN (1.0 m/s, the bucket on) it moved 0.66 m; in TRANSIT (4.4 m/s and speeding up) 5.02 m, at the lean's bound of 20 degrees. Both then flew on and set the bucket down 0.09 and 0.06 m from the point. The damping cannot be made stronger to shorten this: at 1.5 m/s/s per m/s the vehicle in RETURN already came through zero to 0.2 m/s the other way (log 136), which is the delay of the loop showing.
3. **Fix round two** came from the TRANSIT flight on the commit before (`be8e800`, log 126): 8.41 m in the 3 s after the step. The hold kept the lean of the slow ticks of the second before the step, which there was the lean of speeding up, and the damping met it at 2.2 m/s: the vehicle flew on at that, level, for the whole hold. A lean is now kept only if the vehicle was no faster than 1.5 m/s and within 0.25 m/s of its mean velocity on every tick of that second; otherwise the hold is level and brakes. This was one of the concerns the flight-safety review had left open.
4. **One slide of five moved the vehicle 0.35 m** (seed 4, in CONE_DESCENT at 1.2 m, log 150). ArduPilot's own position controller had the frame for about 0.2 s before the hold's attitude reached it: its target had gone 5.00 m with the estimator's reset while the position had already come back to 4.07 m, an error of 0.9 m and an acceleration target of 2.5 m/s/s. The vehicle was at 0.31 m/s 0.25 s after the step and 0.47 m/s at 0.5 s; the hold then braked it, and it had gone 0.36 m at 1.5 s. The other four slides came with the vehicle in LIFT or VERIFY_ATTACH and moved it 0.01 to 0.10 m. That time is a pose's wait for the mission's tick, one tick for the executor to publish, and the link; none of it was changed.
5. **In that flight the shift followed was 0.35 m from the real one** (followed 0.03 m south, really 0.37 m). The reported velocity did not have the vehicle's own movement in it (0.10 m/s reported against 0.31 m/s true, 0.25 s after the step), so the follower took the movement for the frame's. "The reported velocity stays honest through a step" held in every log of a standing vehicle and does not hold for a vehicle pushed inside a slide. The flight then lost the handle once (`LOST_TARGET`), centred again, took the bucket and set it down 0.12 m from the point.
6. **After a slide in LIFT or VERIFY_ATTACH the bucket was set down 0.24 to 0.26 m from the true return point**, against 0.04 to 0.07 m in the flights with no slide. The shift followed there (0.26 to 0.28 m south) was within 0.12 m of the real one when the slide came to rest. In the logs of 26 December the frame goes on creeping back for seconds after a slide has come to rest, and what it creeps is not followed; that is the likely reason, and it was not measured in these flights (see 9).
7. **With no fault nothing is followed**: both flights in moderate wind and 21 of the 25 detector flights (the glitch there steps the latitude and longitude only) have no step, and no shift.
8. **The step in SET_DOWN is marked INVALID** by the harness because the flight ended before the scenario's step back, 60 s later, was due ("only 1 of 2 scheduled changes were made"). What the vehicle did is in its row: 0.06 m, and the bucket 0.09 m from the point. It was flown twice, the same both times, and not again.
9. **The replay cannot read a log flown with the hold.** ArduPilot logs no PSCN while Guided flies an attitude target, so `sim/step_replay.py` finds a gap of 1.2 to 1.4 s in the position in each of the five slide logs and gives up there. The replay of the logs of 26 December below stands; for these flights the shift followed is the mission's own word (`launch.log`) held against the simulator's position.
10. **The jam** is for the record only: with GPS jammed the local position wandered off (24.7 m west and 11.4 m south in the end), the guard followed 3.1 m of it as steps, and the mission did not take the bucket.

### The flights before fix round two (commit `be8e800`, the hold rebuilt, the lean kept from slow ticks)

| Flight | Seeds | Result | Step in | The vehicle itself moved in the 3 s after (m) | Bucket from the true return point (m) | Logs | The mark |
| --- | --- | --- | --- | --- | --- | --- | --- |
| guard_gps_step | 1, 2, 3 | OK | VERIFY_ATTACH, VERIFY_ATTACH, LIFT | 0.06, 0.06, 0.04 | 0.076, 0.096, 0.070 | 116 to 118 | met |
| guard_pickup_detector | 1, 3, 5, 6, 7 | OK | none | | 0.027 to 0.066 | 119 to 123 | met |
| guard_step_return | 1 | OK | RETURN | 0.68 | 0.076 | 124 | **missed**: moved |
| guard_step_set_down | 1 | INVALID (the step back not due before the flight ended) | SET_DOWN | 0.05 | 0.085 | 125 | met |
| guard_step_transit | 1 | OK | TRANSIT | 8.41 (top speed 4.78 m/s, lean 18.2 degrees) | 0.069 | 126 | **missed**: moved; the cause of fix round two |
| guard_wind | 1 | OK, 0 points | none | | 14.422 (never taken) | 127 | **missed**: bucket; not the guard's, see below |
| guard_wind | 2 | OK | none | | 0.002 | 128 | met |
| guard_jam | 1 | INVALID (no rate check) | ABORT_CLIMB; EKF failsafe LAND at 97.5 s | 0.00 | 14.422 | 129 | for the record |
| guard_pickup_detector | 2, 4, 8, 9 | OK | none | | 0.043 to 0.084 | 130 to 133 | met |
| guard_pickup_detector | 10 | INVALID (pose stamps 1.34 s from the sim clock at the 95th percentile) | a slide, in CLIMB | 0.08 (top speed 0.06 m/s, lean 0.7 degrees, at 1.6 m) | 0.175 | 134 | met; not counted among the five |

No crash in these 20 either. The time check of seed 10 most likely failed because flight logs were being read on the same machine while it flew; none was read during the flights on the final code.

### A finding that is not the guard's: after a missed grab the gripper is not opened again

Moderate wind, seed 1, on `be8e800` (log 127): no step and nothing followed, and the mission failed with "3 descents onto the handle did not take the bucket". The first close missed the handle by 0.129 m (`payload_bridge.jsonl`: one `grab_miss`; the capture box is 0.10 m), and the flight never opens the gripper again before the second and third descents, so those could not catch it: `recovery_flight.py` sends OPEN only in SET_DOWN. It is the same on `origin/main`. Nothing was changed for it on this branch: it is release code, and the lead decides. The same seed took the bucket on the final code (19.97 points).

## The first hold, and the crash

The hold first built kept the vehicle still through a slide by changing the kind of setpoint each tick the frame had moved (the point, then a zero velocity, by turns), on the reading that each change starts ArduCopter's Guided position controller again at the vehicle's own position (`mode_guided.cpp`, `pva_control_start`). That reading was half of what the source says, and it was flown without a model of the controller.

`AC_PosControl::init_xy_controller` sets the target position to the present one and the desired velocity to the present velocity, and loads the velocity PID's integrator with the acceleration target. It reads that target from the lean angles only when the controller is **not** active (`is_active_xy`: run within the last scheduler tick). Started again while active, it keeps the acceleration target it has. So each change of kind zeroed the velocity error and kept the acceleration, and between changes the slide's position error added to it: nothing ever braked.

**`guard_pickup_detector` seed 1, log 109 (commit `2a7339c`):** at 105.27 s the position steps 5 m north on a lane switch and slides back. The acceleration target (`PSCN.TAN`) is 5.6 m/s/s 0.3 s after the step and stays near it while the velocity error is under 1 m/s and the desired velocity (`DVN`) follows the actual one. From a standstill 1.5 m up, with the bucket on the hook, the vehicle is at 3.6 m/s 1.2 s later, leans past 60 degrees, hits the ground, and ArduPilot disarms it at 110.14 s (`Crash: Disarming: AngErr=62>30`). The run was marked INVALID for MAVROS's IMU rate; it is counted here as a failed flight and was not flown again.

The same hold through a step in one sample changed kind once and held, which is why the three flights before it did not show it. What was flown on that hold before the batch was stopped (commit `2a7339c`; `sim/step_guard_flights.py` on each suite):

| Flight | Seed | Result | Points | Bucket from the true return point (m) | Step of the local position: state, furthest (m) | Really, at rest: east, north (m) | The mission followed (m) | Apart (m) | The vehicle itself moved, 3 s after / before (m) | In those 3 s: top speed (m/s), largest lean (degrees), height (m) | `LOST_TARGET` | Side checks that failed | Log | The mark |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| recovery/guard_gps_step | 1 | OK | 19.91 | 0.075 | VERIFY_ATTACH, 10.01 | +0.01, +9.99 | -0.03, +10.01 | 0.05 | 0.22 / 0.01 | 0.19, 2.2, 1.5 | 0 | none | 00000106.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
|  |  |  |  |  | LANDING, 9.99 | -0.02, -10.00 | -0.03, -9.98 | 0.03 | 0.03 / 0.04 | 0.04, 0.3, 3.7 |  |  |  |  |
| recovery/guard_gps_step | 2 | OK | 19.90 | 0.081 | VERIFY_ATTACH, 10.01 | +0.00, +9.99 | -0.04, +10.01 | 0.05 | 0.12 / 0.05 | 0.10, 1.2, 1.5 | 0 | none | 00000107.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
|  |  |  |  |  | LANDING, 10.01 | +0.07, -10.01 | +0.05, -9.99 | 0.03 | 0.05 / 1.93 | 0.07, 1.3, 3.7 |  |  |  |  |
| recovery/guard_gps_step | 3 | OK | 19.90 | 0.078 | VERIFY_ATTACH, 10.01 | +0.00, +9.99 | -0.01, +10.01 | 0.02 | 0.13 / 0.01 | 0.10, 1.4, 1.5 | 0 | none | 00000108.BIN | **met**: no crash; **met**: moved at most 0.3 m; **met**: bucket within 0.5 m |
|  |  |  |  |  | LANDING, 9.98 | -0.03, -10.00 | -0.03, -9.98 | 0.02 | 0.08 / 0.82 | 0.05, 0.3, 3.7 |  |  |  |  |
| recovery/guard_pickup_detector | 1 | INVALID: the run was on sim time but MAVROS's message rates were not held: /mavros/imu/data was under 90% of the 50 Hz asked in 4 of its 12 five-second windows (ATTITUDE) | 0.00 | 17.184 | VERIFY_ATTACH, 5.00 (a slide) | +0.09, -0.11 | -0.12, -0.10 | 0.21 | 3.67 / 0.01 | 3.69, 68.1, 1.5 | 0 | rate_check: /mavros/imu/data was under 90% of the 50 Hz asked in 4 of its 12 five-second windows (ATTITUDE); height_check: 1 heights came from the rangefinder while the vehicle was tilted over 17 degrees | 00000109.BIN | **MISSED**: no crash; **MISSED**: moved at most 0.3 m; **MISSED**: bucket within 0.5 m (**ArduPilot: 110.1 s: Crash: Disarming: AngErr=62>30, Accel=0.1<3.0**) |
| recovery/guard_pickup_detector | 3 | OK | 19.97 | 0.027 | none |  | nothing |  |  |  | 0 | none | 00000110.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 5 | OK | 19.96 | 0.035 | none |  | nothing |  |  |  | 0 | none | 00000111.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 6 | OK | 19.93 | 0.058 | none |  | nothing |  |  |  | 0 | none | 00000112.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_pickup_detector | 7 | OK | 19.95 | 0.044 | none |  | nothing |  |  |  | 0 | none | 00000113.BIN | **met**: no crash; **met**: bucket within 0.5 m |
| recovery/guard_step_return | 1 | OK | 19.89 | 0.087 | RETURN, 10.06 | -0.01, +9.99 | -0.04, +10.03 | 0.05 | 0.54 / 2.97 | 1.05, 13.7, 5.1 | 0 | none | 00000114.BIN | **met**: no crash; **MISSED**: moved at most 0.3 m; **met**: bucket within 0.5 m |
|  |  |  |  |  | LANDING, 9.99 | +0.03, -10.00 | -0.02, -9.97 | 0.06 | 0.00 / 0.02 | 0.00, 0.2, -0.0 |  |  |  |  |

- The four other `guard_pickup_detector` flights had the step that only the latitude and longitude make (shape b): nothing to follow, nothing followed.
- `guard_step_return`: the step came with the vehicle carrying the bucket home at 1 m/s (2.97 m in the 3 s before); it stopped in 0.54 m.
- The slide had been flown once with that hold, and it crashed.

## The hold as it is now

While the frame is moving fast (more than 0.05 m between two ticks) the hold uses no horizontal position at all. The setpoint is an attitude with no climb (Guided's angle target, `ModeGuided::angle_control_run`, which runs no horizontal position control; a thrust of 0.5 is no climb with `GUID_OPTIONS` 0): the lean the vehicle had in the second before the step, which is what was holding it against the wind (kept only if the vehicle was no faster than 1.5 m/s and within 0.25 m/s of its mean velocity on every tick of that second; otherwise the hold is level), with a damping of 1.5 m/s/s per m/s on the reported velocity, which stays honest through a step. The lean is bounded to 20 degrees (the flight controller's own limit is 30) and to 4 s in one hold; the flight controller levels by itself 3 s after the last attitude target (`GUID_TIMEOUT`). The position controller is given back once: when the frame has not moved fast for 0.3 s and the vehicle is under 0.3 m/s, the setpoint is the point where the vehicle then is. Coming from an attitude target the controller is not active, so that one start reads the vehicle's own position, velocity and lean.

Why this and not a zero velocity: Guided's velocity control still holds a position unless `GUID_OPTIONS` bit 4 is set, and no flight-controller parameter is changed here. Why not the point alone, moved with the frame: in the model below the vehicle goes 1.6 m at 2.3 m/s with it, since the flight controller's shaped target cannot be moved as fast as the frame slides.

**The closed loop** (`src/drone_mission_core/test/test_step_hold_closed_loop.py`, written before the hold and failing): the real follower on 30 Hz poses and the real flight's hold at 20 Hz, each command reaching the controller a tick and a link's delay later, against a model of Guided's controllers built from Copter-4.6.3's source (`update_xy_controller`, `init_xy_controller` with the controller active and not, `handle_ekf_xy_reset`, `pva_control_start`, the angle target and its timeout, the shaped target of `input_pos_xyz`) with the sim vehicle's own gains from log 109, a vehicle with drag and a lean that follows in `ATC_INPUT_TC`, and the bucket as a pendulum.

| Hold | Step | Moved in 3 s (m) | Top speed (m/s) | Largest lean (degrees) |
| --- | --- | --- | --- | --- |
| As flown on 27 December | a slide, calm | 4.1 | 2.7 | 26 (the acceleration target 5.3 m/s/s 0.4 s after the step; the log has 5.6 at 0.3 s, and 3.6 m/s) |
| As flown on 27 December | 10 m in one sample | under 0.3 | under 0.5 | |
| The point alone, moved with the frame | a slide, calm | 1.6 | 2.3 | 27 |
| As it is now | a slide, calm | 0.02 | 0.04 | 1 |
| As it is now | each of the three shapes, calm and in a 6 m/s wind, bucket on and off (12 cases) | 0.3 or less in each | 0.5 or less | 20 or less |

For fix round two the model's vehicle hovers and sets off for a point 60 m away one second before the step, so that the second before it has ticks of standing and ticks of speeding up (1.5 m/s when the step comes). With the lean kept from the slow ticks, 0.8 m/s is left 2.5 s after the step and the vehicle has gone 2.8 m; with the rule as it is now, 0.2 m/s and 1.5 m.

The model is a model: its hold of a slide (0.02 m) is better than the flights' (0.01 to 0.35 m), because nothing in it stands for the 0.2 s the flight controller has the frame to itself; it runs away less fast than the flight did (2.7 against 3.6 m/s), and nothing in it stands for the detector, the rangefinder or the real attitude loop.

## What was built

| Part | Where | What it does with the flag on |
| --- | --- | --- |
| The follower | `drone_mission_core/position_step.py` (`StepFollower`, no ROS) | A pair of poses 0.5 m or more apart beyond what the reported velocity explains begins a step. From then on every pair is followed, with no threshold, until the frame has kept within 0.07 m of one place for a second. Nothing is followed outside a step, or before the vehicle is armed |
| The executor's guard | the same file (`PositionStepGuard`, `attach_position_step`), `mission_executor.py`, `mission_context.py` (`position_step()`) | One follower, fed every pose with the velocity of its pair from the pose history. The mission's tick gives it the newest pose first, so its word covers the pose of that tick |
| The tracks | `estimator_feed.py` (`follow_steps`, `shift_tracks`) | The estimator's tracks move by each shift the guard follows, in place of the feed's own one-pair rule: the tracks and the mission move by one and the same shift |
| The flight | `recovery_flight.py` (`_follow_frame`, `_hold_for_step`) | Moves the commanded point, the pickup, the search's centre, the takeoff pair, the leg and its goal, the retreat and clear goals, a place taken by homing and one fixes are agreeing on, and the last track. Holds while a step is followed and for a second after. From the first step on: no global setpoint, no pair in both frames taken, and the abort is LAND |
| The mission's thin side | `package_recovery_mission.py` | Asks the guard every tick, moves the pickup's place, the boundary's corners and its track hint, hands the flight the guard's word, and gives the flight no pose once the guard has given the frame up |

With the flag off the executor attaches nothing, `position_step()` is never called, and the tracks keep the one-pair rule.

## What the logs of 26 December said before anything was built

Read from the dataflash logs in `sim/.state/sitl/logs` (72 to 96: the 25 recovery flights on EKF3), with `tools/dataflash_params.py`. `PSCN` and `PSCE` are the position controller's own record of the local position and velocity the vehicle flies on, which is what MAVROS's pose and velocity carry; `SIM2` is the simulator's; `POS` is the latitude and longitude.

1. **The reported velocity stays honest through a step.** In log 72 (a 5 m step and a slide back) and log 96 (10 m) the velocity in `PSCN` stays within 0.03 m/s of the simulator's while the position steps and slides. So the position's move between two poses, less the velocity's share of it, is the frame's own move. This is what the follower rests on, and it was checked before the follower was written.
2. **The three shapes, as the local position has them:**
   - *a, 10 m that stays (log 96):* one sample, +10.00 m; back in one sample, 10 s after the fault's end. No tail.
   - *b, 5 m for 0.2 s (log 77 and 17 others):* **only the latitude and longitude step.** `POS` reads 5 m north for two samples; the local position (`PSCN`, and both EKF3 cores' `XKF1`) does not move at all. There is nothing for the guard to follow, and nothing moved the vehicle in those flights (0.05 m or less).
   - *c, 5 m and a slide back (logs 72, 74, 76, 93, 94):* a lane switch to a core that had taken the glitched fix. +4.99 m in one sample, then 4.05, 2.62, 1.65, 0.99, 0.53, 0.20 m at 10 Hz as that core fuses the GPS, which by then reads true again; 0.38 m past where it began 1.4 s after the step; then back toward the truth at about 0.11 m/s for two seconds and 0.03 m/s after (0.13 m off at 4 s, 0.02 m at 10 s).
3. **In shape c the vehicle chases the slide whatever point the mission sends.** The slide carries no reset event, so ArduPilot's own shaped target stays behind it: in log 72 the target (`PSCN.TPN`) reads 12.99 m after the reset and 12.36 m 0.9 s later, while the position has slid to 8.29 m. That, not the mission's old coordinates, is the 1.4 m the vehicle moved in five flights. Moving the mission's points cannot stop it. (What was first built to stop it, and what that did, is above.)
4. **Position and velocity disagree a little all the time.** Outside GPS faults the largest unexplained move between two samples in the 25 logs is 0.06 m (the trigger is 0.5 m), but summed it is 0.03 m in a second while hovering (median; 0.07 m at the 99th percentile) and 0.4 to 0.75 m over ten seconds. So following without a threshold is right inside a step and wrong as a standing rule, and the rule for "at rest" (0.07 m in a second) sits just over the hover's own disagreement: it follows the first two seconds of shape c's creep back and not the rest.

## The replay of the logs through the follower

```bash
python3 sim/step_replay.py sim/.state/sitl/logs/000000{72..96}.BIN
```

The EKF3 recovery logs of 26 December that flew: 72 to 96, the 25 flights of "Recovery on EKF3" (each `AHRS_EKF_TYPE` 3). The samples are the log's own, about 10 Hz. Exit 0. The four other EKF3 recovery logs of that night, 49 to 52, are of flights that never armed: replayed the same way (`python3 sim/step_replay.py sim/.state/sitl/logs/000000{49..52}.BIN`, exit 0), nothing is followed in any of them and the position never leaves the simulator's.

| Log | Step began (s) | In a GPS fault | At rest after (s) | Largest (m) | Followed, east and north (m) | Really (m) | Apart (m) | The pair rule kept (m) | Followed in all at the log's end (m) | Really, at the end (m) | Apart at the end (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 72 | 104.3 | yes | 4.8 | 4.99 | -0.11, -0.01 | +0.03, -0.09 | 0.16 | -0.01, +0.98 | -0.11, -0.01 | -0.01, -0.01 | 0.11 |
| 74 | 104.3 | yes | 4.7 | 5.00 | -0.01, -0.02 | +0.01, -0.10 | 0.08 | +0.00, +0.98 | -0.01, -0.02 | -0.01, +0.00 | 0.02 |
| 76 | 105.4 | yes | 4.5 | 4.99 | -0.10, -0.03 | +0.01, -0.10 | 0.13 | -0.01, +0.98 | -0.10, -0.03 | +0.01, +0.00 | 0.11 |
| 93 | 103.3 | yes | 4.9 | 4.99 | -0.12, +0.01 | +0.02, -0.09 | 0.17 | -0.01, +0.98 | -0.12, +0.01 | +0.00, +0.01 | 0.12 |
| 94 | 132.4 | yes | 4.7 | 4.99 | -0.05, -0.01 | +0.02, -0.09 | 0.11 | -0.00, +0.98 | -0.05, -0.01 | +0.00, +0.01 | 0.06 |
| 96 | 105.6 | yes | 1.0 | 10.01 | -0.03, +10.01 | -0.03, +9.99 | 0.02 | -0.02, +9.99 | -0.04, +0.03 | +0.00, -0.01 | 0.05 |
| 96 | 165.4 | yes | 1.1 | 9.99 | -0.01, -9.98 | +0.05, -10.00 | 0.07 | +0.02, -9.99 | | | |
| 73, 75, 77 to 92, 95 (19 logs) | none | | | | | | | +0.00, +0.00 | +0.00, +0.00 | within 0.01 | 0.01 or less |

```
25 log(s), 7 step(s) followed, 0 outside a GPS fault; followed within 0.17 m of the real step at rest
```

- **Within 0.3 m of what the position really stepped:** yes, 0.17 m at most when the frame came to rest and 0.12 m at most at each log's end. The tool exits 1 past 0.3 m at either, on a real step nothing followed, and with no simulator position to compare.
- **Never outside a GPS fault:** yes, 0 of 7. A fault is counted to 15 s after its end (`ekf_log.SETTLE_S`): EKF3 gives a rejected fix up after 10 s, so the 10 s glitch's step comes as the glitch ends, and log 96's step back comes 10 s after the fault is removed.
- **The trap:** the one-pair rule keeps +0.98 m of each slide at the log's 10 Hz. At MAVROS's 30 Hz no pair of the slide is 0.5 m apart and it keeps the whole 4.98 m (`test_position_step.py`, and through the real executor in `test_executor_position_step.py`, where a track ends 4.98 m off with the flag off and on the frame with it on).
- The side-to-side 0.1 m in logs 72, 76 and 93 is the follower following the hover's own disagreement for the 4.5 to 4.9 s it took the slide to come to rest; in those flights, flown without the guard, the vehicle was also moving 1.4 m through it.
- The real logs are replayed at their own 10 Hz. At 30 Hz the follower is held to the same shapes by the tests only, and by the flights below.

## With the flag off

- `test_recovery_step_guard.py::test_with_the_flag_off_not_one_command_changes_whatever_the_guard_says`: the same flight with no guard, with the flag off and a guard's word in the readings all the same (a shift named, held for 11 s), and with the flag on and no step: the same commands, field for field.
- `test_recovery_step_guard_mission.py`: with the flag off the mission never asks the guard (the context's call raises if made) and sends what it sent.
- `test_executor_position_step.py`: the executor attaches nothing, `position_step.py` is not imported, and the tracks keep the one-pair rule.
- Once, against the code before the guard: 18 flights of the test world (the usual flight, GPS untrusted, no GPS, one and three missed grabs, the handle lost low and lost for good, a search, a refused open and a refused close, the shaped carry, no rangefinder, the X alone, a boundary, a short budget, no landing after, a refused landing, home lower than the local frame; 40 204 ticks) were flown on `origin/main`'s `drone_mission_core` and on this branch's, and every tick's state, abort mode and command compared: identical. Done again after the review's fixes: identical.

- The comparison with `origin/main` was run again at each later commit of flight code, the last `a3111e6`: identical.

## Tests, seen failing first

| Test file | First run | Now |
| --- | --- | --- |
| `test_position_step.py` | could not be collected (`cannot import name 'position_step'`) | 32 pass |
| `test_recovery_step_guard.py` | 59 failed of 59 | 69 pass |
| `test_executor_position_step.py` | 4 failed of 5 (`AttributeError: _position_step`) | 6 pass |
| `test_recovery_step_guard_mission.py` | 14 failed of 17 | 17 pass |
| `test_step_replay.py`, `test_step_guard_flights.py` | written after the tools they test, which were first run on the real logs | 5 and 4 pass |

Each first run was `python3 -m pytest -q <file>` with the test file written and the code it tests not yet; "now" is the same command at the last commit.

The test of fix round two (`test_a_step_met_while_speeding_up_is_braked_and_the_lean_of_speeding_up_is_not_kept`) passed when first written, on the code it was meant to fail: the model's vehicle was then already over 1.5 m/s for the whole second, and no lean was kept. Made to set off one second before the step, it fails with the old rule (0.8 m/s left, 0.5 asked) and passes with the new. `test_the_lean_a_hold_keeps_is_the_one_of_the_second_before_the_step_damped_and_bounded` failed on the new rule as written and was changed to it: one tick of the second at speed, or 0.6 m/s from the rest, and no lean is kept.

The tests added for the review (a step in CLEAR, in RETREAT and with homing) were held to the code the other way: with the moves of the clear and retreat goals and of the homing places taken out of `_follow_frame`, five of them fail.

A step is tested in every state: TRANSIT, ACQUIRE, APPROACH, CENTRE, CONE_DESCENT, ENGAGE, LIFT, VERIFY_ATTACH, CLIMB, RETURN, SET_DOWN, CLEAR, CHECKS, SEARCH, ABORT_CLIMB and LOST_TARGET with each of three shapes (stays, slides back, goes back 20 s later), and RETREAT, CARRYING_FAULT and LANDING on their own.

## Decisions made here, for the lead

1. **The flight controller's own landing is not held.** In LANDING, CARRYING_FAULT and a set-down that has gone to a landing, the mission has given the vehicle to LAND, and a hold would be a setpoint commanded over it. Through a step there the mission sends nothing, asks for LAND again if it was not taken, and commands no gripper and changes no state until the hold is over. LAND itself keeps the vehicle still through a reset; "no descent" does not hold there.
2. **A hold is where the vehicle is when the step comes**, not the point it was being sent to: in TRANSIT that point is the pickup, 14 m away.
3. **More ways a step "cannot be followed" than the three named**, each ending as no position: the frame still stepping about 6 s after its step began (a frame that is only creeping by then is followed no further, and is not lost); 60 s held in all in one mission; whatever keeps the tracks failing on a shift (they would no longer be where the mission's points are); the clock stepping back while a step is followed; any fault inside the guard itself on a pose.
4. **The time budget counts the time held; the states' limits do not.** The clock moves on 0.25 s over each hold, so that nothing that must be watched without a break (the set-down felt for 0.3 s) is counted across one; the second centred over the handle before the cone, and the second of homing fixes agreeing on a place, begin again after a hold.
5. **Nothing is followed before the vehicle is armed.** On the ground the estimator may still be finding its place, and a step then is a correction. A step being followed when the vehicle disarms is followed no further and not held for.
6. **A step followed before the mission begins counts** (in the takeoff's climb): the abort is LAND from the start, and a pickup or boundary given as latitude and longitude is placed where it was before the step and moved by the shift, since the flight controller's own latitude and longitude moved with its position.
7. **In the replay, a GPS fault runs to 15 s after its end** (above).
8. **A track not seen while held grows old by the time held.** A hold in which the handle is not seen therefore ends in LOST_TARGET (in APPROACH or CENTRE) as soon as the track is 1.5 s old in all, not 1.5 s after the hold.
9. **Once the guard has given a frame up, the tracks go back to the one-pair rule** for a reset, so that whatever flies after the mission that lost the frame still has today's rule.
10. **With the flag on and the vehicle not yet armed, nothing moves the tracks for a reset**: the guard stands by, and the one-pair rule is off while the guard is the one followed. A track made on the ground before arming is not corrected for a step there. Left so: nothing in the recovery flies on a track made before arming.

11. **The third fix round was not used.** After round two one slide of five still moved the vehicle 0.35 m. Its cause is the time the flight controller has the frame before the hold's attitude reaches it, and the two ways to shorten the movement are not ones this work could support: a stronger damping (the loop already overshoots at 1.5, finding 2), or an attitude sent from outside the mission's tick the moment a step begins, which is a change to how the executor publishes and wants its own review and its own flights. Sending the hold's first attitude at once and not on the next tick would take about 0.05 s of the 0.2 s; it was not flown. The guard is left not ready on this count, for the lead to say whether the round is worth flying.
12. **A flight marked INVALID was read before anything else was done with it**, and none was flown again for its mark: the step in SET_DOWN (finding 8) and seed 10 on `be8e800`.

## What the guard cannot do

- **The flight controller's own RTL and fence still go by the moved position.** After a step its home, its fence and anything given to it as latitude and longitude are 10 m from where they were over the ground. The mission stops using them (local frame only, abort LAND), but a failsafe RTL, a pilot's RTL or a fence breach is the flight controller's own and flies or trips on the moved coordinates.
- **A position that drifts slowly is not a step.** Under 0.5 m between two poses nothing begins: a 2 m glitch that EKF3 follows over 110 s (`2026-12-26-ekf3-gates.md`, section 1) moves the vehicle 2 m and the guard says nothing. The end of a slide is the same: what EKF3 creeps back after it has come to rest (0.02 to 0.12 m in the logs) is not followed.
- **It takes the frame before a step for the true one.** A step that is a correction (the estimator coming back to a GPS that was right all along, after a drift nobody followed) is followed like any other, and the mission's points are then off by it, and stay so: the shift is never given back except by an equal step the other way. For the glitches flown here the two cancel (log 96: +10.01 and -9.98 m).
- **After one step the abort is a landing for the rest of the mission**, and the way back is local, even when the frame has since come back. That is the rule asked for; it means a later failure lands where the vehicle is and does not fly home.
- **The latitude and longitude alone can step** (shape b): the local position does not, the guard sees nothing, and a mission that takes a pair in both frames in those 0.2 s (the start of a global leg) takes it 5 m wrong. Not changed here.
- **The hold's attitude target rests on ArduCopter 4.6.3's Guided mode** as read in its source: no horizontal position control on an attitude target, a thrust of 0.5 for no climb with `GUID_OPTIONS` 0, and a position controller that starts from the vehicle's own state when it has not been running. Another firmware, or `GUID_OPTIONS` bit 3 set, is another hold.
- **A vehicle that is moving when the step comes takes its stopping distance**: 0.66 m from 1 m/s with the bucket on, 5.0 m from 4.4 m/s, as flown.
- **It does not hold the first 0.2 s of a slide.** Until the hold's attitude reaches the flight controller, the flight controller chases its own target across the sliding frame: 0.35 m in one slide of five, and then the shift followed is off by as much, since the reported velocity does not show that movement.
- **What the frame creeps after a slide has come to rest is not followed**: the bucket was set down 0.24 to 0.26 m from the point after a slide in LIFT or VERIFY_ATTACH.
- Once the guard has given a frame up it stays given up until the executor is started again.

## Reviews

- **Spec review**, two rounds, the last before the hold was rebuilt: "INCOMPLETE: no code to change". Every row of code and tests was found done; what was left were records (the logs that never armed, the decisions above, a test count), since made here.
- **Flight-safety review**: two rounds on the first hold (concerns, fixed), then the rebuilt hold: a blocker (an attitude left standing when the position went in the middle of a lean), fixed in `be8e800` and found closed on re-check: "No path remains on which the executor keeps republishing an attitude while the flight commands nothing". Verdict then: CONCERNS, with four left open and unchanged, because flights were in the air on that code:
  1. An exit straight from a lean (a failure, or a success with `land_after` off) clears the attitude and puts nothing in its place: the flight controller keeps the last lean until `GUID_TIMEOUT` (3 s), then flies level with no horizontal hold, until the abort's mode is taken.
  2. The lean a hold keeps was gated on speed, not on acceleration. Fix round two changed this (finding 3), after the TRANSIT flight showed it.
  3. When the guard's hold ends while the lean is still out, the point given back is where the hold began (moved with the frame), not where the vehicle then is.
  4. A lean and a zero velocity can alternate if the pose's validity flaps during a slide. No test or flight has it.
- **Flight-safety review of fix round two** (the last verdict, on `a3111e6`): CONCERNS, no blocker, and the flag-off path untouched (the window, the gate and the hold all sit behind the flag). Three concerns, none changed, since the flights above were flown on this code:
  1. One velocity sample more than 0.25 m/s from the second's mean now drops a true wind trim, which the rule before kept. Hovering in a gusty 6 m/s wind the hold would then be level, drift downwind at about 1 m/s and lean its full 4 s: about 4 m. No test and no flight has a noisy velocity in wind: the model's wind is steady, and the two wind flights had no step.
  2. The second has no least number of ticks: a window of one tick passes, as just after a hold has ended or with a stale velocity.
  3. A steady speeding up of up to 0.5 m/s/s passes the gate, and the lean kept then meets the damping at 0.33 m/s: about 1.3 m in 4 s, where it was 8.4 m.

## Not done

- The guard is not ready: the mark is missed by a vehicle under way, and by one slide of five. The third fix round was not used (decision 11).
- Concerns 1, 3 and 4 of the flight-safety review of the hold are open, and the three of the review of fix round two. The first of those (a wind trim dropped for one noisy tick) wants the reported velocity of a windy hover looked at before the guard is flown with a step in wind.
- The creep of the frame after a slide (finding 6) was not measured in these flights, and the mismatch of the reported velocity inside a slide (finding 5) was seen in one flight only.
- The gripper that is not opened again after a missed grab: found, not changed (the lead decides).
- The fourteen were flown once each on the final code. Nothing was flown with GPS noise, in strong wind, or on the aircraft, and the slide was flown only in calm air.
- The spec review was not run again after the hold was rebuilt.
