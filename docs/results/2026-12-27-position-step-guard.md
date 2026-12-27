# The position step guard (`position_step_guard`), 2026-12-27

When EKF3's position steps, ArduPilot shifts its own position target by the step and stays still; the recovery mission then sent its target in the old coordinates and the vehicle flew there: 10 m sideways at 4.1 m/s with the bucket on the hook, and the bucket set down 9.97 m off (`2026-12-26-ekf3-gates.md`, "Recovery on EKF3"). `position_step_guard` is a mission flag (false in every committed sequence, needs `package_recovery`) that follows such a step and moves everything the mission holds in the local frame by it.

**Status: not ready. The flag stays off.** The hold first built for it crashed the sim vehicle in a slide of the frame (below, "The first hold, and the crash"). The hold was rebuilt on an attitude target and passes a closed-loop model of the flight controller that reproduces the crash with the old one; its flights are in "Flights on the new hold". As this is written the new hold has not been flown: until its flights are in this file, nothing here says it holds in the sim.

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

While the frame is moving fast (more than 0.05 m between two ticks) the hold uses no horizontal position at all. The setpoint is an attitude with no climb (Guided's angle target, `ModeGuided::angle_control_run`, which runs no horizontal position control; a thrust of 0.5 is no climb with `GUID_OPTIONS` 0): the lean the vehicle had in the second before the step, which is what was holding it against the wind, with a damping of 1.5 m/s/s per m/s on the reported velocity, which stays honest through a step. The lean is bounded to 20 degrees (the flight controller's own limit is 30) and to 4 s in one hold; the flight controller levels by itself 3 s after the last attitude target (`GUID_TIMEOUT`). The position controller is given back once: when the frame has not moved fast for 0.3 s and the vehicle is under 0.3 m/s, the setpoint is the point where the vehicle then is. Coming from an attitude target the controller is not active, so that one start reads the vehicle's own position, velocity and lean.

Why this and not a zero velocity: Guided's velocity control still holds a position unless `GUID_OPTIONS` bit 4 is set, and no flight-controller parameter is changed here. Why not the point alone, moved with the frame: in the model below the vehicle goes 1.6 m at 2.3 m/s with it, since the flight controller's shaped target cannot be moved as fast as the frame slides.

**The closed loop** (`src/drone_mission_core/test/test_step_hold_closed_loop.py`, written before the hold and failing): the real follower on 30 Hz poses and the real flight's hold at 20 Hz, each command reaching the controller a tick and a link's delay later, against a model of Guided's controllers built from Copter-4.6.3's source (`update_xy_controller`, `init_xy_controller` with the controller active and not, `handle_ekf_xy_reset`, `pva_control_start`, the angle target and its timeout, the shaped target of `input_pos_xyz`) with the sim vehicle's own gains from log 109, a vehicle with drag and a lean that follows in `ATC_INPUT_TC`, and the bucket as a pendulum.

| Hold | Step | Moved in 3 s (m) | Top speed (m/s) | Largest lean (degrees) |
| --- | --- | --- | --- | --- |
| As flown on 27 December | a slide, calm | 4.1 | 2.7 | 26 (the acceleration target 5.3 m/s/s 0.4 s after the step; the log has 5.6 at 0.3 s, and 3.6 m/s) |
| As flown on 27 December | 10 m in one sample | under 0.3 | under 0.5 | |
| The point alone, moved with the frame | a slide, calm | 1.6 | 2.3 | 27 |
| As it is now | a slide, calm | 0.02 | 0.04 | 1 |
| As it is now | each of the three shapes, calm and in a 6 m/s wind, bucket on and off (12 cases) | 0.3 or less in each | 0.5 or less | 20 or less |

The model is a model: it runs away less fast than the flight did (2.7 against 3.6 m/s), and nothing in it stands for the detector, the rangefinder or the real attitude loop.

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

## Tests, seen failing first

| Test file | First run | Now |
| --- | --- | --- |
| `test_position_step.py` | could not be collected (`cannot import name 'position_step'`) | 32 pass |
| `test_recovery_step_guard.py` | 59 failed of 59 | 69 pass |
| `test_executor_position_step.py` | 4 failed of 5 (`AttributeError: _position_step`) | 6 pass |
| `test_recovery_step_guard_mission.py` | 14 failed of 17 | 17 pass |
| `test_step_replay.py`, `test_step_guard_flights.py` | written after the tools they test, which were first run on the real logs | 5 and 4 pass |

Each first run was `python3 -m pytest -q <file>` with the test file written and the code it tests not yet; "now" is the same command at the last commit.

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

## What the guard cannot do

- **The flight controller's own RTL and fence still go by the moved position.** After a step its home, its fence and anything given to it as latitude and longitude are 10 m from where they were over the ground. The mission stops using them (local frame only, abort LAND), but a failsafe RTL, a pilot's RTL or a fence breach is the flight controller's own and flies or trips on the moved coordinates.
- **A position that drifts slowly is not a step.** Under 0.5 m between two poses nothing begins: a 2 m glitch that EKF3 follows over 110 s (`2026-12-26-ekf3-gates.md`, section 1) moves the vehicle 2 m and the guard says nothing. The end of a slide is the same: what EKF3 creeps back after it has come to rest (0.02 to 0.12 m in the logs) is not followed.
- **It takes the frame before a step for the true one.** A step that is a correction (the estimator coming back to a GPS that was right all along, after a drift nobody followed) is followed like any other, and the mission's points are then off by it, and stay so: the shift is never given back except by an equal step the other way. For the glitches flown here the two cancel (log 96: +10.01 and -9.98 m).
- **After one step the abort is a landing for the rest of the mission**, and the way back is local, even when the frame has since come back. That is the rule asked for; it means a later failure lands where the vehicle is and does not fly home.
- **The latitude and longitude alone can step** (shape b): the local position does not, the guard sees nothing, and a mission that takes a pair in both frames in those 0.2 s (the start of a global leg) takes it 5 m wrong. Not changed here.
- **The hold's attitude target rests on ArduCopter 4.6.3's Guided mode** as read in its source: no horizontal position control on an attitude target, a thrust of 0.5 for no climb with `GUID_OPTIONS` 0, and a position controller that starts from the vehicle's own state when it has not been running. Another firmware, or `GUID_OPTIONS` bit 3 set, is another hold.
- **A vehicle that is moving when the step comes takes its stopping distance.** Carrying the bucket home at 1 m/s it cannot stop in 0.3 m inside a 20 degree lean and the 0.1 s it takes a command to reach the flight controller.
- Once the guard has given a frame up it stays given up until the executor is started again.

## Not done

- The new hold has not been flown. The fourteen flights of the plan (the 10 m, 60 s step, seeds 1 to 3; `recovery/gate_pickup_detector` seeds 1, 3, 5, 6 and 7; the step timed for RETURN, SET_DOWN and TRANSIT; moderate wind with no fault, seeds 1 and 2; one jam), and `recovery/gate_pickup_detector` until the slide has been flown five times, are to be flown on it.
- The new hold's flight-safety review was running when this was written.
- Of the first batch, `guard_step_set_down` was in the air when the batch was stopped, and `guard_step_transit`, `guard_wind` and `guard_jam` were not flown.
