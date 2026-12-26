# Sim judges

Scores one sim run the way the organisers will, from Gazebo's true positions and never from the EKF.

**The points are 2026's.** They are from the 2027 C-UASC Rules, Rev 1, pages 11 to 15. Page 12 gives them as the 2026 scoring, "for reference": 2027's scheme is finalised at registration. Every point, penalty and limit is a setting in `sim/judge/score.py` (`tools/score_model.py` reads them from there), so that is the file to change when it is. What only the model needs, how many missions count and how many waypoints and markers there are, is in `tools/score_model.yaml`.

```bash
python3 sim/judge/cli.py <run folder>      # writes <run folder>/score.json, prints one line
```

## A run folder

| File | Written by | What it holds |
| --- | --- | --- |
| `judge.yaml` | scenario builder | `mission:` and optional `settings:`, `vehicle_ground_offset_m:` |
| `truth.json` | scenario builder | Where everything really is (below) |
| `trace.jsonl` | run recorder | True poses and events on sim time (format in `record.py`) |
| `judges_list.csv`, `judges_list_merged.csv` | the mission | Localisation only: the list as it stood at landing, and the merged list |
| `score.json` | the judge | Points, the numbers behind them, and the checks every mission gets |

`truth.json` positions are metres east (`e`) and north (`n`) of the world origin; heights (`u`) are above the ground. Each judge needs only its own keys:

| Key | Used by |
| --- | --- |
| `origin: {latitude_deg, longitude_deg}` | localisation (list coordinates to metres) |
| `takeoff: {e, n}` | all (the takeoff zone); defaults to where the vehicle armed |
| `fence: {polygon: [[e, n], ...], max_height_m}` | all (breach report); geofence |
| `waypoints: [{name, e, n, u}]` | waypoint navigation, time trial |
| `markers: [{name, id, e, n}]`, `survey_area: [[e, n], ...]` | localisation |
| `target: {e, n}`, `payload: {name, mass_kg}` | drop, delivery |
| `bucket: {name, mass_kg}`, `return_points: {takeoff: {e, n}, compass_rose: {e, n}}` | recovery |

## What each judge does

| Mission | Points before the bonus | Settings (defaults) |
| --- | --- | --- |
| `waypoint_navigation` | 10, less 1 for each metre beyond 1 m at each waypoint, by the least distance of the whole flight; never below 0. `details.hit` is the stricter count gate G6 uses: passed within the tolerance, in order. No autonomy bonus | `max_points` 10, `points_per_metre` 1, `tolerance_m` 1.0, `dimensions` 3 |
| `time_trial` | Every waypoint within the tolerance in order, else 0; sim time from first to last waypoint; 12 for the fastest, 8 for the slowest, by rank against `reference_times_s` (none given: 8). No autonomy bonus | `tolerance_m` 4.0, `dimensions` 3 |
| `localisation` | 14, less what each marker loses, with the list matched to truth by the Hungarian method: 0.5 for a wrong ID or a wrong location, 1 for both, 1 for a marker not on the list; never below 0. −3 if the lowest height over the survey area is under 7.62 m, 0 under 6.10 m; 0 if no `list_written` event before landing; the merged list is scored beside it, not added | `max_points` 14, `wrong_id_penalty` 0.5, `wrong_location_penalty` 0.5, `both_wrong_penalty` 1, `extra_row_penalty` 0, `tolerance_m` 2.0 |
| `drop` | 14 − distance of the payload at rest (or of the vehicle at a fake release) from the target; −6 released below 1.83 m; −6 if the vehicle is below 1.83 m outside the takeoff zone. With `hold_height_m` set (gate G1, not a rule): `details.hold_error_p95_m`, the vehicle's true distance from the target over the last unbroken stretch within `hold_band_m` of that height before the release, less its first `hold_settle_s`; no number for a hold under `hold_min_s`. `hold_point_body_m` [forward, left] judges the hold at that point of the vehicle (the payload's release point), placed with the vehicle's true heading from the trace | `max_points` 14, `hold_height_m` none, `hold_band_m` 0.5, `hold_settle_s` 2, `hold_min_s` 10, `hold_point_body_m` none |
| `delivery` | 13 − distance; 0 if released above 1.83 m; +0.25 per 500 g; the largest `contact` impulse is reported against `impulse_limit_ns` and not scored | `impulse_limit_ns` none |
| `recovery` | 16 − distance of the bucket at rest from the return point; 0 unless it rose more than 0.5 m; 0 if released above 1.83 m | `return_point` `takeoff` |
| `geofence` | Not a competition mission: 1 if the fence held. The autopilot must report the breach and switch to a mode that flies home or stops within `max_response_s` of the true position crossing the fence, and the true position must stay within `max_excursion_m` of it. No autonomy bonus | `max_response_s` 2.0, `max_excursion_m` 10.0 |

Every mission: only the first flight (arm to disarm, having left the ground) is scored, and `common.flights` says how many there were; fence breaches are measured from true positions with their worst excursion; failsafes are listed. Localisation, drop, delivery and recovery gain 25% (`autonomy_bonus_fraction`) when the scored flight has no `gcs_command` or `rc_override` event; the rules give the other missions no bonus, so their default is 0.

A run is one attempt. A mission may be attempted again in a later slot, and the second attempt counts only if it scores higher (rules, page 11): score each run by itself and keep the higher.

## Our readings of the rules

What the rules leave open, and what the judge does until the organisers say:

- **Waypoint rate.** "Points will be deducted for any meter of distance over 1 meter" gives no rate. The worked example on page 13 does: three waypoints at 1.5 m lose 0.5 each, for 8.5. So 1 point a metre, in proportion (`points_per_metre`).
- **Waypoint order.** The rules record the minimum distance from each waypoint and leave the course to the team, so the order costs nothing.
- **A marker not on the list** is counted as wrong on both counts: 1 point (`both_wrong_penalty`). It is our assumption; the rules speak only of objects not correctly identified or localised. It makes a list with a header and no rows worth 14 less the number of markers; no list at all scores 0.
- **A row beyond the markers** (a false find) costs nothing and is reported as `extra_rows`: the rules take points off for each object, and it is none. `extra_row_penalty` changes that.
- **Where the judge still differs from the rules' words, as it has since SIM-08.** The list must be written before landing, where the rules (page 14) allow 30 minutes after the slot. The delivery's impulse is reported and costs nothing, where the rules (page 14) take 6 points once the limits are announced. The drop can lose 6 points twice, for a low release and for flying low, where the rules (page 14) have one deduction for descending below 6 ft. The time trial is scored by rank, where the rules (page 13) go by time between the fastest and the slowest; the recovery loses 1 point a metre from the return point, where the rules (page 15) give 16 for bringing the package back and no rate.
- **How near is "correctly localised"** is not in the rules: `tolerance_m`, 2.0.

A setting name the judge does not know is an error, so a typo cannot leave a default in place.
