# Scoring model on the rules' scoring

2026-12-26, build machine. The sim's judge and the scoring model now score the localisation and the waypoints as the 2027 C-UASC Rules, Rev 1, write them. No flight was flown: these are the model's numbers, on sim results and assumptions, nothing from the field.

**This scoring is 2026's.** The rules (page 12) give it for reference; 2027's is finalised at registration. The numbers are kept in one place, the judge's settings (`sim/judge/score.py`), and `tools/score_model.py` reads them from there.

## What changed

| | Before | Now | Rules |
| --- | --- | --- | --- |
| Localisation | 1 a marker right, less 0.5 for a wrong ID or place, less 1 for both or an extra row; a marker not listed cost nothing | 14, less 0.5 a marker for a wrong ID or place, less 1 for both or not listed; never below 0 | page 14 |
| Waypoints | 1 for each of 7 passed within 1 m, in order | 10, less 1 a metre beyond 1 m at each waypoint; never below 0 | page 13 |
| A second attempt | replaced the first (assumed) | counts only if it scores higher | page 11 |

Our readings, not the rules' words (all in `sim/judge/README.md`):

- **1 point a metre at the waypoints** is from the worked example on page 13 (three waypoints at 1.5 m lose 0.5 each, for 8.5). The text gives no rate.
- **A marker not on the list counts as wrong on both counts,** so it costs 1. This is an assumption.
- **A row beyond the markers costs nothing,** because the rules take points off for each object. `extra_row_penalty` changes that.

Worked, for a field of ten markers, before the 25% bonus (`score_list` in `sim/judge/missions.py`; the tests hold the same rules):

| List | Points |
| --- | --- |
| all ten right | 14.0 |
| one wrong ID, or one wrong place | 13.5 |
| one wrong in both, or one not listed | 13.0 |

## Result

```
$ python3 tools/score_model.py
20000 draws, seed 1; the best 4 missions of 6 turns count, one mission a turn

plan                       mean    p10    p50    p90  turns
one_turn_each              54.1   34.8   58.0   67.4  waypoint_navigation | time_trial | localisation | drop | delivery | recovery
best order                 54.8   35.1   58.3   67.5  localisation | drop | delivery | recovery | time_trial | waypoint_navigation

one_turn_each: waypoint_navigation 9.4, time_trial 8.7, localisation 12.6, drop 11.8, delivery 10.5, recovery 9.3  (mean points by mission, before the best are picked)
best order: waypoint_navigation 8.0, time_trial 7.9, localisation 13.3, drop 12.6, delivery 11.2, recovery 9.9  (mean points by mission, before the best are picked)
```

| Points, 20000 draws, seed 1 | Expected | 10th percentile | Median | 90th percentile |
| --- | --- | --- | --- | --- |
| Before (`2026-12-02-score-model-own-turns.md`), listed order | 48.9 | 26.9 | 52.7 | 63.1 |
| **Now, listed order** | **54.1** | **34.8** | **58.0** | **67.4** |
| Before, best order | 50.1 | 32.8 | 53.1 | 63.2 |
| Now, best order | 54.8 | 35.1 | 58.3 | 67.5 |

## What it says

- **The same flying is worth about 5 points more** (48.9 to 54.1), and 8 more at the 10th percentile. The chances of flying each mission are as they were; the localisation and the waypoints score more.
- **The localisation is now worth the most:** 12.6 expected points against 8.2 before, ahead of the drop (11.8). A survey that is flown and listed starts at 14 and loses a little.
- **The waypoints went from 6.3 to 9.4,** ahead of the time trial's 8.7.
- **A guess is worth half a point a marker.** An unlisted marker costs 1 and a wrong digit at the right place 0.5. If every marker that is not right had one thing wrong and not two (`p_wrong=1`), the localisation is worth 13.5 instead of 12.6.
- **A second attempt is now worth having.** With `recovery | drop | delivery | localisation` a second recovery adds 4.2 points (46.8 to 51.0); if it replaced the first it would add nothing (46.8). The kept plan has six turns for six missions and no second attempt. The commands:

```bash
python3 tools/score_model.py --plan "recovery | drop | delivery | localisation"                                             # 46.8
python3 tools/score_model.py --plan "recovery | drop | delivery | localisation | recovery"                                  # 51.0
python3 tools/score_model.py --plan "recovery | drop | delivery | localisation | recovery" --set second_attempt=replaces    # 46.8
```

| Inputs (`python3 tools/score_model.py` and) | Listed order: expected | 10th pct | Best order: expected | 10th pct |
| --- | --- | --- | --- | --- |
| nothing more: as committed | 54.1 | 34.8 | 54.8 | 35.1 |
| `--set missions.localisation.p_wrong=1` | 55.0 | 35.7 | 55.8 | 35.7 |
| `--set missions.localisation.p_each=1` | 56.1 | 36.8 | 57.0 | 36.6 |
| `--set missions.localisation.items=5` | 55.1 | 35.8 | 56.0 | 35.8 |
| `--set missions.*.p_flown=0.9` | 57.9 | 37.1 | 59.5 | 47.5 |
| `--set missions.*.p_flown=0.75` | 52.1 | 26.2 | 53.4 | 33.1 |
| `--set missions.*.p_flown=0.5` | 37.4 | 10.0 | 38.3 | 15.6 |
| `--set p_flight_lost=0` | 58.1 | 48.8 | 58.1 | 48.7 |
| `--set p_flight_lost=0.1` | 46.1 | 10.0 | 48.2 | 16.2 |
| `--set p_no_human_input=1` | 55.0 | 35.1 | 55.8 | 35.4 |

## Inputs

- The waypoints needed a distance where they had a chance of passing: a median closest approach of 0.3 m (G6's worst waypoint of a flight in moderate wind, 0.20 to 0.31 m) and a 95th percentile of 1.0 m (the 0.95 chance of passing within 1 m that was there before). Each waypoint is drawn by itself; a GPS offset that moves all seven together is not modelled.
- The localisation's chances are unchanged, so that the difference above is the scoring's. The 0.80 is from the G4 of 20 November (24 of 30); the G4 of 26 December has 30 of 30 on the same stand-ins, and the `p_each=1` row is what that would be worth.
- The rules give 5 to 10 markers. Each costs the same, so the model's ten is the most there is to lose.

## What it does not say

- Points in results files before this one are on the old scoring: a perfect ten-marker list reads 12.50 in the G4 results (10 and the bonus) and is 17.50 now.
- The other missions are scored as they were. Where the judge still differs from the rules' words (the time trial by rank, the recovery's point a metre, the list before landing and two more) is listed in `sim/judge/README.md`.
- What the 23 November and 2 December files say of the chances being sim results and guesses still holds.
