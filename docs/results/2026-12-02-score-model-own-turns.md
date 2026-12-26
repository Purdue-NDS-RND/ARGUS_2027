# Scoring model (OPS-04): a turn for every mission

2026-12-02, build machine. The lead has confirmed that every mission gets its own guaranteed turn. The model had assumed three shared slots; `tools/score_model.yaml` now has six turns, one mission a turn (`slots: 6`, marked "lead, 2 Dec 2026"), and the penalty by which a failed mission cost the mission behind it in the same flight (`p_abort_ends_flight`) is gone from the inputs and from the tool. Every other input is as it was on 23 November: sim results and assumptions, nothing from the field.

```
$ python3 tools/score_model.py
20000 draws, seed 1; the best 4 missions of 6 turns count, one mission a turn

plan                       mean    p10    p50    p90  turns
one_turn_each              48.9   26.9   52.7   63.1  waypoint_navigation | time_trial | localisation | drop | delivery | recovery
best order                 50.1   32.8   53.1   63.2  drop | delivery | recovery | localisation | time_trial | waypoint_navigation

one_turn_each: waypoint_navigation 6.3, time_trial 8.7, localisation 8.2, drop 11.8, delivery 10.6, recovery 9.4  (mean points by mission, before the best are picked)
best order: waypoint_navigation 5.4, time_trial 7.9, localisation 7.9, drop 12.9, delivery 11.6, recovery 10.4  (mean points by mission, before the best are picked)
```

## Before and after

Points, 20000 draws, seed 1. "Before" is `docs/results/2026-11-23-score-model.md` (three shared slots).

| | Plan | Expected | 10th percentile | Median | 90th percentile |
| --- | --- | --- | --- | --- | --- |
| Before | one mission a flight, three slots: recovery, drop, delivery | 34.7 | 16.2 | 33.5 | 52.9 |
| Before | combined, if the organisers allowed it: localisation and drop, time trial and delivery, recovery | 48.7 | 28.3 | 52.7 | 63.2 |
| **After** | **a turn for every mission, in the order the inputs list them** | **48.9** | **26.9** | **52.7** | **63.1** |
| After | the same six turns in the best order found: drop, delivery, recovery, localisation, time trial, waypoints | 50.1 | 32.8 | 53.1 | 63.2 |

## What it says

- **The expected score is 48.9 points and the 10th-percentile score 26.9,** against 34.7 and 16.2 for the three slots the model assumed with one mission a flight: 14 expected points more. All six missions are flown and the worst two are dropped, where three slots left nothing to fall back on.
- **It is what the combined plan was worth** (48.7), without needing leave to combine and without one failed mission taking the next one home with it.
- **The order of the turns is worth about 1 expected point and 6 at the 10th percentile** (50.1 and 32.8 in the best order). The order matters only through `p_flight_lost`, the 3 in 100 chance that a flight ends the day: the missions worth most are best flown first. The order is the organisers' and is not known, so the listed order is the figure to quote and the best order is the most there is to gain by asking.
- **A flight that ends the day is now the largest single term.** With `p_flight_lost=0` the order stops mattering and the figures are 52.9 and 41.3; at 0.1 they fall to 40.7 and 7.0.

| Inputs (`python3 tools/score_model.py` and) | Listed order: expected | 10th pct | Best order: expected | 10th pct |
| --- | --- | --- | --- | --- |
| nothing more: as committed | 48.9 | 26.9 | 50.1 | 32.8 |
| `--set missions.*.p_flown=0.9` | 53.4 | 32.4 | 55.4 | 42.1 |
| `--set missions.*.p_flown=0.75` | 47.6 | 23.1 | 49.3 | 30.1 |
| `--set missions.*.p_flown=0.5` | 33.9 | 9.3 | 35.0 | 13.9 |
| `--set p_flight_lost=0` | 52.9 | 41.3 | 52.9 | 41.3 |
| `--set p_flight_lost=0.1` | 40.7 | 7.0 | 44.1 | 17.0 |
| `--set p_no_human_input=1` | 49.7 | 27.1 | 50.9 | 33.1 |

The three-slot plan measured on today's tool (`--plan "recovery | drop | delivery"`) gives 34.9 and 16.2: the 0.2 against the 34.7 of 23 November is the draws: the same seed gives other luck now that there are six turns to draw for and no draw for the removed penalty.

## What it does not say

- How long a turn is, the retry rules and the day-by-day schedule are not known, and none is modelled. `second_attempt` is still the assumed answer to organiser question 21, and with six turns for six missions the kept plan has no second attempt in it.
- `p_flight_lost` is kept: a crash ends the day whoever the next turn belongs to. It is an assumption (0.03), not the removed penalty.
- A plan with two missions in one turn is now refused by the tool. If the organisers were also to allow combining, the model would have to be given that back.
- Everything "What it does not say" listed on 23 November still holds: the chances are sim results and guesses, the time trial's rank is a guess, and three of the judges' terms are left out.
