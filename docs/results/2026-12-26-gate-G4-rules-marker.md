# Gate G4 with the rules' marker (2026-12-26)

**PASS**: every rule met, in three judged flights, on the first run of the suite. No fix-and-rerun cycle was used.

**The detector is the oracle and the classifier is the stand-in.** The detector in these flights is the sim's
oracle (`features.sim_oracle_detector`), which reports the true markers through the camera model. The digit
classifier is the template stand-in (`features.template_digit_classifier`), which knows the seven-segment digit
of the sim's own marker model. This gate says nothing about a trained detector, a trained classifier or a real
marker.

- **Pass rule:** ≥ 95% listed and IDs correct; error median ≤ 1.0 m, p95 ≤ 2.0 m; never below 7.62 m; CSV before landing
- **Commit:** `688d561`
- **Flags:** flags on; on: loc_node.features.digit_reader=True, loc_node.features.digit_vote=True, loc_node.features.judges_list=True, loc_node.features.loc_median_position=True, loc_node.features.loc_node=True, loc_node.features.marker_tracker=True, loc_node.features.sim_oracle_detector=True, loc_node.features.template_digit_classifier=True, survey_search=True, use_frame_time_pose=True, use_height_estimator=True
- **Command:** `sim/run_scenarios.sh G4`, then `python3 sim/gate.py check G4 sim/.state/suites/G4-20261226T135231Z`

## What changed since the last G4 (2026-11-20, FAIL at 24 of 30)

The 2027 rules, Rev 1, page 15, draw the numbered marker with its digit in the right-hand white triangle,
underlined. The sim's marker had its digit centred on the X, so nothing said which way up it was, a 6 was a 9
turned half round, and the gate lost both in every flight.

- The sim's numbered marker (`build_marker_sdf`) and the synthetic one (`SurveyMarker` in
  `tools/synth_targets.py`) are now drawn as the rules draw it, with the boxes `build_bw_target_sdf` uses, at
  0.6 m. Boundary markers are still 1.2 m with no digit.
- The reader's default layout is the one with the side cue (`rules_2027`). The centred layout is still there by
  name (`centred_2027`; it was `x_2027`). No threshold changed.

## Rules

| Rule | Verdict | Found |
| --- | --- | --- |
| at least 95% of the markers listed with the right ID | PASS | 30 of 30 (1.000; needs ≥ 0.95) |
| median position error within 1.0 m | PASS | median 0.03704 over 30 value(s) (needs ≤ 1) |
| p95 position error within 2.0 m | PASS | p95 0.09132 over 30 value(s) (needs ≤ 2) |
| never below 7.62 m over the survey area | PASS | minimum 10.66 over 3 value(s) (needs ≥ 7.62) |
| the list is written before landing | PASS | 3 of 3 = True (needs 3): True, True, True |
| the judge's height floor is 7.62 m | PASS | 3 of 3 = 7.62 (needs 3): 7.62, 7.62, 7.62 |

```
$ python3 sim/gate.py check G4 sim/.state/suites/G4-20261226T135231Z
G4: PASS
  ok   at least 95% of the markers listed with the right ID: 30 of 30 (1.000; needs ≥ 0.95)
  ok   median position error within 1.0 m: median 0.03704 over 30 value(s) (needs ≤ 1)
  ok   p95 position error within 2.0 m: p95 0.09132 over 30 value(s) (needs ≤ 2)
  ok   never below 7.62 m over the survey area: minimum 10.66 over 3 value(s) (needs ≥ 7.62)
  ok   the list is written before landing: 3 of 3 = True (needs 3): True, True, True
  ok   the judge's height floor is 7.62 m: 3 of 3 = 7.62 (needs 3): 7.62, 7.62, 7.62
```

## Every flight

| Scenario | Seed | Flags | Status | Result | Points | Real-time factor | Judged |
| --- | --- | --- | --- | --- | --- | --- | --- |
| localisation/gate_field | 1 | on | OK | 10 of 10 markers correct | 12.50 | 0.61 | yes |
| localisation/gate_field | 2 | on | OK | 10 of 10 markers correct | 12.50 | 0.61 | yes |
| localisation/gate_field | 3 | on | OK | 10 of 10 markers correct | 12.50 | 0.61 | yes |

| Seed | Listed | Right ID | Wrong ID | Missed | Error median (m) | Error max (m) | Lowest height (m) | List before landing | Crops answered | Crops not answered |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 10 | 10 | 0 | 0 | 0.030 | 0.093 | 10.66 | yes | 199 | 134 |
| 2 | 10 | 10 | 0 | 0 | 0.036 | 0.057 | 10.66 | yes | 165 | 142 |
| 3 | 10 | 10 | 0 | 0 | 0.040 | 0.102 | 10.66 | yes | 188 | 101 |

Numbers are copied from each run's `result.json`, `score.json` and `loc_check.json`; distances are from
Gazebo's true positions. Each flight's field is ten 0.6 m markers, digits 0 to 9, each at its own heading,
placed by the seed inside the four corner markers. Each flight's `world.sdf` has ten `underline` links and no
`digit_field`: the flights flew the rules' marker.

- All ten digits are listed in every flight, the 6 and the 9 among them, each with the right ID.
- A single crop is answered about six times in ten (552 answered, 377 not, over the three flights); no frame's
  crops were skipped for time and none faulted. The vote over a track's sightings decided all ten tracks in
  every flight, with none contested.

## The reader on synthetic markers, both layouts

```bash
python3 tools/digit_reader_eval.py --n 1000 --seed 1 --mpp 0.0136 --layout rules_2027
python3 tools/digit_reader_eval.py --n 1000 --seed 1 --mpp 0.0068 --layout rules_2027
python3 tools/digit_reader_eval.py --n 1000 --seed 1 --mpp 0.0136 --layout centred_2027
python3 tools/digit_reader_eval.py --n 1000 --seed 1 --mpp 0.0068 --layout centred_2027
```

Run on the tree that became `688d561`. Each marker: a random digit, any rotation, up to 12 degrees of tilt each
way, blur up to 1 px, noise up to 4 levels, brightness 0.75 to 1.2, on a noisy field. The lines are the spec's
99% precision and 90% coverage; this is the stand-in on its own synthetic markers, not the spec's field-day test.

| Layout | Metres a pixel | Px across | Crops | Answered (coverage) | Right of answered (precision) | 6s and 9s left as "6 or 9" | Wrong answers | Lines met |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rules_2027 (digit to the right, underlined) | 0.0136 | 44 (the sim's 720p frame) | 1000 | 685 (68.5%) | 675 (98.5%) | none: it has a cue | 10 x 7 read as 1 | no: both |
| rules_2027 | 0.0068 | 88 | 1000 | 961 (96.1%) | 961 (100.0%) | none: it has a cue | none | yes |
| centred_2027 (digit on the X) | 0.0136 | 44 | 1000 | 683 (68.3%) | 679 (99.4%) | 180 of 211 | 2 x 7 as 1, 1 x 7 as 3, 1 x 1 as 7 | no: coverage |
| centred_2027 | 0.0068 | 88 | 1000 | 776 (77.6%) | 775 (99.9%) | 206 of 211 | 1 x 5 as 1 | no: coverage |

```
== rules_2027 0.0136
FAIL: precision 98.5% (675 of 685 answers right), coverage 68.5% (685 of 1000 crops answered); lines 99% and 90%
source: synthetic, seed 1, markers 44 to 44 px across; marker layout rules_2027; classifier: template (stand-in)
abstained: 279 probability, 28 too small or not a square, 8 digit's side
wrong: 10 x 7 read as 1
time a crop: median 1.79 ms, 95th percentile 2.03 ms (this machine)
== rules_2027 0.0068
PASS: precision 100.0% (961 of 961 answers right), coverage 96.1% (961 of 1000 crops answered); lines 99% and 90%
source: synthetic, seed 1, markers 88 to 88 px across; marker layout rules_2027; classifier: template (stand-in)
abstained: 19 probability, 16 too small or not a square, 4 digit's side
time a crop: median 2.27 ms, 95th percentile 2.56 ms (this machine)
== centred_2027 0.0136
FAIL: precision 99.4% (679 of 683 answers right), coverage 68.3% (683 of 1000 crops answered); lines 99% and 90%
source: synthetic, seed 1, markers 44 to 44 px across; marker layout centred_2027; classifier: template (stand-in)
6 or 9: 180 of 211 such crops left as 'a 6 or a 9' (this layout does not say which way up); of the other 789 crops, 86.6% answered
abstained: 180 a 6 or a 9, 133 probability, 3 too small or not a square, 1 no marker outline
wrong: 2 x 7 read as 1, 1 x 7 read as 3, 1 x 1 read as 7
time a crop: median 1.72 ms, 95th percentile 1.98 ms (this machine)
== centred_2027 0.0068
FAIL: precision 99.9% (775 of 776 answers right), coverage 77.6% (776 of 1000 crops answered); lines 99% and 90%
source: synthetic, seed 1, markers 88 to 88 px across; marker layout centred_2027; classifier: template (stand-in)
6 or 9: 206 of 211 such crops left as 'a 6 or a 9' (this layout does not say which way up); of the other 789 crops, 98.4% answered
abstained: 206 a 6 or a 9, 18 probability
wrong: 1 x 5 read as 1
time a crop: median 2.21 ms, 95th percentile 2.5 ms (this machine)
```

Reading them:

- At 88 px the rules' layout meets both lines on all ten digits, and no answer in 961 is wrong.
- At the sim's 44 px the digit is 18 px high (it was 22 px when centred) and its bars 2 px thick. Single crops
  are answered 68.5% of the time, and ten 7s in a thousand crops are read as 1: the 7's top bar is lost. The
  flights are at this scale. The vote over each track's sightings carried it there (no wrong ID in 30), but
  the margin on a single crop is thin at this marker size.
- The centred layout never meets the coverage line: it leaves its 6s and 9s.

## Tests

- New and changed tests failed before the implementation and pass after it: 23 of the marker-model tests
  failed, the reader's test file failed at import on the missing layout, and the four node tests failed.
- A 6 and a 9 at eight headings (0, 37, 90, 123, 180, 200, 270 and 333 degrees) are each read correctly by the
  reader the node makes (`test_a_six_and_a_nine_are_each_read_at_eight_headings`).
- The boundary marker has no digit in the sim's model, in the synthetic marker and in a built scenario's world.
- The node with its flags on tells a 6 from a 9 lying either way round.
- `CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh` ends in `OK`.

## Reviews

- **Spec audit:** every code and test item DONE. Two record items are open and are under "Not done" below.
- **Flight-safety review:** CONCERNS, no blocker; nine of ten invariants with no finding. Its concern is for the
  lead: the reader now settles 6 against 9 from which side of the marker the digit is on, and the rules page
  that says which side is not in this repo. If a real marker had its digit on the other side, every 6 and 9
  would be listed swapped, and with re-visits on the drone would not go back to them, because their digit would
  no longer be unknown. No node parameter selects the layout: going back to the centred one is a code change.
  A real marker with a centred digit falls back to the old behaviour (the side comes out "not clear").

## Not done

- `docs/build/FEATURES.md` lines 362 and 642 still say the digit is centred on the X, and
  `docs/build/PROGRESS.md` (the decisions at lines 211 and 447) still calls the 6/9 mark an open question. They
  were not to be edited in this run. Neither file records that the rules' page supersedes them.
- `docs/build/features.json` has no G4 result from this run: the ledger was not to be edited, and `/gate` was
  not run. The 2026-11-20 FAIL is still what it holds.
- `docs/build/notes/LOC-6.md` and `docs/build/notes/SIM-01.md` describe the centred marker as current.
- `docs/results/2026-11-20-digit-reader-synthetic.md` lists commands with no `--layout`. They now measure
  `rules_2027`; `--layout centred_2027` gives that file's numbers (checked for the first: 782 of 1000 answered,
  209 of 211 left as "6 or 9").
- The 7 read as 1 at 44 px was not worked on: it is the stand-in at the sim's camera scale, and the gate passed.
- No trained detector or classifier, no real marker, no 4K frame: the data hold.
