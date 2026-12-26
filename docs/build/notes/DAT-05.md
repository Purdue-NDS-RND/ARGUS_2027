# DAT-05: Evaluation protocol

Flag: none (nothing here runs in flight) · Status: DONE at its level (unit); no model has been evaluated · Commits: `git log --oneline --grep '^DAT-05:'`

## What it solves

Nothing said whether a detector is good enough to fly, or whether tiles or a merged marker class help. Now one script scores a model on days it never saw, and another decides by the spec's rule, and refuses when the evidence is not whole.

## Architecture

In `tools/training/`, no ROS: `eval.py` (detection level, `--compare`), `det_mission.py` (the mission's measure, by replay through `tools/second_pass.py`'s pipeline), `latency.py` (on the Jetson), `promote.py` (the rule; the only thing that sets `promoted`). They use the registry (DAT-04), the manifests (DAT-01), `det_metrics.py` and `parity.py` (DAT-03).

## Flow

A test frame and its labels → `shrink_for_detector()`, 16 tiles, or both → the model → boxes in 4K pixels → matched to the labels → `full.json`. With `latency.json` and `parity.json` → `promote.py` → "NOT PROMOTED" and all that is missing, or a report in `docs/results/` and `promoted` in `registry.yaml`.

## Code

- One way into 4K pixels for every mode, by the flight's own functions: `tools/training/eval.py:76`.
- Frames, labels and model must be the ones on record, and no test flight one it was trained on: `eval.py:186`.
- A class counts only where somebody looked for it: `eval.py:123`.
- The rule, and what is missing: `promote.py:166`, `:77`.
- The list held to the laid markers: `det_mission.py:83`.
- Found on the way: `export.py` (DAT-03) and `promote.py` stopped at an import when run by themselves, which the tests' own path hid. `det_schema.py` now finds the contract itself, and `test_every_command_starts_by_itself` starts all eleven commands in a new Python.

## Evidence

```
$ python3 -m pytest -q -p no:cacheprovider tools/test/test_training_eval.py
85 passed
$ CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh | tail -1
OK
```

`test_partial_evidence_is_no_promotion_and_what_is_missing_is_named` takes away or spoils one piece of evidence at a time (36 cases). The detector in the tests finds coloured squares: the numbers in them say nothing about a real one.

## Spec check

spec-auditor, round 1: INCOMPLETE. Good heights could make up for a bad one; the evaluated file could be the weights or another engine than the timed one; one laid marker was enough; a log could be any flight's; a report's numbers and settings were not checked against each other; `--compare` could lay different surveys side by side; percentiles, model loading and the list level were weakly tested. Round 2: those closed, INCOMPLETE on four more: one engine's evidence promoted the model's other engines (the registry now names the engine, DAT-04), a training frame under a renamed flight was accepted, and digits, the merged list through `eval.py` and two lines of the rule were weakly tested. All changed, each with a test; two rounds is the limit, so these last changes were not audited. flight-guardian did not run: no flight file is touched.

- Each recall is held to its line at every height band. The spec says "at 25 to 40 ft", which could also mean all heights together; this is the stricter reading.
- The counts that make evidence whole (100 frames, 100 objects, 30 a height band, 200 timed frames, 10 laid markers) are not in the spec. They are constants in `promote.py`, for the lead to change.
- The mission-level figures must be there, but the spec gives them no line to pass. Digits may be unmeasured: that model is DAT-08's.
- The in-flight list is the replay of the logged frames, not of every frame the aircraft saw. The list the flight itself made is scored beside it.
- A model that was started from another model's weights is not traced back to that one's training days. The run's `meta.json` names the weights it started from; look at it.
- Whether to train the marker classes merged is not settled: it needs two trained models.

## Not done

**For a person**

- Fly the field day (DAT-10) with a whole day kept for the test. Label those frames for all five classes, check them by hand, and write down where the markers lay.
- Fly the heights a little inside the bands: at exactly 25 or 40 ft half the frames fall outside the rule's range.
- Run `eval.py` in the three modes, `latency.py` in the power mode that will fly, and `parity.py`; then `promote.py`. Put the comparison in `docs/results/`.
- The lead: confirm or change the counts and the per-height reading above, and decide on the merged marker class from the comparison.
