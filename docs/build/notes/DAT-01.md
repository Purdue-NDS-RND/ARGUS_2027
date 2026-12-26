# DAT-01: Dataset specification and label schema

Flag: none (nothing here runs in flight) · Status: DONE · Commits: `git log --oneline --grep '^DAT-01:'`

## What it solves

The 2026 detector was trained from a notebook, on tiles, one class, with a validation split that leaked. This is one written definition of a dataset that the code enforces: what a label is, which flights may test, and that training pictures are the ones the aircraft's detector sees. It fixes the cause.

## Architecture

New folder `tools/training/`, no ROS: `det_schema.py` (the rules), `det_splits.py` (splits and near copies), `det_manifest.py` (what the repo keeps of a dataset), `build_dataset.py` (the command), `README.md` (the rules for the person who labels). It imports `argus_localisation.shrink` and the class names of `drone_mission_core.detection_contract`; neither is changed.

## Flow

Before: frames cut into tiles in a notebook, split by frame. After: master labels on full 4K frames → every rule checked → flights split by day → frames compared across splits → each frame through `shrink_for_detector()` to 1280 x 720, labels at a third → Ultralytics folder and `manifests/det-<YYYY>.<n>.yaml`. Anything wrong stops it before a file is written.

## Code

- The rules, each problem named with its image or object: `tools/training/det_schema.py:255` (`problems`); the 30% rule and box against corners: `:204`.
- The digit looked for in the right-hand white triangle: `det_schema.py:134`.
- Splits by a hash of the flight's name: `det_splits.py:27`; near copies: `:62`.
- What a frame must have to train, validate or test: `build_dataset.py:89`; the build: `:119`.
- The manifest, never written over: `det_manifest.py:39`.

## Evidence

```
$ python3 -m pytest -q -p no:cacheprovider tools/test/test_training_dataset.py
51 passed in 10.75s
$ CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh | tail -1
OK
```

The test compares each training picture with `shrink_for_detector()`'s own output, pixel for pixel. All frames are drawn in the test; no real frame has been through it.

## Spec check

spec-auditor: INCOMPLETE on six rows, all changed after the report and not audited again (fixes and tests of a line or two each): the day has one spelling (`YYYY-MM-DD`); a build with no test day warns; a real build needs `--drive-folder`; `marker_layout: none` is refused on a frame with a marker; markers without corners are counted in a warning; a tile on the disk is tested. flight-guardian did not run: no flight file is touched.

- **Corrected spec.** FEATURES.md (LOC section) says the rules centre the digit in the X. Rules Rev 1, page 15, show it in the right-hand white triangle, underlined, as in 2026. The schema and README follow the rules, and a drawn frame whose `marker_layout` is `digit_centred` is refused. The pixels are looked at too, and a digit not seen on the right is a warning: a shadow can hide one.
- **Added to the spec's fields,** because later rows need them: `labelled_classes` (the 2026 labels have markers only), `background` (DAT-05 counts false positives by background), `marker_layout`, `visible_fraction`.
- One or two marker classes: both can be built; DAT-05 settles it.
- **Allowed on purpose:** markers with null corners and a dataset with no test day, each with a warning. The 2026 labels have only boxes, and `det-2027.1` has no 2027 field day to hold out.

## Not done

**For a person**

- Check the README's box rules with whoever labels, before the first field day.
- Keep the masters on the team Drive and pass that folder as `--drive-folder`.
- (Settled 26 December 2026.) `tools/synth_targets.py`'s `marker27` and the sim's marker (`build_marker_sdf`) now draw the digit where the rules do. The centred digit is only drawn when asked for (`centred=True`), and pictures of it must not be trained on.

**Known limit:** a target under 30% in view has no label, so a detector that finds it is counted wrong.
