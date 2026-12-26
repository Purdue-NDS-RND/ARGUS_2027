# DAT-03: Training script and export

Flag: none (nothing here runs in flight) · Status: PARTIAL (built and unit-tested with stand-ins; nothing has been trained, exported or built) · Commits: `git log --oneline --grep '^DAT-03:'`

## What it solves

The 2026 detector came out of a notebook with no seed, no export step and no record of what it was trained on. A run now comes from a committed configuration and manifest, and leaves a record that ties the engine on the aircraft back to both.

## Architecture

In `tools/training/`, no ROS: `train.py`, `export.py`, `build_engine.sh` with `build_engine.py`, `parity.py`, `det_metrics.py` (matching boxes, average precision; DAT-05 uses it too), and `configs/`. torch, Ultralytics, onnx and tensorrt are imported only where they are used. `.gitignore` gains `*.pt`.

## Flow

`det_y26n_1280.yaml` and a training folder → `train.py` checks the tree, the versions and the manifest → `<runs>/<name>-<UTC>-<commit>/` with `meta.json` and `weights/best.pt` → `export.py` adds the ONNX file at 736 x 1280 → on the Jetson `build_engine.sh` writes `<run id>.engine` and its record → `parity.py` says whether the engine lost more than 0.01 mAP50.

## Code

- What stops a run before it starts: `tools/training/train.py:148` (`train`), a tree with uncommitted files or a configuration that is in no commit first.
- The record is written when the run starts and again however it ends: `train.py:184`.
- The ONNX file must take one 736 x 1280 picture and name the run's classes in order: `export.py:47`.
- The FP16 engine carries the model's own notes in front, as the 2026 loader expects: `build_engine.py:90`.
- Parity: `parity.py:83`, both models asked at 736 x 1280; which engine it may be of, on which machine: `:102`.

## Evidence

```
$ python3 -m pytest -q -p no:cacheprovider tools/test/test_training_run.py
33 passed
$ CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh | tail -1
OK
```

The tests put stand-ins for torch, Ultralytics, onnx and tensorrt in place. They show what these are asked for, not that the real ones do it. The calls were checked by reading Ultralytics 8.4.12's source.

## Spec check

spec-auditor: INCOMPLETE on five rows, all changed after the report, each with a test, and not audited again: an edited `data.yaml` could have trained on the held-out days; a configuration outside the repo was accepted; parity passed when neither model found anything, took an engine from an earlier export, and copied the TensorRT version instead of asking the machine; its command's wiring and the IoU line had no test. flight-guardian did not run: no flight file is touched.

- A training picture swapped for another of the same name is not noticed: the manifest hashes the full frames and the labels, and only counts the shrunk pictures.

- No Colab notebook is added: the README has the lines to paste. A notebook in the repo is where the 2026 key leaked from.

## Not done

**For a person**

- Convert the 2026 data (DAT-02) or collect new data (DAT-10): there is no manifest to train on yet.
- A `--smoke` run in Colab first. It settles what could not be run here: that Ultralytics fetches `yolo26n.pt` into `<runs>/weights`, and that Colab's own packages accept `ultralytics==8.4.12`.
- The two whole runs (YOLO26n, YOLO26s), then the four ablations; record them in `docs/results/`.
- Export, build the engine on the Jetson in the power mode that will fly, and run `parity.py` there. The Jetson needs `onnx` and `ultralytics==8.4.12`, and the whole training folder.
- The Ultralytics licence is AGPL-3.0: the lead decides whether that suits the team's use.
