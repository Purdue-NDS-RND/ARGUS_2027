# DAT-04: Model registry

Flag: `features.model_registry` on the `argus_localisation` node (default false) · Status: DONE at its level (unit); no model is registered yet · Commits: `git log --oneline --grep '^DAT-04:'`

## What it solves

An engine on a Jetson is a file with a name. Nothing said which model it was, what it was trained on, or whether it was built for the TensorRT installed there; a wrong one showed as a detector that finds nothing. The registry says it, and with the flag on the node checks it before it starts.

## Architecture

New: `argus_localisation/model_registry.py` (reads and checks the registry, no ROS), `tools/training/registry.py` (fills it) and `tools/training/registry.yaml` (empty). The node gains three parameters, `model_id`, `model_registry_path` and `engine_dir`, all empty. `package.xml` gains `python3-yaml`. No topic or message changes.

## Flow

Flag off: `engine_path` and `engine_classes` → `load_engine`, as before; the registry is not read. Flag on: `model_id` → its entry → the engine for the installed TensorRT → found in `engine_dir` → sha256, 736 x 1280 and FP16 checked → `load_engine` with the entry's classes. Any mismatch: the node says why in its log and does not start. `registry.py flight-check` makes the same check on the ground.

## Code

- What may fly and what may not: `src/argus_localisation/argus_localisation/model_registry.py:150` (`flight_engine`).
- What a whole registry is (one promoted a task, a promoted model has its evaluation, an engine comes from its model's ONNX file): `model_registry.py:122`.
- Where the node turns to it, and nowhere else: `loc_node.py:248`. A candidate starts with a warning, so that it can be flown on trial: `:283`.
- A run is entered only if it is finished, exported, no smoke run, and its files are the ones on record: `tools/training/registry.py:69`.
- The check before `go`, which names the engine for `tools/go.py`: `registry.py:145`.

## Evidence

```
$ python3 -m pytest -q -p no:cacheprovider src/argus_localisation/test/test_model_registry.py src/argus_localisation/test/test_loc_node.py tools/test/test_training_registry.py
79 passed
$ CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh | tail -1
OK
```

TensorRT and Ultralytics are stand-ins in the tests, and the engines are a few bytes: no real engine has been loaded this way.

## Spec check

spec-auditor: every row DONE but the two `check.sh` lines, which were not in the diff it was given; they are in. It asked for a test of two Jetsons' engines with one name; added.

flight-guardian: CONCERNS, no blocker. The node's refusal is only a log line: the preflight can say GO, and the mission flies the survey with no detector (or fails in the air with `localisation_required: true`). A wrong `engine_path` does the same today. Not cleared, only narrowed: `flight-check` was added for a person to run before `go`; nothing makes them. To clear it, the preflight must resolve the model id itself, or the mission must wait for the node on the ground. Both change flight code outside this row.

After the reviews one thing changed: a promotion names the engine it was made on, and another engine of the same model starts with the candidate's warning (DAT-05's audit found that it would have counted as promoted). It changes a log line and refuses nothing more in flight.

- A model with its two marker classes merged is refused in flight: the pipeline has nothing that splits them again. DAT-05 can still score one.

## Not done

**For a person**

- **The lead:** decide on the guardian's concern before the flag is turned on for a flight: put `flight-check` in the preflight (PLT-04), or keep it a step on the checklist.
- Register the first model once DAT-03 has made one: `add`, then `add-engine` for each Jetson image, then commit `registry.yaml`.
- On each Jetson, choose the engines' folder and set the three parameters. Turn the flag on for a bench start first, and once with a wrong `model_id`, to see it refuse.
- After a JetPack or TensorRT update, build and register the engine again: the old one is refused. The new one needs its own evaluation, latency and parity before it counts as promoted.
- `yolo26n_v1.0.engine`, last year's, is not registered: its run and manifest are not known. It flies as before, with the flag off.
