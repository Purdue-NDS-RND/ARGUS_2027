# Detector training

How a detector gets from labelled frames to the aircraft. Nothing here runs in flight. Frames, weights and engines are never in this repo: they are on the team Drive, and the repo keeps their hashes.

Ultralytics is AGPL-3.0.

## The dataset (DAT-01)

`det_schema.py` holds the rules and checks them; this is what they mean for the person who labels.

**Frames.** Labels are made on the full 3840 x 2160 frame. No tiles, no shrunk copies. The training pictures are made from it by `shrink_for_detector()`, the function the flight node calls.

**What gets a box**

| Class | Box | Corners, rotation, digit |
| --- | --- | --- |
| `marker` (numbered, 0.6 m) | round the printed area only | all three |
| `boundary_marker` (1.2 m) | round the printed area only | corners and rotation |
| `bullseye` | round the whole mat | optional corners |
| `green_x` | round the whole mat | optional corners |
| `bucket` | round the rim and the handle | none |

- **Cut off by the frame's edge:** labelled when at least 30% is in view, with `truncated: true` and the box round the part in view. Under 30%: no label.
- **Corners** go clockwise from the top left of the marker *as its digit stands*. The rules (Rev 1, page 15) print the digit in the **right-hand white triangle, underlined**, as on the 2026 plate. So stand the marker up in your head with the underline below the digit: the digit is then on the right, between corners 2 and 3 of the four. `rotation_deg` is how far it is turned clockwise from there in the picture.
- **Digit:** 0 to 9, `unreadable`, or null when nobody has looked.

The build points out a marker with no digit in its right-hand triangle: its corners start at the wrong corner, or it is not the rules' marker.

**The master file** is COCO JSON. On top of COCO:

- `info.schema` is 1; `flights` is a list of `{id, day}`, the day as `YYYY-MM-DD`.
- Each image: `flight_id`, `capture_ns`, `height_m` (above the ground), `pose` (`position_enu_m`, `orientation_xyzw`), `rectified`, `K` (nine numbers), `source` (`real`, `synth_p1`, `synth_blender`, `sam3`), `label_status` (`unreviewed`, `reviewed`, `hand_checked`), `labelled_classes`, `background` (`grass`, `asphalt`, `concrete`, `dirt`, `mixed`, `unknown`), `marker_layout`. What is not known is null: `capture_ns`, `height_m`, `pose`, `K`.
- Each object: `truncated`, `visible_fraction` (needed for a cut-off target with no corners), `digit`, `rotation_deg`, `corners`.
- `labelled_classes` is every class somebody looked for in that frame, found or not. A frame labelled for markers only is not used to train the bullseye.

**Splits** are by flight, never by frame. Whole field days are held out for the test; about 15% of the other days' flights validate. Two frames in different splits with perceptual hashes 6 bits or less apart fail the build.

```bash
python3 tools/training/build_dataset.py --labels labels.json --images <frames> --out <new folder outside the repo> \
    --id det-2027.2 --test-days 2027-03-13 --drive-folder "det/masters" --check-only   # then without --check-only
```

`--drive-folder` is where the frames are on the team Drive; upload the labels file there too. With no `--test-days` it builds, and says that nothing can be promoted on it.

It writes the Ultralytics folder and the manifest `tools/training/manifests/det-<YYYY>.<n>.yaml`, which is committed. `--marker-classes merged` trains both kinds of marker as one class, to be told apart afterwards by their size on the ground (over 0.9 m is a boundary marker); DAT-05's evaluation decides which way is used.

## The 2026 data (DAT-02)

`convert_roboflow.py` turns the 2026 Roboflow export into masters and the manifest `det-2027.1`. It needs three things a person has: the **full-frame** COCO export (or a key to download it), the original frames from the Drive's flight folders, and a `flights.yaml` that says for each flight its day, its frames' folder and its telemetry CSV. The script's own help has an example.

```bash
export ROBOFLOW_API_KEY=...      # never an option, never a file
python3 tools/training/convert_roboflow.py --workspace W --project P --version N --export <new folder> \
    --originals <2026 flights> --flights flights.yaml --out <new folder> --drive-folder "2026/flights" --label-status reviewed
```

- The Jetson's clock started again in every 2026 flight, so frames of different flights share names. A frame's flight is found by its name and its looks together. One that could belong to two flights is left out and listed, not guessed; `conversion.json` says how each of the others was told. A flight you forget to put in `flights.yaml` cannot be noticed.
- `--label-status reviewed` is a person's word that they looked at the boxes. Without it the masters are written and no dataset is built.
- The 2026 labels hold markers only, so `det-2027.1` trains `marker` alone.

**Keys.** In Colab, a secret named `ROBOFLOW_API_KEY` is read only when a cell calls `convert_roboflow.main([...])` itself. A `!python3` line needs it in the environment: `os.environ["ROBOFLOW_API_KEY"] = userdata.get("ROBOFLOW_API_KEY")` in a cell before it. Everything Roboflow says is printed with its keys taken out (`redact.py`): an address loses its whole query, so `?key=` and `?api_key=` go whatever they are called. The 2026 notebook is not in this repo. `clean_notebook.py` makes a copy without keys, addresses, outputs or account data; read the copy before anyone commits it. A key that was in a shared notebook must be revoked, whatever happens to the notebook.

## Training, export and the engine (DAT-03)

Three steps on two machines. Each reads the record the one before it left (`meta.json` in the run's folder), and refuses files whose sha256 is not the record's.

```bash
# where the GPU is (Colab or a desktop), with ultralytics==8.4.12:
python3 tools/training/train.py  --config tools/training/configs/det_y26n_1280.yaml --data <training folder> --runs <Drive folder> --smoke   # then without --smoke
python3 tools/training/export.py --run <Drive folder>/<run id>                        # ONNX at 736 x 1280
# on the Jetson:
tools/training/build_engine.sh   --run <run's folder> --out <engines' folder>         # FP16 engine and its record, <run id>.engine.json
python3 tools/training/parity.py --run <run's folder> --engine <run id>.engine --data <training folder> --out parity.json
```

- `train.py` runs only from a committed tree, with the pinned Ultralytics, on the folder the manifest was written for. A whole run needs a GPU; `--smoke` does not, and its model cannot be registered.
- `det_y26s_1280.yaml` is the same run with the larger model. `--ablation optimizer_sgd|optimizer_adamw|mosaic_off|mosaic_half` changes that one setting.
- `parity.py` puts 300 validation pictures through the weights and the engine. The engine may lose 0.01 of mAP50.
- An engine runs only on the TensorRT it was built with, so each Jetson image needs its own.

In Colab no notebook is kept in the repo; these lines are enough (`<commit>` is a pushed commit, and it is what the run's record names):

```python
from google.colab import drive; drive.mount("/content/drive")
!git clone https://github.com/Purdue-NDS-RND/ARGUS_2027.git /content/argus && git -C /content/argus checkout <commit>
!pip install ultralytics==8.4.12
!cd /content/argus && python3 tools/training/train.py --config tools/training/configs/det_y26n_1280.yaml --data /content/data --runs "/content/drive/<shared drive>/training/runs"
```

## The model registry (DAT-04)

`registry.yaml` lists every model: classes, manifest, run, versions, where its weights and ONNX file are on the Drive, each engine built of it (device, JetPack, TensorRT, power mode, sha256), its evaluation and its status. It holds no weights. `registry.py` fills it from the records the runs left; commit the file after a change.

```bash
python3 tools/training/registry.py add        --id det-y26n-1 --run <run's folder> --drive-folder training/runs
python3 tools/training/registry.py add-engine --id det-y26n-1 --record <run id>.engine.json
python3 tools/training/registry.py show       --id det-y26n-1     # with the engine's sha256, for tools/go.py --engine-sha256
```

`candidate` is a model on trial, `promoted` the one that flies (one a task), `retired` one that must not. `registry.py` cannot promote: `promote.py` does, on the evaluation of one engine. An engine built later of a promoted model is not covered: the node starts with it and warns.

**On the aircraft**, in `argus_localisation`'s params file, with `detector: engine`:

```yaml
    model_id: det-y26n-1
    model_registry_path: <the repo on this machine>/tools/training/registry.yaml
    engine_dir: <the engines' folder>
    features:
      model_registry: true
```

Before `go`, on the Jetson:

```bash
python3 tools/training/registry.py flight-check --id det-y26n-1 --engine-dir <the engines' folder>
```

It makes the node's own check and prints the `--engine` and `--engine-sha256` for `tools/go.py`. **Do not skip it:** the node makes the check again when it starts, but a refusal there is a line in its log. The mission does not wait for the node, so the aircraft would take off and survey with no detector.

The node finds the engine built for the TensorRT it has, checks its sha256, and does not start on any mismatch. With the flag off it uses `engine_path` and `engine_classes` as before.

## Evaluation and promotion (DAT-05)

The test is a manifest's `test` split: whole field days, hand-checked. `eval.py` refuses it when the model was trained on one of its flights or frames; that no other flight of those days was used is for the person who builds the datasets. Every mode is scored in 4K pixels against the same labels, at the flight's own confidence (0.25) and IoU 0.5.

```bash
# the same model and test three times, for the comparison; `full` is what flies
python3 tools/training/eval.py --model det-y26n-1 --file <engine> --manifest det-2027.2 --mode full --images <frames> --labels <labels.json> --flights truth.yaml --out full.json
python3 tools/training/eval.py ... --mode tiled  --out tiled.json
python3 tools/training/eval.py ... --mode merged --out merged.json
python3 tools/training/eval.py --compare full.json tiled.json merged.json
# on the Jetson, in the power mode that will fly:
python3 tools/training/latency.py --model det-y26n-1 --file <engine> --images <frames> --out latency.json
# and the decision:
python3 tools/training/promote.py --id det-y26n-1 --evaluation full.json --latency latency.json --parity parity.json --check-only   # then without
```

**The report** has, for each class, AP50, precision and recall, and recall by height and by size; false positives a frame by background; and how often one kind of marker was taken for the other. A class is scored only in frames somebody looked for it in.

**`--flights`** adds the mission's measure. It replays logged surveys through the flight's own pipeline and holds the list to where the markers were laid (`det_mission.py` shows the file's form): markers seen in 3 frames or more, digits right after the vote (with `--digit-model`), and position error, whole and with each flight's common offset taken off. A survey must hold at least one of its flight's labelled frames, by capture stamp. `full` gives the in-flight list, `merged` the list after the second pass.

**The rule:** marker recall 0.95 or more at 25 to 40 ft; 0.05 false positives a frame or fewer; bullseye and X recall 0.99 or more at 7.6 to 30 m; p95 latency 50 ms or less at 736 x 1280 FP16.

`promote.py` holds each recall to its line at every height, so finds at 25 ft do not make up for misses at 40. It promotes on whole evidence only and otherwise lists everything that is missing. It needs all three reports, about the same engine (the promotion is of that engine alone); a manifest of this repo; 100 test frames; 100 objects for each recall and 30 in each height band; 200 timed frames; a mission-level measure over 10 laid markers; and nobody having skipped a class in the test frames. Those counts are this repo's choice, not the spec's: they are at the top of `promote.py`. It finds slips and old reports. It cannot tell a report somebody wrote by hand.

**Merged marker classes.** To settle `separate` against `merged`, build both datasets from the same labels (`--marker-classes`), train both, score both on **one** manifest (`--manifest` is the test, not what the model was trained on), and compare their reports on the marker rows and "markers taken for the other kind". `eval.py` splits a merged marker by its size on the ground (over 0.9 m is a boundary marker). Merged can be scored but not flown yet: the flight's pipeline has no such split.
