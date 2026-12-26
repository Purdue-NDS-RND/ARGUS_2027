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
