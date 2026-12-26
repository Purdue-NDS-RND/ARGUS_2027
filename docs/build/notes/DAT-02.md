# DAT-02: Convert the 2026 data

Flag: none (nothing here runs in flight) · Status: PARTIAL (the code is built and tested; no 2026 data has been through it) · Commits: `git log --oneline --grep '^DAT-02:'`

## What it solves

The 2026 labels are in Roboflow, on frames whose flight, height and pose nobody recorded, reached through a notebook with the API key in an address. This turns them into 2027 masters with a flight, a height and a pose each, and keeps the key out of everything it prints or writes.

## Architecture

In `tools/training/`, no ROS: `convert_roboflow.py` (the command), `redact.py` (keys out of text), `clean_notebook.py` (a public copy of an old notebook; uses `scripts/secret_scan.py`'s rules). `roboflow` and Colab's secrets are imported only when a download is asked for.

## Flow

One picture of the export, `img_1_5_jpg.rf.<hash>.jpg` → its original name `img_1_5.jpg` → the flights that have a frame of that name → the one that also looks the same (hash within 6 bits, and 2 bits closer than any frame of another flight, whatever its name) → its boxes scaled to that 4K frame → height and pose from the flight's CSV → a line in the masters → DAT-01's build → `det-2027.1`.

## Code

- Keys out of text: `tools/training/redact.py:43` (`strip_keys`); an address loses its query, fragment, user and password.
- The key's only two sources: `convert_roboflow.py:102`; what Roboflow prints or raises is cleaned, and its traceback is dropped, a Ctrl-C's too, and logging is off meanwhile: `:118`.
- Which flight: `convert_roboflow.py:221` (`place`). It does not guess between two.
- Poses: `:257` (`Telemetry`), from the data logger by frame name or by the exact stamp in `image_grabber`'s file name, or from the flight controller's log by time.
- The rectified frames' camera matrix, as `image_grabber` made it: `:318`.

## Evidence

```
$ python3 -m pytest -q -p no:cacheprovider tools/test/test_training_convert.py
64 passed
$ CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh | tail -1
OK
```

`test_a_key_is_stripped_from_an_address` proves `?key=` and `?api_key=` (and ten other forms); `test_the_download_asks_for_coco_and_never_prints_the_key` runs the download against a stand-in Roboflow that prints and raises the key. The export, the flights and the CSVs are made in the test.

## Spec check

spec-auditor: INCOMPLETE on six rows, all changed after the report, each with a test, and not audited again. The two that mattered: `image_grabber`'s frames never matched the data logger's CSV by name and would have had no pose (now joined by stamp); a frame whose name fitted one flight and whose looks fitted another went to the first unsaid (now left out). Also a Ctrl-C or a log handler could have shown the key, a box in the frame's corner was taken as whole, the attitude's signs were not proven, and the help's command lacked `--drive-folder`. flight-guardian did not run: no flight file is touched.

- **The notebook is not archived.** The spec asks for it under `tools/training/legacy/` with keys and addresses removed; the lead's instruction for this run is not to add it. `clean_notebook.py` does the removing, for whoever has the file.
- The spec's "timestamps fail" is kept for finding the flight. A flight controller's CSV is by time only, so it is used only when `clock_offset_s` is given for that flight.

## Not done

**For a person**

- **Revoke the 2026 Roboflow key and make a new one.** It was in a shared notebook: treat it as leaked. (Roboflow workspace owner)
- Get the full-frame COCO export and the 2026 flight folders (frames, telemetry CSVs), and fill in the workspace, project and version in `docs/assets.md`.
- Write `flights.yaml`. For a flight with only the flight controller's CSV, work out `clock_offset_s` from one moment seen in both a frame and the log.
- Look at the boxes, then run the conversion with `--label-status reviewed`, read `conversion.json`, and commit `manifests/det-2027.1.yaml`.
- If the notebook is wanted in the repo: `clean_notebook.py`, read the copy, commit it.
- Look at the frames `conversion.json` says were placed by looks alone: a flight missing from `flights.yaml` cannot be noticed by the script.

**Not known until the real export is seen:** the class names in it (only `kite` is on record, from the v1.0 engine; another stops the conversion until `--class` maps it), and whether a full-frame version was kept.
