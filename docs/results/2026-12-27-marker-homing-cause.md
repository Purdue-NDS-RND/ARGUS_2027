# Why the home marker was not read on the way back (REC-7b), 2026-12-27

`recovery/marker_homing` has failed its own log line since November: the tag was read on the takeoff climb and in almost no frame on the way back, so the committed homing rule had nothing to agree on (docs/results/2026-11-24-visual-homing.md). This is the look at why.

**The cause is the sim's base world, not the detector or the rule.** The world's `axes` model has three bars that start at the origin: a red one lying 10 m east, a green one lying 10 m north, and a blue one standing 10 m up. The scenario lays the tag at the origin. So the green and the red bar are drawn across the tag from its centre to its edge in every frame, and the blue one stands on its middle. With them the tag is read only when it is small in the picture, under about 60 px across, which is above about 6 m; the bucket is carried back at 5 m, where the tag is 60 px and larger. Without the bars, on the committed rule (fixes agreeing within 0.3 m for a second, a place kept for 8 s unseen), four flights of four set the bucket down on the marker.

## Commands

```
sim/run_scenarios.sh <a copy of recovery/marker_homing with save_frames> --variants on                (flight 1)
sim/run_scenarios.sh <the same copy with axis_bars: false> --variants on                              (flight 2)
sim/run_scenarios.sh <recovery/marker_homing with axis_bars: false and another `near`> --variants on  (flights 3, 4, 5)
sim/run_scenarios.sh <a copy of recovery/keyframe_homing with axis_bars: false> --variants on         (flight 6)
python3 sim/marker_frames.py <run folder> --csv <file>                                                (the offline reads)
```

The copies lay under `sim/.state/`. The line added for the frames was `save_frames: {after_log: "State: CLIMB -> RETURN", wait_s: 9, seconds: 13, elsewhere_every_s: 1.0}`: every frame from 9 s into the return leg for 13 s of the camera's own time, and one frame a second through the rest of the flight. The recovery on the real detector (`recovery_cv`), sim time, seed 1, calm, the sim's own state estimate. Six flights, which was the cap. The frames stay under `sim/.state/` and are not committed.

## The flights

"Climb" is the node's own count of tag reads before the return leg began (its last report before `CLIMB -> RETURN`); "return leg" is what it added from there to its first report after the set-down began. "Distance" is the judge's: the bucket's true place against the true takeoff point, where the tag lies.

| Flight | Scenario | Coordinates published | Bars | Tag reads, climb | Tag reads, return leg | Place taken as seen | Result | Distance |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | marker_homing | 1.5 m east of the tag | in | 58 | 2 | none | FAIL, 18.14 points | 1.49 m |
| 2 | marker_homing | 1.5 m east | out | 97 | 46 | (0.06, 0.03) | OK, 19.91 points | 0.07 m |
| 3 | marker_homing | 1.2 m north | out | 134 | 31 | (0.02, 0.04) | OK, 19.95 points | 0.04 m |
| 4 | marker_homing | 1.5 m west | out | 115 | 33 | (0.02, 0.05) | OK, 19.92 points | 0.06 m |
| 5 | marker_homing | 1.0 m east and 1.0 m south (1.41 m) | out | 123 | 64 | (0.06, 0.02) | OK, 19.92 points | 0.07 m |
| 6 | keyframe_homing | the takeoff point | out | no tag: 4 pictures kept | takeoff point found 47 times in the flight | (0.03, 0.03) | OK, 19.96 points | 0.04 m |

Flight 1 is November's failure again (then: 32, 32 and 65 reads on the climb, 2, 0 and 0 after it). With the bars in, the node first read the tag at 58 px across, about 5.4 m up; with them out it first read it at 326 to 346 px across, just off the ground. In flights 2 to 5 the place was taken while the vehicle was still on the return leg, before the 3 s wait at the coordinates was needed.

Flight 6 answers whether keyframe homing had leaned on the bars as something to match: it had not. In November, with the bars, the committed code found the takeoff point 66 times and set the bucket down 0.038 m away.

## Reads per frame, with and without the bars

`sim/marker_frames.py` runs the node's own `home_marker.find` on each saved frame twice: as saved, and with the pixels of the bars' three colours painted over from what lies beside them. The stretch is every frame of 13 s from 9 s into the return leg: the last 5 s of the approach, the arrival, and the start of the set-down.

| Frames | Count | Tag read as saved | Tag read with the bars painted out |
| --- | --- | --- | --- |
| Flight 1 (bars in), the stretch | 243 | 3 | 158 |
| Flight 1, one frame a second elsewhere | 116 | 6 | 11 |
| Flight 2 (bars out), the stretch | 296 | 69 | 69 |
| Flight 2, one frame a second elsewhere | 117 | 16 | 16 |

Flight 1's stretch, bar by bar (the same 243 frames):

| Painted out | Tag read |
| --- | --- |
| nothing | 3 |
| the red bar | 3 |
| the blue bar | 3 |
| the green bar | 149 |
| the green and the blue bar | 158 |
| all three | 158 |

Flight 1's stretch in time, with the bars painted out: no read in the first 46 frames (the tag is not wholly in the picture until 4.1 m out); a read in 44 of the next 45 frames, to 0.2 s before the coordinates were reached; no read in 38 frames, 2.1 s, on arriving; then a read in every one of the last 114 frames, through the descent. As saved, the three reads are single frames.

Flight 2's stretch in time: no read in the first 56 frames, as in flight 1; a read in 69 of the 97 frames from the tag coming into the picture, 4.1 m out, to the vehicle being 1 m from it; then none in 143 frames, with the vehicle over the tag.

Size is what separates the climb from the way back. One frame a second on flight 1's climb: not read as saved at 1.6 m and 3.8 m (the tag 206 and 83 px across; read with the bars painted out), read as saved at 6.5, 8.9, 11.3 and 13.2 m (48, 34, 26 and 22 px). On flight 2's climb, bars out, it is read at 2.1 m and 4.3 m as well (163 and 72 px). On the way back at 5.2 m the tag is 58 to 64 px across, and up to 105 px in the descent. Shrinking flight 1's 158 readable stretch frames, bars still in them, brings the reads back:

| Frame shrunk to | 1.0 | 0.9 | 0.8 | 0.7 | 0.6 | 0.5 |
| --- | --- | --- | --- | --- | --- | --- |
| Tag read as saved, of 158 | 3 | 34 | 54 | 75 | 92 | 86 |

## What the frames show

- On the climb the camera is straight above the origin. The green bar runs from the tag's centre up through its top border and margin, the red one to the right through its right border, each drawn about a pixel wide whatever the height (a bar 1 cm wide is under a pixel from anywhere above 4 m, and the renderer does not let it vanish). Below about 4 m the blue bar, which the camera is beside, is a blue wedge over the tag's middle. Higher up it is a dot.
- On the way back at 5.2 m the tag comes in from the picture's edge whole and clear of the bucket. The red and green lines cross it as before, and the blue bar, now seen from the side, is a third line from the tag's centre outwards across its cells, border and margin.
- On arriving 1.5 m short of the tag, the bucket swings out under the camera and its handle, a dark rod that reaches past the rim, lies over the tag's near border for about two seconds. Nothing reads then, bars or no bars. In the descent after it the tag is whole and clear again.
- With the bars out (flight 2) the same approach shows the tag alone on the ground. The gaps in its reads are the handle and the rim passing over the tag's near edge, and from 1 m out the bucket covers it, by which time the place has been taken.

## The cause

1. The bars of the base world's `axes` model cross the tag, because the tag lies at the origin. Painting them out of the very frames the node failed on turns 3 reads in 243 into 158; flying without them turns 2 reads on the return leg into 31 to 64 and a failed flight into four that set the bucket down within 0.07 m.
2. The green bar does nearly all of it (149 of the 158). My reading of why, not tested further: it is the bright one of the three once the picture is made grey, and it cuts the tag's black border, which the reader needs whole; the red one is dark in grey and leaves the border in one piece. The blue one costs 9 more reads.
3. A line a pixel wide spoils a large tag and not a small one. That is why the tag was read on the climb, from about 6 m up, and not at the 5 m the bucket is carried at; it is also why the first read in November was at 64 px across.
4. The bucket is the smaller second effect November suspected: about 2 s without a read on arriving beside the tag. On the committed rule it did not matter in these flights, because the fixes had agreed before it.

## What was changed

- `axis_bars: false`, a scenario key: that run's world is built without the three bars. The base world is as it was, and so is every scenario that does not ask. `recovery/marker_homing` asks, and no other scenario does.
- `save_frames`, a scenario key, and `sim/frame_saver.py`, which the runner starts beside a flight that asks. No committed scenario asks.
- `sim/marker_frames.py`, the offline reads.
- Not changed: the homing rule, the detector, `home_marker.py`, any tuned value.

## What it shows and does not

- Shown: the cause of the missing reads in the sim, on saved frames and in flight; marker homing on the committed rule with the coordinates 1.2 to 1.5 m off in four directions; keyframe homing without the bars.
- Not shown: more than one seed; wind; any of it on real ground with a real camera. A real field has no axis bars, but it has lines of its own (paint, tape, a strap across the tag), and what a thin bright line across the border does to a large tag is the same there.
- Not done: the committed file `recovery/marker_homing` was not flown as a file of its own. Flight 2 flew it with the `save_frames` line added, which starts the saver and changes nothing else.
- Not done: the two November attempts to save frames were not rerun to learn why they saved none. That grabber counted its time on the wall clock from when it was started; this one counts in the frames' own stamps and is started by the runner.
- Not done: `keyframe_homing` is committed as it was, with the bars. docs/results/2026-11-24-visual-homing.md and docs/build/notes/REC-7b.md still say the cause was not established, and REC-7b's status in the ledger is as it was.
