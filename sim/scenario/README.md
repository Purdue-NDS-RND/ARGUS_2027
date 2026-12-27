# Scenarios

A scenario is one sim test case: a YAML in `sim/scenarios/<mission>/`. The builder turns it into a run folder that holds everything the run needs.

```bash
python3 sim/scenario/build.py sim/scenarios/delivery/baseline.yaml            # flags off: the 2026 behaviour
python3 sim/scenario/build.py sim/scenarios/delivery/clutter.yaml --seed 7 --variant on
RUN_DIR=sim/.state/runs/delivery-clutter-s7-on HEADLESS=1 sim/run_sim.sh      # start its world at its site
```

## A scenario file

| Key | Meaning |
| --- | --- |
| `mission` | Which judge scores it (`sim/judge`); also the folder it lives in |
| `site` | A site in `sim/sites/` |
| `seed` | Default seed for random placement and coordinate error (`--seed` overrides) |
| `timeout_s` | Sim seconds the flight may take |
| `sequence`, `params` | The shipped sequence and params files to fly (`src/drone_mission_demo/config/`). Required unless the scenario has a `driver` |
| `launch` | Launch file; default `<sequence name>.launch.py`, else `multi_mission_demo.launch.py` |
| `config` | Overrides per mission name in the sequence. The setting must exist in the shipped file |
| `targets` | `<mission name>: <object name>`: that mission's `target_latitude` and `target_longitude` are set to the object's position |
| `payload`, `bucket` | The object the mission carries, and the object recovery must bring back. Only these are the judge's payload and bucket; other packages and buckets are just on the field |
| `coordinate_error` | Error added to those coordinates: `{east_m, north_m}`, `{radius_m}` (random bearing) or `{max_radius_m}` (random within the circle) |
| `flags`, `node_flags` | Mission flags and `<node>: {<flag>: value}` flags, applied only with `--variant on` |
| `sim_time` | `true`: with `--variant on` the sim runs on Gazebo's clock (`/clock`, every node on sim time, MAVROS time sync) and the run must pass `sim/time_check.py`. Default `false`: wall time, as in 2026 |
| `objects` | The things on the field (below) |
| `waypoints` | `{mission: <name>, points: [{name, east_m, north_m, height_m}]}`: written as that mission's waypoint file |
| `wind` | `{level: calm, moderate or strong}`, with `direction_deg` and optional numbers; passed to the runner |
| `gps_events` | GPS faults, each at `at_s` seconds after arming (sim time): `{at_s, kind: glitch, north_m, east_m, up_m, for_s}`, `{kind: noise, amplitude_m, for_s}`, `{kind: satellites, count, for_s}`, `{kind: jam, for_s}`, `{kind: dropout, for_s}`, `{kind: clear}`; and two that are not GPS faults, `{kind: rangefinder, scale, for_s}` and `{kind: mode, mode}` (with `after_climb_m`, `at_s` counts from that climb). `sim/inject.py` makes them during the flight; see "GPS faults" in `sim/README.md` |
| `sun` | `{elevation_deg, azimuth_deg}`; left out, the world keeps the 2026 sim's light |
| `sensor_profile` | Camera and vehicle variant: `delivery` (the default), `survey`, `still4k` (headless only) or `flow`; see "Sensors" in `sim/README.md` |
| `sensor_check` | `true`: `sim/sensor_check.py` runs beside the flight, which must pass it (camera frame rate, rangefinder against the true height) |
| `truth_poses` | `true`: true poses of the vehicle and the objects go out on `/sim/truth/poses` during the flight |
| `axis_bars` | `false`: this run's world is without the base world's three axis bars at the origin (the blue one stands 10 m up from whatever lies at the takeoff point). Default `true`: the base world as it is |
| `save_frames` | `{after_log, wait_s, seconds, elsewhere_every_s}`: `sim/frame_saver.py` saves every camera frame of the stretch that opens `wait_s` after the mission's log says `after_log` and lasts `seconds`, counted in the frames' own stamps, into the run folder's `frames/`. A diagnostic; the pictures are never committed |
| `sitl_params` | Extra SITL parameters for the run |
| `judge` | Settings for the judge |
| `driver` | `{tool: fence_check, speed_mps, height_m}`: a tool flies the vehicle in place of a mission launch. Such a scenario has no `sequence`, `params`, `config`, `targets`, `flags` or `waypoints` |
| `list_file` | Localisation: the file the mission writes its judges' list to. The runner notes each rewrite and keeps the copy as it stood when the flight ended |

Objects have a `name`, a `kind` and a place: `at: {east_m, north_m}`, `at: {random: {area, min_separation_m, margin_m}}` (area is `survey_area`, `flight_boundary` or `{east_m: [a, b], north_m: [c, d]}`), or `on_top_of: <object>`. `heading_deg` is a compass heading.

| Kind | Settings | Model |
| --- | --- | --- |
| `bullseye` | `size_m` 5.0, `rings` 8 | The 2026 red and white target |
| `marker` | `digit` 0 to 9, `size_m` 0.6; no digit makes a 1.2 m boundary marker | Black and white X, the digit in the right-hand white triangle, underlined |
| `x_mat` | `size_m` 5.0, `arm_width_m` 0.5 | Green X on a white mat |
| `bucket` | `mass_kg` 1.5, `diameter_m` 0.19, `height_m` 0.20 | Dynamic, with an upright handle |
| `payload` | `mass_kg` 0.5, `size_m` [x, y, z] | Dynamic box |

The models are built by `src/drone_utils/drone_utils/sdf_objects.py`.

## A run folder

`world.sdf` (the site world with every object embedded, so nothing is spawned at run time), `bridge.yaml`, `sitl.parm`, `sequence.yaml`, `params.yaml`, `waypoints.yaml` when the scenario has a route, `truth.json` and `judge.yaml` for the judge (`sim/judge/README.md`), and `scenario.json` for the runner: launch file and arguments, timeout, wind, GPS events, expected missions.

## Rules the builder enforces

- **Flags stay off in shipped files.** `--variant off` leaves every flag false; the generated sequence is then the shipped one plus the target coordinates. `--variant on` sets the scenario's flags, only in the copies under the run folder.
- **A flag must be declared.** A mission flag has to be listed under `features:` in the shipped sequence, and a node flag under that node's `ros__parameters.features` in the shipped params file, or the build fails.
- **No silent typos.** An unknown scenario key, object setting, config setting, judge setting, site, sequence or wind level fails the build with a message naming it.
- **Everything is inside the fence.** An object or waypoint outside the site's flight boundary fails the build.
- **The same seed gives the same world.**
