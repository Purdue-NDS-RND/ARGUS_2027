# The ground station (PLT-14)

The ground laptop does four things in a slot: it shows the aircraft (QGroundControl), keeps the clock (the slot clock), brings the attempt's bundle down after the landing, and lets a person read the judges' list before it is handed in. Everything here runs on the club's Jazzy laptops through the repository's own Humble container, so that every laptop runs the same thing:

```bash
sim/run_sim.sh --build                                   # once per laptop: makes the image argus-sim:humble
tools/ground_station.sh <a tool of tools/> [arguments]   # runs it in that image, in this checkout, as you
tools/ground_station.sh ros2 bag info attempts/<attempt>/bag
```

The Python tools have no ROS in them and also run on the laptop itself (`python3 tools/<tool>`); the container is the way that does not depend on the laptop. One tool is always run on the laptop itself, by the same command: `attempt_download.py` needs ssh, rsync and your own keys, and the image has no ssh and no rsync. None of this has been run on a club laptop or against the aircraft yet.

## QGroundControl

QGroundControl runs on the laptop itself, not in the container.

- **Link:** the telemetry radio's serial port, at the radio's rate. Turn off QGroundControl's automatic connection to anything else (UDP, other serial devices): one link, the radio.
- **It is the ground station the flight controller listens for.** QGroundControl's MAVLink system ID stays 255. With the 2027 baseline, when its heartbeat stops for 5 s the aircraft returns to the takeoff point (`FS_GCS_ENABLE`), unless a person is flying it. Do not close QGroundControl, unplug the radio or put the laptop to sleep while the aircraft is armed.
- **During an autonomous flight it is a display.** No mode button, no "pause", no "go to", no arming from it: the flight controller logs every command with its sender, the post-flight audit finds it, and the autonomy bonus is lost (`tools/post_flight.py`).
- **Before the flight:** the fence drawn on the map is the day's (`field/<name>/fence.plan` is the file to compare with); the parameters are saved to a file for the preflight's `--param-dump`.
- **What to watch:** the mode, the battery, the messages. The stack's own lines arrive as status text: `LOC list: <n> markers` (and which digits are guesses, not read) during a survey; the preflight's and the missions' lines are in the launch's own terminal on the aircraft.
- **Radio frequencies and powers** allowed at the competition are organiser question 22: the radios are the current ones until that is answered.

## The slot clock

```bash
tools/ground_station.sh slot_clock.py start --slot 2
tools/ground_station.sh slot_clock.py show --watch
```

The line it prints is where the team is in its slot and how long until the localisation list is due. `start` prints the command that gives the aircraft the same start time.

## After the landing: the bundle

On the aircraft the attempt's folder is made by `tools/bundle_attempt.py` (the checklist's "After each flight"). From the laptop:

```bash
tools/ground_station.sh attempt_download.py pilot@aircraft --list
tools/ground_station.sh attempt_download.py pilot@aircraft <attempt> --list-first
```

The download runs on the laptop itself (python3, ssh and rsync must be installed there), with the keys and known hosts of whoever runs it. It never answers a prompt: before the first slot, run `ssh pilot@aircraft true` once by hand, accept the aircraft's host key, and make sure the key needs no passphrase typed (an agent, or a key of its own).

`--list-first` brings `judges_list.csv` before the gigabytes of frames and says where it is. The rest follows, and every file is checked against the bundle's manifest: `DOWNLOADED AND VERIFIED`, or what is not whole. A copy that stops is taken up again by the same command. Nothing on the aircraft is changed.

## The judges' list

```bash
tools/ground_station.sh judges_list_view.py attempts/<attempt>/judges_list.csv --site field/<name>/site.yaml --map list.html
```

It prints the list by ID with each marker's distance and bearing from the takeoff point, and says what is wrong with it: a row that is not the format, an ID twice, a marker outside the survey area, two IDs on one spot. `list.html` is one page with the area and the markers drawn on it: open it in the browser and hold it against what the team saw on the field. Every marker the drone confirmed has a row. A digit it could not read is a guess: the CSV cannot say so. The survey's last status text names the guessed digits ("LOC list: 10 markers, guessed 6 9"), and `judges_list.png` and `judges_list.kml` mark them; those two are in `judges_list_dir` on the aircraft and are not in the attempt's bundle, so copy them by hand. Look at the guesses first, and put in the right digit if somebody knows it. Leave a doubtful row in: we take a marker left off the list to cost a full point, the same as one with its ID and place both wrong, and a guess at the right place costs half (`sim/judge/README.md` has the readings this rests on). Changing the list by hand is the lead's call.

Then `tools/post_flight.py attempts/<attempt>` for the report and the autonomy audit.
