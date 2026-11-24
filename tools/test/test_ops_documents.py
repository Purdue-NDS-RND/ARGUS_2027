"""OPS-09: the SOP, emergency procedures and checklists, written from the code (tools/ops_documents.py). No ROS."""

import dataclasses
import re
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
REPO = TOOLS.parent
sys.path.insert(0, str(TOOLS))

import ops_documents as od  # noqa: E402
from drone_mission_core import actuation_lock  # noqa: E402  (on the path through ops_documents)
from drone_utils import preflight  # noqa: E402

DOCS = REPO / "docs" / "ops"
NAMES = ("sop.md", "emergency_procedures.md", "checklists.md")


def test_the_committed_documents_are_what_the_tool_writes_now(capsys):
    """The point of the row: a limit changed in the preflight, or a failsafe in the baseline, fails this until the documents are written again."""
    assert od.main(["--check"]) == 0
    assert capsys.readouterr().out.strip() == "documents: as generated"
    made = od.documents()
    assert set(made) == set(NAMES) and all((DOCS / name).read_text() == made[name] and made[name].startswith(od.HEADER) for name in NAMES)


def test_every_preflight_check_is_a_line_of_the_checklist_with_its_own_limit_and_remedy():
    text = od.checklists()
    position = 0
    for name, (meaning, remedy) in preflight.guide().items():
        line = f"- [ ] **{name}**: {meaning}"
        assert line in text and f"  - NO-GO: {remedy}" in text
        assert text.index(line) > position  # in the preflight's own order
        position = text.index(line)
    limits = preflight.Limits()
    assert f"HDOP {limits.max_hdop:g} or less, {limits.min_satellites} satellites or more" in text and f"{limits.min_cell_v:g} V a cell or more, resting, on a {limits.cells}-cell pack" in text
    assert set(preflight.GUIDE) == set(preflight.CHECKS) and all(len(entry) == 2 and all(entry) for entry in preflight.GUIDE.values())
    # Every limit the preflight has is in a line: none can be tuned without the checklist changing (the spec audit: the 100 ms step limit was in no line).
    meanings = " ".join(entry[0] for entry in preflight.GUIDE.values())
    for name in (field.name for field in dataclasses.fields(preflight.Limits)):
        assert "{" + name + ":" in meanings or "{" + name + "}" in meanings, name
    assert f"none over {limits.max_timesync_step_ms:g} ms" in text and "With none named, nothing is compared and the line is GO" in text
    # The SOP names the same checks in the same order.
    assert ", ".join(f"`{name}`" for name in preflight.CHECKS) in od.sop(od.baseline())


def test_a_limit_changed_in_the_preflight_changes_the_checklist_and_fails_the_check(monkeypatch, tmp_path, capsys):
    stricter = od.checklists(preflight.Limits(min_cell_v=4.0, max_hdop=1.2))
    assert "4 V a cell or more" in stricter and "HDOP 1.2 or less" in stricter and stricter != od.checklists()
    monkeypatch.setitem(preflight.GUIDE, "battery", ("{min_cell_v:g} V a cell or more, measured under load.", "Change the pack."))
    assert od.main(["--check"]) == 1
    out = capsys.readouterr().out
    assert "checklists.md: not what tools/ops_documents.py writes now" in out and out.strip().splitlines()[-1] == "documents: DRIFTED"
    # Written somewhere else, the three files appear, and the check there then passes.
    assert od.main(["--out", str(tmp_path)]) == 0 and sorted(path.name for path in tmp_path.iterdir()) == sorted(NAMES)
    assert od.main(["--check", "--out", str(tmp_path)]) == 0


def test_what_the_aircraft_does_by_itself_is_read_from_the_baselines_values():
    params = od.baseline()
    rows = {row["what"]: row for row in od.failsafes(params)}
    assert list(rows) == ["Fence breached", "Battery low", "Battery critical", "Transmitter lost", "Ground station lost", "Position estimate lost (EKF)"]
    # The baseline as committed (PLT-08), and as its sim flights showed: home on a low battery, a silent receiver or a lost ground station; down on a critical battery.
    assert "RTL" in rows["Battery low"]["does"] and "lands where it is" == rows["Battery critical"]["does"] and "RTL" in rows["Transmitter lost"]["does"] and "RTL" in rows["Ground station lost"]["does"]
    assert rows["Position estimate lost (EKF)"]["does"] == "lands where it is" and "RTL" in rows["Fence breached"]["does"]
    assert "under 21 V (3.50 V a cell) for 10 s" == rows["Battery low"]["when"] and "no heartbeat from it for 5 s" == rows["Ground station lost"]["when"]
    assert rows["Battery critical"]["when"] == "under 19.8 V (3.30 V a cell) for 10 s"  # ArduPilot's timer is for both levels
    assert rows["Fence breached"]["when"] == "outside the polygon or above 120 m"
    text = od.emergency_procedures(params)
    for row in rows.values():
        assert f"| {row['what']} | {row['when']} | {od._does(row)} | `{row['params']}` |" in text
    # A baseline that changes an action changes the table AND the row that says what the people do about it (the spec audit).
    landing = od.emergency_procedures({**params, "FS_GCS_ENABLE": 5.0})
    assert "| Ground station lost | no heartbeat from it for 5 s | lands where it is; not while" in landing
    assert "| Ground station lost (the aircraft lands where it is; not while" in landing and "Ground station lost (the aircraft returns" not in landing
    braking = od.emergency_procedures({**params, "FENCE_ACTION": 4.0})
    assert "| Fence breached (the aircraft brakes, or lands) |" in braking and "(RTL), or lands) | Watches" not in braking
    for name in ("Fence breached", "Ground station lost", "Transmitter lost", "Battery low", "Position estimate lost (EKF)"):
        assert f"| {name.replace(' (EKF)', '')} (the aircraft {od._does(rows[name])})" in text, name


def test_when_a_failsafe_does_not_act_is_read_from_the_baselines_options():
    """The spec audit: the baseline's FS_OPTIONS says a lost ground station does nothing while the safety pilot is flying; the document said "coming home by itself"."""
    params = od.baseline()
    assert int(params["FS_OPTIONS"]) == 16
    assert od.failsafe_exceptions(params) == {"Ground station lost": "not while a person is flying it in LOITER, ALT_HOLD, STABILIZE or another pilot mode"}
    rows = {row["what"]: row for row in od.failsafes(params)}
    assert rows["Ground station lost"]["params"] == "FS_GCS_ENABLE, FS_OPTIONS" and rows["Transmitter lost"]["unless"] == ""
    assert "returns to the takeoff point (RTL); not while a person is flying it" in od.sop(params)
    assert od.failsafe_exceptions({"FS_OPTIONS": 0.0}) == {}
    guided = od.failsafe_exceptions({"FS_OPTIONS": 4.0 + 8.0})
    assert guided["Transmitter lost"] == "not in GUIDED (the mission stack's mode); a landing already under way goes on" and guided["Battery low"] == "a landing already under way goes on"
    assert od.failsafe_exceptions({"FS_OPTIONS": 3.0}) == {"Transmitter lost": "not in AUTO", "Ground station lost": "not in AUTO"}
    with pytest.raises(od.DocumentError, match="FS_OPTIONS is 64"):
        od.failsafe_exceptions({"FS_OPTIONS": 64.0})
    # The fence's trigger is its type's, and a baseline with the fence off writes no procedures.
    assert od.fence_trigger({**params, "FENCE_TYPE": 7.0, "FENCE_RADIUS": 300.0}) == "outside the polygon or over 300 m from home or above 120 m"
    assert od.fence_trigger({**params, "FENCE_TYPE": 4.0}) == "outside the polygon"
    with pytest.raises(od.DocumentError, match="FENCE_ENABLE is not 1"):
        od.fence_trigger({**params, "FENCE_ENABLE": 0.0})
    with pytest.raises(od.DocumentError, match="FENCE_TYPE is 0"):
        od.fence_trigger({**params, "FENCE_TYPE": 0.0})


def test_a_baseline_the_tool_has_no_words_for_is_refused_and_a_failsafe_may_never_release_the_payload():
    params = od.baseline()
    with pytest.raises(od.DocumentError, match="FS_THR_ENABLE is 2, which this tool has no words for"):
        od.failsafes({**params, "FS_THR_ENABLE": 2.0})
    missing = dict(params)
    del missing["BATT_FS_LOW_ACT"]
    with pytest.raises(od.DocumentError, match="the baseline has no BATT_FS_LOW_ACT"):
        od.failsafes(missing)
    with pytest.raises(od.DocumentError, match="a failsafe would release the gripper"):
        od.emergency_procedures({**params, "FS_OPTIONS": 48.0})
    assert "`FS_OPTIONS` bit 5 is clear" in od.emergency_procedures(params)


def test_what_the_documents_name_is_in_the_repo():
    """Every tool, script and document a procedure sends a person to, and the stack's own names."""
    made = od.documents()
    named = set()
    for text in made.values():
        named |= set(re.findall(r"(?<![A-Za-z0-9_/>-])((?:tools|platform|sim|docs|src)/[A-Za-z0-9_./-]+\.(?:py|sh|md|param|yaml))", text))
        named |= {f"docs/ops/{name}" for name in re.findall(r"`([a-z_]+\.md)`", text)}
    assert len(named) >= 14
    for path in sorted(named):
        assert (REPO / path).is_file(), path
    emergency = made["emergency_procedures.md"]
    assert ", ".join(actuation_lock.RELEASE_STATES) in emergency
    takeover = (REPO / "src/drone_mission_core/drone_mission_core/takeover.py").read_text()
    assert "rearm_autonomy" in takeover and "/mission_executor/rearm_autonomy std_srvs/srv/Trigger" in emergency
    # The failure policies are the executor's two, by their own names.
    api = (REPO / "src/drone_mission_core/drone_mission_core/mission_api.py").read_text()
    for policy in re.findall(r"`((?:abort_and|continue)_[a-z_]+)`", emergency):
        assert f'"{policy}"' in api, policy
    assert emergency.count("`abort_and_rtl`") == 2 and emergency.count("`continue_to_next`") == 2
    # Every option a command line of the documents uses is one its tool takes.
    for tool, options in (("tools/field_setup.py", ["--for-flight"]), ("sim/fence_upload.py", ["--site", "--url"]), ("tools/dataflash_pull.py", ["--fc-url", "--out"]),
                          ("tools/bundle_attempt.py", ["--slot", "--mission", "--from-run"]), ("tools/freeze_check.py", ["--worktree"]), ("tools/slot_clock.py", ["--slot", "--watch"]),
                          ("tools/go.py", ["--profile", "--sequence", "--params", "--camera", "--param-dump", "--clock-source", "--record", "--override"])):  # fmt: skip
        source = (REPO / tool).read_text()
        for option in options:
            assert f'"{option}"' in source, (tool, option)
            assert any(option in text and tool.split("/")[-1] in text for text in made.values()), (tool, option)
    # What the documents say a command prints is what it prints.
    for tool, words in (("tools/freeze_check.py", "FREEZE HOLDS"), ("tools/bundle_attempt.py", '"COMPLETE"'), ("tools/post_flight.py", "NO HUMAN INPUT FOUND"), ("tools/field_setup.py", "summary.txt"),
                        ("platform/jetson/lib.sh", "CHECKLIST: $ok of $# ok")):  # fmt: skip
        assert words in (REPO / tool).read_text(), (tool, words)
    assert "`CHECKLIST: 3 of 3 ok`" in made["checklists.md"] and 'STEPS=(clone at_tag build)' in (REPO / "platform/jetson/fallback.sh").read_text()
    # The statements about the stack are the code's own (the spec audit found four that were not).
    recovery = " ".join((REPO / "src/drone_mission_demo/drone_mission_demo/missions/package_recovery_mission.py").read_text().split())
    assert "RTL while the gripper has never closed and the vehicle has a position to fly home on, LAND from the first close for the rest of the mission and whenever there is no pose, no GPS fix or GPS is not trusted" in recovery
    assert "RTL while the gripper has never closed and there is a position to fly home on; a landing from the first close on, and whenever there is no pose, no GPS fix or GPS is not trusted" in emergency
    executor = (REPO / "src/drone_mission_core/drone_mission_core/mission_executor.py").read_text()
    assert 'get_parameter("abort_rtl_mode")' in executor and "`abort_rtl_mode`" in emergency
    assert "with `continue_to_next` the executor flies the sequence's next mission" in emergency and "failure_policy: continue_to_next" in (REPO / "src/drone_mission_demo/config/sequences/package_delivery_live.yaml").read_text()
    limits_doc = (REPO / "src/drone_mission_core/drone_mission_core/safety_limits.py").read_text()
    assert "The June 2026 missions" in limits_doc and "do not import this module" in limits_doc and "The drop and the delivery, 2026's and 2027's, do not read the flight boundary" in emergency
    # The margin the document quotes is the one every 2027 mission module uses (two of them keep their own constant).
    for module in ("gps_route.py", "recovery_flight.py", "safety_limits.py"):
        source = (REPO / "src/drone_mission_core/drone_mission_core" / module).read_text()
        assert float(re.search(r"^GEOFENCE_MARGIN_M = ([0-9.]+)", source, re.M).group(1)) == od.safety_limits.GEOFENCE_MARGIN_M, module
    assert "each behind its flag" not in emergency and "ends by its failure policy (home)" not in emergency
    assert "adds `--engine <file>`: without it the `engine` check compares nothing" in made["sop.md"] and "no engine was named" in (REPO / "src/drone_utils/drone_utils/preflight.py").read_text()
    # The flags the procedures speak of are declared in the shipped sequences.
    sequence = (REPO / "src/drone_mission_demo/config/sequences/package_delivery_live.yaml").read_text()
    assert "takeover_latch: false" in sequence and "actuation_lock: false" in sequence
    for profile in re.findall(r"profile `([a-z0-9_]+)`", made["sop.md"]):
        assert (REPO / "profiles" / f"{profile}.yaml").is_file(), profile


def rows_of(text):
    """The emergency table: {situation: (safety pilot, operator, spotter)}."""
    table = text[text.index("| Situation |") : text.index("After any of these")]
    cells = [[cell.strip() for cell in line.strip("|").split(" | ")] for line in table.splitlines() if line.startswith("| ")][2:]
    assert all(len(row) == 4 for row in cells)
    return {row[0]: tuple(row[1:]) for row in cells}


def row(rows, start):
    (found,) = [cells for situation, cells in rows.items() if situation.startswith(start)]
    return found


def test_with_the_latch_off_the_operator_stops_the_launch_at_every_takeover_and_every_failsafe():
    """The landing review: "any mode switch takes the aircraft from the stack" is false with takeover_latch off, the default.

    What the missions still do then: src/drone_mission_demo/test/test_after_a_takeover.py.
    """
    text = od.emergency_procedures(od.baseline())
    rows = rows_of(text)
    for start in ("The aircraft does something nobody expects", "It heads for the boundary", "Fence breached", "Ground station lost", "Transmitter lost", "Battery low", "Position estimate lost",
                  "The companion computer, MAVROS or the executor stops", "A person or a vehicle", "Payload or bucket hung up"):  # fmt: skip
        assert "stops the launch at once" in row(rows, start)[1].lower(), start
    # Every failsafe the flight controller has is one of those rows: a new one must get its own.
    assert {name["what"] for name in od.failsafes(od.baseline())} == {"Fence breached", "Battery low", "Battery critical", "Transmitter lost", "Ground station lost", "Position estimate lost (EKF)"}
    assert "at every takeover (the pilot switches first) and every failsafe, without waiting to be asked: until then" in text and "can ask for a mode over the pilot's" in text
    # The stack may still be about to launch: the take-off service asks for GUIDED, arms and takes off on its own timer.
    takeoff = (REPO / "src/drone_utils/drone_utils/simple_takeoff_service.py").read_text()
    assert "self._request_arm(True)" in takeoff and "a take-off still pending arms and launches by itself: nobody walks up to the aircraft" in text
    # The safety pilot looks at no screen in flight (the SOP): with a dead terminal somebody else reads the mode.
    assert "the operator calls every mode change" in text and "Looks at a screen in flight" in od.sop(od.baseline())
    assert "on the safety pilot's word |" not in text and "takes the aircraft from the stack" not in text
    # How the operator knows the latch is on is what go prints.
    assert "`mission flags:`" in text and "; mission flags: {" in (REPO / "tools/go.py").read_text()


def test_a_release_is_still_possible_until_the_launch_is_stopped():
    note = od.gripper_note(od.baseline())
    assert "until the launch is stopped" in note and "can still command a release" in note and "comes down with the aircraft" not in note


def test_modes_are_named_by_what_they_do_with_the_2026_switch_read_from_its_parameter_file():
    settings = preflight.read_param_file(REPO / "platform/fcu/comp_2026.param")
    assert od.switch_modes(settings) == ["STABILIZE", "POSHOLD", "RTL"]
    with pytest.raises(od.DocumentError, match="FLTMODE1 is 99"):
        od.switch_modes({**settings, "FLTMODE1": 99.0})
    # The 2027 baseline does not set the switch: the documents must not say what is on it.
    assert not [name for name in od.baseline() if re.fullmatch(r"FLTMODE\d", name)]
    rows = rows_of(od.emergency_procedures(od.baseline()))
    first, estimate = row(rows, "The aircraft does something nobody expects")[0], row(rows, "Position estimate lost")[0]
    assert "holds position and height" in first and "POSHOLD on the April 2026 switch" in first and "LOITER" not in first
    assert "needs no position estimate" in estimate and "STABILIZE on the April 2026 switch" in estimate and "ALT_HOLD" not in estimate
    # A procedure that names a mode the 2026 switch did not have is not written.
    with pytest.raises(od.DocumentError, match="POSHOLD is not on"):
        od.emergency_procedures(od.baseline(), {**settings, "FLTMODE4": 0.0, "FLTMODE5": 0.0})
    start = od.checklists().split("## Before each flight: by hand")[0]
    assert "read out position by position" in start and "written on the day's sheet" in start
    # Nobody walks out to an aircraft whose stack is still running: the take-off service arms it by itself.
    assert "Disarmed, props stopped, the launch stopped, before anybody walks out" in od.checklists()


def test_the_drop_and_the_delivery_do_not_read_the_flight_boundary():
    missions = REPO / "src/drone_mission_demo/drone_mission_demo/missions"
    readers = {path.name for path in missions.glob("*.py") if '"flight_boundary"' in path.read_text()}
    assert readers == {"gps_route_2027.py", "search_pattern_mission.py", "package_recovery_mission.py"}
    text = od.emergency_procedures(od.baseline())
    assert "do not read the flight boundary: only the flight controller's fence holds them" in text
    assert "The survey and the recovery keep that margin themselves" in text and "the 2027 route code only for the points it adds or reorders, the 2026 route not at all" in text


def test_the_companion_stopping_in_flight_has_a_row_and_it_is_the_flight_controllers_readme():
    rows = rows_of(od.emergency_procedures(od.baseline()))
    (situation,) = [name for name in rows if name.startswith("The companion computer, MAVROS or the executor stops")]
    pilot, _operator, _spotter = rows[situation]
    readme = " ".join((REPO / "platform/fcu/README.md").read_text().split())
    assert "It is not part of the baseline file" in readme and "without the watchdog" in situation.lower() and "GUIDED" in situation and "no failsafe acts on the loss" in situation
    assert "(the companion computer is not the ground station)" in readme
    assert "see LOITER within two seconds" in readme and "LOITER within two seconds" in situation
    assert "or is taking off" in readme and "time on the ground, are left alone" in readme and "not in a take-off or on the ground" in situation
    assert "with the throttle stick at its middle" in readme 
    assert "in LOITER a low stick brings it down" in pilot and "a stick resting low brings the vehicle down" in readme  # the watchdog's LOITER comes with no switch by the pilot
    # The stick is every takeover's, not this row's alone: in STABILIZE it is the thrust itself.
    preface = od.emergency_procedures(od.baseline()).split("## What the people do")[1].split("| Situation |")[0]
    assert "Before any switch the throttle stick is at its middle" in preface and "move it to RTL, count one, and move it back; the operator then calls the mode" in preface and "Never go through STABILIZE" in preface


def test_each_document_has_its_parts():
    made = od.documents()
    for heading in ("## Who", "## At the field, once", "## Each flight", "## Between flights", "## What the aircraft will do by itself"):
        assert heading in made["sop.md"]
    for heading in ("## What the aircraft does by itself", "## What the people do", "## Taking over, and giving back"):
        assert heading in made["emergency_procedures.md"]
    for heading in ("## Start of the day", "## Before each flight: by hand", "## Before each flight: the preflight", "## After each flight"):
        assert heading in made["checklists.md"]
    assert made["checklists.md"].count("- [ ]") >= 7 + 5 + len(preflight.CHECKS) + 6
    assert made["emergency_procedures.md"].count("\n| ") >= 6 + 11
