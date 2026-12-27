"""--estimator sim|ekf3: the builder, the runner, the reports and the gate check.

The default ("sim") is what the sim has always flown on: ArduPilot's own SITL default, with nothing written. Every
shipped scenario's sitl.parm, built with the option absent, is held to the bytes it had before the option existed:
their SHA-256 digests, taken from the builder at the commit before this one, are in sitl_parm_before_estimator.json.
A scenario whose own parameters are changed on purpose has its line there changed with it:
    sha256sum <run folder>/sitl.parm
"""

import hashlib
import json
import subprocess
import sys
from pathlib import Path

import pytest

SIM = Path(__file__).resolve().parents[1]
ROOT = SIM.parent
sys.path[:0] = [str(SIM), str(SIM / "runner"), str(SIM / "test")]

import ekf_log  # noqa: E402
import gate  # noqa: E402
import result  # noqa: E402
import test_ekf_log as log_test  # noqa: E402
import test_gates as gates_test  # noqa: E402
import test_runner as runner_test  # noqa: E402
from scenario import BuildError, build_run  # noqa: E402
from scenario import build as build_module  # noqa: E402

SCENARIOS = SIM / "scenarios"
SHIPPED = sorted(SCENARIOS.glob("*/*.yaml"))
BEFORE = json.loads((Path(__file__).resolve().parent / "sitl_parm_before_estimator.json").read_text())
DELIVERY = SCENARIOS / "delivery" / "baseline.yaml"
RECOVERY = SCENARIOS / "recovery" / "gate_pickup.yaml"


# --- the builder ---------------------------------------------------------------------


@pytest.mark.parametrize("path", SHIPPED, ids=lambda p: f"{p.parent.name}/{p.stem}")
@pytest.mark.parametrize("variant", ["off", "on"])
def test_sitl_parm_is_byte_identical_when_the_option_is_absent(path, variant, tmp_path):
    absent = (build_run(path, tmp_path / "absent", variant=variant) / "sitl.parm").read_bytes()
    assert b"AHRS_EKF_TYPE" not in absent
    assert (build_run(path, tmp_path / "sim", variant=variant, estimator="sim") / "sitl.parm").read_bytes() == absent  # naming the default writes nothing either
    key = f"{path.parent.name}/{path.stem} {variant}"
    if key in BEFORE:  # a scenario added since has no bytes from before to hold it to
        assert hashlib.sha256(absent).hexdigest() == BEFORE[key], f"{key}: sitl.parm is not what it was before --estimator existed"


def test_the_bytes_from_before_cover_the_gate_scenarios():
    for name in ("G0", "G1", "G2", "G3", "G4", "G5", "G6"):
        for flight in gate.flights(name):
            key = f"{flight['scenario'].parent.name}/{flight['scenario'].stem} {flight['variant']}"
            assert key in BEFORE, key


def test_the_command_line_without_the_option_builds_the_same_bytes(tmp_path):
    assert build_module.main([str(DELIVERY), "--out", str(tmp_path / "run")]) == 0
    assert (tmp_path / "run" / "sitl.parm").read_bytes() == b"SIM_TERRAIN 0\n"
    assert json.loads((tmp_path / "run" / "scenario.json").read_text())["estimator"] == "sim"


# What --estimator ekf3 appends to sitl.parm, by vehicle. The recovery vehicle's source set 2 takes its velocity from
# optical flow, and EKF3's arming check wants the flow sensor enabled for that: FLOW_TYPE, at the aircraft's value.
EKF3_LINES = {"delivery": {"AHRS_EKF_TYPE": 3.0}, "recovery": {"FLOW_TYPE": 5.0, "AHRS_EKF_TYPE": 3.0}}
AIRCRAFT_RECOVERY = ROOT / "docs" / "fc" / "recovery.parm"


def parm_lines(path):
    return [tuple(line.split()) for line in Path(path).read_text().splitlines()]


@pytest.mark.parametrize("path, variant, vehicle", [(DELIVERY, "off", "delivery"), (RECOVERY, "on", "recovery")], ids=["delivery", "recovery"])
def test_ekf3_adds_its_lines_to_sitl_parm_and_changes_nothing_else_but_the_record(path, variant, vehicle, tmp_path):
    plain = build_run(path, tmp_path / "plain", variant=variant)
    ekf3 = build_run(path, tmp_path / "ekf3", variant=variant, estimator="ekf3")
    before, after = parm_lines(plain / "sitl.parm"), parm_lines(ekf3 / "sitl.parm")
    assert [line for line in after if line in before] == before  # every line the default has, with its value, in its order
    assert {name: float(value) for name, value in after if (name, value) not in before} == EKF3_LINES[vehicle]
    assert len(after) == len(before) + len(EKF3_LINES[vehicle]) and after[-1] == ("AHRS_EKF_TYPE", "3")
    assert json.loads((plain / "scenario.json").read_text())["estimator"] == "sim"
    assert json.loads((ekf3 / "scenario.json").read_text())["estimator"] == "ekf3"
    for file in sorted(plain.iterdir()):
        if file.name in ("sitl.parm", "scenario.json") or not file.is_file():
            continue
        assert (ekf3 / file.name).read_bytes().replace(str(ekf3).encode(), b"<run>") == file.read_bytes().replace(str(plain).encode(), b"<run>"), file.name
    one, other = (json.loads((folder / "scenario.json").read_text().replace(str(folder), "<run>")) for folder in (plain, ekf3))
    assert {key for key in one if one[key] != other[key]} == {"estimator"}


RECOVERY_FLIGHTS = sorted(path for path in SHIPPED if "sensor_profile: recovery" in path.read_text())


@pytest.mark.parametrize("path", RECOVERY_FLIGHTS, ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_a_recovery_vehicle_on_ekf3_gets_the_aircrafts_flow_type(path, tmp_path):
    """EK3_SRC2_VELXY 5 with FLOW_TYPE 0 is refused at arming on EKF3: "EK3 sources require OpticalFlow"."""
    aircraft = build_module.read_parm(AIRCRAFT_RECOVERY)
    ekf3 = dict(parm_lines(build_run(path, tmp_path / "ekf3", variant="on", estimator="ekf3") / "sitl.parm"))
    assert float(ekf3["EK3_SRC2_VELXY"]) == 5 and float(ekf3["FLOW_TYPE"]) == aircraft["FLOW_TYPE"] == 5
    # The default estimator makes no such check, and its file is the one it always was.
    assert "FLOW_TYPE" not in dict(parm_lines(build_run(path, tmp_path / "sim", variant="on") / "sitl.parm"))


def test_the_recovery_scenarios_are_found():
    names = {f"{path.parent.name}/{path.stem}" for path in RECOVERY_FLIGHTS}
    assert {"recovery/gate_pickup", "recovery/gate_pickup_detector", "recovery/gate_pickup_detector_narrow", "recovery/gps_step"} <= names


def test_a_vehicle_with_no_flow_source_gets_no_flow_sensor_on_ekf3(tmp_path):
    assert "sensor_profile: recovery" not in DELIVERY.read_text()
    assert "FLOW_TYPE" not in (build_run(DELIVERY, tmp_path / "run", estimator="ekf3") / "sitl.parm").read_text()


def test_the_sims_recovery_files_and_the_aircrafts_agree_on_every_ekf_source_and_flow_value_they_share():
    """On EKF3 the sim's recovery vehicle flies sim/params/recovery.parm and recovery_ekf3.parm; the aircraft, docs/fc/recovery.parm."""
    sim = {**build_module.read_parm(build_module.RECOVERY_PARM), **build_module.read_parm(build_module.RECOVERY_EKF3_PARM)}
    aircraft = build_module.read_parm(AIRCRAFT_RECOVERY)

    def sources_and_flow(params):
        return {name for name in params if name.startswith(("EK3_SRC", "FLOW_"))}

    shared = sources_and_flow(sim) & sources_and_flow(aircraft)
    assert shared == {"EK3_SRC_OPTIONS", "EK3_SRC2_POSXY", "EK3_SRC2_VELXY", "EK3_SRC2_POSZ", "EK3_SRC2_VELZ", "EK3_SRC2_YAW", "FLOW_TYPE"}
    for name in sorted(shared):
        assert sim[name] == aircraft[name], name
    # Neither file has a source or flow value the other lacks: on EKF3 the sim's profile is not short of the aircraft's.
    assert sources_and_flow(sim) == sources_and_flow(aircraft)
    # The EKF3 file is that one line, and the file every recovery flight gets has no flow sensor in it.
    assert build_module.read_parm(build_module.RECOVERY_EKF3_PARM) == {"FLOW_TYPE": 5.0}
    assert "FLOW_TYPE" not in build_module.read_parm(build_module.RECOVERY_PARM)


def test_no_optical_flow_is_sent_and_source_set_2_is_not_asked_for_on_ekf3(tmp_path):
    """FLOW_TYPE 5 only names where flow would come from. Nothing sends it, and nothing selects the set that would use it."""
    import yaml

    for name in ("gate_pickup", "gate_pickup_detector", "gate_pickup_detector_narrow", "gps_step"):
        run = build_run(SCENARIOS / "recovery" / f"{name}.yaml", tmp_path / name, variant="on", estimator="ekf3")
        params = yaml.safe_load((run / "params.yaml").read_text())
        flow = params["flow_odometry"]["ros__parameters"]
        assert flow["send_optical_flow"] is False and flow["features"]["flow_odometry"] is False, name
        sitl = dict(parm_lines(run / "sitl.parm"))
        assert float(sitl["EK3_SRC_OPTIONS"]) == 0, name  # EKF3 does not change source set by itself
        assert not any(key.startswith(("SIM_FLOW", "EK3_SRC1_")) for key in sitl), name  # no simulated flow sensor; set 1 is ArduPilot's own (GPS)


def test_ekf3_no_gps_noise_comes_with_it(tmp_path):
    text = (build_run(RECOVERY, tmp_path / "run", variant="on", estimator="ekf3") / "sitl.parm").read_text()
    assert "NOISE" not in text and "SIM_GPS" not in text


def test_the_command_line_takes_the_estimator(tmp_path):
    assert build_module.main([str(DELIVERY), "--out", str(tmp_path / "run"), "--estimator", "ekf3"]) == 0
    assert (tmp_path / "run" / "sitl.parm").read_text() == "SIM_TERRAIN 0\nAHRS_EKF_TYPE 3\n"
    with pytest.raises(SystemExit):
        build_module.main([str(DELIVERY), "--out", str(tmp_path / "other"), "--estimator", "ekf2"])
    assert not (tmp_path / "other").exists()


def test_an_estimator_nobody_knows_is_refused(tmp_path):
    with pytest.raises(BuildError, match="estimator"):
        build_run(DELIVERY, tmp_path / "run", estimator="ekf2")


def test_a_scenario_that_sets_the_estimator_itself_is_refused(tmp_path):
    """Otherwise scenario.json could say one estimator while sitl.parm flies another."""
    import yaml

    data = yaml.safe_load(DELIVERY.read_text())
    data["sitl_params"] = {"AHRS_EKF_TYPE": 3}
    path = tmp_path / "delivery" / "own.yaml"
    path.parent.mkdir()
    path.write_text(yaml.safe_dump(data))
    for estimator in ("sim", "ekf3"):
        with pytest.raises(BuildError, match="--estimator"):
            build_run(path, tmp_path / "run", estimator=estimator)


# --- a run's result and its report -----------------------------------------------------


def readback_file(run, asked, found):
    wanted = ekf_log.AHRS_EKF_TYPE_OF[asked]
    problem = "" if found == wanted else f"00000042.BIN says AHRS_EKF_TYPE {found} where estimator {asked} is {wanted}"
    report = {"asked": asked, "wanted_ahrs_ekf_type": wanted, "logs": ["00000042.BIN"], "ahrs_ekf_type": [found], "matches": found == wanted, "problem": problem, "offsets": [], "glitches": []}
    (run / ekf_log.READBACK_FILE).write_text(json.dumps(report))


def test_an_ekf3_flight_counts_only_when_its_log_says_ekf3(tmp_path):
    run = runner_test.make_run(tmp_path / "good", score=runner_test.SCORE, manifest={"estimator": "ekf3"})
    readback_file(run, "ekf3", 3)
    good = result.run_result(run)
    assert good["status"] == "OK" and good["estimator"] == "ekf3" and good["ekf_readback"]["ahrs_ekf_type"] == [3]
    assert "| Estimator | ekf3 (AHRS_EKF_TYPE 3 in 00000042.BIN) |" in result.render_report(good)

    run = runner_test.make_run(tmp_path / "wrong", score=runner_test.SCORE, manifest={"estimator": "ekf3"})
    readback_file(run, "ekf3", 10)
    wrong = result.run_result(run)
    assert wrong["status"] == "INVALID" and "AHRS_EKF_TYPE 10" in wrong["reason"]
    assert "NOT what was asked" in result.render_report(wrong)

    unread = result.run_result(runner_test.make_run(tmp_path / "unread", score=runner_test.SCORE, manifest={"estimator": "ekf3"}))
    assert unread["status"] == "INVALID" and "read back" in unread["reason"]


def test_a_failed_flight_is_not_an_ekf3_failure_unless_its_log_says_ekf3(tmp_path):
    for outcome, status in (("TIMEOUT", "TIMEOUT"), ("NEVER_ARMED", "NEVER_ARMED")):
        run = runner_test.make_run(tmp_path / f"{outcome}-good", outcome=outcome, score=runner_test.SCORE, manifest={"estimator": "ekf3"})
        readback_file(run, "ekf3", 3)
        assert result.run_result(run)["status"] == status
    run = runner_test.make_run(tmp_path / "timeout-wrong", outcome="TIMEOUT", score=runner_test.SCORE, manifest={"estimator": "ekf3"})
    readback_file(run, "ekf3", 10)
    assert result.run_result(run)["status"] == "INVALID"
    # A vehicle that never armed wrote no log: that is its result, not an unread estimator.
    never = result.run_result(runner_test.make_run(tmp_path / "never", outcome="NEVER_ARMED", manifest={"estimator": "ekf3"}))
    assert never["status"] == "NEVER_ARMED"


def test_a_flight_on_the_default_estimator_is_judged_as_before_and_says_which(tmp_path):
    old = result.run_result(runner_test.make_run(tmp_path / "old", score=runner_test.SCORE))  # a run folder from before the option
    assert old["status"] == "OK" and old["estimator"] == "sim" and old["ekf_readback"] is None
    assert "| Estimator | sim (not read back from a flight log) |" in result.render_report(old)
    run = runner_test.make_run(tmp_path / "new", score=runner_test.SCORE, manifest={"estimator": "sim"})
    readback_file(run, "sim", 10)
    new = result.run_result(run)
    assert new["status"] == "OK" and "| Estimator | sim (AHRS_EKF_TYPE 10 in 00000042.BIN) |" in result.render_report(new)
    assert {key: value for key, value in new.items() if key not in ("run_dir", "ekf_readback")} == {key: value for key, value in old.items() if key not in ("run_dir", "ekf_readback")}


def test_the_suite_table_names_the_estimator(tmp_path):
    rows = [result.run_result(runner_test.make_run(tmp_path / "a", score=runner_test.SCORE))]
    assert result.suite_table(rows).startswith("Estimator: sim\n")
    run = runner_test.make_run(tmp_path / "b", score=runner_test.SCORE, manifest={"estimator": "ekf3", "seed": 2})
    readback_file(run, "ekf3", 3)
    assert "Estimator: ekf3" in result.suite_table([result.run_result(run)])


# --- the host loop, with a stand-in for the sim ---------------------------------------------


def fly_with_stub(tmp_path, *args, log_type=3.0):
    """sim/run_scenarios.sh on the stand-in sim; its flight leaves a dataflash log of the given AHRS_EKF_TYPE (None: no log)."""
    env = runner_test.stub_env(tmp_path, "ok")
    stub = tmp_path / "stub"
    logs_dir = tmp_path / "sitl-logs"
    logs_dir.mkdir()
    env["ARGUS_SITL_LOGS"] = str(logs_dir)
    if log_type is not None:
        log_test.write_log(stub / "flight.BIN", log_test.flight(), ekf_type=log_type)
        text = (stub / "run_sim.sh").read_text()
        assert 'echo "flight: DONE"' in text
        (stub / "run_sim.sh").write_text(text.replace('echo "flight: DONE"', 'cp "$STUB_DIR/flight.BIN" "$ARGUS_SITL_LOGS/00000042.BIN"\n            echo "flight: DONE"'))
    done = subprocess.run(["bash", str(SIM / "run_scenarios.sh"), *args], capture_output=True, text=True, env=env, timeout=120)
    suite_dir = None
    for line in done.stdout.splitlines():
        if line.startswith("Summary: "):
            suite_dir = (ROOT / line.split("Summary: ", 1)[1]).parent
    return done, suite_dir


def test_run_scenarios_flies_on_ekf3_and_reads_the_estimator_back_from_the_flight_log(tmp_path):
    done, suite_dir = fly_with_stub(tmp_path, "delivery/baseline", "--estimator", "ekf3")
    try:
        assert done.returncode == 0, done.stdout + done.stderr
        assert "ekf3" in suite_dir.name
        run = suite_dir / "runs" / "delivery-baseline-s1-off"
        assert (run / "sitl.parm").read_text() == "SIM_TERRAIN 0\nAHRS_EKF_TYPE 3\n"
        assert json.loads((run / "scenario.json").read_text())["estimator"] == "ekf3"
        readback = json.loads((run / ekf_log.READBACK_FILE).read_text())
        assert readback["ahrs_ekf_type"] == [3] and readback["matches"] is True and readback["logs"] == ["00000042.BIN"]
        assert "estimator: ekf3 (AHRS_EKF_TYPE 3 in 00000042.BIN)" in done.stdout
        assert json.loads((run / "result.json").read_text())["status"] == "OK"
        assert "| Estimator | ekf3 (AHRS_EKF_TYPE 3 in 00000042.BIN) |" in (run / "report.md").read_text()
        assert "Estimator: ekf3" in (suite_dir / "summary.md").read_text()
    finally:
        runner_test._remove(suite_dir)


def test_an_ekf3_flight_whose_log_says_another_estimator_does_not_count(tmp_path):
    done, suite_dir = fly_with_stub(tmp_path, "delivery/baseline", "--estimator", "ekf3", log_type=10.0)
    try:
        assert done.returncode == 1
        result_file = json.loads((suite_dir / "runs" / "delivery-baseline-s1-off" / "result.json").read_text())
        assert result_file["status"] == "INVALID" and "AHRS_EKF_TYPE 10" in result_file["reason"]
    finally:
        runner_test._remove(suite_dir)


def test_without_the_option_run_scenarios_flies_as_before(tmp_path):
    done, suite_dir = fly_with_stub(tmp_path, "delivery/baseline", log_type=10.0)
    try:
        assert done.returncode == 0, done.stdout + done.stderr
        assert "ekf3" not in suite_dir.name
        run = suite_dir / "runs" / "delivery-baseline-s1-off"
        assert (run / "sitl.parm").read_bytes() == b"SIM_TERRAIN 0\n"
        assert json.loads((run / "scenario.json").read_text())["estimator"] == "sim"
        assert json.loads((run / ekf_log.READBACK_FILE).read_text())["ahrs_ekf_type"] == [10]
        assert "Estimator: sim" in (suite_dir / "summary.md").read_text()
    finally:
        runner_test._remove(suite_dir)


def test_a_default_flight_that_leaves_no_flight_log_still_counts(tmp_path):
    done, suite_dir = fly_with_stub(tmp_path, "delivery/baseline", log_type=None)
    try:
        assert done.returncode == 0, done.stdout + done.stderr
    finally:
        runner_test._remove(suite_dir)


def test_run_scenarios_refuses_an_estimator_it_does_not_know():
    assert runner_test.run_script("--list", "smoke", "--estimator", "ekf2").returncode == 2
    assert runner_test.run_script("--list", "smoke", "--estimator").returncode != 0
    listed = runner_test.run_script("--list", "smoke", "--estimator", "ekf3")
    assert listed.returncode == 0 and listed.stdout == runner_test.run_script("--list", "smoke").stdout  # the same flights, on another estimator


# --- the gate check ------------------------------------------------------------------------


def on(estimator, runs):
    for run in runs:
        run["manifest"]["estimator"] = estimator
    return runs


def test_a_gate_is_checked_on_one_estimator_at_a_time():
    distances = [0.02, 0.03, 0.02, 0.09, 0.12]
    assert gate.check("G0", on("ekf3", gates_test.deliveries(distances)))["verdict"] == "PASS"
    assert gate.check("G0", on("ekf3", gates_test.deliveries(distances)))["estimator"] == "ekf3"
    assert gate.check("G0", gates_test.deliveries(distances))["estimator"] == "sim"  # run folders from before the option
    mixed = on("ekf3", gates_test.deliveries(distances[:3])) + [gates_test.run(seed=4, distance_m=0.09), gates_test.run(seed=5, distance_m=0.12)]
    with pytest.raises(gate.GateError, match="ekf3.*sim|sim.*ekf3"):
        gate.check("G0", mixed)
    # A scenario that did not build left a result but no scenario.json: it is on neither estimator, and mixes nothing.
    unbuilt = {**gates_test.run(status="ERROR", seed=5), "manifest": {}}
    verdict = gate.check("G0", on("ekf3", gates_test.deliveries(distances[:4])) + [unbuilt])
    assert verdict["estimator"] == "ekf3" and verdict["verdict"] == "FAIL"


def estimator_folder(tmp_path, estimator, distances=(0.02, 0.03, 0.02, 0.09, 0.12)):
    folder = gates_test.suite_folder(tmp_path, list(distances))
    for run_dir in (folder / "runs").iterdir():
        manifest = json.loads((run_dir / "scenario.json").read_text())
        if estimator is not None:
            manifest["estimator"] = estimator
        (run_dir / "scenario.json").write_text(json.dumps(manifest))
    return folder


def test_the_gate_cli_refuses_folders_that_mix_estimators_and_names_the_one_it_checked(tmp_path):
    ekf3 = estimator_folder(tmp_path / "ekf3", "ekf3")
    out = tmp_path / "gate.md"
    done = gates_test.run_cli("check", "G0", ekf3, "--write", out)
    assert done.returncode == 0 and "G0: PASS" in done.stdout and "ekf3" in done.stdout
    assert "- **Estimator:** ekf3" in out.read_text()

    plain = estimator_folder(tmp_path / "plain", None)
    done = gates_test.run_cli("check", "G0", plain, "--write", out)
    assert done.returncode == 0 and "- **Estimator:** sim" in out.read_text()

    mixed = gates_test.run_cli("check", "G0", ekf3, plain, "--write", tmp_path / "mixed.md")
    assert mixed.returncode == 2 and "mix" in mixed.stderr and "ekf3" in mixed.stderr and "sim" in mixed.stderr
    assert not (tmp_path / "mixed.md").exists()

    # One folder that holds both is refused the same way.
    one = estimator_folder(tmp_path / "one", "ekf3")
    first = sorted((one / "runs").iterdir())[0]
    manifest = json.loads((first / "scenario.json").read_text())
    manifest["estimator"] = "sim"
    (first / "scenario.json").write_text(json.dumps(manifest))
    assert gates_test.run_cli("check", "G0", one).returncode == 2
