"""tools/land_plan.py: which commits of the integration branch land with which landing group. Standard library and git."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
REPO = TOOLS.parent
sys.path.insert(0, str(TOOLS))

import land_plan  # noqa: E402

PLAN = REPO / "docs" / "build" / "land_plan.json"
BEFORE_PART_A = "9f1da50"  # the integration branch's head before the post-build cleanup


def row(feature, group, status="DONE"):
    return {"id": feature, "land": group, "status": status}


FEATURES = [row("SIM-08", "L01"), row("SIM-07", "L01"), row("FND-01", "L02"), row("LOC-13", None, "HUMAN"), row("LOC-14", "LOC-14", "LEAD"),
            row("DAT-01", "L03", "HOLD-DATA"), row("CEN-14", "CEN-14", "PARTIAL"), row("SIM-05", "L02"), row("REC-7b", "REC-7b")]  # fmt: skip


def commits(*subjects):
    return [(f"{index:040x}", subject, False) for index, subject in enumerate(subjects, start=1)]


def shape(made):
    return {group["group"]: [commit["subject"] for commit in group["commits"]] for group in made["groups"]}


def test_groups_are_the_ledgers_in_its_order_without_the_rows_that_are_not_landed():
    groups, group_of = land_plan.land_order(FEATURES)
    assert groups == ["L01", "L02", "CEN-14", "REC-7b"]  # no group from a LEAD, HUMAN or HOLD-DATA row
    assert group_of == {"SIM-08": "L01", "SIM-07": "L01", "FND-01": "L02", "CEN-14": "CEN-14", "SIM-05": "L02", "REC-7b": "REC-7b"}
    made = land_plan.plan(FEATURES, [])
    assert [(group["group"], group["features"], group["commits"]) for group in made["groups"]] == [
        ("L01", ["SIM-08", "SIM-07"], []), ("L02", ["FND-01", "SIM-05"], []), ("CEN-14", ["CEN-14"], []), ("REC-7b", ["REC-7b"], [])]  # fmt: skip


def test_a_commit_goes_by_its_subject_and_a_gate_to_the_furthest_group_reached():
    made = land_plan.plan(FEATURES, commits(
        "SIM-08: add the judges", "FND-01: stamp frames", "SIM-07: add the runner", "G0: PASS five deliveries", "SIM-08: a late fix",
        "CEN-14: confirm the release", "G0-W2: PASS", "REC-7b: homing", "SIM-07: another late fix", "G2: FAIL"))  # fmt: skip
    assert shape(made) == {
        "L01": ["SIM-08: add the judges", "SIM-07: add the runner", "SIM-08: a late fix", "SIM-07: another late fix"],
        "L02": ["FND-01: stamp frames", "G0: PASS five deliveries"],  # the furthest reached when G0 was committed, though an L01 commit came just before it
        "CEN-14": ["CEN-14: confirm the release", "G0-W2: PASS"],
        "REC-7b": ["REC-7b: homing", "G2: FAIL"],  # a late fix to L01 does not bring the gate back
    }
    orders = [commit["order"] for group in made["groups"] for commit in group["commits"]]
    assert sorted(orders) == list(range(1, 11)) and all(a["order"] < b["order"] for group in made["groups"] for a, b in zip(group["commits"], group["commits"][1:]))
    assert made["nowhere"] == []


def test_the_body_of_a_commit_places_nothing():
    """The fault this replaces: `git log --grep '^G[0-9]'` also matches a line of a commit's body, and every gate not yet landed."""
    made = land_plan.plan(FEATURES, commits("SIM-08: add the judges", "FND-01: stamp frames\n\nG0: was flown before this"))
    assert shape(made)["L02"] == ["FND-01: stamp frames\n\nG0: was flown before this"] and shape(made)["L01"] == ["SIM-08: add the judges"]
    assert land_plan.GATE.match("G0-W3: PASS") and land_plan.GATE.match("G6: PASS") and not land_plan.GATE.match("G10: x") and not land_plan.GATE.match("Gate G0: x") and not land_plan.GATE.match("G0 PASS")


def test_merges_go_nowhere_and_four_commits_are_placed_by_hand():
    by_hand = [("8fb0023" + "0" * 33, "SIM-05: carry the frames", False), ("0a60a2e" + "0" * 33, "SIM-05: one profile", False), ("7601ee7" + "0" * 33, "FND-01: box a marker", False),
               ("183492c" + "0" * 33, "Resume wave 1: remove the pause line", False), ("f" * 40, "Merge origin/main", True)]  # fmt: skip
    features = FEATURES + [row("CEN-04", "L12"), row("LOC-5", "L14")]
    made = land_plan.plan(features, commits("SIM-05: sensors") + by_hand)
    assert shape(made)["L02"] == ["SIM-05: sensors"] and shape(made)["L12"] == ["SIM-05: carry the frames", "SIM-05: one profile"] and shape(made)["L14"] == ["FND-01: box a marker"]
    assert [(entry["subject"], entry["why"]) for entry in made["nowhere"]] == [
        ("Resume wave 1: remove the pause line", land_plan.NOWHERE["183492c"]), ("Merge origin/main", "a merge commit")]
    assert sorted(land_plan.PLACED) == ["0a60a2e", "7601ee7", "8fb0023"] and {group for group, _why in land_plan.PLACED.values()} == {"L12", "L14"}
    # A gate after a commit placed by hand goes by where that commit was placed.
    assert shape(land_plan.plan(features, commits("SIM-08: judges") + by_hand[:1] + [("a" * 40, "G2: FAIL", False)]))["L12"] == ["SIM-05: carry the frames", "G2: FAIL"]


def test_the_cleanup_after_the_build_is_one_last_group():
    """From the commit named in POST_FROM on, every commit lands in POST, after every group of the ledger, whatever its subject says."""
    start = (land_plan.POST_FROM + "0" * 33, "SIM-08: steady a timing test", False)
    after = [("b" * 40, "CEN-14: refuse the release", False), ("c" * 40, "G0: PASS again", False), ("d" * 40, "Merge origin/main", True), ("e" * 40, "SIM-08: one more", False)]
    made = land_plan.plan(FEATURES, commits("SIM-08: add the judges", "CEN-14: confirm the release", "G0: PASS") + [start] + after)
    assert [group["group"] for group in made["groups"]][-2:] == ["REC-7b", "POST"]
    assert shape(made)["POST"] == ["SIM-08: steady a timing test", "CEN-14: refuse the release", "G0: PASS again", "SIM-08: one more"]
    assert shape(made)["L01"] == ["SIM-08: add the judges"] and shape(made)["CEN-14"] == ["CEN-14: confirm the release", "G0: PASS"]
    assert made["groups"][-1]["features"] == ["SIM-08", "CEN-14"] and made["groups"][-1]["why"] == land_plan.POST_WHY
    assert [entry["subject"] for entry in made["nowhere"]] == ["Merge origin/main"]
    # A branch that has not reached that commit has no such group, and a commit placed by hand still goes where it was placed.
    assert "POST" not in shape(land_plan.plan(FEATURES, commits("SIM-08: add the judges")))
    by_hand = ("8fb0023" + "0" * 33, "SIM-05: carry the frames", False)
    made = land_plan.plan(FEATURES + [row("CEN-04", "L12")], commits("SIM-08: add the judges") + [start, by_hand])
    assert shape(made)["L12"] == ["SIM-05: carry the frames"] and shape(made)["POST"] == ["SIM-08: steady a timing test"]


@pytest.mark.parametrize("subject, word", [
    ("Tidy up", "Tidy up"), ("DAT-01: convert a dataset", "DAT-01"), ("LOC-14: retire the logger", "LOC-14"), ("XYZ-99: no such feature", "XYZ-99"), ("sim-08: lower case", "sim-08")])  # fmt: skip
def test_a_commit_with_no_place_stops_the_tool(subject, word):
    with pytest.raises(land_plan.PlanError, match="no landing group for") as raised:
        land_plan.plan(FEATURES, commits("SIM-08: add the judges", subject))
    assert word in str(raised.value)
    with pytest.raises(land_plan.PlanError, match="before any feature"):
        land_plan.plan(FEATURES, commits("G0: PASS"))


# --- the command, on a repository made for the test ----------------------------------------------------------


def git(repo, *args):
    done = subprocess.run(["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@example.invalid", "-c", "commit.gpgsign=false", "-c", "core.hooksPath=/dev/null", *args], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return done.stdout.strip()


@pytest.fixture
def repo(tmp_path, monkeypatch):
    repo = tmp_path / "repo"
    (repo / "docs" / "build").mkdir(parents=True)
    git(repo, "init", "-q", "-b", "main")
    ledger = repo / "docs" / "build" / "features.json"
    ledger.write_text(json.dumps({"features": [row("SIM-08", "L01", "TODO"), row("FND-01", "L02", "TODO")]}))
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", "Start")
    git(repo, "switch", "-q", "-c", "build")

    def commit(subject, body=""):
        (repo / "file.txt").write_text(subject)
        git(repo, "add", "-A")
        git(repo, "commit", "-q", "-m", subject + ("\n\n" + body if body else ""))
        return git(repo, "rev-parse", "HEAD")

    monkeypatch.setattr(land_plan, "REPO", repo)
    return repo, commit, ledger


def test_the_command_writes_the_plan_from_the_branch_and_checks_it(repo, capsys):
    repo, commit, ledger = repo
    out = repo.parent / "land_plan.json"  # outside the repository: the test's commits add everything in it
    first = commit("SIM-08: add the judges", "G0: flown before this, says the body")
    second = commit("FND-01: stamp frames")
    ledger.write_text(json.dumps({"features": [row("SIM-08", "L01"), row("FND-01", "L02"), row("LOC-14", "LOC-14", "LEAD")]}))  # the branch's ledger, not main's
    third = commit("G0: PASS")
    git(repo, "switch", "-q", "main")
    (repo / "main.txt").write_text("a teammate's change")
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", "A change on main")
    git(repo, "switch", "-q", "build")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge main", "main")
    git(repo, "switch", "-q", "main")  # the tool is run from another branch than the one it reads
    arguments = ["--branch", "build", "--base", "main", "--out", str(out)]
    assert land_plan.main(arguments + ["--check"]) == 1 and "NOT what the branch gives now" in capsys.readouterr().out
    assert land_plan.main(arguments) == 0
    assert "2 groups (2 with commits), 3 commits, 1 placed nowhere" in capsys.readouterr().out
    made = json.loads(out.read_text())
    assert made["branch"] == "build" and made["head"] == git(repo, "rev-parse", "build") and "Do not edit by hand" in made["_about"]
    assert [(group["group"], group["features"], [commit["sha"] for commit in group["commits"]]) for group in made["groups"]] == [("L01", ["SIM-08"], [first]), ("L02", ["FND-01"], [second, third])]
    assert [entry["subject"] for entry in made["nowhere"]] == ["Merge main"]  # and main's own commit is not in the plan at all
    assert land_plan.main(arguments + ["--check"]) == 0 and "is current" in capsys.readouterr().out
    # A commit that fits no group stops it, and the file is left as it was.
    git(repo, "switch", "-q", "build")
    commit("Tidy up")
    git(repo, "switch", "-q", "main")
    before = out.read_text()
    assert land_plan.main(arguments) == 1 and "no landing group for" in capsys.readouterr().err and out.read_text() == before
    assert land_plan.main(["--branch", "no-such-branch", "--base", "main", "--out", str(out)]) == 2


# --- the committed plan ---------------------------------------------------------------------------------------


def test_a_commit_that_changes_only_the_builds_records_goes_nowhere(repo, capsys):
    """/land keeps PROGRESS.md and features.json as main has them, so such a pick is empty and would never reach landed.txt."""
    repo, commit, ledger = repo
    out = repo.parent / "land_plan.json"
    first = commit("SIM-08: add the judges")
    ledger.write_text(json.dumps({"features": [row("SIM-08", "L01"), row("FND-01", "L02")]}))
    (repo / "docs" / "build" / "PROGRESS.md").write_text("- SIM-08 DONE\n")
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", "SIM-08: mark it done")
    records = git(repo, "rev-parse", "HEAD")
    assert land_plan.main(["--branch", "build", "--base", "main", "--out", str(out)]) == 0
    made = json.loads(out.read_text())
    assert [(group["group"], [entry["sha"] for entry in group["commits"]]) for group in made["groups"]] == [("L01", [first]), ("L02", [])]
    assert [(entry["sha"], entry["why"]) for entry in made["nowhere"]] == [(records, land_plan.RECORDS_WHY)]
    # In plan() itself: named by sha, before any other rule, and after POST_FROM too.
    start = (land_plan.POST_FROM + "0" * 33, "SIM-08: steady a timing test", False)
    made = land_plan.plan(FEATURES, commits("SIM-08: add the judges") + [start, ("b" * 40, "Tidy the log", False)], records_only={"b" * 40})
    assert shape(made)["POST"] == ["SIM-08: steady a timing test"] and [entry["subject"] for entry in made["nowhere"]] == ["Tidy the log"]


def test_a_subject_that_starts_with_the_word_commit_is_still_one_commit(repo):
    repo, commit, _ledger = repo
    first = commit("SIM-08: add the judges")
    second = commit("commit the regenerated profiles")
    _features, found, head, _records = land_plan.read_branch("build", "main")
    assert found == [(first, "SIM-08: add the judges", False), (second, "commit the regenerated profiles", False)] and head == second


@pytest.mark.parametrize("ledger_text", ['{"features": [{"land": "L01", "status": "DONE"}]}', '{"features": ["SIM-08"]}', '{"features": {"SIM-08": "L01"}}', '{"features": [{"id": 8, "land": "L01"}]}'])
def test_a_ledger_with_a_row_that_is_not_a_row_is_exit_code_2(repo, capsys, ledger_text):
    repo, commit, ledger = repo
    commit("SIM-08: add the judges")
    ledger.write_text(ledger_text)
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", "SIM-08: a ledger gone wrong")
    assert land_plan.main(["--branch", "build", "--base", "main", "--out", str(repo.parent / "land_plan.json")]) == 2
    assert "is not a ledger" in capsys.readouterr().err


def committed():
    return json.loads(PLAN.read_text())


def test_the_committed_plan_is_whole():
    made = committed()
    assert made["branch"] == "origin/platform/build-2027" and len(made["head"]) == 40
    every = [commit for group in made["groups"] for commit in group["commits"]] + made["nowhere"]
    assert sorted(commit["order"] for commit in every) == list(range(1, len(every) + 1))  # each commit of the branch once, placed or said to go nowhere
    assert len({commit["sha"] for commit in every}) == len(every)
    for group in made["groups"]:
        assert group["features"], group["group"]
        assert [commit["order"] for commit in group["commits"]] == sorted(commit["order"] for commit in group["commits"]), group["group"]
        for commit in group["commits"]:
            subject = commit["subject"]
            feature = land_plan.FEATURE.match(subject)
            assert land_plan.GATE.match(subject) or any(commit["sha"].startswith(sha) for sha in land_plan.PLACED) or (feature and feature.group(1) in group["features"]), (group["group"], subject)
    assert [(entry["sha"][:7], entry["why"]) for entry in made["nowhere"] if entry["why"] != "a merge commit"] == [("183492c", land_plan.NOWHERE["183492c"])]


def test_the_committed_plan_is_the_one_the_lead_gave_for_the_branch_before_the_cleanup():
    """37 groups from the ledger and 115 commits up to 9f1da50, each gate result where the lead put it; then POST, the cleanup's ten commits."""
    made = committed()
    every = {commit["sha"]: (group["group"], commit) for group in made["groups"] for commit in group["commits"]}
    last = next(commit["order"] for _group, commit in every.values() if commit["sha"].startswith(BEFORE_PART_A))
    before = {sha: placed for sha, placed in every.items() if placed[1]["order"] <= last}
    assert len(made["groups"]) == 38 and len(before) == 115
    assert [group["group"] for group in made["groups"]] == [f"L{n:02d}" for n in range(1, 24)] + [
        "CEN-14", "LOC-4", "REC-5", "REC-6", "REC-7b", "LOC-12", "PLT-11", "PLT-14", "OPS-05", "OPS-07", "CEN-07", "CEN-08", "CEN-09", "SIM-12", "POST"]
    gates = [(commit["subject"].split(":")[0], group) for group, commit in sorted(before.values(), key=lambda placed: placed[1]["order"]) if land_plan.GATE.match(commit["subject"])]
    assert gates == [("G0", "L02"), ("G0-W2", "L08"), ("G1", "L09"), ("G3", "L11"), ("G2", "L12"), ("G4", "L14"), ("G5", "L17"), ("G6", "L18"), ("G0-W3", "L18"), ("G0-W4", "L23"), ("G2", "SIM-12"), ("G0", "SIM-12")]
    by_sha = {sha[:7]: group for sha, (group, _commit) in every.items()}
    assert (by_sha["8fb0023"], by_sha["0a60a2e"], by_sha["7601ee7"]) == ("L12", "L12", "L14")
    # The cleanup's ten commits, 69918b5 to e9082ea, are one last group and in no feature's own.
    post = made["groups"][-1]
    # Only its start is fixed: a later commit on the branch joins POST when the plan is written again.
    assert [commit["sha"][:7] for commit in post["commits"]][:10] == ["69918b5", "5ea3fc6", "8b78576", "c3adf6c", "0828f5c", "5b37e83", "ee91ed8", "0348eed", "53e1112", "e9082ea"]
    assert [commit["subject"].split(":")[0] for commit in post["commits"]][:10] == ["LOC-6", "PLT-08", "PLT-10", "PLT-08", "FND-05", "G0", "CEN-03", "REC-5", "REC-7", "G2"]
    assert post["features"][:7] == ["LOC-6", "PLT-08", "PLT-10", "FND-05", "CEN-03", "REC-5", "REC-7"] and post["why"] == land_plan.POST_WHY
    assert all(group == "POST" for group, commit in every.values() if commit["order"] > last)
