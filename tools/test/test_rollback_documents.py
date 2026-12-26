"""OPS-06: the ways back in docs/ops/freeze_and_rollback.md fly the day's coordinates, held to the code. No ROS.

The shipped sequences carry last year's template coordinates. A command in docs/ops that names one by its bare
name, or starts a 2026 launch file with no sequence, sends the aircraft there.
"""

import json
import re
import shlex
import subprocess
import sys
import types
from pathlib import Path

import pytest
import yaml

TOOLS = Path(__file__).resolve().parents[1]
REPO = TOOLS.parent
sys.path.insert(0, str(TOOLS))

import field_setup as fs  # noqa: E402
import go  # noqa: E402

DOCS = REPO / "docs" / "ops"
SHIPPED = REPO / "src/drone_mission_demo/config/sequences/package_delivery_live.yaml"
TAG = "comp-2026"


def commands(text):
    """Every command line of a Markdown text: the lines of its code blocks (a trailing backslash joins two) and its inline code."""
    fence = r"^[ ]*```[a-z]*\n(.*?)^[ ]*```"
    blocks = re.findall(fence, text, re.M | re.S)
    lines = [line.strip() for block in blocks for line in re.sub(r"\\\n\s*", " ", block).splitlines()]
    return [line for line in lines + re.findall(r"`([^`\n]+)`", re.sub(fence, "", text, flags=re.M | re.S)) if line]


def flies_the_template(command):
    """Whether a command flies a sequence on the aircraft by anything but the path of a file the day's setup generated."""
    if "tools/go.py" in command and "--sequence" in command and "--sim" not in command.split():
        return not re.search(r"--sequence[ =]\"?field/<name>/sequences/", command)
    if re.search(r"fallback\.sh launch\b|\bros2 launch\b", command):
        return not re.search(r"\bsequence:=\$PWD/field/<name>/sequences/", command)  # absolute: a relative one is looked for in the package
    return False


def section():
    text = (DOCS / "freeze_and_rollback.md").read_text()
    return text[text.index("## The two ways back") : text.index("## Rehearse it")]


@pytest.fixture()
def day(tmp_path):
    """The example day, marked verified, generated as `field_setup.py --for-flight` does: (its folder, the delivery's coordinates)."""
    data = {**yaml.safe_load((REPO / "field" / "example_day.yaml").read_text()), "verified": True}
    made = fs.parse_day(data)
    fs.generate(made, tmp_path / "day", "ab" * 32)
    return tmp_path / "day", made.targets["delivery"]


BOTH = pytest.mark.parametrize("mission, target", [("package_delivery", "delivery"), ("package_drop", "drop")])


def test_no_command_in_docs_ops_flies_a_shipped_sequence_by_its_bare_name():
    found = {path.name: [line for line in commands(path.read_text()) if flies_the_template(line)] for path in sorted(DOCS.glob("*.md"))}
    assert {name: lines for name, lines in found.items() if lines} == {}
    # The rule is looking at something: the flights the documents do start.
    flights = [line for path in DOCS.glob("*.md") for line in commands(path.read_text()) if "--sequence" in line or "fallback.sh launch" in line]
    assert len(flights) >= 4


@pytest.mark.parametrize(
    "command, template",
    [
        ("python3 tools/go.py --profile comp_2026 --sequence package_delivery_live.yaml --params p.yaml", True),
        ("python3 tools/go.py --profile comp_2026 --sequence src/drone_mission_demo/config/sequences/package_delivery_live.yaml", True),
        ("python3 tools/go.py --profile comp_2026 --sequence field/<name>/sequences/package_delivery_live.yaml", False),
        ("python3 tools/go.py --sim --profile comp_2026 --sequence package_delivery_live.yaml", False),
        ("platform/jetson/fallback.sh launch package_delivery_live.launch.py", True),
        ("platform/jetson/fallback.sh launch x.launch.py sequence:=field/<name>/sequences/package_delivery_live.yaml", True),
        ('platform/jetson/fallback.sh launch x.launch.py "sequence:=$PWD/field/<name>/sequences/package_delivery_live.yaml"', False),
        ("ros2 launch drone_mission_demo package_delivery_live.launch.py", True),
        ("platform/jetson/fallback.sh --check", False),
    ],
)
def test_the_rule_tells_the_template_from_the_days_file(command, template):
    assert flies_the_template(command) is template


def test_the_first_way_back_is_a_flight_go_plans_with_every_flag_off_and_the_days_coordinates(day):
    folder, (latitude, longitude) = day
    (line,) = [line for line in commands(section()) if "tools/go.py" in line and "--sequence" in line]
    arguments = shlex.split(line.replace("field/<name>", str(folder)).replace("<today's dump>", "today.param"))[2:]
    plan = go.plan(go.build_parser().parse_args(arguments))
    assert plan.flags == "" and plan.node_flags == "" and not [item for item in plan.launch if "flags" in item or "overrides" in item]
    flown = Path(next(item for item in plan.launch if item.startswith("sequence:=")).split(":=", 1)[1])
    assert flown == (folder / "sequences" / "package_delivery_live.yaml").resolve()
    config = yaml.safe_load(flown.read_text())["mission_sequence"]["missions"][1]["config"]
    assert (config["target_latitude"], config["target_longitude"]) == pytest.approx((latitude, longitude), abs=1e-7)
    # A day file nobody has verified is refused by the same command, as the text says.
    flown.write_text(flown.read_text().replace("mission_sequence:", "# NOT VERIFIED: not for flight.\nmission_sequence:", 1))
    with pytest.raises(go.GoError, match="not verified"):
        go.plan(go.build_parser().parse_args(arguments))
    assert "refuses one from a day file that is not verified" in section()


def at_tag(path):
    shown = subprocess.run(["git", "-C", str(REPO), "show", f"{TAG}:{path}"], capture_output=True, text=True)
    assert shown.returncode == 0, f"the tag {TAG} is needed (git fetch --tags): {shown.stderr}"
    return shown.stdout


@BOTH
def test_the_2026_loader_takes_a_generated_file_features_block_included(day, tmp_path, mission, target):
    """The tag's own registry.py and mission_api.py, in an interpreter of their own, on a file the day's setup generated."""
    folder, _ = day
    latitude, longitude = fs.load_day(REPO / "field" / "example_day.yaml").targets[target]
    package = tmp_path / "tag" / "drone_mission_core"
    package.mkdir(parents=True)
    for name in ("__init__.py", "mission_api.py", "registry.py"):
        (package / name).write_text(at_tag(f"src/drone_mission_core/drone_mission_core/{name}"))
    generated = folder / "sequences" / f"{mission}_live.yaml"
    assert "features" in yaml.safe_load(generated.read_text())["mission_sequence"]
    program = (
        "import json, sys; sys.path.insert(0, sys.argv[1])\n"
        "from drone_mission_core import registry\n"
        "assert registry.__file__.startswith(sys.argv[1])\n"
        "print(json.dumps([[s.type_name, s.failure_policy.value, s.config] for s in registry.load_sequence_file(sys.argv[2])]))"
    )
    done = subprocess.run([sys.executable, "-c", program, str(package.parent), str(generated)], capture_output=True, text=True, cwd=tmp_path)
    assert done.returncode == 0, done.stderr
    missions = json.loads(done.stdout)
    assert [(kind, policy) for kind, policy, _ in missions] == [("takeoff", "abort_and_rtl"), (mission, "continue_to_next"), ("rtl", "abort_and_rtl")]
    config = missions[1][2]
    assert (config["target_latitude"], config["target_longitude"]) == pytest.approx((latitude, longitude), abs=1e-7)
    template = yaml.safe_load(at_tag(f"src/drone_mission_demo/config/sequences/{mission}_live.yaml"))["mission_sequence"]["missions"][1]["config"]
    assert config["target_latitude"] != template["target_latitude"]
    # And those two keys are the ones the 2026 mission flies to.
    base = at_tag("src/drone_mission_demo/drone_mission_demo/missions/red_bullseye_mission_base.py")
    assert 'config.get("target_latitude"' in base and 'config.get("target_longitude"' in base


@BOTH
def test_the_2026_launch_file_hands_an_absolute_sequence_path_to_the_executor(monkeypatch, mission, target):
    """The tag's launch file, run with stand-ins that record: its sequence is <share folder> joined with sequence:=.

    Joining a folder with an absolute path gives the absolute path (os.path.join and pathlib agree), so the day's file
    reaches the executor; a relative one would be looked for inside the 2026 package.
    """

    class Recorded:
        def __init__(self, *args, **kwargs):
            self.args, self.kwargs = args, kwargs

    kinds = {name: type(name, (Recorded,), {}) for name in ("LaunchDescription", "DeclareLaunchArgument", "IfCondition", "LaunchConfiguration", "PathJoinSubstitution", "Node", "FindPackageShare")}
    for module, names in {
        "launch": ["LaunchDescription"], "launch.actions": ["DeclareLaunchArgument"], "launch.conditions": ["IfCondition"], "launch.substitutions": ["LaunchConfiguration", "PathJoinSubstitution"],
        "launch_ros": [], "launch_ros.actions": ["Node"], "launch_ros.substitutions": ["FindPackageShare"],
    }.items():  # fmt: skip
        stand_in = types.ModuleType(module)
        for name in names:
            setattr(stand_in, name, kinds[name])
        monkeypatch.setitem(sys.modules, module, stand_in)
    scope = {}
    exec(compile(at_tag(f"src/drone_mission_demo/launch/{mission}_live.launch.py"), "tag.launch.py", "exec"), scope)
    actions = scope["generate_launch_description"]().args[0]
    (executor,) = [action for action in actions if isinstance(action, kinds["Node"]) and action.kwargs["executable"] == "mission_executor"]
    sequence = next(item["sequence_file"] for item in executor.kwargs["parameters"] if isinstance(item, dict))
    assert isinstance(sequence, kinds["PathJoinSubstitution"])
    share, argument = sequence.args[0]
    assert isinstance(share, kinds["FindPackageShare"]) and share.args == ("drone_mission_demo",)
    assert isinstance(argument, kinds["LaunchConfiguration"]) and argument.args == ("sequence",)
    assert str(Path("/share/drone_mission_demo", "/day/sequences/package_delivery_live.yaml")) == "/day/sequences/package_delivery_live.yaml"


def test_before_either_way_back_the_launch_is_stopped_and_the_coordinates_are_read_against_the_summary(day):
    text = section()
    before = text[: text.index("**First:")]
    assert "Ctrl-C" in before and "still running from the 2027 launch" in before
    assert "aloud" in before and "`target_latitude` and `target_longitude`" in before and "`field/<name>/summary.txt`" in before
    # A terminal that is dead cannot be asked: the executor's absence is looked for.
    assert "on the aircraft's computer, `pgrep -af mission` prints nothing" in before
    # What is read out is in the file: the day it is for, a flag that is on, the coordinates.
    pattern = re.search(r"grep -iE '([^']+)' field/<name>/sequences/package_delivery_live\.yaml", before).group(1)
    header = (day[0] / "sequences" / "package_delivery_live.yaml").read_text().splitlines()
    shown = [line for line in header if re.search(pattern, line, re.I)]
    assert len(shown) == 3 and "example_day (2027-06-04" in shown[0]  # no flag of a shipped sequence is on
    assert all(re.search(pattern, f"    takeover_latch: {word}", re.I) for word in ("true", " True", "yes", "on # why")) and re.search(pattern, "# NOT VERIFIED: not for flight.")
    # The summary has what the crew is told to hold them against, digit for digit as the sequence file has them.
    folder, _ = day
    row = next(line for line in (folder / "summary.txt").read_text().splitlines() if line.startswith("targets.delivery"))
    values = re.findall(r"^\s*target_l(?:at|ong)itude: (\S+)", (folder / "sequences" / "package_delivery_live.yaml").read_text(), re.M)
    assert len(values) == 2 and row.split()[1:3] == values
    # The template's coordinates are what the text says they are: not the day's.
    assert not set(values) & set(re.findall(r"^\s*target_l(?:at|ong)itude: (\S+)", SHIPPED.read_text(), re.M))
