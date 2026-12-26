"""OPS-04: the scoring model and slot planner (tools/score_model.py). No ROS."""

import copy
import sys
from pathlib import Path

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1]
REPO = TOOLS.parent
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(REPO / "sim"))

import score_model as sm  # noqa: E402
from score_model import ModelError  # noqa: E402

INPUTS = sm.load_inputs()
ONE_EACH = INPUTS["plans"]["one_turn_each"]  # every mission in its own turn (lead, 2 Dec 2026)
THREE = [["recovery"], ["drop"], ["delivery"]]  # three turns only: what the model assumed before


def certain(**changes):
    """The committed inputs with nothing left to chance: every mission flown and perfect, no human input, no flight lost."""
    data = copy.deepcopy(INPUTS)
    data.update({"p_no_human_input": 1.0, "p_flight_lost": 0.0})
    for mission in data["missions"].values():
        mission["p_flown"] = 1.0
        if mission["kind"] == "list":
            mission.update({"p_each": 1.0, "p_wrong": 0.0})
        if mission["kind"] == "route":
            mission.update({"miss_median_m": 1.0e-9, "miss_p95_m": 1.0e-9})
        if mission["kind"] == "distance":
            mission.update({"miss_median_m": 1.0e-9, "miss_p95_m": 1.0e-9, "p_penalty": 0.0})
        if mission["kind"] == "range":
            mission.update({"rank_low": 1.0, "rank_high": 1.0})
    for key, value in changes.items():
        if key in data:
            data[key] = value
        else:
            name, field = key.split("__")
            data["missions"][name][field] = value
    return sm.check_inputs(data)


def totals(inputs, plan, count=400, seed=3):
    return sm.Draws(inputs, count, seed).totals(plan)


def test_with_nothing_left_to_chance_a_plan_is_worth_the_rules_own_sum():
    # Three turns: recovery 16, drop 14, delivery 13, each with the 25% bonus.
    assert totals(certain(), THREE) == pytest.approx(np.full(400, 20.0 + 17.5 + 16.25))
    # A turn each: six missions flown, the best four counted: recovery 20, drop 17.5, localisation 17.5, delivery 16.25 (the time trial's 12 and the waypoints' 10 are left out).
    assert totals(certain(), ONE_EACH) == pytest.approx(np.full(400, 20.0 + 17.5 + 17.5 + 16.25))
    assert totals(certain(best_of=5), ONE_EACH) == pytest.approx(np.full(400, 71.25 + 12.0))
    draws = sm.Draws(certain(), 50, 1)
    by_mission = dict(zip(draws.names, draws.scores(ONE_EACH)[0]))
    assert by_mission == pytest.approx({"waypoint_navigation": 10.0, "time_trial": 12.0, "localisation": 17.5, "drop": 17.5, "delivery": 16.25, "recovery": 20.0})


def test_the_points_and_penalties_are_the_judges_own():
    from judge.score import default_settings

    m = INPUTS["missions"]
    for name in ("drop", "delivery", "recovery"):
        assert m[name]["max_points"] == default_settings(name)["max_points"] and m[name]["points_per_metre"] == default_settings(name)["points_per_metre"], name
    assert m["drop"]["penalty"] == default_settings("drop")["low_release_penalty"]
    assert (m["time_trial"]["points_slowest"], m["time_trial"]["points_fastest"]) == (default_settings("time_trial")["points_slowest"], default_settings("time_trial")["points_fastest"])
    loc, route = default_settings("localisation"), default_settings("waypoint_navigation")
    assert (m["localisation"]["max_points"], m["localisation"]["wrong_penalty"], m["localisation"]["unlisted_penalty"]) == (loc["max_points"], loc["wrong_id_penalty"], loc["both_wrong_penalty"]) == (14.0, 0.5, 1.0)
    assert loc["wrong_id_penalty"] == loc["wrong_location_penalty"]  # the model has one chance for "one of the two wrong"
    assert (m["waypoint_navigation"]["max_points"], m["waypoint_navigation"]["points_per_metre"], m["waypoint_navigation"]["tolerance_m"]) == (route["max_points"], route["points_per_metre"], route["tolerance_m"]) == (10.0, 1.0, 1.0)
    assert INPUTS["autonomy_bonus"] == default_settings("drop")["autonomy_bonus_fraction"]
    # The delivery and the recovery score nothing when released above 6 ft: their penalty is the whole score.
    assert m["delivery"]["penalty"] == m["delivery"]["max_points"] and m["recovery"]["penalty"] == m["recovery"]["max_points"]
    # The bonus is on the four missions the rules give it to, and the judges give it to.
    assert {name for name, mission in m.items() if mission["bonus"]} == {name for name in m if default_settings(name)["autonomy_bonus_fraction"] > 0}


def test_the_rules_numbers_are_in_one_place_and_the_model_follows_it(tmp_path, monkeypatch):
    """A change of the judge's settings is a change of the model; the inputs file has no second copy, and may not have one."""
    import yaml
    from judge import score

    text = sm.INPUTS.read_text()
    for number in ("max_points", "points_per_metre", "points_slowest", "points_fastest", "wrong_penalty", "unlisted_penalty", "penalty", "autonomy_bonus"):
        assert not any(line.strip().startswith(f"{number}:") for line in text.splitlines()), number
    monkeypatch.setitem(score.MISSIONS["localisation"][1], "max_points", 20.0)
    monkeypatch.setitem(score.MISSIONS["localisation"][1], "both_wrong_penalty", 2.0)
    changed = sm.load_inputs()
    assert (changed["missions"]["localisation"]["max_points"], changed["missions"]["localisation"]["unlisted_penalty"]) == (20.0, 2.0)
    own = yaml.safe_load(text)
    own["missions"]["drop"]["max_points"] = 99.0
    (tmp_path / "own.yaml").write_text(yaml.safe_dump(own))
    with pytest.raises(ModelError, match="missions.drop.max_points is the rules' .*sim/judge/score.py"):
        sm.load_inputs(tmp_path / "own.yaml")


def test_the_bonus_needs_a_flight_with_no_human_input_and_a_bonus_mission():
    assert totals(certain(p_no_human_input=0.0), THREE) == pytest.approx(np.full(400, 16.0 + 14.0 + 13.0))
    plan = [["time_trial"], ["waypoint_navigation"]]
    assert totals(certain(), plan) == pytest.approx(np.full(400, 12.0 + 10.0))  # no bonus on these two, clean or not


def test_a_miss_and_a_penalty_cost_what_the_rules_say():
    one_metre = certain(drop__miss_median_m=1.0, drop__miss_p95_m=1.0)
    assert totals(one_metre, [["drop"]]) == pytest.approx(np.full(400, (14.0 - 1.0) * 1.25))
    penalised = certain(drop__p_penalty=1.0)
    assert totals(penalised, [["drop"]]) == pytest.approx(np.full(400, (14.0 - 6.0) * 1.25))
    far = certain(delivery__miss_median_m=40.0, delivery__miss_p95_m=40.0)
    assert totals(far, [["delivery"]]) == pytest.approx(np.zeros(400))  # never below nothing
    # Ten markers, none right: listed with one thing wrong they cost 0.5 each, not listed 1 each (both wrong).
    one_wrong = certain(localisation__p_each=0.0, localisation__p_wrong=1.0)
    assert totals(one_wrong, [["localisation"]]) == pytest.approx(np.full(400, (14.0 - 5.0) * 1.25))
    unlisted = certain(localisation__p_each=0.0, localisation__p_wrong=0.0)
    assert totals(unlisted, [["localisation"]]) == pytest.approx(np.full(400, (14.0 - 10.0) * 1.25))
    assert totals(certain(localisation__p_each=0.0, localisation__items=20), [["localisation"]]) == pytest.approx(np.zeros(400))  # never below nothing
    # Seven waypoints each 1.5 m out lose half a point each; far out, everything, and no more.
    wide = certain(waypoint_navigation__miss_median_m=1.5, waypoint_navigation__miss_p95_m=1.5)
    assert totals(wide, [["waypoint_navigation"]]) == pytest.approx(np.full(400, 10.0 - 7 * 0.5))
    lost = certain(waypoint_navigation__miss_median_m=9.0, waypoint_navigation__miss_p95_m=9.0)
    assert totals(lost, [["waypoint_navigation"]]) == pytest.approx(np.zeros(400))


def test_every_mission_has_its_own_turn_and_a_failed_one_costs_nothing_behind_it(capsys):
    """Lead, 2 Dec 2026: every mission gets its own guaranteed turn. The old penalty (a failed mission taking the next one in its flight home with it) is gone."""
    assert INPUTS["slots"] == 6 == len(INPUTS["missions"]) and "p_abort_ends_flight" not in INPUTS and "p_abort_ends_flight" not in sm.TOP
    assert sorted(mission for turn in ONE_EACH for mission in turn) == sorted(INPUTS["missions"]) and all(len(turn) == 1 for turn in ONE_EACH)
    assert list(INPUTS["plans"]) == ["one_turn_each"]
    failed = certain(localisation__p_flown=0.0)
    assert totals(failed, [["localisation"], ["drop"]]) == pytest.approx(np.full(400, 17.5))  # the failed survey costs the drop nothing
    assert totals(failed, ONE_EACH) == pytest.approx(np.full(400, 20.0 + 17.5 + 16.25 + 12.0))  # (the time trial takes its place)
    # A turn holds one mission: a plan that puts two in one is refused, in the inputs and on the command line.
    with pytest.raises(ModelError, match="one mission a turn .*localisation, drop"):
        sm.check_plan([["localisation", "drop"]], INPUTS)
    assert sm.main(["--plan", "drop | delivery, recovery"]) == 2 and "one mission a turn" in capsys.readouterr().err
    assert not hasattr(sm.Draws(INPUTS, 100, 1), "ends_flight")


def test_a_second_attempt_replaces_the_first_or_the_best_counts_as_the_input_says():
    """The rules, page 11: a higher score overwrites the earlier one, so the best counts. The second attempt has its own luck."""
    twice = [["recovery"], ["recovery"]]
    assert INPUTS["second_attempt"] == "best"
    replaces = certain(recovery__p_flown=0.5, second_attempt="replaces")
    draws = sm.Draws(replaces, 6000, 5)
    first, second = draws.done["recovery"][0], draws.done["recovery"][1]
    assert not np.array_equal(first, second) and 0.45 < first.mean() < 0.55 and 0.45 < second.mean() < 0.55
    column = draws.names.index("recovery")
    assert np.array_equal(draws.scores(twice)[:, column] > 0, second)  # replaces: the second attempt stands, a failed one too
    best = sm.Draws(certain(recovery__p_flown=0.5), 6000, 5)
    assert np.array_equal(best.scores(twice)[:, column] > 0, first | second)
    assert best.totals(twice).mean() == pytest.approx(0.75 * 20.0, abs=0.5) and draws.totals(twice).mean() == pytest.approx(0.5 * 20.0, abs=0.5)
    # A second attempt that scores, but lower, does not take the first's place; a higher one does.
    for inputs, second_points, stands in ((certain(), 5.0, 20.0), (certain(second_attempt="replaces"), 5.0, 6.25), (certain(), 17.0, 21.25)):
        scored = sm.Draws(inputs, 100, 5)
        scored.score["recovery"][1][:] = second_points
        assert scored.totals(twice) == pytest.approx(np.full(100, stands))
    # A second attempt that is never begun (the day was lost) changes nothing: the first stands.
    lost = sm.Draws(certain(p_flight_lost=1.0), 300, 5)
    assert lost.totals(twice) == pytest.approx(np.full(300, 20.0))
    # A plan with no second attempt has the luck it had before second attempts existed.
    assert np.array_equal(sm.Draws(INPUTS, 500, 1).scores(ONE_EACH), sm.Draws(sm.with_changes(INPUTS, ["second_attempt=replaces"]), 500, 1).scores(ONE_EACH))


def test_an_input_can_be_changed_for_one_run(capsys):
    changed = sm.with_changes(INPUTS, ["p_flight_lost=0.1", "missions.*.p_flown=0.9", "missions.drop.miss_median_m=0.5", "best_of=3"])
    assert changed["p_flight_lost"] == 0.1 and all(mission["p_flown"] == 0.9 for mission in changed["missions"].values())
    assert changed["missions"]["drop"]["miss_median_m"] == 0.5 and changed["best_of"] == 3 and INPUTS["p_flight_lost"] == 0.03  # the committed inputs are not touched
    for bad, word in (("p_flight_lost", "NAME=VALUE"), ("p_flight_lost=often", "is not a number"), ("missions.drop.wings=2", "drop has no 'wings'"), ("plans=1", "not an input"), ("p_flight_lost=2", "must be a probability")):
        with pytest.raises(ModelError, match=word):
            sm.with_changes(INPUTS, [bad])
    assert sm.main(["--draws", "500", "--set", "missions.*.p_flown=0.9"]) == 0 and sm.main(["--set", "nothing=1"]) == 2
    capsys.readouterr()


def test_a_lost_flight_loses_every_slot_after_it():
    lost = certain(p_flight_lost=1.0)
    assert totals(lost, THREE) == pytest.approx(np.full(400, 20.0))  # the first turn's flight was flown; then the day was over
    assert totals(lost, [[], ["drop"]]) == pytest.approx(np.full(400, 17.5))  # a slot with no flight loses nothing
    some = certain(p_flight_lost=0.5)
    assert totals(some, THREE, count=4000).mean() == pytest.approx(20.0 + 0.5 * 17.5 + 0.25 * 16.25, abs=0.8)


def test_every_plan_is_judged_on_the_same_draws_and_a_seed_gives_the_same_answer():
    a, b = sm.Draws(INPUTS, 3000, 7), sm.Draws(INPUTS, 3000, 7)
    assert np.array_equal(a.totals(ONE_EACH), b.totals(ONE_EACH))
    assert not np.array_equal(a.totals(ONE_EACH), sm.Draws(INPUTS, 3000, 8).totals(ONE_EACH))
    # A mission's luck does not depend on the plan it is in: the drop in the first turn scores the same whatever follows it.
    alone, followed = a.scores([["drop"]]), a.scores([["drop"], ["localisation"], ["recovery"]])
    assert np.array_equal(alone[:, a.names.index("drop")], followed[:, a.names.index("drop")])


def test_a_turn_for_every_mission_is_worth_more_than_three_turns_on_the_committed_inputs():
    """What the lead's answer is worth on this file's numbers: six missions flown and the worst two dropped, against three with nothing to fall back on."""
    draws = sm.Draws(INPUTS, 20000, 1)
    three, each = sm.summary(draws, THREE), sm.summary(draws, ONE_EACH)
    assert each["mean"] > three["mean"] + 8.0 and each["p10"] > three["p10"] + 5.0
    assert 30.0 < three["mean"] < 45.0 and 42.0 < each["mean"] < 60.0
    assert each["p10"] <= each["p50"] <= each["p90"] and set(each["by_mission"]) == set(INPUTS["missions"])


def test_the_planner_tries_every_order_and_its_best_is_no_worse_than_the_plan_kept_ready():
    plans = sm.all_plans(["a", "b"], slots=2)
    assert sorted(map(str, plans)) == sorted(map(str, [[["a"], []], [[], ["a"]], [["b"], []], [[], ["b"]], [["a"], ["b"]], [["b"], ["a"]]]))
    assert all(len(turn) <= 1 for plan in sm.all_plans(["a", "b", "c"], 3) for turn in plan)
    draws = sm.Draws(INPUTS, 1500, 1)
    best = sm.best_plan(draws)
    assert best["mean"] >= sm.summary(draws, ONE_EACH)["mean"] - 1e-9 and best["mean"] > sm.summary(draws, THREE)["mean"]
    flown = [mission for turn in best["plan"] for mission in turn]
    assert sorted(flown) == sorted(INPUTS["missions"])  # every mission is flown
    assert {"drop", "localisation"} <= set(flown[:3])  # and the two worth most go early, before a flight can end the day


@pytest.mark.parametrize(
    "change, word",
    [
        (lambda d: d.pop("best_of"), "the inputs have exactly"),
        (lambda d: d.update(p_flight_lost=1.5), "p_flight_lost must be a probability"),
        (lambda d: d["missions"]["drop"].update(kind="guess"), "missions.drop.kind is one of"),
        (lambda d: d["missions"]["drop"].pop("penalty"), "missions.drop .distance. has exactly"),
        (lambda d: d["missions"]["drop"].update(p_flown=-0.1), "missions.drop.p_flown must be a probability"),
        (lambda d: d["missions"]["drop"].update(miss_median_m=2.0, miss_p95_m=1.0), "miss_median_m must be above 0 and no more than miss_p95_m"),
        (lambda d: d["missions"]["time_trial"].update(rank_low=0.9, rank_high=0.1), "rank_low to rank_high"),
        (lambda d: d["plans"].update(bad=[["drop"], ["drop"], ["drop"]]), "a mission is attempted 2 times at most .drop."),
        (lambda d: d.update(second_attempt="adds"), "second_attempt is one of replaces, best"),
        (lambda d: d["plans"].update(bad=[["racing"]]), "unknown mission.s. racing"),
        (lambda d: d["plans"].update(bad=[["drop"], [], [], [], [], [], ["delivery"]]), "at most 6 turns"),
        (lambda d: d["plans"].update(bad=[["drop", "delivery"]]), "one mission a turn"),
        (lambda d: d.update(p_abort_ends_flight=0.5), "the inputs have exactly"),
    ],
)
def test_inputs_the_model_cannot_run_on_are_refused_with_the_reason(change, word):
    data = copy.deepcopy(INPUTS)
    change(data)
    with pytest.raises(ModelError, match=word):
        sm.check_inputs(data)


def test_the_command_prints_the_plan_kept_ready_a_plan_given_and_the_best_order_found(capsys):
    assert sm.main(["--draws", "2000", "--plan", "drop | delivery | recovery"]) == 0
    out = capsys.readouterr().out
    lines = out.splitlines()
    assert lines[0] == "2000 draws, seed 1; the best 4 missions of 6 turns count, one mission a turn"
    names = [line.split("  ")[0].strip() for line in lines[3:6]]
    assert names == ["one_turn_each", "given", "best order"]
    assert "drop | delivery | recovery" in lines[4] and "waypoint_navigation | time_trial | localisation | drop | delivery | recovery" in lines[3]
    assert sm.parse_plan("waypoint_navigation | time_trial|localisation | drop | delivery | recovery") == ONE_EACH
    assert sm.main(["--plan", "drop | racing"]) == 2 and "unknown mission" in capsys.readouterr().err
    assert sm.main(["--inputs", "/nowhere.yaml"]) == 2 and sm.main(["--draws", "5"]) == 2
