#!/usr/bin/env python3
"""Decide whether a model may be promoted, and promote it (DAT-05). No ROS.

  python3 tools/training/promote.py --id det-y26n-1 --evaluation full.json --latency latency.json --parity parity.json \\
      [--report docs/results/<date>-<topic>.md] [--check-only]

The rule: marker recall 0.95 or more at 25 to 40 ft, 0.05 false positives a
frame or fewer, bullseye and X recall 0.99 or more at 7.6 to 30 m, and a p95
latency of 50 ms or less at 736 x 1280 FP16.

Each recall is held to its line at every height, not over all of them
together: finds at 25 ft do not make up for misses at 40.

A model is promoted on whole evidence only. The three reports must be about
one engine of this model, the evaluation on the test split of a manifest in
the repo, in mode `full`, with enough of everything the rule speaks of at
every height, and their numbers must agree with each other. That finds slips
and old reports, not somebody who writes a false one. What is missing is listed, all of it at once, and
nothing is written. The promotion is of that one engine: the model's others
are not covered by it. It writes the report, sets the model `promoted`
in the registry and makes the one before it a candidate again.

Exit code 0 when it may be (or was) promoted, 1 when it was measured and
falls short, 2 when evidence is missing or something could not be read.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import sys
from dataclasses import dataclass, field
from datetime import date
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import det_manifest  # noqa: E402
import det_metrics  # noqa: E402
import eval as evaluation_tool  # noqa: A004, E402  (tools/training/eval.py)
import parity as parity_tool  # noqa: E402
import registry as registry_tool  # noqa: E402
from argus_localisation import model_registry, pipeline  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
RECALLS = (("marker", 0.95, 7.6, 12.2), ("bullseye", 0.99, 7.6, 30.0), ("green_x", 0.99, 7.6, 30.0))  # class, least recall, from and to (m)
MAX_FALSE_PER_FRAME = 0.05
MAX_P95_MS = 50.0
# How much of everything is enough. These are this script's own numbers: the spec sets the lines above and not the counts.
MIN_FRAMES = 100
MIN_OBJECTS = 100
MIN_OBJECTS_A_BAND = 30
MIN_TIMED = 200
MIN_LAID_MARKERS = 10  # one field layout (DAT-10)
SLACK = 1e-9


@dataclass
class Verdict:
    missing: List[str] = field(default_factory=list)
    failed: List[str] = field(default_factory=list)
    met: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)

    @property
    def may_promote(self) -> bool:
        return not self.missing and not self.failed and len(self.met) == len(RECALLS) + 2

    def line(self, good: bool, text: str) -> None:
        (self.met if good else self.failed).append(text)


def _evaluation(verdict: Verdict, model_id: str, entry: Dict[str, Any], report: Dict[str, Any], timed: Optional[str], manifests: Any) -> None:
    engines = {engine["sha256"] for engine in entry["engines"]}
    of = report["model"]
    if of["id"] != model_id or of["weights_sha256"] != entry["weights"]["sha256"] or of["file_sha256"] not in {entry["weights"]["sha256"], *engines}:
        verdict.missing.append(f"an evaluation of {model_id}: this one is of another model or file")
        return
    if of["file_sha256"] not in engines:
        verdict.missing.append(f"an evaluation of {model_id}'s engine, which is what flies: this one is of the weights")
    elif timed in engines and of["file_sha256"] != timed:
        verdict.missing.append(f"an evaluation of {model_id}'s timed engine: this one is of another engine")
    manifest = Path(manifests) / f"{report['manifest']['id']}.yaml"
    if not manifest.is_file() or det_manifest.sha256_of(manifest) != report["manifest"]["sha256"]:
        verdict.missing.append(f"an evaluation on a manifest of this repo: {report['manifest']['id']} is not in {Path(manifests).name}/, or has changed since")
    if report["confidence"] != pipeline.MIN_SCORE or report["iou"] != det_metrics.IOU:
        verdict.missing.append(f"an evaluation at the flight's confidence {pipeline.MIN_SCORE:g} and IoU {det_metrics.IOU:g}: this one is at {report['confidence']} and {report['iou']}")
    alarms = report["false_positives"]
    if abs(alarms["per_frame"] * report["images"] - alarms["count"]) > 1e-6 or alarms["count"] < 0 or any(not 0 <= band["found"] <= band["objects"] for values in report["classes"].values() for band in values["by_height"]):
        verdict.missing.append("an evaluation whose numbers agree: in this one the counts and the rates do not agree")
    if report["split"] != "test":
        verdict.missing.append(f"an evaluation on the test split: this one is on {report['split']}")
    if report["mode"] != "full":
        verdict.missing.append(f"an evaluation in mode full, which is what flies: this one is {report['mode']}")
    if not report["images"] >= MIN_FRAMES:
        verdict.missing.append(f"{MIN_FRAMES} test frames: this evaluation has {report['images']} test frames")
    for name, frames in report["not_looked_for"].items():
        verdict.missing.append(f"labels: nobody looked for {name} in {frames} of the test frames, so what was found or missed there is not known")
    for name, least, low, high in RECALLS:
        if name not in report["classes"]:
            verdict.missing.append(f"{name} recall: the model or the evaluation has no such class")
            continue
        edges = [edge for edge in evaluation_tool.HEIGHTS_M if low <= edge <= high]
        bands = {band["from_m"]: band for band in report["classes"][name]["by_height"]}
        thin = [(start, end, bands.get(start, {}).get("objects", 0)) for start, end in zip(edges, edges[1:]) if bands.get(start, {}).get("objects", 0) < MIN_OBJECTS_A_BAND]
        if thin:
            verdict.missing.append(f"{name} recall by height needs {MIN_OBJECTS_A_BAND} in each band: " + ", ".join(f"{count} at {start:g} to {end:g} m" for start, end, count in thin))
            continue
        objects = sum(bands[start]["objects"] for start in edges[:-1])
        if objects < MIN_OBJECTS:
            verdict.missing.append(f"{name} recall needs {MIN_OBJECTS} objects at {low:g} to {high:g} m: there are {objects}")
            continue
        worst, start, end = min((bands[start]["found"] / bands[start]["objects"], start, end) for start, end in zip(edges, edges[1:]))
        verdict.line(worst >= least - SLACK, f"{name} recall {worst:.3f} at {start:g} to {end:g} m, its worst height of {low:g} to {high:g} m, {objects} objects in all (at least {least:g} at each)")
    rate = alarms["per_frame"]
    verdict.line(rate <= MAX_FALSE_PER_FRAME + SLACK, f"false positives {rate:.3g} a frame over {report['images']} frames (at most {MAX_FALSE_PER_FRAME:g})")
    mission = report["mission"]
    if not mission:
        verdict.missing.append("the mission-level measure: markers seen in 3 frames and their position error, from logged test flights (eval.py --flights)")
        return
    if not mission.get("markers") or mission.get("seen_fraction") is None or not mission.get("position_error_m"):
        verdict.missing.append("the mission-level measure is not whole: the markers seen in 3 frames, or their position error, is not in it")
        return
    if not mission["markers"] >= MIN_LAID_MARKERS:
        verdict.missing.append(f"the mission-level measure over {MIN_LAID_MARKERS} laid markers or more: this one has {mission['markers']}")
    verdict.notes.append(f"mission: {mission['seen_fraction']:.3f} of {mission['markers']} markers seen in 3 frames, position error {mission['position_error_m']['median']:.2f} m in the middle. The rule has no line for either")
    digits = mission.get("digits")
    verdict.notes.append("digits after the vote: not measured (no digit model was given)" if digits is None else f"digits after the vote: {digits['right']} right, {digits['wrong']} wrong, {digits['unread']} unread. The rule has no line for them")


def _latency(verdict: Verdict, model_id: str, entry: Dict[str, Any], report: Dict[str, Any]) -> None:
    if report["engine_sha256"] not in {engine["sha256"] for engine in entry["engines"]}:
        verdict.missing.append(f"the latency of an engine of {model_id}: this report is of another engine")
        return
    lacking = []
    if report["precision"] != "fp16" or list(report["input_shape"]) != model_registry.INPUT_SHAPE:
        lacking.append(f"at 736 x 1280 in fp16: this one is {report['input_shape']}, {report['precision']}")
    if not report["power_mode"] or report["power_mode"] == "unknown":
        lacking.append("with the power mode recorded")
    if not report["frames"] >= MIN_TIMED:
        lacking.append(f"over {MIN_TIMED} frames or more: this one has {report['frames']} frames")
    p50, p95 = report["detect_ms"]["p50"], report["detect_ms"]["p95"]
    if not 0.0 < p50 <= p95:
        lacking.append(f"whose numbers agree: p50 {p50} and p95 {p95} ms do not agree")
    verdict.missing += [f"a latency report {text}" for text in lacking]
    if not lacking:
        verdict.line(p95 <= MAX_P95_MS + SLACK, f"latency p95 {p95:.1f} ms in power mode {report['power_mode']} (at most {MAX_P95_MS:g} ms)")


def _parity(verdict: Verdict, model_id: str, entry: Dict[str, Any], report: Dict[str, Any], timed: Optional[str]) -> None:
    engines = {engine["sha256"] for engine in entry["engines"]}
    if report["engine_sha256"] not in engines or report["weights_sha256"] != entry["weights"]["sha256"] or (timed in engines and report["engine_sha256"] != timed):
        verdict.missing.append(f"the parity check of {model_id}'s timed engine: this one is of another engine or other weights")
        return
    if not report["images"] >= parity_tool.IMAGES:
        verdict.missing.append(f"a parity check on {parity_tool.IMAGES} pictures: this one has {report['images']} pictures")
        return
    if report["passed"] is not True or not report["loss"] <= parity_tool.MAX_LOSS + SLACK:
        verdict.failed.append(f"parity: the engine loses {report['loss']:.4f} of the weights' mAP50 (at most {parity_tool.MAX_LOSS:g})")


def judge(model_id: str, entry: Dict[str, Any], evaluation: Any, latency: Any, parity: Any, manifests: Any = det_manifest.FOLDER) -> Verdict:
    """The rule on this evidence. None is a report that was not given."""
    verdict = Verdict()
    if entry["marker_classes"] != "separate":
        verdict.missing.append("a model with separate marker classes: this one has them merged, and nothing in flight tells them apart again")
    if entry["task"] != "detect" or entry["status"] == "retired":
        verdict.missing.append(f"a detector in use: this is a {entry['status']} model for the task {entry['task']}")
    timed = latency.get("engine_sha256") if isinstance(latency, dict) else None
    parts: List[tuple] = [
        ("evaluation", "eval.py, mode full, on the test split", evaluation, lambda report: _evaluation(verdict, model_id, entry, report, timed, manifests)),
        ("latency", "latency.py, on the Jetson", latency, lambda report: _latency(verdict, model_id, entry, report)),
        ("parity", "parity.py, on the Jetson", parity, lambda report: _parity(verdict, model_id, entry, report, timed)),
    ]
    for kind, source, report, look in parts:
        _look(verdict, kind, source, report, look)
    others = [engine["file"] for engine in entry["engines"] if engine["sha256"] != timed]
    if timed and others:
        verdict.notes.append(f"not covered: {', '.join(others)}. These engines of the model were not evaluated, and the node warns when it starts with one")
    return verdict


def _look(verdict: Verdict, kind: str, source: str, report: Any, look: Callable[[Dict[str, Any]], None]) -> None:
    if report is None:
        verdict.missing.append(f"the {kind} report ({source})")
    elif not isinstance(report, dict) or report.get("kind") != kind:
        verdict.missing.append(f"the {kind} report ({source}): what was given is no {kind} report")
    else:
        try:
            look(report)
        except (KeyError, TypeError, ValueError, AttributeError, ZeroDivisionError) as error:
            verdict.missing.append(f"a whole {kind} report ({source}): this one has no usable {error}")


def as_report(model_id: str, entry: Dict[str, Any], verdict: Verdict, evidence: Dict[str, Path], evaluation: Dict[str, Any], latency: Dict[str, Any], parity: Dict[str, Any]) -> str:
    lines = [f"# Promotion of {model_id}", "", f"Written by `tools/training/promote.py` on {date.today().isoformat()}.", "", "```",
             f"python3 tools/training/promote.py --id {model_id} " + " ".join(f"--{kind} {path.name}" for kind, path in evidence.items()), "```", "",
             "## The rule", "", *(f"- {line}" for line in verdict.met), f"- parity: the engine loses {parity['loss']:.4f} of the weights' mAP50 on {parity['images']} pictures (at most {parity_tool.MAX_LOSS:g})", "",
             "## Beside the rule", "", *(f"- {line}" for line in verdict.notes), "",
             "## By class", "", "| Class | Objects | Recall | Precision | AP50 |", "| --- | --- | --- | --- | --- |",
             *(f"| {name} | {values['objects']} | " + " | ".join("-" if values.get(key) is None else f"{values[key]:.3f}" for key in ("recall", "precision", "ap50")) + " |" for name, values in evaluation["classes"].items()), "",
             "## Recall by height", "", "| Class | Height | Found | Recall |", "| --- | --- | --- | --- |",
             *(f"| {name} | {band['from_m']:g} to {band['to_m']:g} m | {band['found']} of {band['objects']} | {band['found'] / band['objects']:.3f} |"
               for name, _least, low, high in RECALLS for band in evaluation["classes"][name]["by_height"] if low <= band["from_m"] < high), "",
             "## Evidence", "", f"Tested on {evaluation['manifest']['id']} (sha256 `{evaluation['manifest']['sha256']}`), {evaluation['images']} frames. Run {entry['run']['id']} at {entry['run']['git_sha']}. Engine `{latency['engine_sha256']}`.", "",
             *(f"- {kind}: `{path.name}`, sha256 `{model_registry.sha256_of(path)}`" for kind, path in evidence.items()), ""]  # fmt: skip
    return "\n".join(lines)


def promote(registry: Dict[str, Any], registry_path: Any, model_id: str, engine_sha256: str, text: str, report: Path) -> List[str]:
    """Writes the report and the registry, with the engine it was decided on. Gives the models that were stepped down."""
    if report.exists():
        raise model_registry.RegistryError(f"{report.name} exists: a promotion's report is not written over")
    changed = copy.deepcopy(registry)
    task = changed["models"][model_id]["task"]
    before = [name for name, entry in changed["models"].items() if entry["task"] == task and entry["status"] == "promoted" and name != model_id]
    for name in before:
        changed["models"][name]["status"] = "candidate"
    place = report.resolve()
    where = place.relative_to(REPO).as_posix() if REPO in place.parents else report.name
    changed["models"][model_id].update(status="promoted", evaluation={"report": where, "sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(), "engine_sha256": engine_sha256})
    report.write_text(text, encoding="utf-8")
    try:
        registry_tool.save(changed, registry_path)
    except BaseException:
        report.unlink()
        raise
    return before


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Decide whether a model may be promoted, and promote it (DAT-05).")
    parser.add_argument("--id", required=True, help="the model's id in the registry")
    parser.add_argument("--evaluation", help="eval.py's report, mode full, test split")
    parser.add_argument("--latency", help="latency.py's report")
    parser.add_argument("--parity", help="parity.py's report")
    parser.add_argument("--report", help="where the promotion's report goes (default docs/results/<date>-promotion-<id>.md)")
    parser.add_argument("--check-only", action="store_true", help="say what the rule says and write nothing")
    parser.add_argument("--registry", default=str(registry_tool.REGISTRY), help=argparse.SUPPRESS)
    parser.add_argument("--manifests", default=str(det_manifest.FOLDER), help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    evidence = {kind: Path(getattr(args, kind)) for kind in ("evaluation", "latency", "parity") if getattr(args, kind)}
    try:
        registry = model_registry.load(args.registry)
        entry = registry_tool._model(registry, args.id)
        reports = {kind: json.loads(path.read_text(encoding="utf-8")) for kind, path in evidence.items()}
        verdict = judge(args.id, entry, *(reports.get(kind) for kind in ("evaluation", "latency", "parity")), args.manifests)
        if not verdict.may_promote:
            print(f"NOT PROMOTED: {args.id}", file=sys.stderr)
            for title, lines in (("missing", verdict.missing), ("falls short", verdict.failed), ("met", verdict.met)):
                for line in lines:
                    print(f"  {title}: {line}", file=sys.stderr)
            return 2 if verdict.missing else 1
        for line in (*verdict.met, *verdict.notes):
            print(f"  {line}")
        if args.check_only:
            print(f"{args.id} may be promoted. Nothing was written.")
            return 0
        report = Path(args.report) if args.report else REPO / "docs" / "results" / f"{date.today().isoformat()}-promotion-{args.id}.md"
        before = promote(registry, args.registry, args.id, reports["latency"]["engine_sha256"], as_report(args.id, entry, verdict, evidence, reports["evaluation"], reports["latency"], reports["parity"]), report)
    except (model_registry.RegistryError, OSError, ValueError) as error:
        print(f"promote: {error}", file=sys.stderr)
        return 2
    print(f"PROMOTED: {args.id}" + (f"; {', '.join(before)} is a candidate again" if before else "") + f". Commit {Path(args.registry).name} and {report.name}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
