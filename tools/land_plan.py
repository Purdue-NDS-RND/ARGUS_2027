#!/usr/bin/env python3
"""Write docs/build/land_plan.json: which commits of the integration branch land with which landing group.

  python3 tools/land_plan.py                     # from origin/platform/build-2027, into docs/build/land_plan.json
  python3 tools/land_plan.py --check             # write nothing; exit 1 if the committed file is not what would be written
  python3 tools/land_plan.py --branch <ref> --base <ref> --out <file>

The integration branch is never merged whole: `/land` puts one landing group at a time on a branch off main
(.claude/skills/land/SKILL.md). This is the list it works from. Standard library and git only.

The groups are the `land` fields of the ledger (docs/build/features.json, read from the branch itself), in the
ledger's order. A row whose status is LEAD, HUMAN or HOLD-DATA is not landed and gives no group. Each group lists its
commits in commit order. A commit is placed by its subject alone, never by its body:

  "<ID>: ..."              the group of the feature <ID>
  "G0: ...", "G0-W2: ..."  a gate result (^G[0-9](-W[0-9])?:): the furthest group, in land order, that any commit
                           before it has reached, so a gate lands with the last of what it flew
  a merge commit           nowhere: main's own commits come with main
  a commit that changes only PROGRESS.md and features.json
                           nowhere: /land keeps both as main has them, so there is nothing to pick

and four commits are placed by hand (PLACED, NOWHERE), each with its reason. A commit that fits none of these stops
the tool: nothing is left out without a line that says so.

One group is not in the ledger: POST, the last. From the commit POST_FROM on (the cleanup after the build), every
commit lands there whatever its subject says, unless PLACED names it. Those commits change files that many groups
bring, so they apply only once every group has landed.

Exit code 0 when the file is written (or, with --check, is current), 1 when it is not current or a commit cannot be
placed, 2 when git or the ledger cannot be read.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Collection, Dict, List, Optional, Sequence, Set, Tuple

REPO = Path(__file__).resolve().parents[1]
BRANCH, BASE = "origin/platform/build-2027", "origin/main"
OUT = REPO / "docs" / "build" / "land_plan.json"
NOT_LANDED = ("LEAD", "HUMAN", "HOLD-DATA")  # the lead's statuses: these rows have nothing to land
GATE = re.compile(r"^G[0-9](-W[0-9])?:")
FEATURE = re.compile(r"^([A-Z]+-[0-9]+[a-z]?):")
# Commits whose subject names one feature and whose change belongs with another group, by the start of their sha.
PLACED = {
    "8fb0023": ("L12", "its subject says SIM-05; it lands with L12"),
    "0a60a2e": ("L12", "its subject says SIM-05; it lands with L12"),
    "7601ee7": ("L14", "its subject says LOC-5; it lands with L14"),
}
POST, POST_FROM = "POST", "69918b5"
POST_WHY = "the cleanup after the build: these commits change files from many groups, so they land after every group of the ledger"
RECORDS = ("docs/build/PROGRESS.md", "docs/build/features.json")  # /land keeps these as main has them
RECORDS_WHY = "it changes only the build's records (PROGRESS.md, features.json), which stay as main has them: nothing to pick"
NOWHERE = {"183492c": "a line in the build log taken out again: nothing to land"}


class PlanError(ValueError):
    """A commit that cannot be placed, or a ledger that cannot be read. The message says which."""


def land_order(features: Sequence[dict]) -> Tuple[List[str], Dict[str, str]]:
    """(the landing groups in the ledger's order, {feature id: its group}), without the rows that are not landed."""
    groups: List[str] = []
    group_of: Dict[str, str] = {}
    for row in features:
        group = row.get("land")
        if row.get("status") in NOT_LANDED or not group:
            continue
        group_of[row["id"]] = group
        if group not in groups:
            groups.append(group)
    return groups, group_of


def _by_hand(table: dict, sha: str):
    return next((value for prefix, value in table.items() if sha.startswith(prefix)), None)


def plan(features: Sequence[dict], commits: Sequence[Tuple[str, str, bool]], records_only: Collection[str] = ()) -> dict:
    """The plan for `commits`, each (sha, subject, is a merge), oldest first. Raises PlanError for a commit with no place.

    `records_only` holds the shas of the commits that change nothing but RECORDS."""
    groups, group_of = land_order(features)
    placed: Dict[str, List[dict]] = {group: [] for group in groups}
    nowhere: List[dict] = []
    furthest = -1  # the index, in land order, of the furthest group any commit so far has gone to
    unplaced: List[str] = []
    post: List[dict] = []  # the commits from POST_FROM on
    in_post = False
    for order, (sha, subject, is_merge) in enumerate(commits, start=1):
        entry = {"order": order, "sha": sha, "subject": subject}
        why_nowhere = "a merge commit" if is_merge else _by_hand(NOWHERE, sha) or (RECORDS_WHY if sha in records_only else None)
        if why_nowhere:
            nowhere.append({**entry, "why": why_nowhere})
            continue
        by_hand = _by_hand(PLACED, sha)
        feature = FEATURE.match(subject)
        in_post = in_post or sha.startswith(POST_FROM)
        if by_hand:
            group, entry["why"] = by_hand
        elif in_post:
            post.append(entry)
            continue
        elif GATE.match(subject):
            if furthest < 0:
                unplaced.append(f"{sha[:7]} {subject}: a gate result before any feature's commit")
                continue
            group, entry["why"] = groups[furthest], "a gate result: with the furthest group reached before it"
        elif feature and feature.group(1) in group_of:
            group = group_of[feature.group(1)]
        else:
            unplaced.append(f"{sha[:7]} {subject}")
            continue
        if group not in placed:
            unplaced.append(f"{sha[:7]} {subject}: placed by hand in {group}, which is not a landing group")
            continue
        placed[group].append(entry)
        furthest = max(furthest, groups.index(group))
    if unplaced:
        raise PlanError("no landing group for: " + "; ".join(unplaced) + ". A subject must start with a landed feature's ID or a gate's name, or the commit be named in PLACED or NOWHERE (tools/land_plan.py)")
    made = [{"group": group, "features": [fid for fid, g in group_of.items() if g == group], "commits": placed[group]} for group in groups]
    if post:
        named = [match.group(1) for match in (FEATURE.match(entry["subject"]) for entry in post) if match]
        made.append({"group": POST, "features": list(dict.fromkeys(named)), "why": POST_WHY, "commits": post})
    return {"groups": made, "nowhere": nowhere}


def _git(*args: str) -> str:
    done = subprocess.run(["git", "-C", str(REPO), *args], capture_output=True, text=True)
    if done.returncode != 0:
        raise OSError(f"git {' '.join(args)}: {done.stderr.strip() or 'failed'}")
    return done.stdout


def read_branch(branch: str, base: str) -> Tuple[List[dict], List[Tuple[str, str, bool]], str, Set[str]]:
    """(the ledger's rows as the branch has them, the branch's commits that the base has not, oldest first, the branch's
    head, the shas of the commits that change only RECORDS)."""
    try:
        features = json.loads(_git("show", f"{branch}:docs/build/features.json"))["features"]
        if not isinstance(features, list) or not all(isinstance(row, dict) and isinstance(row.get("id"), str) for row in features):
            raise TypeError("every row must be an object with an id")
    except (json.JSONDecodeError, KeyError, TypeError) as problem:
        raise OSError(f"{branch}:docs/build/features.json is not a ledger ({problem})") from None
    commits: List[Tuple[str, str, bool]] = []
    records_only: Set[str] = set()
    # One record per commit, set off by bytes no subject holds: a subject may itself start with the word "commit".
    for record in _git("log", "--reverse", "--topo-order", "--name-only", "--format=%x01%H%x00%P%x00%s", f"{base}..{branch}").split("\x01")[1:]:
        header, _, names = record.partition("\n")
        sha, parents, subject = header.split("\x00", 2)
        is_merge = len(parents.split()) > 1
        commits.append((sha, subject, is_merge))
        files = [name for name in names.splitlines() if name]
        if not is_merge and files and all(name in RECORDS for name in files):
            records_only.add(sha)
    return features, commits, _git("rev-parse", branch).strip(), records_only


def as_text(made: dict, branch: str, head: str) -> str:
    about = ("Which commits of the integration branch land with which landing group, in the order to pick them. Written by tools/land_plan.py "
             "from the branch's own ledger and commit subjects; /land reads it. Do not edit by hand: run the tool again.")  # fmt: skip
    return json.dumps({"_about": about, "branch": branch, "head": head, **made}, indent=1) + "\n"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Write the landing plan: each landing group's commits, from the integration branch.")
    parser.add_argument("--branch", default=BRANCH, help=f"the integration branch (default: {BRANCH})")
    parser.add_argument("--base", default=BASE, help=f"what its commits are counted from (default: {BASE})")
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--check", action="store_true", help="write nothing; exit 1 if the file is not what would be written now")
    args = parser.parse_args(argv)
    try:
        features, commits, head, records_only = read_branch(args.branch, args.base)
        text = as_text(plan(features, commits, records_only), args.branch, head)
    except OSError as problem:
        print(f"land_plan: {problem}", file=sys.stderr)
        return 2
    except PlanError as problem:
        print(f"land_plan: {problem}", file=sys.stderr)
        return 1
    made = json.loads(text)
    with_commits = [group for group in made["groups"] if group["commits"]]
    count = sum(len(group["commits"]) for group in made["groups"])
    summary = f"{len(made['groups'])} groups ({len(with_commits)} with commits), {count} commits, {len(made['nowhere'])} placed nowhere; {args.branch} at {head[:7]}"
    if args.check:
        current = args.out.is_file() and args.out.read_text() == text
        print(f"land_plan: {args.out} is {'current' if current else 'NOT what the branch gives now: run tools/land_plan.py'} ({summary})")
        return 0 if current else 1
    args.out.write_text(text)
    print(f"land_plan: wrote {args.out}: {summary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
