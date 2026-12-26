---
name: land
description: Prepare the next landing group from the platform/build-2027 integration branch as its own branch off origin/main, ready for the lead to run /ship. Never opens, merges or approves a pull request. Person-invoked only.
disable-model-invocation: true
argument-hint: "[<group, e.g. L06 or CEN-14>]"
---

Prepare a landing group for review. Group, if given: $ARGUMENTS

The integration branch is never merged whole. Each landing group (the `land` field in `docs/build/features.json`; a feature whose group is its own ID lands alone; and one group that is not in the ledger, `POST`, the last, which holds the cleanup commits made after the build) becomes one branch off `origin/main` holding only that group's commits, so the lead reviews a few related features at a time. Which commits belong to which group is in `docs/build/land_plan.json` on `main`, written by `tools/land_plan.py` from the integration branch's ledger and commit subjects. What has already landed is recorded on `main` in `docs/build/landed.txt`, one line per integration-branch commit: `<sha> <ID or gate> <group>`. Stop and report at any "stop".

## 1. Preconditions

- Run this only when no `/build` session is working in this checkout; it switches branches.
- `git fetch origin`. Stop if `git status --short` shows changes.
- Read the ledger and the landed list from the remote branches, not the working tree:
  `git show origin/platform/build-2027:docs/build/features.json` and `git show origin/main:docs/build/landed.txt` (the file may not exist yet: nothing has landed).
- The plan must be the branch's: `python3 tools/land_plan.py --check` (run from a checkout of `origin/main`) must say `is current`. If it does not, the integration branch has moved since the plan was written: stop, and say that `tools/land_plan.py` has to be run and its new `docs/build/land_plan.json` landed first (through `/ship`, like any change).

## 2. Choose the group

- If a group was given, use it. Otherwise take the first group, in the plan's order (which is the ledger's), that has a commit not yet in landed.txt.
- A group with no commits in the plan, or with every commit already in landed.txt, has nothing to land: skip it and say so. If that was the group asked for, stop there.
- `POST` has no rows of its own in the ledger: it lands only when every other group in the plan is in landed.txt, and the two checks below do not apply to it. Its branch is `platform/land-post`.
- Every feature in the group must be DONE or PARTIAL. A BLOCKED feature that nothing else in the group depends on is left out and named in the report; otherwise stop and say which rows are missing.
- Every dependency outside the group must already be in landed.txt (`python3 tools/build_ledger.py --ledger <copy of the remote ledger> group <name>` lists them). If one is only on an open landing branch, stop: that pull request has to merge first.
- Branch: `<area>/land-<group in lower case>`, where the area is `sim` for SIM features, `centring` for CEN, `localisation` for LOC, `recovery` for REC and `platform` for everything else (the area of most features in the group). Stop if that branch already exists on origin and its pull request hasn't merged.

## 3. Collect the commits

Take the group's commits from the plan, never from `git log --grep`: a `--grep` for gate results also matches lines in commit bodies and every gate that has not landed yet, so the first group picked up nineteen commits and stopped on a conflict.

```bash
git show origin/main:docs/build/land_plan.json | python3 -c 'import json, sys; [print(c["sha"], c["subject"]) for g in json.load(sys.stdin)["groups"] if g["group"] == sys.argv[1] for c in g["commits"]]' <group>
```

- The list is already in commit order, and holds the group's features' commits, their late fixes, the gate results that land with the group, and the few commits placed there by hand (each has a `why`). Pick these and no others.
- Drop every sha that is in landed.txt, then show the list to the lead before applying it.
- A commit listed under `nowhere` in the plan is never picked.

## Group notes

- **L11.** After the picks, `scripts/check.sh` must have the line `run_test "" sim/test/test_ab.py` in its cv2/numpy/yaml block: add it if the picks did not, right after `run_test "" sim/test/test_gates.py` (where the integration branch has it, so the later commit that brings the line merges without a second copy), in the commit that records the landing. The pull request's description must carry this line, word for word, which the lead gave: `[tuning: ring_fit max_height_m 6.0 to 8.0, the value the near-field ring fit was proven at]`. Tell the lead to put it in the description when running `/ship`.
- **POST.** The ten commits of the cleanup after the build (`69918b5` to `e9082ea`: eight fixes and the G0 and G2 results of 26 November), and any commit made on the integration branch after them. They change files that many groups bring, so they are in no feature's group and land last, after `SIM-12`. In 'What changed', name the features from the plan's `features` list for `POST`.
- **L13 and L14 land as one pull request.** Asked for either, build one branch, `<area>/land-l13-l14`, with L13's commits and then L14's, each list from the plan; landed.txt gets every sha with its own group.

## 4. Build the branch

```bash
git switch -c <branch> origin/main
for sha in <the collected shas, oldest first>; do
  git cherry-pick --no-commit "$sha" || true
  git checkout origin/main -- docs/build/PROGRESS.md docs/build/features.json
  if git diff --cached --quiet && [ -z "$(git diff --name-only --diff-filter=U)" ]; then git cherry-pick --quit; continue; fi
  git commit -C "$sha"
done
```

- `PROGRESS.md` and `features.json` stay as they are on main; the checkout above resolves their expected conflicts.
- A conflict in `scripts/check.sh`: resolve only the conflicted part. There, keep main's lines plus the picked commit's own new lines (its `run_test` lines; `git show <sha> -- scripts/check.sh` shows which it added), each in the block the commit put it in, right after the nearest line above it on the commit's side that main already has (first in the conflicted part if there is none). Lines the commit only carries from features that have not landed are not its own: leave them out.
- Any other conflict: keep both behaviours if that is clearly right and the tests agree; otherwise `git cherry-pick --abort`, delete the branch, and stop with the conflict shown.
- Last, append one line per applied sha to `docs/build/landed.txt` (`<sha> <ID or gate> <group>`, the integration-branch sha, not the new one) and commit it as `Land <group>: record landed commits`.

## 5. Check and hand over

```bash
CHECK_STRICT=1 PR_TITLE=local PR_BODY=local scripts/check.sh
```

It must end in exactly `OK`. If it fails, show the failing part and stop; don't fix code here.

Report to the lead:

- the branch, the features in it (with their notes files `docs/build/notes/<ID>.md`), any late fixes and gate results it carries, and any BLOCKED feature left out;
- the check result;
- "Run `/ship` on this branch. Start 'What changed' with `Landing group <group>: <IDs>`."

Don't push the branch, open the pull request, merge or approve anything here: `/ship` and the lead do that. This skill never commits to `platform/build-2027`.
