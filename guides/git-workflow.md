---
layout: handbook
lang: en
translation_key: git-workflow
title: Git workflow
section: Start here
nav_order: 2
permalink: /guides/git-workflow/
legacy: mac-to-lab-pc
summary: Move a change from the Mac to the Ubuntu test bench and record the exact commit you tested.
---

## Hand off an Ubuntu work session

Start each session with a dated task brief. Include the base commit, code entry points, test commands, expected results and rollback. On the Ubuntu PC, verify the source on GitHub, implement on a task branch, test and commit. Return the commit, segment IDs and outstanding checks. Document reusable diagnostics in a guide and link each dated result from the work log. [Diagnose joint tracking](../record-a-run/#diagnose-tracking)

<span id="which-branch-should-i-use"></span>

## Branches and tags
{: #branches}

Since 30 November 2026, `main` is the only long-lived code branch. Use it unless a task brief names a feature branch.

| Name | Kind | Use |
| --- | --- | --- |
| `main` | branch | The 5-DOF arm without the lift column. Must pass the offline tests. |
| `feat/<topic>`, `fix/<topic>` | branch | One change at a time, branched from `main`. Deleted after it is merged. |
| `sim/il` | branch | Simulation work in `sim/` (pure Python, no ROS), on top of `main`. |
| `gh-pages` | branch | This handbook and the work log. |
| `v0.3-5dof-lift` | tag | Last version with the lift column (the course demo), the old `main` at `a11ee42`. |
| `hw-YYYY-MM-DD-<topic>` | tag | A commit that passed a hardware check on that date. Record the segment IDs in the work log. |
| `archive/<name>` | tag | Work that is kept but not developed further. `archive/wip-local-2026-11-29` holds the uncommitted iteration-4 motor-parameter skeleton (mock service, `remibot_interfaces`) found on the lab PC. |

A branch name points to a line of work. A commit ID identifies a fixed revision. Save the commit ID with each experiment so the same code can be recovered after its branch is deleted. Links in older log entries use commit IDs and keep working.

### Tidy-up on 6 December 2026

`feat/gravity-compensation` was fully contained in `feat/impedance-control`, which had become the working line (impedance, drag teaching, console, mock profile, licence). `main` was fast-forwarded to it ([`962096e`](https://github.com/peiyuwang1018/remibot/commit/962096e)) and both branches were deleted. Older pages and log entries name these branches together with commit IDs; the commits are all on `main`.

### Tidy-up on 30 November 2026

The three lab branches formed one linear chain on top of `main`: `lab/tracking-recordings` → `lab/gravity-compensation` → `lab/console-no-lift`. `main` was fast-forwarded to the end of the chain ([`c7bf672`](https://github.com/peiyuwang1018/remibot/commit/c7bf6723e3818adf50f881354b9bfb70a5ff20ac)) and the `lab/*` branches were deleted. Merged `fix/*`, `iter*/*` and `polish/*` branches were deleted from the lab PC. Branches from the squash-merged PRs #1–#8 are not ancestors of `main`; their history is kept in those [pull requests](https://github.com/peiyuwang1018/remibot/pulls?q=is%3Apr+is%3Amerged). Nothing was lost: every commit is reachable from `main`, `gh-pages` or a tag. The steps are in [`scripts/repo_tidy.sh`](https://github.com/peiyuwang1018/remibot/blob/c7bf6723e3818adf50f881354b9bfb70a5ff20ac/scripts/repo_tidy.sh), which runs as a dry run unless given `--apply`.

## Roadmap

The repository was renamed from `kitchen_arm_ws` to `remibot` on 30 November 2026, so the 5-DOF and 6-DOF arms share one history. GitHub redirects the old repository URLs; this handbook moved to `peiyuwang1018.github.io/remibot/`. The local folder `~/kitchen_arm_ws` keeps its name.

| Stage | Branch | End point |
| --- | --- | --- |
| Gravity compensation on the 5-DOF arm | `main` (from `feat/gravity-compensation`, merged 6 Dec 2026) | Measured holding torque explained by the model within the agreed tolerance; tag `hw-…` |
| Impedance control on the 5-DOF arm | `main` (from `feat/impedance-control`, merged 6 Dec 2026) | Impedance mode with gravity feedforward holds and follows poses on hardware; tag `hw-…` once the J2 actuator is replaced |
| Simulation and imitation learning | `sim/il` | MuJoCo model, tasks, demonstrations and evaluation in `sim/`; merged into `main` when the pipeline is stable |
| Freeze the 5-DOF version | `main` | Tag `v1.0-5dof`. Later 5-DOF fixes go on a `maint/5dof` branch created from that tag. |
| 6-DOF arm | `main` | Restructured around the new URDF in the same repository |

## Develop on the Mac

Set `branch` to a new descriptive name with the `feat/` or `fix/` prefix. Stage the specific file you edited.

```bash
cd ~/kitchen_arm_ws  # or the actual Mac checkout
git status -sb
git fetch origin
branch=feat/my-change
git switch -c "$branch" origin/main
# Edit and review the file.
git diff
printf "Edited file path: "
IFS= read -r changed_file
git add -- "$changed_file"
git commit -m "Describe the change"
git push -u origin "$branch"
git rev-parse --short HEAD
```

## Test on the Ubuntu PC

Stop the running console with `bash scripts/stop_kitchen_arm.sh`, check for local edits, then use a fresh terminal on the bench PC. Replace `main` with the feature branch when testing one.

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch --prune origin
git switch main
git pull --ff-only
git rev-parse --short HEAD
source /opt/ros/humble/setup.bash
source ~/motor_test_ws/install/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
for test_file in src/remibot_console/test/test_*.py; do python3 -m pytest -q "$test_file"; done
```

Compare the short SHA with the Mac and record it with the test outcome. If `git status -sb` lists edited calibration or source files, inspect them with `git diff` before switching. Run the test files one at a time: a combined run can stop when two tests create different Qt application types.

## Finish a change

1. Offline tests pass on the branch.
2. Hardware check, if the change affects motion: follow the check list in the relevant guide and record the SHA and segment IDs in the work log.
3. Merge into `main`. A fast-forward is enough when `main` has not moved: `git switch main && git merge --ff-only "$branch" && git push origin main`. Otherwise open a pull request.
4. Delete the branch: `git push origin --delete "$branch"` and `git branch -d "$branch"`.
5. If the hardware check passed, tag it: `git tag -a hw-2026-12-02-gravity -m "…" && git push origin hw-2026-12-02-gravity`.

On other computers, `git fetch --prune origin` removes the deleted remote names. GitHub keeps the discussion and changes in [merged pull requests](https://github.com/peiyuwang1018/remibot/pulls?q=is%3Apr+is%3Amerged).

## Publish a handbook edit

The site builds from the `gh-pages` branch. A separate checkout lets you edit the page while keeping the code checkout on `main`. From the code checkout, create the handbook worktree once:

```bash
git fetch origin
git worktree add ../remibot-handbook gh-pages
cd ../remibot-handbook
# Example: edit the Git workflow chapter.
git diff -- guides/git-workflow.md guides/git-workflow_CN.md
git add guides/git-workflow.md guides/git-workflow_CN.md
git commit -m "Update the lab handbook"
git push origin gh-pages
```

Edit matching English and Chinese Markdown files together, for example `guides/git-workflow.md` and `guides/git-workflow_CN.md`. The pair shares a `translation_key`.

[View repository Actions](https://github.com/peiyuwang1018/remibot/actions).
