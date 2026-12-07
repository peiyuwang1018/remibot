#!/usr/bin/env python3
"""Check the board data (_data/project.json) for drift between tasks, parents and the log.

    python3 _tools/check_board.py

Reports, without changing anything:
- unknown ids in `parent` or `depends`, duplicate ids;
- a parent whose status does not follow its children (done only when all children are done,
  in progress when any child is in progress);
- a task in progress or planned whose end date has passed;
- a task marked done whose dependencies are not done, or without a completion date;
- missing English or Chinese title or detail;
- board ids in the experiment roadmap (_data/roadmap.yml) that do not exist;
- log entries: unknown ids in `tasks`, `owners` that are not initials.

Log entries may name the tasks they report on (`tasks`, board ids) and who did the work
(`owners`, initials as in tasks). The weekly brief groups entries by the goal of their first
task and filters them by owner (an entry without `owners` takes its tasks' owners).
Exit code 1 if anything is reported.
"""
import datetime as dt
import json
import re
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
data = json.loads((root / "_data" / "project.json").read_text(encoding="utf-8"))
tasks = data["tasks"]
by_id = {}
problems = []
for t in tasks:
    if t["id"] in by_id:
        problems.append(f"duplicate id {t['id']}")
    by_id[t["id"]] = t
children = {}
for t in tasks:
    if t.get("parent"):
        if t["parent"] not in by_id:
            problems.append(f"{t['id']}: unknown parent {t['parent']}")
        children.setdefault(t["parent"], []).append(t)
    for dep in t.get("depends") or []:
        if dep not in by_id:
            problems.append(f"{t['id']}: unknown dependency {dep}")
    for field in ("title", "detail"):
        value = t.get(field)
        if not value or len(value) != 2 or not all(value):
            problems.append(f"{t['id']}: {field} needs an English and a Chinese text")

today = dt.date.today().isoformat()
for t in tasks:
    kids = children.get(t["id"], [])
    if kids:
        states = {k["status"] for k in kids}
        expected = "done" if states == {"done"} else "active" if "active" in states else None
        if expected and t["status"] != expected:
            problems.append(f"{t['id']}: status {t['status']}, children suggest {expected} ({sorted(states)})")
        if t["status"] == "done" and states != {"done"}:
            problems.append(f"{t['id']}: done but children are {sorted(states)}")
    if t["status"] != "done" and t.get("dates") and t["dates"][1] < today:
        problems.append(f"{t['id']}: {t['status']} but its end date {t['dates'][1]} has passed")
    if t["status"] == "done" and not t.get("dates"):
        problems.append(f"{t['id']}: done without a completion date")
    if t["status"] == "done":
        open_deps = [d for d in t.get("depends") or [] if d in by_id and by_id[d]["status"] != "done"]
        if open_deps:
            problems.append(f"{t['id']}: done while dependencies are open: {open_deps}")

for entry in data["log"]:
    for ref in entry.get("tasks") or []:
        if ref not in by_id:
            problems.append(f"log {entry['date']} {entry['title'][0]!r}: unknown task {ref}")
    for who in entry.get("owners") or []:
        if not re.fullmatch(r"[A-Z]{1,3}", str(who)):
            problems.append(f"log {entry['date']} {entry['title'][0]!r}: owner {who!r} is not initials")

roadmap = root / "_data" / "roadmap.yml"
if roadmap.exists():
    for line in roadmap.read_text(encoding="utf-8").splitlines():
        m = re.match(r"\s*(goals|tasks):\s*\[(.*)\]", line)
        for ref in (m.group(2).split(",") if m else []):
            ref = ref.strip()
            if ref and ref not in by_id:
                problems.append(f"roadmap.yml: unknown board id {ref}")

for p in problems:
    print(p)
print(f"{len(tasks)} tasks, {len(data['log'])} log entries, {len(problems)} findings")
sys.exit(1 if problems else 0)
