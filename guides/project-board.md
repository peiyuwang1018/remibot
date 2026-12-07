---
layout: handbook
lang: en
translation_key: project-board
title: Project board
summary: Follow the rebuild, baseline reproduction and application experiment across five workstreams.
section: Project
subgroup: current
nav_order: 19
widget: board
permalink: /guides/project-board/
---

{% include board.html %}

### Claim, update and submit with your agent
{: #agent-prompt}

Open a card: the task id in its details is the name to use below. Copy the whole block to your agent (Claude Code, Codex or similar) and change only the first two lines: your initial, and what you want done this time.

```text
You are helping me work on the Remibot project (GitHub: peiyuwang1018/remibot). I am J.
This time: claim task sim-env

Follow these rules exactly:
1. The board data is _data/project.json on the gh-pages branch; read the notes at the top of _tools/check_board.py first. Change only the tasks this request is about, never someone else's task.
2. Claim: first check that every task in its depends is done; if not, stop and tell me. Then add my initial to owners, set status to active and dates to ["today", "expected end"], dates as YYYY-MM-DD.
3. Progress update: change only detail, both the English and the Chinese text, saying what is done and what is blocking.
4. Done: set status to done and the second date to today; add an entry at the top of the log list with date today, title and note both as ["English", "中文"], saying what was done, the result and where the data or code is; tasks lists the task ids it reports on (e.g. ["sim-env"]) and owners your initials (e.g. ["J"]), which the weekly brief uses to group and filter; for code, branch is the code branch and url is "/pull/<number>" or "/commit/<id>".
5. Run python3 _tools/check_board.py afterwards; it must report 0 findings. If it reports a parent status mismatch, fix that parent as well.
6. For code: branch from main (from sim/il for simulation work) as feat/<topic>; read the task brief first (the task's detail and any matching file in sim/tasks/); run the relevant tests before committing and put the results in the pull request.
7. Submit: board changes on a branch board/<task id>, code on feat/<topic>. Push and open a pull request (board → gh-pages, code → main or sim/il). Never push to main, sim/il or gh-pages directly and never merge yourself. The description says what changed, how it was checked and what is still missing. Without push access, fork first and open the pull request from the fork.
8. Finally, send me the pull request link and a short summary of the change.
```
{: .wrap}

Typical second lines:

- `This time: claim task sim-env`
- `This time: progress on sim-env: the converter reads the 3 Dec recordings, camera frames not aligned yet`
- `This time: sim-env is done, code on feat/sim-env, PR #12`
- `This time: start coding for task sim-env`

Peiyu reviews and merges. After a board change is merged into gh-pages, the site updates within a few minutes.
