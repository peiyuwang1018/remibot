---
layout: handbook
lang: zh-CN
translation_key: project-board
title: 项目进度
summary: 跟踪五条工作泳道，查看硬件升级、基线复现和应用实验的任务、依赖与工作记录。
section: Project
subgroup: current
nav_order: 19
widget: board
permalink: /guides/project-board_CN/
---

{% include board.html %}

### 和你的 agent 一起申领、更新和提交
{: #agent-prompt}

点开任务卡片，详情里的「任务 id」就是下面要填的名字。把整段复制给你的 agent（Claude Code、Codex 等都可以），只改前两行：第一行是你的缩写，第二行是这次要做的事。

```text
你在帮我参与 Remibot 项目（GitHub：peiyuwang1018/remibot）。我是 J。
这次要做的：申领任务 sim-env

请严格按下面的规则操作：
1. 看板数据在 gh-pages 分支的 _data/project.json，先读 _tools/check_board.py 开头的说明。只改和这次有关的任务，不改别人的任务。
2. 申领：先确认该任务 depends 里的任务都是 done，否则停下来告诉我。然后 owners 加上我的缩写，status 改为 active，dates 写成 ["今天", "预计完成日"]，日期格式 YYYY-MM-DD。
3. 更新进展：只改 detail，中英两版都要改，写清当前进展和卡在哪里。
4. 完成：status 改为 done，dates 的第二个日期改为今天；在 log 列表最前面加一条记录：date 为今天，title 和 note 都写成 ["English", "中文"] 两版，写清做了什么、结果、数据或代码在哪；tasks 写这条记录对应的任务 id（例如 ["sim-env"]），owners 写你的缩写（例如 ["J"]），周报靠这两个字段分组和按人筛选；有代码时 branch 写代码分支名，url 写 "/pull/PR编号" 或 "/commit/提交号"。
5. 改完运行 python3 _tools/check_board.py，必须是 0 findings；如果提示父任务状态不一致，按提示一起改。
6. 写代码时：从 main 拉分支（仿真相关的从 sim/il 拉），命名 feat/主题；先读任务说明（任务的 detail，以及 sim/tasks/ 里对应的文件）；提交前运行相关测试，把结果写进 PR。
7. 提交：看板改动放在 board/任务id 分支，代码放在 feat/主题 分支。推送后开 pull request（看板 → gh-pages，代码 → main 或 sim/il）。不要直接推送 main、sim/il、gh-pages，也不要自己合并。PR 描述写做了什么、怎么验证、还缺什么。没有推送权限就先 fork 再开 PR。
8. 最后把 PR 链接和改动摘要发给我。
```
{: .wrap}

第二行的常见写法：

- `申领任务 sim-env`
- `任务 sim-env 的进展：转换器能读 12 月 3 日的录制了，相机帧还没对齐`
- `任务 sim-env 已完成，代码在 feat/sim-env，PR #12`
- `开始为任务 sim-env 写代码`

Peiyu 审核后合并。看板改动合并到 gh-pages 后，网站几分钟内更新。
