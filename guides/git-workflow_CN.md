---
layout: handbook
lang: zh-CN
translation_key: git-workflow
title: Git 工作流
section: Start here
nav_order: 2
permalink: /guides/git-workflow_CN/
legacy: mac-to-lab-pc
summary: 把改动从 Mac 送到 Ubuntu 实验台，并为每次实验保存准确的提交号。
---

## 交接一次 Ubuntu 工作

每次开始前写一份带日期的任务说明，包括基线提交、代码入口、测试命令、预期结果和回退方法。在 Ubuntu 电脑上先核对 GitHub 上的源码，在任务分支上实现、测试并提交。结束时交回提交号、片段 ID 和尚未完成的检查。可复用的诊断方法写进指南，每次带日期的结果从工作日志链接过去。[诊断关节跟踪](../record-a-run_CN/#diagnose-tracking)

<span id="which-branch-should-i-use"></span>

## 分支与标签
{: #branches}

从 2026 年 11 月 30 日起，`main` 是唯一长期存在的代码分支。除非任务说明指定了功能分支，否则一律使用 `main`。

| 名称 | 类型 | 用途 |
| --- | --- | --- |
| `main` | 分支 | 不带升降台的 5-DOF 机械臂，必须通过离线测试 |
| `feat/<主题>`、`fix/<主题>` | 分支 | 一次一个改动，从 `main` 拉出，合并后删除 |
| `sim/il` | 分支 | `sim/` 中的仿真工作（纯 Python，不依赖 ROS），基于 `main`。 |
| `gh-pages` | 分支 | 本手册和工作日志 |
| `v0.3-5dof-lift` | 标签 | 最后一个带升降台的版本（课程演示），即原来 `main` 的 `a11ee42` |
| `hw-YYYY-MM-DD-<主题>` | 标签 | 当天通过实机检查的提交；片段 ID 记在工作日志里 |
| `archive/<名称>` | 标签 | 保留但不再开发的工作。`archive/wip-local-2026-11-29` 保存了实验室电脑上发现的、未提交的第 4 轮电机参数框架（mock 服务、`remibot_interfaces`） |

分支名指向一条开发线，提交号标识一个固定版本。每次实验都记下提交号，分支删除后仍能找回同一份代码。旧日志条目里的链接用的是提交号，继续有效。

### 2026 年 12 月 6 日的整理

`feat/gravity-compensation` 已全部包含在 `feat/impedance-control` 里，而后者已经成为实际的工作主线（阻抗、拖动示教、上位机、mock 模式、许可证）。`main` 快进到它（[`962096e`](https://github.com/peiyuwang1018/remibot/commit/962096e)），两个分支随后删除。旧页面和日志里提到这两个分支时都附有提交号，这些提交都在 `main` 上。

### 2026 年 11 月 30 日的整理

三个实验分支在 `main` 之上是一条线性链：`lab/tracking-recordings` → `lab/gravity-compensation` → `lab/console-no-lift`。`main` 已快进到链的末端（[`c7bf672`](https://github.com/peiyuwang1018/remibot/commit/c7bf6723e3818adf50f881354b9bfb70a5ff20ac)），`lab/*` 分支已删除。实验室电脑上已合并的 `fix/*`、`iter*/*`、`polish/*` 分支也已删除。通过 PR #1–#8 压缩合并的分支，末端不在 `main` 的历史里，其历史保留在这些 [PR](https://github.com/peiyuwang1018/remibot/pulls?q=is%3Apr+is%3Amerged) 中。没有丢失任何内容：每个提交都能从 `main`、`gh-pages` 或某个标签找到。具体步骤见 [`scripts/repo_tidy.sh`](https://github.com/peiyuwang1018/remibot/blob/c7bf6723e3818adf50f881354b9bfb70a5ff20ac/scripts/repo_tidy.sh)，不加 `--apply` 时只演练、不改动。

## 路线

2026 年 11 月 30 日，仓库由 `kitchen_arm_ws` 改名为 `remibot`，5-DOF 和 6-DOF 共用同一份历史。GitHub 会把旧仓库地址自动跳转过去；本手册的网址改为 `peiyuwang1018.github.io/remibot/`。本地文件夹 `~/kitchen_arm_ws` 名字不变。

| 阶段 | 分支 | 完成标准 |
| --- | --- | --- |
| 5-DOF 重力补偿 | `main`（来自 `feat/gravity-compensation`，2026-12-06 合并） | 实测保持力矩能被模型在约定误差内解释；打 `hw-…` 标签 |
| 5-DOF 阻抗控制 | `main`（来自 `feat/impedance-control`，2026-12-06 合并） | 阻抗模式加重力前馈，在实机上能保持和跟随姿态；J2 执行器更换后打 `hw-…` 标签 |
| 仿真与模仿学习 | `sim/il` | `sim/` 中的 MuJoCo 模型、任务、示范和评估；流程稳定后合入 `main` |
| 冻结 5-DOF 版本 | `main` | 打 `v1.0-5dof` 标签；之后 5-DOF 的修复放在从该标签拉出的 `maint/5dof` 分支 |
| 6-DOF 机械臂 | `main` | 在同一仓库中围绕新 URDF 重构 |

## 在 Mac 上开发

把 `branch` 设成带 `feat/` 或 `fix/` 前缀的新名字，只暂存你改过的文件。

```bash
cd ~/kitchen_arm_ws  # 或 Mac 上实际的检出目录
git status -sb
git fetch origin
branch=feat/my-change
git switch -c "$branch" origin/main
# 编辑并检查文件
git diff
printf "Edited file path: "
IFS= read -r changed_file
git add -- "$changed_file"
git commit -m "Describe the change"
git push -u origin "$branch"
git rev-parse --short HEAD
```

## 在 Ubuntu 电脑上测试

先用 `bash scripts/stop_kitchen_arm.sh` 停掉正在运行的上位机，确认没有本地改动，再在实验台电脑上开新终端。测试功能分支时，把 `main` 换成分支名。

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

核对短提交号与 Mac 上的一致，并和测试结果一起记录。如果 `git status -sb` 列出改过的标定或源码文件，切换前先用 `git diff` 查看。测试文件要逐个运行：一起运行时，两个测试会创建不同类型的 Qt 应用，可能中途退出。

## 完成一个改动

1. 分支上离线测试通过。
2. 如果改动影响运动，按相关指南的检查清单做实机检查，把提交号和片段 ID 记进工作日志。
3. 合并到 `main`。`main` 没有新提交时直接快进即可：`git switch main && git merge --ff-only "$branch" && git push origin main`；否则开一个 PR。
4. 删除分支：`git push origin --delete "$branch"`，再 `git branch -d "$branch"`。
5. 实机检查通过的，打标签：`git tag -a hw-2026-12-02-gravity -m "…" && git push origin hw-2026-12-02-gravity`。

在其他电脑上运行 `git fetch --prune origin` 即可清掉已删除的远端分支名。讨论和改动保留在 GitHub 的[已合并 PR](https://github.com/peiyuwang1018/remibot/pulls?q=is%3Apr+is%3Amerged) 里。

## 发布手册修改

网站从 `gh-pages` 分支构建。单独检出一份，就可以在编辑网页的同时让代码目录保持在 `main`。在代码目录里创建一次手册工作树：

```bash
git fetch origin
git worktree add ../remibot-handbook gh-pages
cd ../remibot-handbook
# 示例：编辑 Git 工作流一章
git diff -- guides/git-workflow.md guides/git-workflow_CN.md
git add guides/git-workflow.md guides/git-workflow_CN.md
git commit -m "Update the lab handbook"
git push origin gh-pages
```

中英文 Markdown 要一起改，例如 `guides/git-workflow.md` 和 `guides/git-workflow_CN.md`，两者共用同一个 `translation_key`。

[查看仓库 Actions](https://github.com/peiyuwang1018/remibot/actions)。
