#!/usr/bin/env python3
"""@file rsi.py @module 工程工具/RSI
@brief 给定改进目标，自动实验、验证和保留胜出补丁。
@details 默认实验不改开发树。用 --spec 描述领域指标，--agent 接受 JSON 参数数组。
@frame N/A @units 时间为秒
"""

import argparse
import json
from pathlib import Path
import subprocess
import sys

import run_evidence as evidence
from rsi_lab import proposals
from rsi_lab.engine import Experiment


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("goal", nargs="?")
    p.add_argument("--spec", type=Path, help="受信任的项目目标与独立评测契约 JSON")
    p.add_argument("--agent", help="本机提案器的 JSON 参数数组，输入输出为 UTF-8 JSON")
    p.add_argument("--rounds", type=int)
    p.add_argument("--apply", action="store_true", help="验证通过后将胜者应用到原工作区，不提交")
    p.add_argument("--history", action="store_true")
    p.add_argument("--check", type=Path)
    args = p.parse_args()
    if args.check:
        return 0 if evidence.check(args.check) else 1
    if args.history:
        for path in sorted((evidence.ROOT / "tmp/runs").glob("rsi-*/manifest.json"), reverse=True)[:30]:
            info = json.loads(path.read_text("utf8"))
            print(path.parent.name, info["status"], info.get("adoption"), info.get("goal", ""))
        return 0
    if not args.goal or not args.goal.strip():
        p.error("请给定改进目标")
    spec = json.loads(args.spec.read_text("utf8")) if args.spec else proposals.builtin(args.goal)
    agent = json.loads(args.agent) if args.agent else None
    if agent is not None and (
        not isinstance(agent, list) or not agent or any(not isinstance(s, str) or not s for s in agent)
    ):
        p.error("提案器需要非空参数数组")
    if not spec:
        p.error("未匹配本地目标。请由当前 Agent 建立 --spec 量化目标和回归条件，禁止猜测成功判据")
    if spec.get("bench") not in ("documents", "spectrum") and not (agent or spec.get("variants")):
        p.error("此目标需要 --agent 提案器或 variants 候选集")
    if args.rounds is not None:
        spec["rounds"] = args.rounds
    experiment = Experiment(args.goal, spec, agent, args.apply)
    experiment.run()
    print("报告", experiment.folder / "report.md")
    return 0 if experiment.info["status"] == "pass" else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, TypeError, RuntimeError, OSError, subprocess.SubprocessError) as e:
        print("RSI 终止，", e, file=sys.stderr)
        sys.exit(1)
