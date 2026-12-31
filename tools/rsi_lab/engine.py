"""@file engine.py @module 工程工具/RSI
@brief 仓库级目标循环。以已提交版本为起点，在独立 Git 副本内找问题、提案、实验、复核和择优。
@details 主仓库只接受显式 --apply 的已验证补丁。实验命令由本地受信任目标提供。
@frame N/A @units 时间为秒
"""

from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

import run_evidence as evidence
from . import policy, proposals

ROOT = evidence.ROOT
HERE = Path(__file__).parent


def git(root, *args, raw=False):
    p = subprocess.run(
        ["git", "-c", "core.quotepath=false", *args], cwd=root, capture_output=True, timeout=140
    )
    if p.returncode:
        raise RuntimeError("git 操作未完成 " + p.stderr.decode("utf8", "replace")[:400])
    return p.stdout if raw else p.stdout.decode("utf8").strip()


def store(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n", "utf8")
    tmp.replace(path)


@contextmanager
def checkout(head):
    """独立索引和工作区。无用户未提交文件、旧缓存或未跟踪的构建产物。"""
    scratch = ROOT / "tmp" / "work"
    scratch.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="rsi-", dir=scratch) as tmp:
        work = Path(tmp) / "src"
        git(ROOT, "clone", "--quiet", "--shared", "--no-checkout", "--", str(ROOT), str(work))
        git(work, "checkout", "--quiet", "--detach", head)
        (work / "tmp").mkdir(exist_ok=True)
        yield work


def install(work, sources):
    for key, text in sources.items():
        path = work / key
        if path.resolve() != path or not path.is_file():
            raise ValueError("实验文件已替换或不在副本中")
        path.write_text(text, encoding="utf8", newline="\n")


def promote(head, patch, scope):
    if git(ROOT, "rev-parse", "HEAD") != head or git(ROOT, "status", "--porcelain", "--", *scope):
        raise ValueError("基线或目标文件有并发修改，补丁仅归档")
    git(ROOT, "apply", "--check", str(patch))
    git(ROOT, "apply", str(patch))


def env_for(work):
    env = os.environ.copy()
    scratch = work / "tmp" / "rsi-env"
    scratch.mkdir(exist_ok=True)
    for k in ("TMP", "TEMP", "TMPDIR", "APPDATA", "XDG_CONFIG_HOME"):
        env[k] = str(scratch)
    for k in list(env):
        if any(
            t in k.upper() for t in ("TOKEN", "API_KEY", "SECRET", "PASSWORD", "CREDENTIAL", "PRIVATE_KEY")
        ):
            del env[k]
    for k in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "PYTHONPATH", "BIN_DIR"):
        env.pop(k, None)
    env.update(PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1", NO_COLOR="1")
    return env


class Experiment:
    def __init__(self, goal, spec, agent=None, apply=False):
        self.spec = policy.config(spec)
        self.goal = goal
        self.agent = agent
        self.apply = apply
        self.history = []
        self.head = git(ROOT, "rev-parse", "HEAD")
        self.deadline = time.monotonic() + self.spec["budget"]
        self.folder, self.info = evidence.start("rsi", [])
        self.info.update(goal=goal, policy=self.spec, base=self.head, rounds=self.history, adoption="none")
        for p in [
            HERE / "engine.py",
            HERE / "policy.py",
            HERE / "bench.py",
            HERE / "proposals.py",
            ROOT / "tools/rsi.py",
        ]:
            self.artifact(p.name, p.read_bytes())
        self.artifact("goal.json", dict(goal=goal, spec=self.spec, base=self.head))
        print("RSI", self.folder, flush=True)

    def artifact(self, name, value):
        path = self.folder / name
        if isinstance(value, bytes):
            path.write_bytes(value)
        else:
            store(path, value)
        self.info["files"][name] = evidence.digest(path)
        return path

    def command(self, title, args, work):
        budget = min(self.spec["timeout"], int(self.deadline - time.monotonic()))
        if budget < 1:
            raise RuntimeError("实验预算耗尽")
        cmd = [sys.executable if a == "{python}" else a for a in args]
        res = evidence.execute(
            self.folder, len(self.info["results"]) + 1, title, cmd, work, budget, env_for(work)
        )
        evidence.record(self.folder, self.info, res)
        if res["status"] != "pass":
            raise ValueError(f"{title} 执行失败，见 {res['stdout']}、{res['stderr']}")
        return (self.folder / res["stdout"]).read_bytes()

    def measure(self, work, label, seeds):
        rows = {}
        for seed in seeds:
            cmd = (
                self.spec.get("command")
                if self.spec["bench"] == "external"
                else [sys.executable, str(self.folder / "bench.py"), self.spec["bench"], "{seed}"]
            )
            args = [s.replace("{seed}", str(seed)) for s in cmd]
            output = self.command(f"{label}-{seed}", args, work).decode("utf8", "replace")
            lines = [s[11:] for s in output.splitlines() if s.startswith("RSI_RESULT ")]
            if len(lines) != 1:
                raise ValueError("每次评测必须输出唯一一条 RSI_RESULT")
            row = json.loads(lines[0])
            policy.metric(self.spec, row)
            if self.spec["bench"] == "verify":
                runs = [p.parent for p in evidence.history("verify", work)]
                if len(runs) != 1:
                    raise ValueError("没有唯一验证记录")
                dest = self.folder / f"{label}-{seed}-verify"
                shutil.move(runs[0], dest)
                for file in dest.rglob("*"):
                    if file.is_file():
                        self.info["files"][file.relative_to(self.folder).as_posix()] = evidence.digest(file)
            rows[str(seed)] = row
        self.artifact(label + ".json", rows)
        print(label, [r["metrics"][self.spec["metric"]] for r in rows.values()], flush=True)
        return rows

    def gates(self, work, label):
        if self.spec["bench"] == "documents":
            out = self.command(label + "-全库一致性", [sys.executable, "tools/check-doc-stats.py"], work)
            if b"[PASS]" not in out or b"[SKIP]" in out:
                raise ValueError("文档检查缺项")
            digest = hashlib.sha256(out).hexdigest()
        if self.spec["bench"] == "spectrum":
            out = self.command(
                label + "-频谱回归",
                [
                    sys.executable,
                    "-m",
                    "pytest",
                    "TandemVec_FCS/GCS/tests/test_spectrum.py",
                    "-q",
                    "-p",
                    "no:cacheprovider",
                ],
                work,
            )
            if b"passed" not in out or b"skipped" in out:
                raise ValueError("频谱回归缺项")
        for i, cmd in enumerate(self.spec["checks"]):
            self.command(f"{label}-门禁{i + 1}", cmd, work)
        return digest if self.spec["bench"] == "documents" else "passed"

    def propose(self, work, sources, rows, index):
        if not self.agent and self.spec["variants"]:
            choices = self.spec["variants"]
            return choices[index-1] if index <= len(choices) else None
        if not self.agent:
            return proposals.suggest(self.spec, sources, next(iter(rows.values()))["metrics"], self.history)
        prompt = dict(
            task="基于测量分析根因，生成一组最小修改。仅返回 JSON，不能修改评测、测试或文件。无可信改进时返回 null。",
            format={
                "problem": "证据与问题",
                "hypothesis": "可检验的假设",
                "edits": [{"path": "相对路径", "old": "唯一原文", "new": "替换文本"}],
            },
            goal=self.goal,
            metric=self.spec["metric"],
            direction=self.spec["direction"],
            guards=self.spec["guards"],
            measurements=rows,
            history=[{k: v for k, v in x.items() if k not in ("holdout",)} for x in self.history],
            sources=sources,
        )
        request = self.artifact(f"prompt-{index}.json", prompt)
        # 适配器由用户选择。标准输入是冻结的任务 JSON，输出只有提案；任何命令都不取自提案。
        timeout = min(self.spec["timeout"], int(self.deadline - time.monotonic()))
        if timeout < 1:
            raise RuntimeError("实验预算耗尽")
        # 提案器在独立空目录读取任务，不能把其工作目录当作评测树。仅运行受信的本机工具。
        with request.open("rb") as src, tempfile.TemporaryDirectory(dir=work.parent) as scratch:
            proc = subprocess.run(
                self.agent, stdin=src, capture_output=True, cwd=scratch, timeout=timeout, env=env_for(work)
            )
        if proc.returncode or len(proc.stdout) > 1500000:
            raise ValueError("提案适配器失败或响应过长")
        return json.loads(proc.stdout.decode("utf8"))

    def run(self):
        try:
            self.loop()
        except BaseException as e:
            self.info["error"] = str(e)[:800] or type(e).__name__
            self.info["results"].append(dict(name="实验异常", status="error", returncode=None))
            raise
        finally:
            self.report()
            evidence.finish(self.folder, self.info)

    def loop(self):
        spec = self.spec
        with checkout(self.head) as work:
            sources = {}
            for k in spec["scope"]:
                path = work / k
                if path.resolve() != path or not path.is_file() or path.stat().st_size > 500000:
                    raise ValueError("仅允许已跟踪的普通文本源码")
                sources[k] = path.read_text("utf8")
            self.artifact("initial.json", sources)
            rows = self.measure(work, "baseline", spec["seeds"])
            self.info["baseline"] = rows
            initial_gate = self.gates(work, "baseline")
            if any(r["metrics"].get("mismatches", 0) for r in rows.values()):
                raise ValueError("基线未通过正确性检查")
            winner = None
            original = sources.copy()
            for i in range(1, spec["rounds"] + 1):
                if "target" in spec and all(
                    (
                        policy.metric(spec, r) <= spec["target"]
                        if spec["direction"] == "min"
                        else policy.metric(spec, r) >= spec["target"]
                    )
                    for r in rows.values()
                ):
                    self.info["stop"] = "已达到目标"
                    break
                proposal = self.propose(work, sources, rows, i)
                if proposal is None:
                    self.info["stop"] = "没有新的可检验假设"
                    break
                row = dict(round=i, decision="reject", hypothesis="未通过输入检查")
                self.history.append(row)
                try:
                    # 显式候选集按同一基线分别生成，逐一挑战当前胜者。自适应提案沿用上一轮胜者。
                    base = original if spec["variants"] and not self.agent else sources
                    changed = policy.transform(base, proposal)
                    row.update(problem=proposal["problem"], hypothesis=proposal["hypothesis"])
                    print("实验", i, row["hypothesis"], flush=True)
                    self.artifact(f"proposal-{i}.json", proposal)
                    install(work, changed)
                    git(work, "diff", "--check", "--", *spec["scope"])
                    patch = git(work, "diff", "--binary", "--", *spec["scope"], raw=True)
                    if not patch:
                        raise ValueError("空补丁")
                    self.artifact(f"candidate-{i}.patch", patch)
                    trial = self.measure(work, f"candidate-{i}", spec["seeds"])
                    row["search"] = policy.compare(spec, rows, trial)
                    if not row["search"]["passed"]:
                        raise ValueError("；".join(row["search"]["reasons"]))
                    if self.gates(work, f"candidate-{i}") != initial_gate:
                        raise ValueError("输出与原版不同")
                    install(work, sources)
                    before = self.measure(work, f"control-{i}", spec["holdout"])
                    install(work, changed)
                    after = self.measure(work, f"holdout-{i}", spec["holdout"])
                    row["holdout"] = policy.compare(spec, before, after)
                    if not row["holdout"]["passed"]:
                        raise ValueError("复核失败，" + "；".join(row["holdout"]["reasons"]))
                    if git(work, "diff", "--binary", "--", *spec["scope"], raw=True) != patch:
                        raise ValueError("候选在评测中发生变化")
                    row.update(decision="keep", reason="搜索、回归和独立复核通过")
                    sources, rows, winner = changed, trial, patch
                except ValueError as e:
                    row["reason"] = str(e)[:500]
                    install(work, sources)
                print(row["decision"], row["reason"], flush=True)
                evidence.save(self.folder, self.info)
            self.info.setdefault("stop", "已达到轮次上限")
            if winner:
                path = self.artifact("best.patch", winner)
                self.info["adoption"] = "patch"
                if self.apply:
                    if any(r["status"] != "pass" for r in self.info["results"]):
                        raise ValueError("本轮有未成功执行的命令，胜出补丁只归档")
                    if any(evidence.digest(self.folder/name) != sha for name, sha in self.info["files"].items()):
                        raise ValueError("实验文件发生变化，停止应用")
                    if spec["bench"] == "verify" and any(r.get("failed") or any(
                        k.startswith("skip.") and n for k,n in r["metrics"].items()) for r in rows.values()):
                        raise ValueError("验证未全通过或存在跳过，胜出补丁只归档")
                    promote(self.head, path, spec["scope"])
                    self.info["adoption"] = "worktree"
            self.info["best"] = rows

    def report(self):
        info = self.info
        lines = [
            "# UniGNC · 自动改进实验",
            "",
            self.goal,
            "",
            f"基线 `{self.head}`，指标 `{self.spec['metric']}`，方向 `{self.spec['direction']}`。",
            "",
            "| 轮次 | 基线 | 候选 | 独立复核 | 决策 |",
            "|---|---:|---:|---:|---|",
        ]
        for row in self.history:
            a = row.get("search", {})
            b = row.get("holdout", {})
            lines.append(
                f"| {row['round']} | {a.get('before', '—')} | {a.get('after', '—')} | {b.get('before', '—')} → {b.get('after', '—')} | {row['decision']} |"
            )
        for row in self.history:
            lines.extend(
                [
                    "",
                    f"## 第 {row['round']} 轮",
                    "",
                    row.get("problem", ""),
                    "",
                    row["hypothesis"],
                    "",
                    row["reason"] if "reason" in row else "运行中断",
                ]
            )
        lines.extend(
            [
                "",
                info.get("error", info.get("stop", "")),
                f"变更去向 `{info['adoption']}`。仅有 worktree 表示已应用到开发工作区。",
            ]
        )
        self.artifact("report.md", ("\n".join(lines) + "\n").encode())
