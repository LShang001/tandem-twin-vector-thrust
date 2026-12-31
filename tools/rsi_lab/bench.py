"""@file bench.py @module 工程工具/RSI
@brief 在固定工作负载下调用被测版本，正确性与成本分开记录。
@details 评测器来自实验开始前的快照。候选只能修改被测文件。
@frame N/A @units 字节、次数、秒
"""

import contextlib
import hashlib
import io
import json
from pathlib import Path
import random
import runpy
import sys
import tempfile
import time
import tracemalloc
from unittest.mock import patch


def documents(seed):
    """用真实守卫扫描生成的正反例，覆盖豁免、历史表、漏报和重复读取。"""
    check = runpy.run_path("tools/check-doc-stats.py")["main"]
    env = check.__globals__
    with tempfile.TemporaryDirectory(dir="tmp") as temp:
        root = Path(temp).resolve()
        env["ROOT"] = root
        (root / "TandemVec_FCS").mkdir()
        (root / "TandemVec_FCS/platformio.ini").write_text("[env:Known]\n")
        n = 25 + seed % 27
        for i in range(n):
            folder = root / ("docs" if i % 2 else "目录")
            folder.mkdir(exist_ok=True)
            (folder / f"{i}.md").write_text(
                ("本批计数 31\n| Round | 本批计数 100 |\n" * 23) + "[env:Known]\n", encoding="utf8"
            )
        for prefix in ["tmp", "vendor", ".cache", "docs/memory"]:
            (root / prefix).mkdir(exist_ok=True, parents=True)
            (root / prefix / "case.md").write_text("[env:Old]\n参数不持久化\n", encoding="utf8")
        bad = root / "docs/错例.md"
        counters = dict(reads=0, walks=0)
        original = Path.read_text
        walk = env["iter_markdown"]

        def read(path, *args, **kwargs):
            if path.suffix == ".md":
                counters["reads"] += 1
            return original(path, *args, **kwargs)

        def counted():
            counters["walks"] += 1
            yield from walk()

        env["iter_markdown"] = counted
        facts = [dict(name="计数", actual=lambda: 31, patterns=[r"本批计数 (\d+)"])]
        facts += [
            dict(name=f"无关项{i}", actual=lambda: 1, patterns=[rf"未匹配{i} (\d+)"]) for i in range(12)
        ]
        env["FACTS"] = facts
        with patch.object(Path, "read_text", read):
            for fail in (False, True, False):
                bad.write_text("本批计数 19\n[env:Old]\n参数不持久化\n" if fail else "", encoding="utf8")
                out = io.StringIO()
                with contextlib.redirect_stdout(out):
                    rc = check()
                text = out.getvalue()
                if (
                    rc != int(fail)
                    or f"命中 {n * 23 + int(fail)} 处" not in text
                    or (fail and not all(k in text for k in ["[FAIL] 3 处", "写 19", "env 引用", "过时表述"]))
                    or (not fail and "[PASS]" not in text)
                ):
                    raise ValueError("漏报、误报或跨次使用了旧文档")
        return dict(workload=f"docs-{seed}-{n}", metrics={**counters, "cost": sum(counters.values())})


def spectrum(seed):
    """独立计算正时间差的上中位数，检查乱序、重复时间戳和非均匀采样。"""
    fn = runpy.run_path("TandemVec_FCS/GCS/server/spectrum.py")["estimate_fs"]
    rng = random.Random(seed)
    count = 12000 + seed % 4096
    points = []
    t = 0
    for _ in range(count):
        t += rng.choice((0, 4, 5, 5, 5, 7, 9, -1))
        points.append((t * 0.001, 0.0))
    # 接口声明为 Sequence，滚动窗口可按整数索引，但不一定支持切片。
    from collections import deque

    inputs = [[], points[:2], [(0, 0)] * 4, [(0, 0), (1, 0), (3, 0)], points]
    if seed % 2:
        inputs.append(deque(points[:100]))
    mismatches = 0
    for seq in inputs:
        positive = sorted(b[0] - a[0] for a, b in zip(seq, list(seq)[1:]) if b[0] > a[0])
        want = 1 / positive[len(positive) // 2] if positive and len(seq) >= 3 else None
        try:
            actual = fn(seq)
        except TypeError:
            actual = "不支持该序列"
        if actual != want:
            mismatches += 1
    tracemalloc.start()
    try:
        for _ in range(3):
            fn(points)
        peak = tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()
    return dict(workload=f"fs-{seed}-{count}", metrics={"peak_bytes": peak, "mismatches": mismatches})


def verify(seed):
    """对项目已有验证清单逐项验收，保留现存失败并阻止新失败或覆盖下降。"""
    import subprocess

    proc = subprocess.run(
        [sys.executable, "tools/verify-all.py"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT
    )
    print(proc.stdout.decode("utf8", "replace"))
    # 在冻结的副本中执行，兼容仍把运行记录写到临时目录的旧版本。
    runs = [p for base in (Path("output/runs/verify"), Path("tmp/runs"))
            for p in base.glob("verify-*/manifest.json")]
    if len(runs) != 1:
        raise ValueError("缺少唯一的验证归档")
    info = json.loads(runs[0].read_text("utf8"))
    rows = info["results"]
    if (
        not rows
        or [r["name"] for r in rows] != info["planned"]
        or info["changed_inputs"]
        or any(r["status"] in ("timeout", "error") for r in rows)
    ):
        raise ValueError("验证中断或证据缺失")
    failures = [r["name"] for r in rows if r["status"] != "pass"]
    if bool(proc.returncode) != bool(failures):
        raise ValueError("验证退出码与分项不一致")
    metrics = {"failures": len(failures)}
    for r in rows:
        if "tests" in r:
            metrics["pass." + r["name"]] = r["tests"]["pass"]
            metrics["skip." + r["name"]] = r["tests"].get("skipped", 0)
    return dict(
        workload=hashlib.sha256(json.dumps(info["planned"]).encode()).hexdigest(),
        metrics=metrics,
        failed=failures,
    )


if __name__ == "__main__":
    name, seed = sys.argv[1:3]
    start = time.perf_counter()
    result = {"documents": documents, "spectrum": spectrum, "verify": verify}[name](int(seed))
    print(
        "RSI_RESULT "
        + json.dumps(
            dict(result, valid=True, seconds=time.perf_counter() - start), ensure_ascii=False, allow_nan=False
        )
    )
