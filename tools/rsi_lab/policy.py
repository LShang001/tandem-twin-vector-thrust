"""@file policy.py @module 工程工具/RSI
@brief 冻结目标、编辑范围、对照判据与实验预算，候选不能修改裁判。
@frame N/A @units 指标由目标定义，threshold 为相对改善量
"""

from pathlib import PurePosixPath
import math
import statistics


def finite(n):
    return type(n) in (float, int) and math.isfinite(n)


def config(data):
    if not isinstance(data, dict):
        raise ValueError("目标配置需要 JSON 对象")
    spec = dict(
        direction="min",
        threshold=0.03,
        guards={},
        rounds=3,
        seeds=[17, 31, 43],
        holdout=[73, 89],
        timeout=120,
        budget=1800,
        checks=[],
        variants=[],
        bench="external",
    )
    unknown = set(data) - set(spec) - {"metric", "scope", "command", "target", "unit"}
    if unknown:
        raise ValueError(f"未识别配置字段 {sorted(unknown)}")
    spec.update(data)
    if spec["bench"] not in ("external", "documents", "spectrum", "verify"):
        raise ValueError("未知评测器")
    if spec["bench"] == "verify" and spec["metric"] != "failures":
        raise ValueError("全仓检查只按失败项数比较")
    if not isinstance(spec.get("metric"), str) or not spec["metric"]:
        raise ValueError("缺少主指标")
    if not isinstance(spec["guards"], dict) or spec["metric"] in spec["guards"]:
        raise ValueError("副指标须独立")
    if not all(v in ("min", "max", "equal") for v in spec["guards"].values()) or spec["direction"] not in (
        "min",
        "max",
    ):
        raise ValueError("方向须为 min/max，副指标还可指定 equal")
    if not finite(spec["threshold"]) or not 0 <= spec["threshold"] <= 1:
        raise ValueError("改善门槛应在 0 至 1 之间")
    if "target" in spec and not finite(spec["target"]):
        raise ValueError("目标数值无效")
    for key, limit in [("rounds", 20), ("timeout", 7200), ("budget", 86400)]:
        if type(spec[key]) is not int or not 1 <= spec[key] <= limit:
            raise ValueError(f"{key} 超出范围")
    for key in ("seeds", "holdout"):
        items = spec[key]
        if (
            not isinstance(items, list)
            or not 1 <= len(items) <= 40
            or any(type(x) is not int or not 1 <= x <= 2147483647 for x in items)
        ):
            raise ValueError("必须指定有效的搜索和独立复核用例")
    all_cases = spec["seeds"] + spec["holdout"]
    if len(set(all_cases)) != len(all_cases):
        raise ValueError("搜索与复核种子不得重复")
    scope = spec.get("scope")
    if not isinstance(scope, list) or not 1 <= len(scope) <= 24:
        raise ValueError("需指定 1 至 24 个可编辑源码文件")
    for path in scope:
        if not isinstance(path, str) or not path or path.casefold() in {s.casefold() for s in scope if s != path and isinstance(s, str)} or scope.count(path) != 1:
            raise ValueError("编辑范围须为不重复的文件路径")
        p = PurePosixPath(path)
        forbidden = {
            "tmp",
            "output",
            "vendor",
            "tests",
            "test_host",
            "fixtures",
            "rsi_lab",
            "node_modules",
            "release",
        }
        if (
            p.is_absolute()
            or p.as_posix() != path
            or not p.parts
            or ":" in path
            or "\\" in path
            or any(k.startswith(".") or k.lower() in forbidden for k in p.parts)
            or p.name.lower()
            in {
                "agents.md",
                "rsi.py",
                "run_evidence.py",
                "verify-all.py",
                "standalone.html",
                "parameters.mjs",
            }
            or p.name.startswith("test_")
            or p.suffix.lower()
            not in (".h", ".cpp", ".hpp", ".c", ".js", ".mjs", ".py", ".rs", ".css", ".md", ".html", ".json")
        ):
            raise ValueError(f"不可编辑的路径 {path}")
    if not isinstance(spec["checks"], list) or len(spec["checks"]) > 12:
        raise ValueError("门禁列表无效")
    if spec["bench"] == "external" and not spec["checks"]:
        raise ValueError("自定义任务需要至少一个独立回归命令")
    for cmd in spec["checks"] + ([spec.get("command")] if spec["bench"] == "external" else []):
        if not isinstance(cmd, list) or not cmd or any(not isinstance(a, str) or not a for a in cmd):
            raise ValueError("命令使用非空 JSON 参数数组")
    variants = spec["variants"]
    if not isinstance(variants, list) or len(variants) > 20 or any(not isinstance(v, dict) for v in variants):
        raise ValueError("候选集合须为最多 20 组结构化提案")
    if spec["bench"] == "external" and "{seed}" not in " ".join(spec["command"]):
        raise ValueError("外部评测命令必须接收独立种子")
    return spec


def metric(spec, row):
    if not isinstance(row, dict):
        raise ValueError("评测结果必须为对象")
    m = row.get("metrics")
    if (
        row.get("valid") is not True
        or not isinstance(row.get("workload"), str)
        or not row["workload"]
        or not isinstance(m, dict)
        or not all(finite(x) for x in m.values())
        or not (set(spec["guards"]) | {spec["metric"]}) <= m.keys()
    ):
        raise ValueError("任务未完成、指标缺失或出现非有限数值")
    return m[spec["metric"]]


def compare(spec, before, after):
    """逐例检查副指标及有效性，再用配对样本中位数判断主指标，不允许持平晋级。"""
    if not before or before.keys() != after.keys():
        raise ValueError("对照用例集合不一致")
    reasons = []
    for key, old in before.items():
        new = after[key]
        metric(spec, old)
        metric(spec, new)
        if new["workload"] != old["workload"] or old["metrics"].keys() != new["metrics"].keys():
            raise ValueError("工作量或指标集合发生变化")
        if set(new.get("failed", [])) - set(old.get("failed", [])):
            reasons.append(f"{key} 新增失败项")
        for k, x in old["metrics"].items():
            rule = spec["guards"].get(k)
            if spec["bench"] == "verify" and k.startswith(("pass.", "skip.")):
                rule = "max" if k.startswith("pass.") else "min"
            y = new["metrics"][k]
            if (rule == "equal" and x != y) or (rule == "max" and y < x) or (rule == "min" and y > x):
                reasons.append(f"{key} 的 {k} 退化")
    a, b = [statistics.median(metric(spec, r) for r in rows.values()) for rows in (before, after)]
    delta = (a - b) if spec["direction"] == "min" else (b - a)
    if delta <= 0 or delta < abs(a) * spec["threshold"]:
        reasons.append("主指标改善不足或持平")
    return dict(
        before=a, after=b, improvement=delta / abs(a) if a else None, reasons=reasons, passed=not reasons
    )


def transform(sources, proposal):
    if not isinstance(proposal, dict) or set(proposal) != {"problem", "hypothesis", "edits"}:
        raise ValueError("只接受问题、假设和编辑列表")
    if any(
        not isinstance(proposal[k], str) or not proposal[k].strip() or len(proposal[k]) > 1500
        for k in ("problem", "hypothesis")
    ):
        raise ValueError("问题和假设不能为空")
    edits = proposal["edits"]
    if not isinstance(edits, list) or not 1 <= len(edits) <= 32:
        raise ValueError("候选编辑数量无效")
    result = sources.copy()
    for e in edits:
        if (
            not isinstance(e, dict)
            or set(e) != {"path", "old", "new"}
            or any(type(v) != str for v in e.values())
        ):
            raise ValueError("编辑格式错误")
        path = e["path"]
        if path not in sources or not e["old"] or result[path].count(e["old"]) != 1:
            raise ValueError("修改超出目标范围或原文未唯一命中")
        result[path] = result[path].replace(e["old"], e["new"])
    if result == sources or sum(len(s) for s in result.values()) > 750000:
        raise ValueError("无改动或改动超出预算")
    return result
