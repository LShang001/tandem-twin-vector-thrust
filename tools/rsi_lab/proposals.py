"""@file proposals.py @module 工程工具/RSI
@brief 无模型时可复现的项目优化策略。跨域任务也可接入只输出结构化编辑的外部 Agent。
@details 只产生候选，指标、门禁及采用决定均由独立实验器掌握。
@frame N/A @units N/A
"""

DOC = "tools/check-doc-stats.py"
FS = "TandemVec_FCS/GCS/server/spectrum.py"


def builtin(goal):
    text = goal.lower()
    if any(k in text for k in ("文档统计", "文档事实", "check-doc-stats", "docs-scan")):
        return dict(
            bench="documents",
            metric="cost",
            scope=[DOC],
            threshold=0.1,
            guards={"reads": "min", "walks": "min"},
            rounds=3,
        )
    if any(k in text for k in ("频谱内存", "频谱分析内存", "采样率估计内存", "spectrum-memory")):
        return dict(
            bench="spectrum",
            metric="peak_bytes",
            scope=[FS],
            guards={"mismatches": "min"},
            threshold=0.02,
            rounds=3,
        )
    return None


def suggest(spec, sources, current, history):
    name = spec["bench"]
    if name == "documents":
        text = sources[DOC]
        if "for fact in FACTS:" not in text and "def _scan_facts(" not in text:
            return None
        if current["reads"] > 0 and "def _scan_facts(" not in text:
            # 从实际命中的嵌套循环生成变换，保留原判据、输出文本和事实次序。
            import textwrap

            old = text[
                text.index("    problems: list[str] = []", text.index("def main()")) : text.index(
                    "    problems.extend(check_env_refs())"
                )
            ]
            scan = old[old.index("        for md in iter_markdown():") : old.index('        print(f"[实测]')]
            test = (
                scan[scan.index("                for pat in fact") :]
                .replace("hits += 1", "hits[index] += 1")
                .replace("problems.append(", "issues[index].append(")
            )
            scan = textwrap.dedent(scan[: scan.index("                for pat in fact")])
            new = """    problems: list[str] = []
    _scan_facts(problems)
"""
            helper = (
                '''def _scan_facts(problems: list[str]) -> None:
    """一次遍历文档，按规则收集错误，再按原先顺序输出。"""
    actuals = [fact["actual"]() for fact in FACTS]
    hits = [0] * len(FACTS)
    issues: list[list[str]] = [[] for _ in FACTS]
    active = [(i, f, a) for i, (f, a) in enumerate(zip(FACTS, actuals)) if a >= 0]
'''
                + textwrap.indent(scan, "    ")
                + """            for index, fact, actual in active:
"""
                + test
                + """    for index, (fact, actual) in enumerate(zip(FACTS, actuals)):
        if actual < 0:
            print(f"[SKIP] {fact['name']}：无法实测（工具缺失或文件不存在）")
            continue
        problems.extend(issues[index])
        print(f"[实测] {fact['name']} = {actual}（文档命中 {hits[index]} 处）")


"""
            )
            return dict(
                problem=f"基线扫描 {current['walks']} 轮，按规则重读相同文件",
                hypothesis="交换文档与规则的循环次序，每个文件只读一次，保留分组输出",
                edits=[
                    dict(path=DOC, old=old, new=new),
                    dict(path=DOC, old="def main() -> int:", new=helper + "def main() -> int:"),
                ],
            )
        if (
            not any("共享路径清单" in x["hypothesis"] for x in history)
            and current["walks"] > 3
            and "def _scan_facts(" in text
            and "documents = tuple(iter_markdown())" not in text
        ):
            edits = []
            for fn in ("_scan_facts", "check_env_refs", "check_retired"):
                loc = text.index("def " + fn + "(")
                end = text.index("    for md in iter_markdown():", loc) + len(
                    "    for md in iter_markdown():"
                )
                prev = text[loc:end]
                arg = "documents" if fn == "_scan_facts" else "documents=None"
                nxt = prev.replace(") ->", (", " if fn == "_scan_facts" else "") + arg + ") ->", 1)
                nxt = nxt.replace(
                    "for md in iter_markdown():",
                    "for md in documents:"
                    if fn == "_scan_facts"
                    else "for md in (iter_markdown() if documents is None else documents):",
                )
                edits.append(dict(path=DOC, old=prev, new=nxt))
            for old, new in [
                (
                    "_scan_facts(problems)",
                    "documents = tuple(iter_markdown())\n    _scan_facts(problems, documents)",
                ),
                ("check_env_refs())", "check_env_refs(documents))"),
                ("check_retired())", "check_retired(documents))"),
            ]:
                edits.append(dict(path=DOC, old=old, new=new))
            return dict(
                problem="事实、环境和过时表述检查仍分别遍历目录",
                hypothesis="本次检查共享路径清单，不跨次缓存文件内容",
                edits=edits,
            )
    if name == "spectrum":
        text = sources[FS]
        old = """    diffs = [series[i][0] - series[i - 1][0] for i in range(1, len(series))]
    diffs = [d for d in diffs if d > 0]"""
        proposals = [
            (
                "切片配对减少下标操作",
                """    diffs = [b[0] - a[0] for a, b in zip(series, series[1:]) if b[0] > a[0]]""",
            ),
            (
                "单次遍历，只保存正间隔，避免整段切片",
                """    diffs = []
    previous = series[0][0]
    for i in range(1, len(series)):
        timestamp = series[i][0]
        delta = timestamp - previous
        if delta > 0:
            diffs.append(delta)
        previous = timestamp""",
            ),
        ]
        if old not in text:
            old = proposals[0][1]
            if old not in text:
                return None
            proposals = proposals[1:]
        for hypothesis, new in proposals:
            if not any(row["hypothesis"] == hypothesis for row in history):
                return dict(
                    problem=f"时间差建立两份列表，峰值 {current['peak_bytes']} 字节",
                    hypothesis=hypothesis,
                    edits=[dict(path=FS, old=old, new=new)],
                )
    return None
