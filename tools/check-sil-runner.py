#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file    check-sil-runner.py
@module  工具/仿真覆盖审计（SIL 入口 ⇄ 五模块公共运行器）
@brief   守住「闭环入口必须走 sil_runner.h 的 runSilLoop()」这条架构约束：
         固件只能由运行器统一调用，入口不得手抄循环骨架、不得自己调 runGNCExecutive()。
@details 输入：test_host/fw_sil/fw_sil_*main.cpp 与 sil_runner.h。
         处理：
           R1 除豁免清单外，每个入口必须 include sil_runner.h 且调用 runSilLoop(
           R2 除豁免范围外，入口不得直接调用 runGNCExecutive()（必须由运行器调用）
           R3 sil_runner.h 的 runSilLoop() 内五模块调用顺序必须是
              command → sensor → 固件 → actuator → plant → abort_check → post
           R4 runSilLoop() 内 runGNCExecutive() 恰好出现一次（不漏调、不重复调）
         输出：逐项 PASS/FAIL + 退出码。
@theory  2026-12-03 把 6 个入口的手抄循环收敛到 sil_runner.h，目的就是「所有入口跑
         同一份 runGNCExecutive()、不会因手抄漏调或调错顺序」。手抄循环一旦回流，
         这条保证静默失效——2026-12-03 之前解锁前置条件抄漏两处就是同类问题
         （guidance/mode_main 漏 g_ekf_converged → arm 恒 0 → 自由落体到 -16 km，
         而 mode/sf_up 全对，极难看出）。本脚本把「架构不退回手抄」变成红灯。
@ref     test_host/fw_sil/sil_runner.h、tools/check-sil-prereq.py、
         test_host/fw_sil/README.md §0
@frame   N/A（只做文本结构审计，不解算任何量）
@units   N/A
@note    豁免必须写原因，且原因要能被推翻：mode 入口没有 plant/执行器（静态传感器
         控制律单测），env 的 --real-nav 路径要跑真实 handleNavigationSystem()，
         二者结构上无法套五模块运行器。新增豁免等于新增一处「固件不由运行器调用」
         的入口，需在 README §0 同步说明。
@see     tools/check-sil-coverage.py、tools/check-sil-prereq.py
@test    本脚本即自检；反例验证见 tools/check-sil-runner.py 顶部说明与 VER-009 §2.16
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIL_DIR = ROOT / "TandemVec_FCS" / "test_host" / "fw_sil"
RUNNER = SIL_DIR / "sil_runner.h"

# R1 豁免：整个入口不套运行器。值=原因（必须能被推翻，不能写「以后再说」）。
EXEMPT_ENTRY = {
    "fw_sil_mode_main.cpp": (
        "静态传感器控制律单测：无 plant、无执行器模块，只验证模式重入与速率环积分，"
        "结构上不存在五模块闭环"
    ),
}

# R2 豁免：允许在指定函数体内直接调 runGNCExecutive()。值=原因。
# 键为 (文件名, 函数名)。
EXEMPT_DIRECT = {
    ("fw_sil_env_main.cpp", "runRealNavLoop"): (
        "--real-nav 路径跑真实 handleNavigationSystem()，导航任务与固件同拍推进，"
        "无法拆成五模块 hook；该路径不使用 runSilLoop()"
    ),
}

# runSilLoop 内必须按此顺序出现的调用（正则匹配语句行）
ORDER = [
    ("command", r"m\.command\s*\("),
    ("sensor", r"m\.sensor\s*\("),
    ("firmware", r"runGNCExecutive\s*\(\s*\)"),
    ("actuator", r"m\.actuator\s*\("),
    ("plant", r"m\.plant\s*\("),
    ("abort_check", r"m\.abort_check\s*\("),
    ("post", r"m\.post\s*\("),
]

problems: list[str] = []


def strip_comments(text: str) -> list[str]:
    """把注释内容替换成空白，返回逐行文本（保留行号，便于报错定位）。"""
    out: list[str] = []
    in_block = False
    for raw in text.splitlines():
        line = raw
        if in_block:
            idx = line.find("*/")
            if idx < 0:
                out.append("")
                continue
            line = " " * (idx + 2) + line[idx + 2:]
            in_block = False
        # 去掉行内块注释与行尾注释（不做字符串感知：本目录代码不含含 // 的字符串字面量）
        line = re.sub(r"/\*.*?\*/", " ", line)
        if "/*" in line:
            line = line[: line.index("/*")]
            in_block = True
        line = re.sub(r"//.*$", "", line)
        out.append(line)
    return out


def function_body_range(lines: list[str], fname: str) -> tuple[int, int] | None:
    """返回函数体的 (起, 止) 行号区间（0 基，含端点）；找不到返回 None。

    判据：先定位**定义行**（行首有返回类型，避免把后面的调用行当成定义），
    再跨多行参数表找到函数体开头的 `{`，最后取第一行「行首为 }」作为结束。
    """
    def_pat = re.compile(
        rf"^\s*(?:static\s+|inline\s+|extern\s+)*[\w:<>,\s\*&]+?\b{re.escape(fname)}\s*\("
    )
    start = None
    for i, ln in enumerate(lines):
        if def_pat.match(ln):
            start = i
            break
    if start is None:
        return None

    depth = 0
    body_start = None
    for j in range(start, len(lines)):
        ln = lines[j]
        if body_start is None:
            depth += ln.count("(") - ln.count(")")
            # 参数表闭合（depth 归零）后出现的第一个 { 即函数体起点
            if depth <= 0 and "{" in ln:
                body_start = j
        elif ln.startswith("}"):
            return (body_start, j)
    return (body_start if body_start is not None else start, len(lines) - 1)


def check_entries() -> int:
    n = 0
    for f in sorted(SIL_DIR.glob("fw_sil_*main.cpp")):
        n += 1
        name = f.name
        text = f.read_text(encoding="utf-8", errors="replace")
        lines = strip_comments(text)
        joined = "\n".join(lines)

        has_include = '#include "sil_runner.h"' in joined
        calls_runner = re.search(r"\brunSilLoop\s*\(", joined) is not None

        if name in EXEMPT_ENTRY:
            if calls_runner:
                problems.append(
                    f"R1 {name} 已登记豁免（{EXEMPT_ENTRY[name]}）却调用了 runSilLoop()，"
                    f"请撤销豁免或改回静态单测"
                )
            print(f"  [豁免] {name}：{EXEMPT_ENTRY[name]}")
        else:
            if not has_include:
                problems.append(f"R1 {name} 未 include sil_runner.h：闭环入口必须走五模块运行器")
            if not calls_runner:
                problems.append(
                    f"R1 {name} 未调用 runSilLoop()：闭环入口不得手抄循环骨架"
                )
            status = "ok" if (has_include and calls_runner) else "FAIL"
            print(f"  [{status}] {name}: include={has_include} runSilLoop={calls_runner}")

        # R2：直接调 runGNCExecutive()。整入口豁免的文件不参与本项
        # （它连运行器都不用，直调是设计本身，不是架构退化）。
        if name in EXEMPT_ENTRY:
            continue
        exempt_ranges = []
        for (fname, func), _reason in EXEMPT_DIRECT.items():
            if fname != name:
                continue
            rng = function_body_range(lines, func)
            if rng is None:
                problems.append(
                    f"R2 {name} 登记了 {func} 的直调豁免，但源码里找不到该函数，"
                    f"豁免已失效（函数被改名或删除）"
                )
                continue
            exempt_ranges.append((func, rng))

        for i, ln in enumerate(lines):
            if not re.search(r"\brunGNCExecutive\s*\(\s*\)", ln):
                continue
            allowed_by = [func for func, (a, b) in exempt_ranges if a <= i <= b]
            if allowed_by:
                print(f"  [豁免] {name}:{i+1} 直调 runGNCExecutive() 位于 {allowed_by[0]} 内")
                continue
            problems.append(
                f"R2 {name}:{i+1} 直接调用 runGNCExecutive()：固件必须由运行器统一调用"
                f"（否则各入口的调用顺序/次数不再受 sil_runner.h 保证）"
            )
    return n


def check_runner() -> None:
    if not RUNNER.is_file():
        problems.append("R3 找不到 sil_runner.h")
        return
    lines = strip_comments(RUNNER.read_text(encoding="utf-8", errors="replace"))
    rng = function_body_range(lines, "runSilLoop")
    if rng is None:
        problems.append("R3 sil_runner.h 里找不到 runSilLoop()")
        return
    a, b = rng
    body = lines[a : b + 1]

    hits: list[tuple[str, int]] = []
    for label, pat in ORDER:
        for off, ln in enumerate(body):
            if re.search(pat, ln):
                hits.append((label, a + off))
                break
        else:
            problems.append(f"R3 runSilLoop() 里找不到模块调用：{label}")

    if len(hits) == len(ORDER):
        order_ok = all(hits[i][1] < hits[i + 1][1] for i in range(len(hits) - 1))
        if not order_ok:
            seq = " → ".join(f"{lbl}@{ln+1}" for lbl, ln in hits)
            problems.append(f"R3 runSilLoop() 调用顺序被破坏（应 command→sensor→固件→actuator→plant→abort_check→post）：{seq}")
        else:
            seq = " → ".join(lbl for lbl, _ in hits)
            print(f"  [ok] runSilLoop() 顺序：{seq}")

    # ★ 按调用次数计数，不是按行计数：一行里写两次 runGNCExecutive()
    #   也是「一拍跑两次控制律」，按行数会漏判（2026-12-04 反例验证抓到）。
    fw_calls = sum(
        len(re.findall(r"\brunGNCExecutive\s*\(\s*\)", ln)) for ln in body
    )
    if fw_calls != 1:
        problems.append(
            f"R4 runSilLoop() 内 runGNCExecutive() 出现 {fw_calls} 次（必须恰好 1 次："
            f"漏调=固件不跑，重复调=一拍跑两次控制律）"
        )
    else:
        print("  [ok] runSilLoop() 内 runGNCExecutive() 恰好 1 次")


def main() -> int:
    global SIL_DIR, RUNNER
    # --sil-dir：指向一份拷贝做反例验证（证明架构退化时本守卫确实会报红），
    # 正常门禁运行不带该参数。
    if "--sil-dir" in sys.argv:
        i = sys.argv.index("--sil-dir")
        if i + 1 >= len(sys.argv):
            print("[FAIL] --sil-dir 需要目录参数")
            return 2
        SIL_DIR = Path(sys.argv[i + 1]).resolve()
        RUNNER = SIL_DIR / "sil_runner.h"
        print(f"[selftest] SIL_DIR={SIL_DIR}")

    print("=" * 70)
    print("SIL 入口 ⇄ 五模块公共运行器审计")
    print("=" * 70)
    n = check_entries()
    print()
    check_runner()
    print()
    print(f"入口文件 {n} 个")
    if problems:
        print(f"[FAIL] {len(problems)} 项：")
        for p in problems:
            print(f"  ★ {p}")
        return 1
    print("[PASS] 所有闭环入口走 runSilLoop()，固件调用顺序与次数由 sil_runner.h 保证")
    return 0


if __name__ == "__main__":
    sys.exit(main())
