#!/usr/bin/env python3
"""固件自有源码的 cppcheck 静态检查。

@file    tools/check-cppcheck.py
@module  工具/固件
@brief   用 compile_commands.json 的真实编译参数，只对 TandemVec_FCS/src 跑 cppcheck。
@details 2026-12-01 实测结论：
           1) 官方 2.22 的 MSI 用 `msiexec /a` 可解包成绿色目录，自带 cfg，不需要安装；
           2) 直接喂源文件不会自动拿到 -I/-D，必须从 compile_commands.json 提取；
           3) BOARD_NAME / VARIANT_H 两个宏的值带转义引号，simplecpp 解析会整体 bail
              out（internalError: unexpected simplecpp::Output type 12），固件源码并不
              使用这两个宏，跳过即可；
           4) 框架头（Arduino/CMSIS/SrcWrapper）会刷出几十条 uninitMemberVarNoCtor，
              它们不是本项目维护的代码，默认只统计、不列出。
@theory  cppcheck 只做语法与数据流检查，不模拟 ARM 目标；它能抓越界、除零、空指针、
         未初始化成员这类问题，抓不到时序与并发。
@frame   N/A
@units   N/A
@note    cppcheck 的告警走 stderr，用 --output-file 落盘再读，别只看 stdout。
@see     docs/08-参考资料/notes/10-外部开源工具调研-2026-12-01.md
@test   在 src/ 下放一个含 arr[10]=1 与除以 0 的探针文件，默认模式应列出该文件；
         移除探针后回到 0 条自有代码告警。
"""
from __future__ import annotations

import json
import os
import re
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FW = ROOT / "TandemVec_FCS"

# cppcheck 查找顺序：环境变量 → PATH → 本机解包位置
CANDIDATES = [
    os.environ.get("CPPCHECK", ""),
    r"C:\Users\12631\tools\cppcheck\PFiles\Cppcheck\cppcheck.exe",
    "cppcheck",
]

# 带引号/反斜杠的宏值会让 simplecpp 解析失败，整份文件 bail out
BAD_MACRO_PAT = re.compile(r'["\\]')


def find_cppcheck() -> str | None:
    """返回可执行的 cppcheck 路径，找不到就返回 None。"""
    for cand in CANDIDATES:
        if not cand:
            continue
        p = Path(cand)
        if p.is_file():
            return str(p)
        # PATH 里的命令
        from shutil import which
        found = which(cand)
        if found:
            return found
    return None


def extract_flags(entries: list[dict]) -> tuple[list[str], list[str], list[str]]:
    """从第一条 src 编译命令里取 -I / -D，返回 (include, 宏, 被跳过的宏)。"""
    toks = shlex.split(entries[0]["command"], posix=False)
    incs: list[str] = []
    defs: list[str] = []
    i = 0
    while i < len(toks):
        t = toks[i].strip('"')
        if t == "-I" and i + 1 < len(toks):
            incs.append(toks[i + 1].strip('"')); i += 2; continue
        if t.startswith("-I") and len(t) > 2:
            incs.append(t[2:].strip('"'))
        elif t == "-D" and i + 1 < len(toks):
            defs.append(toks[i + 1].strip('"')); i += 2; continue
        elif t.startswith("-D") and len(t) > 2:
            defs.append(t[2:].strip('"'))
        i += 1
    skipped = [d for d in defs if BAD_MACRO_PAT.search(d)]
    defs = [d for d in defs if d not in skipped]
    return sorted(set(incs)), sorted(set(defs)), skipped


def run_self_test(cc_path: str, incs: list[str], defs: list[str]) -> int:
    """自证：往 src/ 放一个含越界与除零的探针，确认这套参数真能报出来。"""
    probe = FW / "src" / "__cppcheck_probe.cpp"
    probe.write_text(
        "int probe_func(void) {\n"
        "    int arr[3];\n"
        "    arr[10] = 1;\n"
        "    int zero = 0;\n"
        "    return arr[0] / zero;\n"
        "}\n", encoding="utf-8")
    try:
        cmd = [cc_path, "--enable=warning", "--inline-suppr", "--quiet",
               "--suppress=missingIncludeSystem", "--suppress=preprocessorErrorDirective",
               "--template={file}:{line}: {severity}: {id}: {message}",
               "-D__GNUC__=12", "-D__ARM_ARCH_PROFILE=77", "-D__ARM_ARCH=7",
               *[f"-D{d}" for d in defs], *[f"-I{p}" for p in incs],
               "src\\__cppcheck_probe.cpp"]
        r = subprocess.run(cmd, cwd=str(FW), capture_output=True, text=True,
                           encoding="utf-8", errors="replace", timeout=600)
        out = (r.stdout or "") + "\n" + (r.stderr or "")
        hits = [ln for ln in out.splitlines()
                if "__cppcheck_probe.cpp" in ln
                and ("arrayIndexOutOfBounds" in ln or "zerodiv" in ln)]
        for h in hits:
            print("  " + h.strip())
        ok = len(hits) >= 2
        print("[自证] " + ("通过：能抓出注入的越界与除零" if ok else "失败：探针没被检出"))
        return 0 if ok else 1
    finally:
        probe.unlink(missing_ok=True)


def main() -> int:
    as_json = "--json" in sys.argv
    strict = "--strict" in sys.argv
    self_test = "--self-test" in sys.argv

    print("=" * 70)
    print("固件 cppcheck 静态检查（仅 TandemVec_FCS/src）")
    print("=" * 70)

    cc_path = find_cppcheck()
    if not cc_path:
        print("[SKIP] 找不到 cppcheck。安装方式：下载官方 MSI 后")
        print(r'       msiexec /a cppcheck-x64-Setup.msi /qn TARGETDIR=C:\Users\12631\tools\cppcheck')
        print("       或设置环境变量 CPPCHECK 指向 cppcheck.exe")
        return 0

    ccjson = FW / "compile_commands.json"
    if not ccjson.exists():
        print(f"[SKIP] 缺少 {ccjson.relative_to(ROOT)}，先用 PlatformIO 生成编译数据库")
        return 0

    cc = json.loads(ccjson.read_text(encoding="utf-8"))
    entries = [e for e in cc if e["file"].replace("/", "\\").lower().startswith("src\\")]
    if not entries:
        print("[SKIP] compile_commands.json 里没有 src/ 编译单元")
        return 0

    incs, defs, skipped = extract_flags(entries)
    files = [e["file"].replace("/", "\\") for e in entries]
    out_file = ROOT / "tmp" / "checks" / "cppcheck_fw.txt"
    out_file.parent.mkdir(parents=True, exist_ok=True)

    if self_test:
        print("自证模式：探针文件放在 src/ 下，跑完即删")
        return run_self_test(cc_path, incs, defs)

    cmd = [
        cc_path,
        "--enable=warning,performance,portability",
        "--inline-suppr", "--quiet",
        "--suppress=missingIncludeSystem",
        "--suppress=preprocessorErrorDirective",
        "--suppress=syntaxError:lib/eigen/*",
        "--template={file}:{line}: {severity}: {id}: {message}",
        f"--output-file={out_file}",
        "-D__GNUC__=12", "-D__ARM_ARCH_PROFILE=77", "-D__ARM_ARCH=7",
        *[f"-D{d}" for d in defs],
        *[f"-I{p}" for p in incs],
        *files,
    ]
    r = subprocess.run(cmd, cwd=str(FW), capture_output=True, text=True,
                       encoding="utf-8", errors="replace", timeout=1800)
    raw = out_file.read_text(encoding="utf-8", errors="replace") if out_file.exists() else ""
    lines = [ln for ln in raw.splitlines() if re.search(r":\d+: ", ln)]

    own, framework = [], []
    own_prefix = str(ROOT).lower()
    for ln in lines:
        (own if ln.lower().startswith(own_prefix) else framework).append(ln)

    print(f"cppcheck: {cc_path}")
    print(f"编译单元 {len(entries)} 个，include 目录 {len(incs)} 个，宏 {len(defs)} 个")
    if skipped:
        print(f"跳过带引号的宏（会导致整体 bail out）：{len(skipped)} 个")
    print(f"自有代码告警 {len(own)} 条；框架头告警 {len(framework)} 条（不计入）")
    print()

    if as_json:
        print(json.dumps({
            "cppcheck": cc_path,
            "translation_units": len(entries),
            "own": own,
            "framework_count": len(framework),
            "skipped_macros": skipped,
            "exit_code": r.returncode,
        }, ensure_ascii=False, indent=2))
    elif own:
        for ln in own:
            print("  " + ln)
    else:
        print("自有代码无告警。")

    if r.returncode != 0:
        print(f"[WARN] cppcheck 退出码 {r.returncode}")
    # 默认只报告；--strict 时有自有代码告警才返回非零
    return 1 if (strict and own) else 0


if __name__ == "__main__":
    sys.exit(main())