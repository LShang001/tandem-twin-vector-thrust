#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file    verify-all.py
@module  工具/总守卫（一键确认全仓一致性未退化）
@brief   依次运行所有一致性/规范性守卫，汇总成一张表并给出总退出码
@details 输入：`--include-sil`（加三机型 SIL 跑批）、`--include-host`（加完整宿主回归）；
         ` --quick` 是默认快档，与两个慢档互斥（不是「跳过 SIL」的开关）；
         处理：按序调用各守卫脚本，记录退出码与耗时，任何一项失败即整体失败；
         输出：逐项 PASS/FAIL 表 + 汇总 + 退出码。
@theory  本脚本不重复实现任何检查，只做编排。每项守卫各自负责一类"矛盾"：
           参数层   仿真 JSON ⇄ 固件 Config.h 同一物理量是否同值
           推进层   propulsion.mjs ⇄ computeWrench 六维公式是否等价
           分配层   computeBTrue ⇄ computeEffectMatrix 3×3 是否等价
           坐标系   @frame 是否都标注了所属坐标系（MOD-002 §0.5 第 1 条）
           注释     GOV-004 五段式与引用标注格式
           仿真域   Node 92 项单测
           坐标系实现 test_frame_conventions（det/正交/往返）
@ref     MOD-002 §0（坐标系正本）、AGENTS.md §命令
@frame   N/A（编排器，不解算任何量）
@units   秒（耗时）
@note    ★ 设计原则：**一项失败不中断**，跑完再汇总——否则一次只能看到一个问题。
          ★ 快档约 1–2 分钟；慢档加三机型 SIL 约 10–20 分钟、完整宿主回归约 15 分钟。
          ★ 本脚本只报"哪一项红了"，具体诊断去跑那一项自己的输出。
@see     tools/check-param-parity.py、tools/check-propulsion-parity.py、
         tools/check-allocation-parity.py、tools/check-frame-refs.py、
         tools/check-code-comments.py、TandemVec_FCS/test_host/fw_sil/run_all_airframes.sh
@test    本脚本即自检：退出码 0 表示全部守卫通过
"""
from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PY = sys.executable


def _strip_windowsapps(entries: list[str]) -> list[str]:
    """剔除 WindowsApps 目录。

    那里的 `bash.exe` 是微软的 App Execution Alias（WSL 启动器），不是 MSYS2
    bash。项目脚本内会再调 `bash xxx`，PATH 顺序不对就静默掉回 WSL——而 SIL 与
    宿主回归脚本依赖 `pwd -W` 取 Windows 绝对路径、`subst` 建 ASCII 盘符，
    WSL 两者都不提供，表现是 subst 失败或编译慢一个量级。
    """
    return [p for p in entries if "windowsapps" not in p.lower()]


def resolve_bash() -> tuple[str, dict[str, str]]:
    """定位 MSYS2/Git Bash，并返回需要传给子进程的环境。

    返回 (bash 路径, env)。非 Windows 直接返回 "bash" 与当前环境。
    Windows 上优先 Git for Windows 的标准安装位置；都找不到时退回 PATH 里的
    "bash"，由调用方用 is_wsl_bash() 判定并报错，不静默降级。
    """
    env = dict(os.environ)
    raw = env.get("PATH", "")
    env["PATH"] = os.pathsep.join(_strip_windowsapps(raw.split(os.pathsep)))
    if os.name != "nt":
        return "bash", env

    for base in (
        os.environ.get("ProgramFiles", r"C:\Program Files"),
        os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"),
        os.environ.get("LOCALAPPDATA", ""),
    ):
        if not base:
            continue
        for sub in (Path("Git") / "bin" / "bash.exe", Path("Programs") / "Git" / "bin" / "bash.exe"):
            cand = Path(base) / sub
            if cand.is_file():
                return str(cand), env
    return "bash", env


def is_wsl_bash(path: str) -> bool:
    """判断 bash 是否是 WSL 启动器（App Execution Alias 或 wsl.exe）。"""
    low = path.lower()
    return "windowsapps" in low or low.endswith("wsl.exe")


BASH, RUN_ENV = resolve_bash()


def build_checks(include_sil: bool, include_host: bool = False) -> list[tuple[str, list[str], Path]]:
    # ★ Node 的测试发现要显式给文件列表：在无 shell 的 subprocess 里，
    #   `node --test <目录>` 与 `*.test.mjs` 都不会被展开（2026-11-07 踩过）。
    import glob

    node_tests = sorted(
        glob.glob(str(ROOT / "simulations" / "vector-thrust-lab" / "tests" / "*.test.mjs"))
    )
    checks: list[tuple[str, list[str], Path]] = [
        ("参数层一致性", [PY, "tools/check-param-parity.py"], ROOT),
        # 2026-11-08 加：aircraft-model.json → parameters.mjs 的生成物同步。
        # 此前只有人记得才跑 `sync-params.py --check`；漏跑会让仿真用的参数
        # 与源 JSON 漂移，而两边都不会自己报。
        ("参数生成物同步", [PY, "tools/sync-params.py", "--check"], ROOT),
        ("推进层对拍", [PY, "tools/check-propulsion-parity.py"], ROOT),
        ("分配层对拍", [PY, "tools/check-allocation-parity.py"], ROOT),
        ("坐标系 @frame 标注", [PY, "tools/check-frame-refs.py"], ROOT),
        ("SIL 覆盖审计", [PY, "tools/check-sil-coverage.py"], ROOT),
        # 2026-12-03 加：SIL 入口的解锁前置条件必须走 declareFlightReady()，固件首次
        # 解锁门不得被 SIL 宏旁路。此前 6 个入口手抄前置条件，同一 bug 11-07 修过一次
        # 只修 2 处，guidance/mode_main 漏到 12-03；且门被 #ifndef FW_SIL_REAL_NAV 旁路，
        # 6 个脚本编出的 SIL 固件没这道门、5 个有——同一个固件两种行为。
        ("SIL 解锁前置条件", [PY, "tools/check-sil-prereq.py"], ROOT),
        # 2026-12-04 加：五模块公共运行器。2026-12-03 把 6 个入口的手抄循环收敛到
        # sil_runner.h 之后，只有解锁前置条件有守卫，「入口必须走运行器、固件只能由
        # 运行器调用、调用顺序与次数固定」这条架构约束此前无人守。手抄循环一旦回流，
        # 「所有入口跑同一份 runGNCExecutive()」的保证静默失效（同 12-03 抄漏前置条件
        # 的那类问题）。反例验证：--sil-dir 指向注入违规的副本，R1/R2/R4 均报红。
        ("SIL 五模块运行器", [PY, "tools/check-sil-runner.py"], ROOT),
        # 2026-11-09 加：同一个物理串口不能被两个用途抢（DBG 文本 vs 协议二进制）。
        # 调 MAVLink 时往 USB 调试口叠镜像帧，导致抓包三流混杂、误判「不发心跳」。
        ("串口用途冲突", [PY, "tools/check-uart-conflicts.py"], ROOT),
        # 2026-11-09 加：docs/memory/ 沉淀索引完整性。此前沉淀写了却不写"何时读"、也不登记索引，导致改模块时想不起来查——当天就因此在
        # ICM-45686 采样率上重走了文档里明写的「无效路线」，耗掉大半天。
        ("沉淀索引完整性", [PY, "tools/check-memory-index.py"], ROOT),
        ("头文件接线审计", [PY, "tools/check-module-wiring.py"], ROOT),
        # 2026-11-12 加：构建矩阵可解性。此前 IMU 采样率重构把 ISR 轮询硬编码成
        # 2×ODR 并断言整除 6400Hz 时基，只对 45686 成立；42688 的 2000→4000 不整除，
        # 四个 42688 env（含单涵道实飞）静默编不过两天——default_envs 是 45686，
        # 日常没人编到它们。本项按 platformio.ini 的宏组合复算 ISR 可解性，几十毫秒。
        ("构建矩阵可解性", [PY, "tools/check-env-matrix.py"], ROOT),
        ("角度单位审计", [PY, "tools/check-angle-units.py"], ROOT),
        ("文档站点收录", [PY, "tools/check-doc-site-coverage.py"], ROOT),
        ("告警判据 NaN 防护", [PY, "tools/check-nan-guards.py"], ROOT),
        ("注释门禁 GOV-004", [PY, "tools/check-code-comments.py", "--check"], ROOT),
        ("文档链接完整性", [PY, "tools/check-links.py"], ROOT),
        ("文档产物同步", [PY, "tools/build-docs.py", "--check"], ROOT),
        ("文档统计数字", [PY, "tools/check-doc-stats.py"], ROOT),
        ("文档编号引用", [PY, "tools/check-doc-refs.py"], ROOT),
        ("代码块路径", [PY, "tools/check-codeblock-paths.py"], ROOT),
        # ★ 2026-11-10 新增：链接检查只能证明「链接不指向空处」，不能证明「文档能被找到」。
        #   整理文档时实测 docs/ 下 191 篇从入口只能走到 2 篇，其余全是孤儿，
        #   而 check-links 当时报的是「零断链」——没被链接的文档连断链的机会都没有。
        ("文档可达性", [PY, "tools/check-doc-reach.py"], ROOT),
        ("IMU 轴映射", [PY, "tools/check_imu_axis_map.py"], ROOT),
        ("解锁门判据", [PY, "tools/check_unlock_gate.py"], ROOT),
        ("仿真域单测（Node）", ["node", "--test"] + node_tests, ROOT),
        ("坐标系实现自检",
         [BASH, "-c",
          "g++ -std=c++17 -ITandemVec_FCS/include "
          "TandemVec_FCS/test_host/test_frame_conventions.cpp "
          "-o tmp/_frame_check.exe && tmp/_frame_check.exe"], ROOT),
        # GCS（上位机）单元测试：170 项、约 0.4 s，足够快，放进快档。
        # 2026-11-08 加：此前 GCS 测试只有人记得才跑，不在任何守卫里。
        ("GCS 单元测试", [PY, "-m", "pytest", "tests/", "-q"],
         ROOT / "TandemVec_FCS" / "GCS"),
        # GCS 冒烟：真起一个演示后端，验资源可达 + WS 命令应答 + 视频流 + 多机。
        # 2026-11-10 加：前面十几轮的功能验证一直是"起服务开浏览器点一遍"，
        # 一旦某轮改动把某页或某条 WS 命令弄坏，只有下次恰好点到才发现。
        # 约 8 s，放进快档。
        ("GCS 能力清单", [PY, str(ROOT / "tools" / "check-gcs-caps.py")], ROOT),
        ("GCS 冒烟", [PY, str(ROOT / "tools" / "gcs_smoke.py")], ROOT),
        # 平板可点性：CSS 改动很容易把控件缩回 24px 而没人发现，
        # 这条把它钉住（脚本自己起服务、自己关）。
        ("GCS 平板可点性", [PY, str(ROOT / "tools" / "tablet_check.py")], ROOT),
    ]
    if include_sil:
        # cwd 已经是 TandemVec_FCS，路径不能再带前缀（2026-11-07 首次跑慢档才发现）
        checks.append(
            ("三机型 SIL 跑批",
             [BASH, "test_host/fw_sil/run_all_airframes.sh"],
             ROOT / "TandemVec_FCS")
        )
    if include_host:
        # 完整宿主回归（73 段，约 15 min）。★ 2026-11-08 加的：那之前改代码
        # 只跑 pio run 就提交，把 test_single_edf_4vane 弄坏了整整两周没人发现
        # （源码在 TandemVec_FCS/test_host/run_all.sh）。
        checks.append(
            ("完整宿主回归",
             [BASH, "test_host/run_all.sh"],
             ROOT / "TandemVec_FCS")
        )
    return checks


def main(argv: list[str]) -> int:
    include_sil = "--include-sil" in argv
    include_host = "--include-host" in argv
    quick = "--quick" in argv
    if quick and (include_sil or include_host):
        print("[FAIL] --quick 与 --include-sil / --include-host 互斥")
        return 2

    # ★ bash 解析自检（2026-12-05）：解析到 WSL 启动器时直接拒绝，不跑一个
    #   注定失败或极慢的档。此前 `--include-sil` 静默落到 WSL，同一份三机型
    #   跑批在 WSL 里 14 分钟没编完一半（9P 跨文件系统 IO + 自动更新抢 CPU），
    #   而原生 Git Bash + MinGW 是分钟级。脚本依赖 pwd -W 与 subst，WSL 两者都没有。
    if os.name == "nt" and is_wsl_bash(BASH):
        print("[FAIL] 未找到 Git Bash：解析到的 bash 是 WSL 启动器（WindowsApps）")
        print("       SIL 与宿主回归脚本依赖 pwd -W 与 subst，WSL 下不可用。")
        print(r"       装 Git for Windows，或把 C:\Program Files\Git\bin 放到 PATH 前面。")
        return 2

    # quick 是默认行为；只有显式慢档开关才跑完整回归
    checks = build_checks(include_sil=include_sil, include_host=include_host)

    slow = []
    if include_sil:
        slow.append("SIL")
    if include_host:
        slow.append("宿主回归")
    print("=" * 74)
    print("UniGNC 全仓总守卫" + (f"（含慢档：{' + '.join(slow)}）" if slow else "（快档）"))
    print("=" * 74)
    print()

    results: list[tuple[str, bool, float, str]] = []
    for name, cmd, cwd in checks:
        t0 = time.time()
        proc = subprocess.run(cmd, cwd=str(cwd), capture_output=True, text=True,
                              encoding="utf-8", errors="replace", env=RUN_ENV)
        dt = time.time() - t0
        ok = proc.returncode == 0
        tail = ""
        if not ok:
            out = (proc.stdout or "") + (proc.stderr or "")
            lines = [ln for ln in out.splitlines() if ln.strip()]
            tail = lines[-1][:90] if lines else "(无输出)"
        results.append((name, ok, dt, tail))
        mark = "PASS" if ok else "FAIL"
        print(f"[{mark}] {name:<20} {dt:6.1f}s" + (f"  ← {tail}" if tail else ""))

    print()
    print("-" * 74)
    passed = sum(1 for _, ok, _, _ in results if ok)
    print(f"通过 {passed}/{len(results)}　总耗时 {sum(d for _, _, d, _ in results):.1f}s")
    if passed != len(results):
        print("失败项：" + "、".join(n for n, ok, _, _ in results if not ok))
        return 1
    print("[PASS] 全部守卫通过：参数 / 推进 / 分配 / 坐标系 / 注释 / 仿真域 均未退化")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
