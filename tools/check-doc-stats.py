#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file    check-doc-stats.py
@module  工具/文档统计数字一致性（单一事实源守卫）
@brief   把「散落在多份文档里的统计数字」与实测值比对，不一致就报错
@details 输入：各事实的实测方式 + 文档里的数字写法（正则）；
         处理：先算实测值，再扫全仓 Markdown 抓同义表述里的数字，逐一比对；
         输出：一致/不一致清单 + 退出码。
@theory  单一事实源原则：一个数字如果有权威来源（如 `node --test` 的实际输出），
         文档里任何复述都只是缓存。缓存要么被同步，要么被检查——否则必然腐烂。
         本项目已有多次教训：测试项数 91→92 散在 8 份文档（2026-11-07）、
         参数数量 133/164/169 散在多份文档（2026-11-07）。手工同步靠不住，
         所以把「比对」这一步自动化。
@ref     AGENTS.md §约定、docs/registers/需求注册表.md
@frame   N/A（只做文本比对）
@units   N/A
@note    ★ 本工具不修文档，只报不一致。修法有两个方向：
          ① 文档改成实际值（当前做法，需要人工）；
          ② 文档改写成「以实测为准」不写死数字（根治，但改动面大）。
          本工具的存在让方向 ① 至少不会漏。
@see     tools/verify-all.py（已并入）、tools/check-links.py
@test    本脚本即自检：退出码 0 表示所有已知统计数字与实测一致
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKIP_PARTS = {".git", "node_modules", "vendor", "lib", "tmp", ".pio"}


def count_node_tests() -> int:
    """实测 Node 测试项数（跑一次 node --test，取其 tests 汇总行）。"""
    tests_dir = ROOT / "simulations" / "vector-thrust-lab" / "tests"
    files = sorted(str(p) for p in tests_dir.glob("*.test.mjs"))
    if not files:
        return -1
    proc = subprocess.run(["node", "--test", *files], capture_output=True,
                          text=True, encoding="utf-8", errors="replace")
    m = re.search(r"^(?:ℹ|#) tests (\d+)$", proc.stdout, re.MULTILINE)
    return int(m.group(1)) if m and proc.returncode == 0 else -1


def count_host_segments() -> int:
    """实测宿主回归段数（run_all.sh 里 run_one 调用数）。"""
    sh = ROOT / "TandemVec_FCS" / "test_host" / "run_all.sh"
    if not sh.exists():
        return -1
    text = sh.read_text(encoding="utf-8", errors="replace")
    return len(re.findall(r"^run_one ", text, re.MULTILINE))


def count_dbg_baud() -> int:
    """实测 DBG 串口波特率（main.cpp 的 BFS_DBG_UART_BAUD 默认值）。"""
    f = ROOT / "TandemVec_FCS" / "src" / "main.cpp"
    if not f.exists():
        return -1
    m = re.search(
        r"#define\s+BFS_DBG_UART_BAUD\s+(\d+)",
        f.read_text(encoding="utf-8", errors="replace"),
    )
    return int(m.group(1)) if m else -1


def serial_baud_from_main(port: str) -> int:
    """从 main.cpp 的 SerialX.begin(值) 提取真实波特率；值为宏时解析宏定义。"""
    f = ROOT / "TandemVec_FCS" / "src" / "main.cpp"
    if not f.exists():
        return -1
    text = f.read_text(encoding="utf-8", errors="replace")
    m = re.search(rf"{port}\.begin\(\s*(\w+)\s*\)", text)
    if not m:
        return -1
    tok = m.group(1)
    if tok.isdigit():
        return int(tok)
    # 宏：从 main.cpp 或 state_data.h 找 #define <tok> <值>
    for src in (f, ROOT / "TandemVec_FCS" / "src" / "state_data.h"):
        if not src.exists():
            continue
        mm = re.search(rf"#define\s+{re.escape(tok)}\s+(\d+)",
                       src.read_text(encoding="utf-8", errors="replace"))
        if mm:
            return int(mm.group(1))
    return -1


def count_rtcm_uart2_baud() -> int:
    """接收机 UART2 的差分数传波特率，独立于飞控 Serial2。"""
    header = ROOT / 'TandemVec_FCS' / 'src' / 'ubx_config.h'
    match = re.search(r'kUbxRtcmUart2Baud\s*=\s*(\d+)U', header.read_text(encoding='utf-8'))
    return int(match.group(1)) if match else -1


def count_vars_chunk() -> int:
    """实测 vars list 每拍行数（communication.cpp 里 anoVarsListStep 的第二个实参）。"""
    f = ROOT / "TandemVec_FCS" / "src" / "communication.cpp"
    if not f.exists():
        return -1
    m = re.search(
        r"anoVarsListStep\(\*s_dbg_port,\s*(\d+)\)",
        f.read_text(encoding="utf-8", errors="replace"),
    )
    return int(m.group(1)) if m else -1


def count_fw_params() -> int:
    """实测固件参数总数（ano_params.h 的 ANO_PARAMS_COUNT）。"""
    h = ROOT / "TandemVec_FCS" / "src" / "ano_params.h"
    if not h.exists():
        return -1
    m = re.search(r"#define\s+ANO_PARAMS_COUNT\s+(\d+)",
                  h.read_text(encoding="utf-8", errors="replace"))
    return int(m.group(1)) if m else -1


# 每项：名称 / 实测函数 / 文档中的写法（捕获组 1 是数字）
def nand_constant(filename: str, pattern: str) -> int:
    """核对日志列数和地面分片长度，避免将旧格式当成当前固件。"""
    source = ROOT / 'TandemVec_FCS' / 'lib' / 'W25N01GV' / 'src' / filename
    match = re.search(pattern, source.read_text(encoding='utf-8'))
    return int(match.group(1)) if match else -1


def count_verify_items() -> int:
    """数 verify-all.py 里快档守卫的项数（不含 --include-sil/--include-host 两项）。"""
    import runpy
    planner = runpy.run_path(str(ROOT / 'tools' / 'verify-all.py'))['build_checks']
    return len(planner(include_sil=False, include_host=False))


def mission_constant(pattern: str) -> int:
    """定点任务的容量与续租门限取自实际执行头文件。"""
    header = ROOT / 'TandemVec_FCS' / 'include' / 'FlightMission.h'
    match = re.search(pattern, header.read_text(encoding='utf-8'))
    if not match:
        raise ValueError(f'未找到局部任务约束 {pattern}')
    return int(match.group(1))


def hil_monitor_bytes() -> int:
    """0x86 是独立 USB 协议，不能以 AnoCom 解码器数量代替长度检查。"""
    header = ROOT / 'TandemVec_FCS' / 'src' / 'hil_link.h'
    match = re.search(r'kMonitorLength\s*=\s*(\d+)', header.read_text(encoding='utf-8'))
    if not match:
        raise ValueError('未找到 HIL 监控载荷长度')
    return int(match.group(1))


def s05_bytes(key: str) -> int:
    """S05 三个帧长必须和固件编码器的静态断言一致。"""
    header = ROOT / 'TandemVec_FCS' / 'include' / 'S05Protocol.h'
    match = re.search(rf'\b{key}\s*=\s*(\d+)', header.read_text(encoding='utf-8'))
    if not match:
        raise ValueError(f'未找到 S05 帧长 {key}')
    return int(match.group(1))


def coax_esc_us(endpoint: str) -> int:
    """按共轴电调标定端点检查文档，避免把通用舵机量程套用到电机。"""
    header = ROOT / 'TandemVec_FCS' / 'include' / 'FlightCtrlParams.h'
    match = re.search(rf'float motor_{endpoint}_us\s*=\s*(\d+)\.0f;', header.read_text(encoding='utf-8'))
    if not match:
        raise ValueError(f'未找到共轴电调行程 {endpoint}')
    return int(match.group(1))


def coax_zero_us() -> int:
    """零推力与停机是两种输出状态，单独核对有效推力段的起点。"""
    header = ROOT / 'TandemVec_FCS' / 'include' / 'CoaxialOutputConstants.h'
    match = re.search(r'constexpr float kCoaxialThrustZeroUs\s*=\s*(\d+)\.0f;', header.read_text(encoding='utf-8'))
    if not match:
        raise ValueError('未找到共轴零推力标定')
    return int(match.group(1))


FACTS = [
    {'name': '共轴零推力脉宽', 'actual': coax_zero_us,
     'patterns': [r'已解锁零推力点 \*\*(\d+) µs\*\*']},
    {'name': '共轴电调最小脉宽', 'actual': lambda: coax_esc_us('min'),
     'patterns': [r'默认电调行程 \*\*(\d+)–\d+ µs\*\*']},
    {'name': '共轴电调最大脉宽', 'actual': lambda: coax_esc_us('max'),
     'patterns': [r'默认电调行程 \*\*\d+–(\d+) µs\*\*']},
    {'name': 'S05 状态帧长度', 'actual': lambda: s05_bytes('kStateBytes'),
     'patterns': [r'S05 状态帧长度为 (\d+) 字节']},
    {'name': 'S05 扩展帧长度', 'actual': lambda: s05_bytes('kNavBytes'),
     'patterns': [r'S05 扩展帧长度为 (\d+) 字节']},
    {'name': 'S05 上行帧长度', 'actual': lambda: s05_bytes('kInputBytes'),
     'patterns': [r'S05 上行帧长度为 (\d+) 字节']},
    {'name': 'HIL 监控载荷字节数', 'actual': hil_monitor_bytes,
     'patterns': [r'HIL 监控帧载荷为 (\d+) 字节']},
    {
        'name': '局部返航段数上限',
        'actual': lambda: mission_constant(r'uint8_t via\[(\d+)\]'),
        'patterns': [r'返航只保存折返点索引，最多 (\d+) 段'],
    },
    {
        'name': '局部航线执行点容量',
        'actual': lambda: mission_constant(r'Point points\[(\d+)\]'),
        'patterns': [r'最多 (\d+) 个执行点'],
    },
    {
        'name': '局部航线禁入圆容量',
        'actual': lambda: mission_constant(r'Circle avoid\[(\d+)\]'),
        'patterns': [r'最多 (\d+) 个禁入圆'],
    },
    {
        'name': '自动航线心跳失效毫秒',
        'actual': lambda: mission_constant(r'phase==Jogging \? \d+u : (\d+)u'),
        'patterns': [r'自动及暂停的续租超时为 (\d+) ms'],
    },
    {
        'name': '手动微调心跳失效毫秒',
        'actual': lambda: mission_constant(r'phase==Jogging \? (\d+)u : \d+u'),
        'patterns': [r'自动及暂停的续租超时为 \d+ ms，手动为 (\d+) ms'],
    },
    {
        'name': '板载日志浮点通道数',
        'actual': lambda: nand_constant('W25N01GV_log.h', r'#define W25N01GV_LOG_CHANNELS (\d+)'),
        'patterns': [r'板载日志采用 (\d+) 个浮点通道'],
    },
    {
        'name': '板载日志导出分片字节数',
        'actual': lambda: nand_constant('W25N01GV_export.h', r'constexpr uint16_t chunk = (\d+)'),
        'patterns': [r'新固件导出每步最多读取 (\d+) 字节'],
    },
    {
        "name": "快档守卫项数",
        "actual": count_verify_items,
        "patterns": [
            r"(\d+)\s*项快档",
            r"^### 快档（(\d+) 项）",
            r"(\d+)\s*项全绿再提交",
        ],
    },

    {
        # ★ 2026-11-08：VER-009 §2.16 的「能失败验证 N/M」会随守卫增加漂移。
        #   M 必须等于全量守卫数（快档 + 两个慢档），N 是人工维护的实测计数。
        "name": "能失败验证的分母",
        "actual": lambda: count_verify_items() + 2,
        "patterns": [
            r"能失败验证[^\n]{0,12}(\d+)/(\d+)",
            r"(\d+)/(\d+)\s*做过违规实验",
        ],
        "group": 2,
    },

    {
        # ★ 2026-11-08：档位数字曾漂移四次（AGENTS.md / VER-009 §2.16 / VER-009 L1172 /
        #   VER-012 L14），其中一处写成「21 项快档 + 2 项慢档 = 22 项」——纯算术错误。
        #   这里守「全量 = 快档 + 2」这个恒等关系：任何一处写错都会报。
        "name": "全量守卫项数",
        "actual": lambda: count_verify_items() + 2,
        "patterns": [
            r"快档\s*\+\s*2\s*项慢档\s*=\s*(\d+)\s*项",
            # ★ 非贪婪：{0,8} 贪婪会先把「全量 2」的 2 吃掉，(\d+) 只剩 3
            r"全量[^\n]{0,8}?(\d+)\s*项",
        ],
    },

    {
        "name": "Node 测试项数",
        "actual": count_node_tests,
        "patterns": [
            r"(\d+)\s*项（\d{4}-\d{2}-\d{2}\s*`node --test`\s*实测）",
            r"(\d+)\s*项（\d{4}-\d{2}-\d{2}\s*实测）",
            r"执行\s*(\d+)\s*项测试",
            r"<br/>(\d+)\s*项",
            r"(\d+)\s*项测试与\s*4\s*项回归基线",
            r"(\d+)\s*项测试、4\s*条回归基线",
            r"实测\s*(\d+)\s*项全绿",
            r"\.test\.mjs`\s*文件（(\d+)\s*项）",
            r"(\d+)\s*项测试性质与容差",
        ],
    },
    {
        "name": "宿主回归段数",
        "actual": count_host_segments,
        "patterns": [
            r"宿主回归全量（(\d+)\+?\s*段",
        ],
    },
    {
        "name": "固件参数总数",
        "actual": count_fw_params,
        "patterns": [
            # ★ 只匹配明确指「固件参数总数」的写法。早期用宽泛的 `(\d+) 项参数`
            #   会误报：`18 项参数扫描`（sweep 脚本的扫描维度）、
            #   `422 项参数断言`（cparams 测试的断言条数）都不是参数总数。
            r"参数总数以\s*`ANO_PARAMS_COUNT`\s*为准（\d{4}-\d{2}-\d{2}\s*时点\s*(\d+)\s*项",
            r"参数总数以\s*`ANO_PARAMS_COUNT`\s*为准（\s*(\d+)\s*项",
            r"`ano_params\.cpp`\s*(\d+)\s*项注册表",
        ],
    },
    {
        "name": "F9P UART2 差分数传波特率",
        "actual": count_rtcm_uart2_baud,
        "patterns": [r"F9P UART2 RX（(\d+) baud"],
    },
    {
        # 2026-12-05：DBG 串口从 921600 改 4000000，README/hardware-reference 各写一处。
        "name": "DBG 串口波特率",
        "actual": count_dbg_baud,
        "patterns": [
            r"Serial8 \(UART8\) \| PE0/PE1 \| (\d+) \|",
            r"USB Type-C 调试输出（(\d+) baud",
        ],
    },
    {
        # 2026-12-05：分片粒度 8 -> 32 -> 64 行/拍，hilmon 说明里写过旧值。
        "name": "vars list 每拍行数",
        "actual": count_vars_chunk,
        "patterns": [
            r"`vars list` 改为分片输出：固件每拍最多发 (\d+) 行",
        ],
    },
    {
        # 2026-12-05：串口波特率是「每个串口一个单值事实」，不能用一个全局数字概括。
        #   早期误把 README 里所有 921600 当成 DBG 口漂移，实际那是 DETA100/光流/发动机口。
        "name": "Serial3 波特率",
        "actual": lambda: serial_baud_from_main("Serial3"),
        "patterns": [r"\| Serial3 \(USART3\) \| PD9/PD8 \| (\d+) \|"],
    },
    {
        "name": "Serial5 波特率",
        "actual": lambda: serial_baud_from_main("Serial5"),
        "patterns": [r"\| Serial5 \(UART5\) \| PD2/PC12 \| (\d+) \|"],
    },
]


def _is_history_line(line: str) -> bool:
    """@brief 判断是否历史跑批记录行（数字是当时的事实，不参与漂移检查）

    @details 识别依据：Markdown 表格行，且含「跑」或「Round」这类历史标识。
             这些行的语义是「某年某月某次跑的结果」，随守卫增加而改变反而是错的。
    """
    s = line.strip()
    if not s.startswith('|'):
        return False
    return ('跑' in s) or ('Round' in s) or ('实测' in s and '/20' in s)


def iter_markdown():
    for p in ROOT.rglob("*.md"):
        # 独立验证树可能放在另一个仓库的 tmp 里。只排除本仓库之内的临时目录。
        relative = p.relative_to(ROOT)
        if relative.parts[:2] == ("output", "runs"):
            continue
        if any(part in SKIP_PARTS or part.startswith(".") for part in relative.parts) or 'desktop/release' in relative.as_posix():
            continue
        yield p


# 历史快照：描述当时现场，不参与「过时表述」比对
EXEMPT_DOC_PREFIXES = (
    "docs/memory/",              # 踩坑记录
    "docs/07-验证与确认/",        # 验证记录与对照表
    "docs/00-项目治理/GOV-005",   # 项目全景与历史
)

# 已被实现或废弃的说法：出现在当前文档即报错。
# 每条给「触发正则 + 原因 + 改法」。加新规则直接往列表里追加。
RETIRED = [
    (r"-DBFS_(?:MISSION|PILOT)_HIL_ONLY", "专用台架编译宏已退役",
     "使用 CoaxialVTVL_ICM45686，在 LinkHub 选择台架启动模式"),
    (r"(?:-e|--environment)[ =]+CoaxialVTVL_ICM45686_Unified\b", "共轴启动模式已合并到默认构建",
     "使用 CoaxialVTVL_ICM45686，台架模式通过 LinkHub 选择"),
    (r"参数不持久化",
     "参数持久化 2026-12-05 已实现（param save/load/erase）",
     "改为「param save 写 Flash、上电自动加载」"),
    (r"param save`? 只回校验帧",
     "param save 现在真写 Flash（bank2 扇区 0）",
     "改为「param save 写入内部 Flash」"),
    (r"参数 UI 不写 Flash",
     "参数持久化已实现",
     "改为「param save/load/erase 可用」"),
    (r"`vars list`.*每拍最多发 8 行",
     "分片粒度已改为 64 行/拍",
     "改为「每拍最多发 64 行」"),
]


def _is_exempt_doc(md: Path) -> bool:
    rel = md.relative_to(ROOT).as_posix()
    return any(rel.startswith(p) for p in EXEMPT_DOC_PREFIXES)


def check_env_refs() -> list[str]:
    """文档里出现的 [env:xxx] 必须在 platformio.ini 里真实存在。

    2026-12-05 教训：env 合并删掉 _Dbg/_Flight 后，多处文档仍引用旧名，
    而链接检查、站点同步、统计数字三项守卫都发现不了——它们只看结构和数字。
    """
    ini = ROOT / "TandemVec_FCS" / "platformio.ini"
    if not ini.exists():
        return []
    known = set(
        re.findall(r"^\[env:([A-Za-z0-9_]+)\]",
                   ini.read_text(encoding="utf-8", errors="replace"),
                   re.MULTILINE)
    )
    if not known:
        return ["platformio.ini 里解析不到任何 [env:]，env 引用检查可能失效"]

    problems: list[str] = []
    for md in iter_markdown():
        if _is_exempt_doc(md):
            continue
        text = md.read_text(encoding="utf-8", errors="replace")
        for m in re.finditer(r"\[env:([A-Za-z0-9_]+)\]", text):
            if m.group(1) not in known:
                line_no = text[: m.start()].count("\n") + 1
                problems.append(
                    f"env 引用：{md.relative_to(ROOT)}:{line_no} 引用了不存在的 "
                    f"[env:{m.group(1)}]（历史记录请放 docs/memory/）"
                )
    return problems


def check_retired() -> list[str]:
    """过时表述扫描：RETIRED 里的说法出现在当前文档即报错。"""
    problems: list[str] = []
    for md in iter_markdown():
        if _is_exempt_doc(md):
            continue
        text = md.read_text(encoding="utf-8", errors="replace")
        for pat, why, fix in RETIRED:
            for m in re.finditer(pat, text):
                if _is_history_line(text.splitlines()[text[: m.start()].count("\n")]):
                    continue
                line_no = text[: m.start()].count("\n") + 1
                problems.append(
                    f"过时表述：{md.relative_to(ROOT)}:{line_no} 出现「{m.group(0)}」"
                    f"——{why}；{fix}"
                )
    return problems


def _scan_facts(problems: list[str]) -> None:
    """一次遍历文档，按规则收集错误，再按原先顺序输出。"""
    actuals = [fact["actual"]() for fact in FACTS]
    hits = [0] * len(FACTS)
    issues: list[list[str]] = [[] for _ in FACTS]
    active = [(i, f, a) for i, (f, a) in enumerate(zip(FACTS, actuals)) if a >= 0]
    for md in iter_markdown():
        try:
            text = md.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        # ★ 2026-11-10：按行扫而不是全文扫，并跳过「历史跑批表」的行。
        #   那些行记的是**当时**的实测数字（如「2026-11-08 九跑 22/22」），
        #   守卫项数后来变了，但历史记录本身是事实，不该被改成今天的值。
        #   之前全文扫导致历史表一直误报，逼着人去改历史记录——那是错的。
        for line in text.splitlines():
            if _is_history_line(line):
                continue
            for index, fact, actual in active:
                for pat in fact["patterns"]:
                    for m in re.finditer(pat, line):
                        hits[index] += 1
                        # ★ 2026-11-08：支持 group 参数（N/M 这类只想核对分母的写法）
                        try:
                            got = int(m.group(fact.get("group", 1)))
                        except (IndexError, ValueError):
                            continue
                        if got != actual:
                            rel = md.relative_to(ROOT)
                            issues[index].append(
                                f"{fact['name']}：{rel} 写 {got}，实测 {actual}"
                            )
    for index, (fact, actual) in enumerate(zip(FACTS, actuals)):
        if actual < 0:
            print(f"[SKIP] {fact['name']}：无法实测（工具缺失或文件不存在）")
            continue
        problems.extend(issues[index])
        print(f"[实测] {fact['name']} = {actual}（文档命中 {hits[index]} 处）")


def main() -> int:
    print("=" * 72)
    print("文档统计数字一致性（单一事实源守卫）")
    print("=" * 72)

    problems: list[str] = []
    _scan_facts(problems)
    problems.extend(check_env_refs())
    problems.extend(check_retired())

    print()
    if problems:
        print(f"[FAIL] {len(problems)} 处统计数字与实际不符：")
        for p in problems:
            print(f"  - {p}")
        print()
        print("修法：把文档数字改成实测值，并同步实测日期。")
        return 1

    print("[PASS] 文档事实一致（统计数字 + 源码常量 + env 引用 + 过时表述）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
