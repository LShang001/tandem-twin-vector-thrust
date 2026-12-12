#!/usr/bin/env python3
"""文档站点可复现构建：docs/ 下 Markdown → simulations/vector-thrust-lab/docs/ HTML 站。

@file     build-docs.py
@module   工具/文档构建
@brief    把 SECTIONS 清单中的 Markdown 用固定 pandoc 命令构建为站点 HTML。
@details  输入：SECTIONS 列出的源 Markdown；处理：pandoc gfm→html5、注入返回
          导航与页脚溯源；输出：站点页面 + 自动生成的文档中心 index.html。
          --check 在临时目录重建并逐字节比对（剥离时间戳页脚），用于漂移检测。
@theory   N/A（工程构建）
@frame    N/A
@units    N/A

用法（仓库根目录）：
    py -3.12 tools/build-docs.py            构建并写入站点
    py -3.12 tools/build-docs.py --check    漂移检测：临时目录重建并与现有站点比对

约定：
- 固定 pandoc 命令（gfm → html5，独立页面，docstyle.css）；
- 每页注入返回导航（← 返回文档中心）与页脚溯源（源文件、生成时间、工具版本）；
- index.html 文档中心由本脚本从页面清单生成，不手工维护；
- --check 比对前剥离页脚溯源行（含时间戳），其余字节级一致。
"""
from __future__ import annotations

import argparse
import datetime
import posixpath
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SITE = ROOT / "simulations" / "vector-thrust-lab" / "docs"

# (分区标题, [(源 MD（相对仓库根）, 输出 HTML（相对站点根）, 页面标题, 卡片描述)])
SECTIONS: list[tuple[str, list[tuple[str, str, str, str]]]] = [
    ("项目治理", [
        ("docs/00-项目治理/GOV-001-项目范围与术语.md", "governance/GOV-001.html",
         "GOV-001 项目范围与术语", "项目定位、范围边界、子系统清单、文档体系地图与术语表"),
        ("docs/00-项目治理/GOV-002-信息与配置管理.md", "governance/GOV-002.html",
         "GOV-002 信息与配置管理", "文档编号规则、参数治理工作流与状态分类、Git 配置管理、行为保持红线"),
        ("docs/00-项目治理/GOV-003-多Agent协作规范.md", "governance/GOV-003.html",
         "GOV-003 多 Agent 协作规范", "多 Agent 协作流程、上下文边界、串行改动约束与 Agent 注册表"),
        ("docs/00-项目治理/GOV-004-代码注释与理论对照规范.md", "governance/GOV-004.html",
         "GOV-004 代码注释与理论对照规范", "L0/L1/L2 三层注释、理论对照五段式、文献引用格式、单位/坐标系约定与机检规则 R01–R10"),
    ]),
    ("方案设计", [
        ("docs/01-方案设计/CFG-000-概念构型基线C0.md", "design/CFG-000.html",
         "CFG-000 概念构型基线 C0", "纵列双发矢量推力布局：总体参数、推进构型、三通道控制机理、已知限制"),
        ("docs/01-方案设计/CONOPS-001-运行概念.md", "design/CONOPS-001.html",
         "CONOPS-001 运行概念", "平台定位、用户角色、运行模式与典型使用场景"),
    ]),
    ("需求与验证", [
        ("docs/02-需求与验证/REQ-001-需求基线.md", "requirements/REQ-001.html",
         "REQ-001 需求基线", "需求编号规则、功能/性能/接口需求表、验证方法与状态"),
    ]),
    ("理论推导", [
        ("docs/03-理论推导/THY-001-旋转与姿态的数学基础.md", "theory/01-attitude-kinematics.html",
         "纯理论推导（一）：旋转与姿态的数学基础", "DCM、轴角与罗德里格斯公式、SO(3) 与角速度、四元数代数与姿态运动学"),
        ("docs/03-理论推导/THY-002-推进系统的物理建模.md", "theory/02-propulsion-modeling.html",
         "纯理论推导（二）：推进系统的物理建模", "桨盘动量理论、k_T/k_Q 相似律来源、反扭矩角动量守恒、电机动态与陀螺力矩"),
        ("docs/03-理论推导/THY-003-刚体动力学控制分配与模态分析.md", "theory/03-dynamics-allocation-modes.html",
         "纯理论推导（三）：刚体动力学、控制分配与模态分析", "牛顿-欧拉方程、控制效能矩阵、权限退化、模态结构与增稳机理"),
    ]),
    ("数学建模", [
        ("docs/04-数学建模/MOD-001-六自由度仿真模型规范.md", "modeling.html",
         "理论分析与建模文档", "从单电机矢量座到整机六自由度：推力映射、气动模型、配平分析、SAS 律与演示性数值检查"),
        ("docs/04-数学建模/MOD-002-坐标系与符号约定.md", "modeling/MOD-002.html",
         "MOD-002 坐标系与符号约定", "代码↔文档接口契约：DCM/四元数/欧拉角实现约定、符号表与代码变量对照"),
        ("docs/04-数学建模/MOD-003-配平与稳定性分析.md", "modeling/MOD-003.html",
         "MOD-003 配平与稳定性分析", "纵向配平推导与数值核对、C_m0 补偿案例、小扰动模态定性分析"),
        ("docs/04-数学建模/MOD-005-共轴双桨VTVL动力学模型.md", "modeling/MOD-005.html",
         "MOD-005 共轴双桨 VTVL 动力学模型", "kT·ω² 推力/反扭/陀螺/摆座几何、6DOF 积分与地面接触、rigorous SIL 与 legacy 对照、推力-油门口径差"),
    ]),
    ("代码理论核查", [
        ("docs/04-数学建模/MOD-004-代码理论对照核查报告.md", "code-audit/MOD-004.html",
         "MOD-004 代码-理论对照核查报告", "305 文件注释落地、8 区域理论核对、6 项 P0、仿真-固件 18 项口径对照"),
        ("docs/04-数学建模/代码理论核查/README.md", "code-audit/README.html",
         "代码理论核查记录（索引）", "区域划分、记录模板、证据纪律与门禁命令"),
        ("docs/04-数学建模/代码理论核查/SIM-代码理论核查.md", "code-audit/SIM.html",
         "SIM 代码理论核查", "仿真 core/browser/tests：四元数、动力学、控制、推进、气动、B 矩阵"),
        ("docs/04-数学建模/代码理论核查/FW-EKF-代码理论核查.md", "code-audit/FW-EKF.html",
         "FW-EKF 代码理论核查", "15 状态 ESKF：F 矩阵、圆锥/划摇、KF/Joseph/NIS、地球模型"),
        ("docs/04-数学建模/代码理论核查/FW-NAV-代码理论核查.md", "code-audit/FW-NAV.html",
         "FW-NAV 代码理论核查", "导航任务、IMU、ins_*、姿态数学、ZUPT/航向/光流辅助"),
        ("docs/04-数学建模/代码理论核查/FW-CTRL-代码理论核查.md", "code-audit/FW-CTRL.html",
         "FW-CTRL 代码理论核查", "轴映射、速率量纲、差速调度、B 矩阵、惯量前馈、RC 曲线、F3/F4"),
        ("docs/04-数学建模/代码理论核查/FW-INFRA-代码理论核查.md", "code-audit/FW-INFRA.html",
         "FW-INFRA 代码理论核查", "主循环、AnoCom 双环、参数/变量注册、UBX、调度、传感器外设"),
        ("docs/04-数学建模/代码理论核查/FW-TESTS-代码理论核查.md", "code-audit/FW-TESTS.html",
         "FW-TESTS 代码理论核查", "65 个宿主测试：覆盖矩阵、断言强度、仿真口径边界与缺口"),
        ("docs/04-数学建模/代码理论核查/GCS-代码理论核查.md", "code-audit/GCS.html",
         "GCS 代码理论核查", "AnoCom 17 帧缩放、128 参数链路、黑匣子、WS/前端字段"),
        ("docs/04-数学建模/代码理论核查/ANALYSIS-代码理论核查.md", "code-audit/ANALYSIS.html",
         "ANALYSIS 代码理论核查", "高保真/EKF 研究仿真、scripts/tools：48 条矩阵 + 18 项口径对照"),
        ("docs/04-数学建模/代码理论核查/P0修复仿真验证-2026-10-23.md", "code-audit/P0-VALIDATION.html",
         "P0 修复仿真验证", "50 seed 稳定性和 80 次航向 A/B、开环旋转、固件 SIL 故障/耦合 A/B、15° 包线"),
    ]),
    ("控制与分配", [
        ("docs/05-控制与分配/CTL-001-控制架构与SAS.md", "control/CTL-001.html",
         "CTL-001 控制架构与 SAS", "控制链总览、三通道 SAS 律、反馈极性整定、差速开方分配"),
        ("docs/05-控制与分配/CTL-002-可控性与失效模式.md", "control/CTL-002.html",
         "CTL-002 可控性与失效模式", "控制效能矩阵、可控性包线、失效模式登记与改进方向"),
        ("docs/05-控制与分配/CTL-003-多机型与执行器抽象.md", "control/CTL-003.html",
         "CTL-003 多机型与执行器抽象", "机型/能力位/执行器输出表、N 输入分配、VTVL/液体火箭扩展边界"),
        ("docs/05-控制与分配/CTL-004-固件仿真一体化.md", "control/CTL-004.html",
         "CTL-004 固件-仿真一体化", "固件=唯一算法源：三层 ABI、统一源清单、能力查询、参数注册表、消费者登记与扩展步骤"),
        ("docs/05-控制与分配/CTL-005-无磁航向与运动EKF.md", "control/CTL-005.html",
         "CTL-005 无磁航向与运动 EKF", "三种航向源模式、可观性与位置保持门控"),
        ("docs/05-控制与分配/CTL-006-控制机型解耦契约与分配器.md", "control/CTL-006.html",
         "CTL-006 控制机型解耦契约与分配器", "分层红线、共轴 α 分配器与尚未接线的部分"),
        ("docs/05-控制与分配/CTL-007-共轴PID统一架构-2026-11-04.md", "control/CTL-007.html",
         "CTL-007 共轴 PID 统一架构", "去掉共轴独立 PID、只保留硬件参数；改造已完成"),
        ("docs/05-控制与分配/CTL-008-单涵道四燃气舵机型移植-2026-11-05.md", "control/CTL-008.html",
         "CTL-008 单涵道四燃气舵机型移植", "舵面映射三轮定案、α 域速率环与首飞记录"),
    ]),
    ("推进与执行机构", [
        ("docs/06-推进与执行机构/PROP-001-推进与摆座模型.md", "propulsion/PROP-001.html",
         "PROP-001 推进与摆座模型", "推力/反扭矩集总模型、一阶滞后、摆座运动学、待标定项与台架计划"),
    ]),
    ("验证与确认", [
        ("docs/07-验证与确认/VER-001-验证确认与模型可信度.md", "verification/VER-001.html",
         "VER-001 验证确认与模型可信度", "V 模型框架、证据清单、模型可信度分级与证据规则"),
        ("docs/07-验证与确认/VER-002-三机型兼容性与虚拟验证.md", "verification/VER-002.html",
         "VER-002 三机型兼容性与虚拟验证", "TandemVec 逐位兼容、共轴 8×5=39/40（旧口径 14/15）与 realistic 对照、液体 9 组回收 SIL 与未证明项"),
        ("docs/07-验证与确认/VER-003-三机型等效模型反演与巨型MC.md", "verification/VER-003.html",
         "VER-003 三机型等效模型反演与巨型 MC", "从可飞行参数反演等效模型、10 万级参数/噪声/故障扫描与边界"),
        ("docs/07-验证与确认/VER-004-共轴机型原始固件对照-控制与安全.md", "verification/VER-004.html",
         "VER-004 共轴原始固件对照-控制与安全", "原始实飞工程的模式/控制律/混控/安全逐项对照，P0 RATE_MODE 与 14/15 实测"),
        ("docs/07-验证与确认/VER-005-共轴机型原始固件对照-导航与系统.md", "verification/VER-005.html",
         "VER-005 共轴原始固件对照-导航与系统", "传感器/导航/参数/遥测/构建逐项对照，DETA100 死代码、航向基准与参数持久化差异"),
        # ★ 2026-11-08 补：VER-012 目标达成度评估。此前 build-docs 的清单是硬编码的，
        #   VER-006~VER-012 都没进站点（VER-012 是新写的，先补它）。
        ("docs/07-验证与确认/VER-006-共轴首飞前检查-2026-11-04.md", "verification/VER-006.html",
         "VER-006 共轴首飞前检查", "首飞前逐项检查单：构型、参数、传感器、执行器方向与限位"),
        ("docs/07-验证与确认/VER-007-共轴SIL场景矩阵-2026-11-05.md", "verification/VER-007.html",
         "VER-007 共轴 SIL 场景矩阵", "8 profiles × 3 seeds 场景矩阵与逐项判据"),
        ("docs/07-验证与确认/VER-008-共轴执行器故障仿真-2026-11-04.md", "verification/VER-008.html",
         "VER-008 共轴执行器故障仿真", "舵机卡死、单电机推力损失的 SIL 注入与响应"),
        ("docs/07-验证与确认/VER-009-SIL验收脚本判据表-2026-11-07.md", "verification/VER-009.html",
         "VER-009 SIL 验收脚本判据表", "快档与慢档清单、测试要求和反例验证记录"),
        ("docs/07-验证与确认/VER-010-实机烧录验证记录-2026-11-07.md", "verification/VER-010.html",
         "VER-010 实机烧录验证记录", "L4 实机证据：9.3 小时连续运行、跨 micros 回绕点 7.9 倍"),
        ("docs/07-验证与确认/VER-011-未接线模块清单-2026-11-08.md", "verification/VER-011.html",
         "VER-011 未接线模块清单", "有实现但固件不调用的模块清单与判据"),
        ("docs/07-验证与确认/VER-012-目标达成度评估-2026-11-08.md", "verification/VER-012.html",
         "VER-012 目标达成度评估", "按目标三子句逐条对账：做到了什么、没做到什么、哪些做不到"),
        ("docs/07-验证与确认/VER-013-共轴随机与摄动测试-2026-11-04.md", "verification/VER-013.html",
         "VER-013 共轴随机种子与模型摄动测试", "随机种子分布与力臂/惯量摄动的敏感性边界"),
        ("docs/07-验证与确认/VER-014-HIL硬件在环台架实机验证-2026-12-05.md", "verification/VER-014.html",
         "VER-014 HIL 硬件在环台架实机验证", "Serial8 注入 IMU/遥控/GNSS 与 0xF1/Serial5 回读，含四个实测 bug"),
        ("docs/07-验证与确认/SAFE-001-初步安全计划.md", "verification/SAFE-001.html",
         "SAFE-001 初步安全计划", "纯软件仿真范围声明、软件层面风险与缓解、硬件化前瞻议题登记"),
    ]),
    ("决策记录", [
        ("docs/09-决策记录/DEC-001-参数单一事实源.md", "decisions/DEC-001.html",
         "DEC-001 参数单一事实源", "ADR：aircraft-model.json + 代码生成 + 漂移检测的决策与备选方案"),
        ("docs/09-决策记录/DEC-002-六项P0修复决策.md", "decisions/DEC-002.html",
         "DEC-002 六项 P0 修复决策", "F3 符号、惯量前馈跨系、仿真旋转项/P0 航向/home_lla、15° 巡航包线的决策与验证"),
        ("docs/09-决策记录/DEC-003-状态灯以实际生效模式为准.md", "decisions/DEC-003.html",
         "DEC-003 状态灯以实际生效模式为准", "ADR：主色取实际模式、告警分级、调试自恢复与发送结果语义"),
        ("docs/09-决策记录/模板-决策记录.md", "decisions/adr-template.html",
         "决策记录模板（ADR）", "新增决策记录使用的空白模板"),
    ]),
    ("参考资料", [
        ("docs/08-参考资料/参考资料注册表.md", "references/reference-register.html",
         "参考资料注册表", "第三方依赖与工具链登记（Three.js、es-module-shims、Pandoc 等）"),
    ]),
    ("注册表", [
        ("docs/registers/参数数据手册.md", "registers/parameter-handbook.html",
         "参数数据手册", "参数值、单位、来源、置信度与代码字段"),
        ("docs/registers/假设与局限日志.md", "registers/assumptions-log.html",
         "假设与局限日志", "ASM-001~015：模型假设、影响评估与解除条件"),
        ("docs/registers/行为保持红线清单.md", "registers/behavior-redlines.html",
         "行为保持红线清单", "修改即需重采回归基线的行为红线项与变更审核流程"),
        ("docs/registers/模型-代码追溯矩阵.md", "registers/traceability-matrix.html",
         "模型-代码追溯矩阵", "方程 ↔ 代码位置 ↔ 单元测试 ↔ 回归基线场景"),
        ("docs/registers/需求注册表.md", "registers/requirements-register.html",
         "需求注册表", "REQ-ID、来源、验证方法、状态与证据"),
        ("docs/registers/验证覆盖矩阵.md", "registers/verification-coverage.html",
         "验证覆盖矩阵", "需求 ↔ 验证方法 ↔ 测试证据 ↔ 状态"),
        ("docs/registers/危害与失效模式日志.md", "registers/hazard-log.html",
         "危害与失效模式日志", "HAZ-001~008：失效模式、严重度、检测与缓解"),
        ("docs/registers/templates/工况与试验卡.md", "registers/test-case-card.html",
         "工况与试验卡模板", "仿真工况与试验记录的空白模板"),
    ]),
]

PROVENANCE_STYLE = (
    "<style>.provenance{margin-top:36px;padding-top:10px;border-top:1px solid var(--line,#333);"
    "font-size:11px;color:var(--dim,#888);letter-spacing:.05em}</style>"
)

HUB_HEAD = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>文档中心 · 纵列双发矢量推力飞行器</title>
<link rel="stylesheet" href="docstyle.css">
<style>
  .hub-head{margin:0 0 26px}
  .hub-head h1{border-bottom:none;margin-bottom:6px;padding-bottom:0}
  .hub-head p{color:var(--dim);font-size:13px;letter-spacing:.12em}
  .card{display:block;text-decoration:none;background:var(--panel);border:1px solid var(--line);
    border-radius:14px;padding:20px 24px;margin:14px 0;transition:all .2s;
    box-shadow:0 8px 30px rgba(0,0,0,.35), inset 0 1px 0 rgba(255,255,255,.04)}
  .card:hover{border-color:rgba(56,189,248,.55);transform:translateY(-2px);box-shadow:0 12px 36px rgba(0,0,0,.45),0 0 18px rgba(56,189,248,.12)}
  .card .tag{display:inline-block;font-size:10.5px;letter-spacing:.15em;color:var(--cyan);
    border:1px solid rgba(56,189,248,.4);border-radius:6px;padding:2px 8px;margin-bottom:8px}
  .card .tag.pure{color:#fbbf24;border-color:rgba(251,191,36,.4)}
  .card h2{margin:0 0 6px;font-size:16px;color:#e0f2fe;letter-spacing:.04em}
  .card p{margin:0;font-size:12.5px;color:var(--dim);line-height:1.7}
  .sec{font-size:11px;letter-spacing:.25em;color:var(--dim);margin:30px 0 4px}
</style>
</head>
<body>
<article>
  <a class="back" href="../index.html">← 返回仿真实验室</a>
  <div class="hub-head">
    <h1>纵列双发矢量推力飞行器 · 文档中心</h1>
    <p>TANDEM TWIN VECTOR-THRUST AIRCRAFT — DOCUMENTATION</p>
  </div>
"""

HUB_FOOT = "</article>\n</body>\n</html>\n"


def pandoc_version() -> str:
    """返回 pandoc 版本字符串（第一行），用于页脚溯源与 --check 比对。"""
    out = subprocess.run(["pandoc", "--version"], capture_output=True, text=True,
                         encoding="utf-8", check=True).stdout
    return out.splitlines()[0].strip()


def md_to_html_map() -> dict[str, str]:
    """仓库根相对 MD 路径 → 站点根相对 HTML 路径（跨文档链接改写用）。"""
    return {src: out for _s, pages in SECTIONS for src, out, _t, _d in pages}


MD_HREF = re.compile(r'href="([^"]+\.md)(#[^"]*)?"')


def rewrite_md_links(html: str, src_rel: str, out_rel: str) -> str:
    """将 pandoc 输出中指向 .md 的链接改写为站内对应 HTML 页面。

    源 MD 间的相对链接（GitHub/编辑器中有效）在 HTML 站中会 404，
    按页面清单映射为 HTML 路径；清单未覆盖的目标保持原样（由 check-links.py 兜底）。
    """
    mapping = md_to_html_map()
    out_dir = posixpath.dirname(out_rel) or "."

    def repl(m: re.Match[str]) -> str:
        resolved = posixpath.normpath(posixpath.join(posixpath.dirname(src_rel), m.group(1)))
        target = mapping.get(resolved)
        if target is None:
            return m.group(0)
        frag = m.group(2) or ""
        return f'href="{posixpath.relpath(target, out_dir)}{frag}"'

    return MD_HREF.sub(repl, html)


def build_page(src: Path, out: Path, title: str, depth: int, src_rel: str, out_rel: str) -> None:
    """单页构建：pandoc + 返回导航 + 页脚溯源。

    depth 为输出页面相对站点根的目录深度（0 = 站点根），
    用于计算 CSS 与返回链接的相对前缀。
    """
    prefix = "../" * depth
    css = f"{prefix}docstyle.css"
    back = f"{prefix}index.html" if depth else "./index.html"
    full_title = f"{title} · 纵列双发矢量推力飞行器"

    result = subprocess.run(
        ["pandoc", "-f", "gfm", "-t", "html5", "-s",
         "--metadata", f"pagetitle={full_title}", "--css", css, str(src)],
        capture_output=True, text=True, encoding="utf-8")
    if result.returncode != 0:
        raise RuntimeError(f"pandoc 失败 {src}:\n{result.stderr}")
    html = result.stdout

    nav = f'<body><article><a class="back" href="{back}">← 返回文档中心</a>'
    if "<body>" not in html:
        raise RuntimeError(f"pandoc 输出缺少 <body>：{src}")
    html = html.replace("<body>", nav, 1)

    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    rel_src = src.relative_to(ROOT).as_posix()
    footer = (f'<footer class="provenance">源文件 <code>{rel_src}</code> · '
              f'由 <code>tools/build-docs.py</code> 生成 · {PANDOC_VER} · {stamp}</footer>')
    html = html.replace("</body>", f"{footer}</article></body>", 1)
    html = html.replace("</head>", f"{PROVENANCE_STYLE}</head>", 1)
    html = rewrite_md_links(html, src_rel, out_rel)

    # 内容相同就保留上次生成时间，避免一次文字修正改动整站。
    if out.is_file() and scrub(out.read_text(encoding='utf-8')) == scrub(html):
        return
    out.parent.mkdir(parents=True, exist_ok=True)
    # ★ 写文件加重试：实测这台机器上偶发 OSError [Errno 22]，每次落在不同页
    #   （README.html / CTL-006.html / DEC-002.html 都撞过），像是杀毒或索引服务
    #   短暂独占。重试 3 次、间隔 0.4 s 即可越过，不必整个构建失败。
    last_err = None
    for attempt in range(3):
        try:
            out.write_text(html, encoding="utf-8", newline="\n")
            last_err = None
            break
        except OSError as e:
            last_err = e
            time.sleep(0.4)
    if last_err is not None:
        raise OSError(f"写 {out} 连续 3 次失败") from last_err


def build_hub(site: Path) -> None:
    """文档中心 index.html 由页面清单生成。"""
    parts = [HUB_HEAD]
    for section, pages in SECTIONS:
        parts.append(f'  <div class="sec">{section}</div>\n')
        for _src, out, title, desc in pages:
            tag = "pure" if title.startswith("纯理论推导") else ""
            tag_cls = f' pure' if tag else ""
            tag_text = "THEORY" if tag else title.split()[0]
            parts.append(
                f'  <a class="card" href="./{out}">\n'
                f'    <span class="tag{tag_cls}">{tag_text}</span>\n'
                f'    <h2>{title}</h2>\n'
                f'    <p>{desc}</p>\n'
                f'  </a>\n')
    parts.append(HUB_FOOT)
    index = site / 'index.html'
    html = ''.join(parts)
    if not index.is_file() or index.read_text(encoding='utf-8') != html:
        index.write_text(html, encoding='utf-8', newline='\n')


def build_all(site: Path) -> int:
    """按 SECTIONS 清单构建全部页面与文档中心，返回生成页数。"""
    targets = {'index.html'}
    for _, pages in SECTIONS:
        for _, out, _, _ in pages:
            if out.casefold() in targets:
                raise ValueError(f'站点输出路径重复：{out}')
            targets.add(out.casefold())
    count = 0
    for _section, pages in SECTIONS:
        for src_rel, out_rel, title, _desc in pages:
            src = ROOT / src_rel
            if not src.is_file():
                raise FileNotFoundError(f"清单源文件不存在：{src_rel}")
            build_page(src, site / out_rel, title, len(Path(out_rel).parent.parts), src_rel, out_rel)
            count += 1
    build_hub(site)
    return count + 1


PROVENANCE_RE = re.compile(r'<footer class="provenance">.*?</footer>', re.S)


def scrub(text: str) -> str:
    """剥离含时间戳的页脚，供 --check 比对。"""
    return PROVENANCE_RE.sub("<footer/>", text)


def main() -> int:
    """命令行入口：构建站点，或执行 --check 漂移检测。"""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="漂移检测：重建并比对，不写入站点")
    args = ap.parse_args()

    global PANDOC_VER
    PANDOC_VER = pandoc_version()

    if not args.check:
        n = build_all(SITE)
        print(f"构建完成：{n} 页 → {SITE.relative_to(ROOT)}")
        return 0

    (ROOT / 'tmp').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as tmp:
        tmp_site = Path(tmp) / "site"
        build_all(tmp_site)
        # 缺页、正文漂移均失败；不删除清单以外的本地页面。
        missing, content, extra = [], [], []
        for rebuilt in sorted(tmp_site.rglob("*.html")):
            rel = rebuilt.relative_to(tmp_site)
            existing = SITE / rel
            if not existing.is_file():
                missing.append(f"新增（站点缺失）: {rel}")
            elif scrub(existing.read_text(encoding="utf-8")) != scrub(rebuilt.read_text(encoding="utf-8")):
                content.append(str(rel))
        for existing in sorted(SITE.rglob("*.html")):
            rel = existing.relative_to(SITE)
            if not (tmp_site / rel).is_file():
                extra.append(str(rel))

    if missing:
        print(f"[FAIL] 站点缺页 {len(missing)} 个（新文档没进 build-docs 页面清单）：")
        for d in missing:
            print(f"  {d}")
        print("  修法：在 tools/build-docs.py 的 SECTIONS 里加条目，再跑一次 build-docs.py")
        return 1
    if content or extra:
        level = 'FAIL' if content else 'WARN'
        print(f"[{level}] 站点与源不同步：内容漂移 {len(content)} 页、多余 {len(extra)} 页")
        print("       同步命令：py -3.12 tools/build-docs.py")
        for d in (content + extra)[:5]:
            print(f"         {d}")
        if len(content) + len(extra) > 5:
            print(f"         ... 另有 {len(content) + len(extra) - 5} 页")
    if content:
        return 1
    print("[PASS] 清单中的站点页面均存在且正文同步。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
