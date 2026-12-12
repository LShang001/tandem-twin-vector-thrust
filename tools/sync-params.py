#!/usr/bin/env python3
"""sync-params.py — 由 models/aircraft-model.json 生成仿真参数模块。

@file    sync-params.py
@module  analysis/工具（参数同步）
@brief   把唯一参数源 JSON 渲染为 simulations/vector-thrust-lab/src/core/parameters.mjs。
@details 输入：models/aircraft-model.json + aircraft-model.schema.json；
         处理：校验 → 按字段顺序渲染 ESM 常量与来源/置信度注释；
         输出：parameters.mjs（生成物，禁止手改）；--check 时只比对不写盘。
         用法：python tools/sync-params.py / python tools/sync-params.py --check
@theory  N/A（参数搬运，不含物理模型）
@frame  N/A
@units   沿用 JSON 内的单位字段（N·s²、kg·m²、rad/s 等）
@note    本文件是参数一致性的唯一通道：改参数必须改 JSON 再同步，
         手改 parameters.mjs 会被 --check 判为漂移（@ref AGENTS.md 边界）。
@see     models/aircraft-model.json、@ref AGENTS.md（参数同步命令）
"""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import date
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODEL_JSON = ROOT / "models" / "aircraft-model.json"
SCHEMA_JSON = ROOT / "models" / "aircraft-model.schema.json"
TARGET = ROOT / "simulations" / "vector-thrust-lab" / "src" / "core" / "parameters.mjs"

HEADER = """// ============================================================
//  物理参数（小型 UAV 量级）
//  单一事实源：仓库根目录 models/aircraft-model.json
//  本文件由 tools/sync-params.py 生成 —— 请勿手工编辑
// ============================================================
"""


def validate_model(model: dict) -> None:
    """对 aircraft-model.json 做轻量结构校验（约束对齐 aircraft-model.schema.json，
    不引入外部 jsonschema 依赖）。违反约束即抛 ValueError。"""
    if not isinstance(model, dict):
        raise ValueError("模型根节点必须是 JSON 对象")
    for key in ("id", "name", "version", "status", "sections"):
        if key not in model:
            raise ValueError(f"缺少顶层必填字段: {key}")

    schema = json.loads(SCHEMA_JSON.read_text(encoding="utf-8"))
    source_enum = schema["properties"]["status"]["enum"]
    param_props = schema["properties"]["sections"]["items"]["properties"]["parameters"]["items"]["properties"]
    p_source_enum = param_props["source"]["enum"]
    p_conf_enum = param_props["confidence"]["enum"]

    if model['status'] not in source_enum:
        raise ValueError(f"status 非法: {model['status']!r}（允许: {source_enum}）")
    if not isinstance(model['sections'], list) or not model['sections']:
        raise ValueError('sections 必须是非空数组')
    if model.keys() - schema['properties'].keys():
        raise ValueError('存在未登记的模型字段')
    for key in ('id', 'version', 'name'):
        if not isinstance(model[key], str) or not re.match(schema['properties'][key].get('pattern', r'\S'), model[key]):
            raise ValueError(f'非法模型字段：{key}')
    seen: set[str] = set()
    for section in model['sections']:
        if (not isinstance(section, dict) or set(section) != {'title', 'parameters'}
                or not isinstance(section['title'], str) or not section['title'].strip()
                or section['title'].splitlines() != [section['title']]
                or not isinstance(section['parameters'], list) or not section['parameters']):
            raise ValueError('分组需包含标题和非空参数数组')
        for p in section['parameters']:
            if not isinstance(p, dict) or p.keys() - param_props.keys():
                raise ValueError(f'存在非法参数字段：{p!r}')
            for key in ("name", "value", "unit", "description", "source", "confidence"):
                if key not in p:
                    raise ValueError(f"参数缺少必填字段 {key}: {p.get('name', '<unnamed>')}")
            name = p["name"]
            if not isinstance(name, str) or not re.fullmatch(param_props['name']['pattern'], name):
                raise ValueError(f'非法参数名: {name}')
            for field in ('description', 'unit', 'appliesTo', 'evidence'):
                if field in p and (not isinstance(p[field], str) or not p[field].strip() or p[field].splitlines() != [p[field]]):
                    raise ValueError(f'参数 {name} 的 {field} 必须是非空单行文本')
            if name in seen:
                raise ValueError(f"参数名重复: {name}（schema additionalProperties 要求全局唯一）")
            seen.add(name)
            if not isinstance(p['value'], (int, float)) or isinstance(p['value'], bool) or not math.isfinite(p['value']):
                raise ValueError(f'参数 {name} 的 value 必须是有限数字')
            if 'uncertainty' in p:
                u = p['uncertainty']
                if type(u) not in (int, float) or not math.isfinite(u) or u < 0:
                    raise ValueError(f'参数 {name} 的 uncertainty 必须是有限非负数字')
            for field in ('measuredOn', 'uncertainty'):
                if field in p and 'evidence' not in p:
                    raise ValueError(f'参数 {name} 提供 {field} 时必须给出 evidence')
            if p['source'] in {'DATASHEET', 'BENCH-TESTED', 'FLIGHT-IDENTIFIED'} and not {'evidence', 'appliesTo'} <= p.keys():
                raise ValueError(f'参数 {name} 的 {p["source"]} 来源必须提供 evidence 和 appliesTo')
            if p['source'] in {'BENCH-TESTED', 'FLIGHT-IDENTIFIED'}:
                if not {'measuredOn', 'uncertainty'} <= p.keys():
                    raise ValueError(f'参数 {name} 的实测来源必须提供 measuredOn 和 uncertainty')
            if 'measuredOn' in p:
                try:
                    if date.fromisoformat(p['measuredOn']).isoformat() != p['measuredOn']:
                        raise ValueError
                except (ValueError, TypeError):
                    raise ValueError(f'参数 {name} 的 measuredOn 必须是 YYYY-MM-DD') from None
            if 'evidence' in p:
                evidence_path = (ROOT / p['evidence']).resolve()
                if Path(p['evidence']).is_absolute() or not evidence_path.is_relative_to(ROOT) or not evidence_path.is_file():
                    raise ValueError(f'参数 {name} 的 evidence 不是存在的仓库内文件')
            if p["source"] not in p_source_enum:
                raise ValueError(f"参数 {name} 的 source 非法: {p['source']!r}（允许: {p_source_enum}）")
            if p["confidence"] not in p_conf_enum:
                raise ValueError(f"参数 {name} 的 confidence 非法: {p['confidence']!r}（允许: {p_conf_enum}）")


def js_number(v: float) -> str:
    """输出与 JS 双精度一致的数值字面量（整数值不带小数点）。"""
    if isinstance(v, int) or (isinstance(v, float) and v.is_integer() and abs(v) < 1e15):
        return str(int(v))
    return repr(float(v))


def render(model: dict) -> str:
    """把参数 JSON 渲染为 parameters.mjs 源码文本（含来源/单位/置信度注释）。

    @param[in] model aircraft-model.json 的解析结果
    @return 生成的 ESM 源码（写盘前可先与现有文件比对）
    """
    lines = [HEADER, "export const P = Object.freeze({\n"]
    for section in model["sections"]:
        lines.append(f"  // ---- {section['title']} ----\n")
        for p in section["parameters"]:
            name = p["name"]
            if not name.isidentifier():
                raise ValueError(f"非法参数名: {name}")
            comment = f"{p['description']} [{p['unit']}]"
            lines.append(f"  {name}: {js_number(p['value'])},  // {comment}\n")
        lines.append("\n")
    lines.append("});\n")
    return "".join(lines)


def _reject_constant(name: str) -> None:
    raise ValueError(f"非法 JSON 常量: {name}（NaN/Infinity 禁止进入参数源）")


FW_CONFIG = ROOT / "TandemVec_FCS" / "include" / "TandemVec_Config.h"
FW_DMAX_RE = re.compile(r"/\*\s*dMax\s*\*/\s*([0-9.]+)f")


def _warn_dmax_calibers(model: dict) -> None:
    """--check 附加提示：模型 dMax 与固件 dMax 两套口径并存时打印 warning。

    @note DEC-002 A-04（2026-10-23）决定不改模型 25°/固件 15°，两套口径显式分开；
          本函数只提示、不改变退出码，避免文档/分析混写两套口径。
    """
    if not FW_CONFIG.exists():
        return
    match = FW_DMAX_RE.search(FW_CONFIG.read_text(encoding="utf-8", errors="ignore"))
    model_dmax = next(
        (p["value"] for s in model["sections"] for p in s["parameters"] if p["name"] == "dMax"),
        None,
    )
    if match is None or model_dmax is None:
        return
    fw_deg = math.degrees(float(match.group(1)))
    model_deg = math.degrees(float(model_dmax))
    if abs(model_deg - fw_deg) > 0.5:
        print(
            f"[WARN] dMax 双口径并存：模型概念窗口 {model_deg:.1f}°（仿真域）"
            f" ≠ 固件实机包线 {fw_deg:.1f}°（TandemVec_Config.h），"
            "两套口径不可互相外推；见 DEC-002 A-04 与 ASM-017"
        )


def main(argv: list[str] | None = None) -> int:
    """CLI 入口：默认生成参数模块；--check 校验来源并比对，不写生成物。"""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--check', action='store_true', help='校验来源及生成物，不写文件')
    args = parser.parse_args(argv)
    try:
        model = json.loads(MODEL_JSON.read_text(encoding='utf-8'), parse_constant=_reject_constant)
    except (OSError, json.JSONDecodeError, ValueError) as exc:
        print(f'[FAIL] 无法读取模型 JSON：{exc}', file=sys.stderr)
        return 1
    try:
        validate_model(model)
    except (OSError, KeyError, TypeError, ValueError, OverflowError) as exc:
        print(f'[FAIL] 模型来源或结构无效：{exc}', file=sys.stderr)
        return 1
    counts = Counter(p['source'] for s in model['sections'] for p in s['parameters'])
    print('[来源] ' + '；'.join(f'{key}={counts[key]}' for key in sorted(counts)))
    content = render(model)
    if args.check:
        if not TARGET.exists():
            print(f"[FAIL] 生成物不存在: {TARGET}", file=sys.stderr)
            return 1
        current = TARGET.read_text(encoding="utf-8")
        ok = current == content
        if ok:
            print(f"[OK] {TARGET.relative_to(ROOT)} 与 {MODEL_JSON.relative_to(ROOT)} 一致")
        else:
            print("[FAIL] 参数漂移：parameters.mjs 与 aircraft-model.json 不一致", file=sys.stderr)
            print("       运行 python tools/sync-params.py 重新生成", file=sys.stderr)
        _warn_dmax_calibers(model)
        return 0 if ok else 1
    TARGET.write_text(content, encoding="utf-8", newline="\n")
    n = sum(len(s["parameters"]) for s in model["sections"])
    print(f"[OK] 已生成 {TARGET.relative_to(ROOT)}（{n} 个参数，模型 {model['id']} v{model['version']}）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
