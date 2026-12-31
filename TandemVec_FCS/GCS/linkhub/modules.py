# -*- coding: utf-8 -*-
"""LinkHub 功能模块注册表：每个能力域可单独开关，支持运行模式预设。

@file    linkhub/modules.py
@module  GCS/LinkHub（链路中枢）模块管理
@brief   把软件拆成可独立启停的能力域：链路中转、遥测监控、参数、记录、
         分析、诊断、校准、MAVLink 输出。用户可以只开「纯中转」，也可以全开。
@details 输入：模块 id 集合或模式名；处理：校验依赖、给出启停后的能力清单；
         输出：模块状态字典（给 REST/界面/CLI 用）。
@theory  N/A（功能开关与依赖管理）
@ref     linkhub/README.md
@frame   N/A
@units   N/A
@note    ★ relay 是唯一必需模块：关掉它软件就没有存在意义，接口层直接拒绝。
  ★ 关闭 monitor 后读线程不再切帧与解码，串口字节直接聚合转发，
    这是「纯中转」模式低延迟低占用的来源。
  ★ 依赖规则：monitor 关 → params/record/analysis/alarm 全部不可用
    （它们都要解码后的数据）；diag 与 calib 走 DBG 文本通道，不依赖 monitor。
"""
from __future__ import annotations

# 依赖关系：key 依赖 value 里的全部模块
DEPS: dict[str, list[str]] = {
    'relay': [],
    'monitor': ['relay'],
    'params': ['relay'],
    'record': ['monitor'],
    'analysis': ['monitor'],
    'alarm': ['monitor'],
    'diag': ['relay'],
    'calib': ['diag'],
    'agent': ['monitor'],
    # MAVLink 出口编码的是「解码后的遥测」，没有 monitor 就没有数据可翻译；
    # 依赖写成 monitor 而不是 relay，避免开了 MAVLink 却一直发空镜像。
    'mavlink': ['monitor'],
}

MODULES: dict[str, dict] = {
    'relay': {
        'name': '链路中转',
        'desc': '独占串口，把匿名遥测发给本机 GCS、匿名助手与局域网。支持从原生 AnoCom 读取，'
                '或从 MAVLink 转换。',
        'required': True,
        'default': True,
        'cost': '极低（只做字节搬运）',
    },
    'monitor': {
        'name': '遥测监控',
        'desc': '解码 AnoCom 或 MAVLink 遥测，维护时序缓冲并推送实时数据。',
        'required': False,
        'default': True,
        'cost': '中（切帧 + 解码 + 20 万点缓冲）',
    },
    'params': {
        'name': '参数读写',
        'desc': 'AnoCom 0xE0–0xE2 参数服务：按名或 ID 读、批量扫描、带包线校验的写入、'
                '恢复默认与保存请求。',
        'required': False,
        'default': True,
        'cost': '低（按需）',
    },
    'record': {
        'name': '记录与回放',
        'desc': '录制遥测 CSV，按架次下载板载 ULog，上传及回放 ULog、CSV 和 tlog。',
        'required': False,
        'default': True,
        'cost': '低（磁盘写入）',
    },
    'analysis': {
        'name': '频域与调参分析',
        'desc': '单通道频谱、多通道共模对比、时频图、选区统计（RMS/峰峰值/主频）、'
                '阶跃响应（上升时间/超调/稳态误差）与振动诊断。',
        'required': False,
        'default': True,
        'cost': '中（按需计算）',
    },
    'alarm': {
        'name': '报警与事件',
        'desc': '规则引擎：电池电压、卫星数、姿态超限、链路超时、定位精度等阈值判定，'
                '事件历史存在服务端（切页不丢）。',
        'required': False,
        'default': True,
        'cost': '低',
    },
    'diag': {
        'name': '固件诊断',
        'desc': 'DBG 文本控制台（health/tasks/imuraw/param save 等）、黑匣子统计/分段/'
                '分片导出、原始字节 hex 监听、设备信息帧。',
        'required': False,
        'default': True,
        'cost': '低（进入 DBG 后固件停发遥测）',
    },
    'calib': {
        'name': '传感器校准',
        'desc': '磁力计标定向导：按步骤驱动固件采集，解析回传字段并给出判读结论。',
        'required': False,
        'default': True,
        'cost': '低',
    },
    'agent': {
        'name': '天枢智能助手',
        'desc': '天枢智能助手（底层基于官方 Pi Agent SDK）：本机使用可配置模型，按授权调用日志、遥测、参数和诊断工具。仅在发送提问时启动。',
        'required': False,
        'default': True,
        'cost': '按需运行，模型服务可能计费',
    },
    'mavlink': {
        'name': 'MAVLink 输出',
        'desc': '向 QGC 等地面站发送 MAVLink。AnoCom 输入提供只读遥测镜像，'
                'MAVLink 输入保留原帧，可启用原帧回程。',
        'required': False,
        'default': False,
        'cost': '中（额外 UDP 出口）',
    },
}

# 运行模式预设：一个模式 = 一组模块
PROFILES: dict[str, dict] = {
    'relay-only': {
        'name': '纯中转',
        'desc': '只搬运字节：串口 → UDP 多路分发 + 回程。不切帧、不解码、不存历史。'
                '适合「本机已有地面站，只需要把数据喂给它」的场景。',
        'modules': ['relay'],
    },
    'monitor': {
        'name': '地面站监控',
        'desc': '中转 + 实时监控 + 参数 + 报警。日常联调最常用的组合。',
        'modules': ['relay', 'monitor', 'params', 'alarm'],
    },
    'full': {
        'name': '全功能',
        'desc': '打开全部模块：监控、参数、记录回放、频域分析、诊断、校准。',
        'modules': ['relay', 'monitor', 'params', 'record', 'analysis',
                    'alarm', 'diag', 'calib', 'agent'],
    },
    'ultimate': {
        'name': '终极版（全模块）',
        'desc': '开启全部 10 个模块（在全功能基础上同时启用 MAVLink 14550 输出），地面站与机载通用。',
        'modules': ['relay', 'monitor', 'params', 'record', 'analysis',
                    'alarm', 'diag', 'calib', 'agent', 'mavlink'],
    },
}

ALL_IDS = list(MODULES.keys())


def resolve(requested: list[str]) -> tuple[list[str], list[str]]:
    """@brief 把请求的模块集合补齐依赖并校验

    @param requested 想要的模块 id 列表
    @return (最终模块列表, 被拒绝的 id 及原因)
    """
    want = set(requested or [])
    rejected: list[str] = []
    for mid in list(want):
        if mid not in MODULES:
            rejected.append(f'{mid}（未知模块）')
            want.discard(mid)
    if 'relay' not in want:
        want.add('relay')
    # 反向补依赖：缺依赖的模块直接拒绝而不是静默开启，避免用户以为关掉了
    changed = True
    while changed:
        changed = False
        for mid in sorted(want):
            for dep in DEPS.get(mid, []):
                if dep not in want:
                    if MODULES[dep]['required']:
                        want.add(dep)
                        changed = True
                    else:
                        rejected.append(f'{mid}（缺少依赖 {dep}）')
                        want.discard(mid)
                        changed = True
                        break
    return [m for m in ALL_IDS if m in want], rejected


def profile_modules(name: str) -> list[str]:
    """@brief 取某个模式的模块列表；未知模式返回全功能"""
    prof = PROFILES.get(name) or PROFILES['full']
    return list(prof['modules'])


def describe() -> dict:
    """@brief 全部模块与模式的说明（给 /api/modules 用）"""
    return {
        'modules': [
            {'id': mid, **info, 'deps': DEPS.get(mid, [])}
            for mid, info in MODULES.items()
        ],
        'profiles': [
            {'id': pid, **info} for pid, info in PROFILES.items()
        ],
    }
