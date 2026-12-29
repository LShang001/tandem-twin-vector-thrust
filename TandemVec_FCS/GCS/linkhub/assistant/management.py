# -*- coding: utf-8 -*-
"""LinkHub/天枢 管理、覆盖与扩展分析工具。

@file    linkhub/assistant/management.py
@module  LinkHub/天枢 管理工具
@brief   把 LinkHub 设备、参数、校准、记录库、频谱与覆盖矩阵接入天枢
@details 隐私与授权边界：
         - 读取文件内容仍仅限用户显式附加的 A/B/C/D（ctx.file），record_library 只列文件名；
         - 实时设备操作全部要求模块启用 + 运行时状态核验 + 操作员确认；
         - 不向模型暴露密钥、配对码、精确经纬度、任意原始字节或任意命令执行。
@frame   N/A @units 各工具参数声明
"""
from __future__ import annotations

import json
import math
import re
import time
from pathlib import Path

from .capabilities import audit
from .registry import choice, number, string

# 只向模型开放的白名单面板直达入口（对应不可由模型直接执行的 panel_action 类功能）
HUMAN_HANDOFFS = {
    'connect_serial': ('settings', 'link', '连接 / 切换串口', '在顶栏或链路面板选择串口、波特率与协议并点击连接。'),
    'mavlink_config': ('settings', 'mavlink', 'MAVLink 网络出口配置', '设置 UDP 端口、固定发送目标 IP:端口及原帧回程开关。'),
    'upload_record': ('record', 'record', '上传本地日志文件', '点击上传按钮从电脑选择 ULog / CSV / tlog 文件。'),
    'legacy_flash_export': ('diag', 'flash', '旧黑匣子同步分片导出', '仅地面断动力上锁使用；同步分片读取可能阻塞主循环数十毫秒。'),
    'dbg_console': ('diag', 'dbg', 'DBG 文本控制台', '由人工进入 DBG、输入命令并观察文本，完成后退出 DBG。'),
    'hex_monitor': ('diag', 'hex', '原始字节监听（hex）', '在本机查看串口原始字节十六进制，不发给模型。'),
    'module_switches': ('settings', 'modules', '功能模块与运行模式开关', '开启或关闭功能模块（关闭 agent 会结束当前会话任务）。'),
    'plugin_manager': ('settings', 'modules', '插件启停', '插件会在 LinkHub 进程中动态加载代码，必须由人确认启停。'),
    'layout_editor': ('settings', 'modules', '工作台布局与面板显隐', '拖拽标题栏调整布局，或用「面板」菜单切换显示。'),
    'map_credentials': ('settings', 'map', '地图服务凭据', '地图 API Key 属于凭据，只在本地凭据设置中填写。'),
    'led_test': ('diag', 'dbg', 'WS2812 状态灯测试', '在诊断台人工执行 ws / wsmode 等灯效命令核对状态指示。'),
    'flow_dump': ('diag', 'dbg', '光流原始字节监听 flowdump', '该命令在调度器中独占 UART7 最长 2 秒，仅在地面断动力上锁由人工执行。'),
}

_SNAPSHOT_NAME = re.compile(r'^snap_[0-9]{10,16}\.json$')


def _snaps_dir(ctx) -> Path:
    path = Path(ctx.host.OUTPUT_DIR) / 'param-snapshots'
    path.mkdir(parents=True, exist_ok=True)
    return path


def _link_for_read(ctx):
    """只读参数/设备信息所需的最低连接条件：串口在线、AnoCom 遥测态、非回放非板载独占。"""
    core = ctx.core
    if (not core.running or core.protocol != 'anocom' or core.mode != 'telemetry'
            or core._board_port is not None or core.replay_state()['on'] or ctx.cancelled()):
        raise ValueError('需要已连接真实飞控且处于 AnoCom 遥测模式（不在回放、DBG 或板载读取中）')
    if ctx.identity != ctx.connection():
        raise ValueError('飞控连接已变化，请重新发起请求')
    return core


def register(reg):
    from .registry import GROUPS  # noqa: F401

    # ---------------- 覆盖矩阵与人工接管直达入口 ----------------
    @reg.tool('workspace', '', '全功能覆盖矩阵',
              '查询 LinkHub 与飞控全部能力的覆盖方式：哪些天枢能直接查、哪些需人工确认、哪些必须在原面板由人操作。')
    def coverage_matrix(ctx):
        a = audit(extra_routes={
            '/api/agent/*': ('internal', '天枢会话与模型管理接口（运行时不可自调）'),
            '/api/twin/*': ('panel_action', '飞行数字孪生（SIM/HIL/回放规划）由孪生工作台运行'),
        })
        http_counts = {}
        for policy, _ in a['http_policy'].values():
            http_counts[policy] = http_counts.get(policy, 0) + 1
        dbg_n = a['firmware_dbg_token_count']
        route_n = a['linkhub_routes_count']
        rule_n = len(a['http_policy'])
        return {
            'complete': a['complete'],
            'summary': f'矩阵完整={a["complete"]}：已覆盖 {route_n} 个运行时挂载路由点（对应 {rule_n} 条 HTTP 策略规则，其中部分前缀规则合并多个挂载点）以及 {dbg_n} 条固件 DBG 一级命令',
            'linkhub_routes': route_n,
            'linkhub_policy_rules': rule_n,
            'firmware_dbg_tokens': dbg_n,
            'audit_source': a.get('audit_source'),
            'audit_warnings': a.get('audit_warnings', []),
            'http_policy_counts': http_counts,
            'http_policy': a['http_policy'],
            'dbg_policy': a['dbg_policy'],
            'note': '汇报数量时请直接引用 summary 与 linkhub_routes / firmware_dbg_tokens，不要把 http_policy 字典条数当运行时路由总数。标为 panel_action/blocked 的项目提供 open_human_action 直达按钮，由操作员接管。',
        }

    @reg.tool('workspace', '', '打开人工功能面板', '为不能由模型直接执行的功能生成一键直达按钮。用户点击后打开对应工作区并高亮面板。',
              required=['target'], target=choice(*HUMAN_HANDOFFS.keys()))
    def open_human_action(ctx, target):
        view, widget, title, how = HUMAN_HANDOFFS[target]
        return dict(action='open_widget', view=view, widget=widget, title=title, instruction=how,
                    status='已生成本机直达按钮，点击后由你操作')

    # ---------------- 本机与链路状态补充 ----------------
    @reg.tool('monitor', 'relay', '串口候选列表', '枚举本机串口设备名称与 USB VID/PID，不打开端口、不发送探测字节。')
    def serial_candidates(ctx):
        from .. import discovery
        items = discovery.list_serial_ports()
        return dict(count=len(items), ports=[
            {k: p.get(k) for k in ('device', 'description', 'vid', 'pid') if k in p}
            for p in items[:24]])

    @reg.tool('monitor', 'relay', '飞控设备信息', '通过 AnoCom 0xE3 帧读取飞控设备 ID、硬件/软件/ bootloader 版本与设备名。')
    def device_identity(ctx):
        core = _link_for_read(ctx)
        info = core.request_device_info(timeout=1.2)
        if not info:
            raise ValueError('读取 0xE3 设备信息帧超时（固件可能未响应或发送缓冲忙）')
        return dict(source='device_0xE3', **info)

    @reg.tool('monitor', 'relay', '链路与UDP分发诊断', '读取 UDP 收发计数、端口、定向广播与回程拦截统计，不含本机进程信息。')
    def link_doc(ctx):
        st = ctx.core.status()
        return dict(link_state=st.get('link_state'), reconnects=st.get('reconnects'),
                    udp=st.get('udp'), udp_tx=st.get('udp_tx'), directed=st.get('directed'),
                    cmd_written=st.get('cmd_written'), uplink_blocked=st.get('uplink_blocked', 0),
                    frames_total=st.get('frames_total'), bad_total=st.get('bad_total'))

    @reg.tool('monitor', '', '地图配置状态', '查看地图源启用与凭据是否已配置的布尔状态，不返回任何密钥。')
    def map_status(ctx):
        from .. import maps as map_mod
        cat = map_mod.catalog(ctx.host.load_config())
        out = [{'id': x['id'], 'name': x['name'], 'kind': x['kind'], 'available': x['available']}
               for x in cat.get('sources', [])]
        creds = [{'id': c['id'], 'configured': c['configured']} for c in cat.get('credentials', [])]
        return dict(sources=out, credentials=creds, note='仅返回可用/已配置布尔状态，地图密钥不发送给模型')

    @reg.tool('records', 'record', '本机记录库清单', '列出本机输出目录最近 25 份日志的文件名和大小。读取内容仍需用户在对话中显式附加。')
    def record_library(ctx):
        root = Path(ctx.host.OUTPUT_DIR)
        items = []
        for path in root.iterdir() if root.is_dir() else []:
            if path.is_file() and path.suffix.lower() in ('.ulg', '.csv', '.tlog') and not path.name.startswith('.'):
                st = path.stat()
                items.append(dict(name=path.name, type=path.suffix.lower(), size=st.st_size,
                                  modified=int(st.st_mtime)))
        items.sort(key=lambda x: x['modified'], reverse=True)
        return dict(count=len(items), recent=items[:25],
                    note='如需分析其中某份，请让用户在右侧「所选记录」勾选附加，或由模型建议用户附加。')

    # ---------------- 参数快照与批量读 ----------------
    @reg.tool('params', 'params', '批量读取设备参数', '从真实飞控按名称读取最多 12 个参数的当前值，逐个核对 E2 名称/类型。只读不写。',
              required=['names'], names=dict(type='array', items=string('参数名', 32), maxItems=12))
    def read_parameters(ctx, names):
        core = _link_for_read(ctx)
        from ..param_ops import ParamError, read_one, verify_identity
        unique = list(dict.fromkeys(names))
        if len(unique) > 12:
            raise ValueError('一次最多读取 12 个参数')
        pm = ctx.host.pm
        catalog = list(pm.expected_names())
        results, missing = [], []
        for name in unique:
            if name not in catalog:
                missing.append(name)
                continue
            pid = catalog.index(name)
            is_float = pm.is_float_name(name)
            try:
                verify_identity(core, pid, name, is_float)
            except ParamError as exc:
                raise ValueError(str(exc)) from exc
            value = read_one(core, pid, timeout=0.8)
            meta = pm.meta_for(name) or {}
            results.append(dict(id=pid, name=name, value=value, is_float=is_float,
                                unit=meta.get('unit', ''), in_range=(value is not None and
                                    (not isinstance(meta.get('min'), (int, float)) or value >= meta['min']) and
                                    (not isinstance(meta.get('max'), (int, float)) or value <= meta['max']))))
        return dict(source='device', count=len(results), parameters=results, unknown_names=missing)

    @reg.tool('params', 'params', '参数快照与对比',
              '把已读取的一组设备参数保存为本机快照（action=save），列出历史快照（list），或比较两份快照的差异（compare）。',
              required=['action'], action=choice('save', 'list', 'compare'),
              names=dict(type='array', items=string('参数名', 32), maxItems=24),
              a=string('快照文件名A', 32), b=string('快照文件名B', 32))
    def parameter_snapshot(ctx, action, names=None, a='', b=''):
        folder = _snaps_dir(ctx)
        if action == 'list':
            files = sorted(folder.glob('snap_*.json'), reverse=True)
            items = []
            for f in files[:12]:
                try:
                    doc = json.loads(f.read_text(encoding='utf-8'))
                    items.append(dict(name=f.name, created=doc.get('created'), count=len(doc.get('values', {}))))
                except (OSError, ValueError):
                    continue
            return dict(snapshots=items)
        if action == 'compare':
            if not _SNAPSHOT_NAME.match(a or '') or not _SNAPSHOT_NAME.match(b or ''):
                raise ValueError('请提供有效的快照文件名（可从 action=list 获取）')
            docs = []
            for fname in (a, b):
                path = folder / fname
                if not path.is_file():
                    raise ValueError('快照不存在')
                docs.append(json.loads(path.read_text(encoding='utf-8')))
            va, vb = docs[0].get('values', {}), docs[1].get('values', {})
            changed = []
            for k in sorted(set(va) | set(vb)):
                x, y = va.get(k), vb.get(k)
                if x is None or y is None or abs(x - y) > max(1e-6, abs(x) * 1e-5):
                    changed.append(dict(name=k, a=x, b=y, delta=(None if x is None or y is None else round(y - x, 6))))
            return dict(a=a, b=b, compared=max(len(va), len(vb)), changed_count=len(changed), changes=changed[:40])
        # save
        if not names:
            raise ValueError('保存快照至少需要提供一个参数名称列表')
        _ = ctx.identity  # 触发 core 有效性检查
        # 记录本地读数（优先在线设备，否则当前缓存，明确标注来源）
        pm = ctx.host.pm
        catalog = list(pm.expected_names())
        values = {}
        online = ctx.core.running and ctx.core.mode == 'telemetry' and ctx.core.protocol == 'anocom' and not ctx.core.replay_state()['on']
        if online:
            with ctx.host._link_lock:
                from ..param_ops import read_one
                for name in list(dict.fromkeys(names))[:24]:
                    if name in catalog:
                        v = read_one(ctx.core, catalog.index(name), timeout=0.6)
                        if v is not None:
                            values[name] = v
            source = 'device_read'
        else:
            flat = ctx.core.flat_snapshot()
            for name in names[:24]:
                if name in flat and isinstance(flat[name], (int, float)):
                    values[name] = float(flat[name])
            source = 'telemetry_cache'
        if not values:
            raise ValueError('没有读到任何有效参数值')
        name = f'snap_{int(time.time() * 1000)}.json'
        doc = dict(created=time.time(), source=source, protocol=ctx.core.protocol, values=values)
        (folder / name).write_text(json.dumps(doc, ensure_ascii=False, indent=2), encoding='utf-8')
        return dict(saved=name, source=source, count=len(values), values=values)

    # ---------------- 频域扩展：多通道共模频谱、时频分析 ----------------
    @reg.tool('analysis', 'analysis', '多通道频谱共模对比',
              '对同一数据源 2–4 个通道分别计算频谱并识别共模峰（区分全机结构振动与单轴局部问题）。',
              required=['names'], names=dict(type='array', items=string('通道键名', 80), maxItems=4),
              source=choice('current', 'A', 'B', 'C', 'D'), start=number(0, 8640000), end=number(0, 8640000))
    def compare_spectra(ctx, names, source='current', start=0, end=None):
        from spectrum import compare_channels, estimate_fs
        from .analysis import _series
        uniq = list(dict.fromkeys(names))
        if len(uniq) < 2 or len(uniq) > 4:
            raise ValueError('请提供 2 到 4 个不同的通道名')
        data = _series(ctx, uniq, source, start, end)
        cleaned = {}
        for k, pts in data.items():
            fs = estimate_fs(pts)
            if len(pts) >= 64 and fs and all(0 < b[0] - a[0] <= 5 / fs for a, b in zip(pts, pts[1:])):
                cleaned[k] = pts
            else:
                raise ValueError(f'通道 {k} 样本不足或时间间隔异常，不适合频谱分析')
        res = compare_channels(cleaned, nperseg=min(512, min(len(v) for v in cleaned.values()) // 2))
        for ch in res.get('channels', []):
            ch.pop('psd_norm', None)
            ch.pop('freqs', None)
            peaks = ch.get('peaks', [])[:3]
            ctx.plot({ch['name'] + ' 峰值': [(p.get('freq_hz', 0), p.get('power', p.get('amp', 0))) for p in peaks]})
        return dict(source=source if source != 'current' else ctx.source(), **res)

    @reg.tool('analysis', 'analysis', '振动时频图分析',
              '用短时傅里叶分析单通道振动随时间的变化，识别何时出现窄带振动峰。原始矩阵不发给模型，仅本机绘图。',
              required=['channel'], channel=string('通道键名', 80),
              source=choice('current', 'A', 'B', 'C', 'D'),
              start=number(0, 8640000), end=number(0, 8640000))
    def spectrogram_summary(ctx, channel, source='current', start=0, end=None):
        import numpy as np
        from spectrum import spectrogram, estimate_fs
        from .analysis import _series
        pts = _series(ctx, [channel], source, start, end)[channel]
        fs = estimate_fs(pts)
        if len(pts) < 256 or not fs or any(not 0 < b[0] - a[0] <= 5 / fs for a, b in zip(pts, pts[1:])):
            raise ValueError('时频分析需要至少 256 个均匀采样点，间隔不超过中位数 5 倍')
        res = spectrogram(pts, nperseg=128, hop=32, max_cols=120)
        if not res.get('n_cols'):
            raise ValueError(res.get('reason', '信号为常量或样本不足，无法做时频分解'))
        mag = np.asarray(res['mag'])
        freqs = np.asarray(res['freqs'])
        times = np.asarray(res['times'])
        # 逐列最大归一化幅值（mag 已是全局 0..1 归一化）
        col_max = mag.max(axis=0)
        dom_freq = freqs[mag.argmax(axis=0)]
        energy = (mag ** 2).sum(axis=0)
        strong = energy >= (float(energy.max()) * 0.6)
        strong_span = [round(float(times[strong].min()), 3), round(float(times[strong].max()), 3)] if strong.any() else []
        ctx.plot({channel + ' 主频随时间 / Hz': list(zip(times.tolist(), dom_freq.tolist()))})
        ctx.plot({channel + ' 相对能量': list(zip(times.tolist(), energy.tolist()))})
        return dict(source=source if source != 'current' else ctx.source(), channel=channel, fs=res['fs'],
                    n_cols=int(res['n_cols']), span_s=[round(float(times[0]), 3), round(float(times[-1]), 3)],
                    dominant_freq_median_hz=round(float(np.median(dom_freq)), 2),
                    dominant_freq_p10_hz=round(float(np.percentile(dom_freq, 10)), 2),
                    dominant_freq_p90_hz=round(float(np.percentile(dom_freq, 90)), 2),
                    strong_energy_interval_s=strong_span,
                    peak_relative_amplitude_range=[round(float(col_max.min()), 3), round(float(col_max.max()), 3)],
                    note='能量与幅值已按全图最大值归一化，仅用于相对比较。')
