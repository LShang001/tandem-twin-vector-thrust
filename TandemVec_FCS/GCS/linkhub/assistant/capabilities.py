# -*- coding: utf-8 -*-
"""LinkHub 与飞控能力覆盖矩阵。

@file    linkhub/assistant/capabilities.py
@module  LinkHub/天枢 能力覆盖声明
@brief   显式声明每个 REST 路由、固件 DBG 命令和面板入口对 Pi 的开放方式
@details 策略分六类：
         - pi_readonly     天枢可直接只读调用（不修改设备或本机持久状态）
         - pi_confirmed    天枢可申请执行，必须经过本机操作员确认
         - panel_action    不交给模型直接执行，天枢给出直达按钮由操作员在原面板完成
         - internal        系统内部接口（WebSocket、瓦片代理等），不经模型
         - blocked         明确不向模型开放的高危入口（复位、擦除、凭据、任意原始帧等）
         提供 audit() 自检，对照固件 communication.cpp 与 LinkHub server.py 真实路由，
         由测试强制校验没有漏管的路由或 DBG 命令。
@frame   N/A @units N/A
"""
from __future__ import annotations

import re
from pathlib import Path

POLICY_LABEL = {
    'pi_readonly': '天枢直接只读',
    'pi_confirmed': '天枢申请+人工确认',
    'panel_action': '原面板人工操作（天枢给直达入口）',
    'internal': '系统内部机制（不经模型）',
    'blocked': '不向模型开放（高危/凭据）',
}

HTTP_POLICY = {
    '/api/mavlink': ('pi_readonly', 'mavlink_status'),
    '/api/mavlink/config': ('panel_action', 'MAVLink 面板：改端口/目标/原帧回程会重启网络出口'),
    '/api/mavlink/restart': ('pi_confirmed', 'restart_mavlink'),
    '/api/status': ('pi_readonly', 'link_status'),
    '/api/telemetry': ('pi_readonly', 'telemetry'),
    '/api/functions': ('pi_readonly', 'frame_status'),
    '/api/history': ('pi_readonly', 'channel_stats(source=current) / channels'),
    '/api/discover': ('pi_readonly', 'serial_candidates（仅枚举候选，不主动写帧探测）'),
    '/api/ports': ('pi_readonly', 'serial_candidates'),
    '/api/config': ('internal', 'GET 在 workspace_inventory 提供无凭据摘要，POST 由设置面板操作'),
    '/api/link/connect': ('panel_action', '顶栏连接：切串口会中断 UDP/录制/回放，由操作员操作'),
    '/api/link/disconnect': ('pi_confirmed', 'disconnect_link'),
    '/api/modules': ('panel_action', '模块面板：开关 agent 会终止当前任务'),
    '/api/params': ('pi_readonly', 'parameter_catalog / read_parameters'),
    '/api/param/{pid}': ('pi_readonly', 'read_parameter / read_parameters / change_parameter'),
    '/api/params/scan': ('pi_readonly', 'read_parameters'),
    '/api/params/restore': ('pi_confirmed', 'restore_parameters'),
    '/api/params/save': ('pi_confirmed', 'save_parameters_flash'),
    '/api/analysis/channels': ('pi_readonly', 'channels'),
    '/api/analysis/series': ('pi_readonly', 'channel_stats（本地绘图，不发送原始序列给模型）'),
    '/api/analysis/spectrum': ('pi_readonly', 'spectrum'),
    '/api/analysis/spectrum_multi': ('pi_readonly', 'compare_spectra'),
    '/api/analysis/spectrogram': ('pi_readonly', 'spectrogram_summary'),
    '/api/analysis/stats': ('pi_readonly', 'channel_stats'),
    '/api/analysis/step': ('pi_readonly', 'step_response'),
    '/api/record/list': ('pi_readonly', 'record_library / selected_records'),
    '/api/record/inspect': ('pi_readonly', 'log_quality'),
    '/api/record/start': ('pi_confirmed', 'recording'),
    '/api/record/stop': ('pi_confirmed', 'recording'),
    '/api/record/replay': ('pi_confirmed', 'playback'),
    '/api/record/replay_stop': ('pi_confirmed', 'playback'),
    '/api/record/upload': ('panel_action', '记录页上传文件（浏览器选择本地文件）'),
    '/download/{name}': ('internal', '浏览器下载本机记录文件'),
    '/api/dbg/enter': ('panel_action', '诊断页进入 DBG（暂停遥测，由操作员切换）'),
    '/api/dbg/exit': ('panel_action', '诊断页退出 DBG'),
    '/api/dbg/cmd': ('panel_action', '诊断页控制台按白名单操作或人工输入命令'),
    '/api/dbg/log': ('pi_readonly', 'diagnostics'),
    '/api/dbg/clear': ('panel_action', '清空本机诊断文本缓冲'),
    '/api/flash/flights': ('pi_confirmed', 'board_log(action=list)'),
    '/api/flash/download': ('pi_confirmed', 'board_log(action=download)'),
    '/api/flash/progress': ('pi_readonly', 'board_log_progress'),
    '/api/flash/cancel': ('pi_confirmed', 'board_log_cancel'),
    '/api/flash/stat': ('panel_action', '也可通过 flight_diagnostic("flash stat") 查询'),
    '/api/flash/findseg': ('panel_action', '诊断页 flash findseg'),
    '/api/flash/export': ('panel_action', '旧黑匣子同步分片导出会阻塞主循环，仅诊断页人工触发'),
    '/api/hex/on': ('panel_action', 'hex 面板：原始字节只在本机显示，不发给模型'),
    '/api/hex/off': ('panel_action', 'hex 面板'),
    '/api/hex/take': ('panel_action', 'hex 面板'),
    '/api/device_info': ('pi_readonly', 'device_identity（AnoCom E3 帧）'),
    '/api/calib/wizard': ('pi_readonly', 'calibration'),
    '/api/calib/step': ('pi_confirmed', 'calibration_step（磁标定向导步骤，上锁确认）'),
    '/api/calib/state': ('pi_readonly', 'calibration'),
    '/api/calib/reset': ('pi_confirmed', 'calibration_reset'),
    '/api/alarms': ('pi_readonly', 'alarms'),
    '/api/alarms/clear': ('pi_confirmed', 'clear_alarm_history'),
    '/api/pairing': ('blocked', '局域网写权限配对码，绝不发送给模型'),
    '/api/layout': ('panel_action', '工作台布局拖拽与持久化（天枢不改用户布局）'),
    '/api/link/doc': ('pi_readonly', 'link_doc（过滤本机路径与进程 PID）'),
    '/api/caps': ('pi_readonly', 'coverage_matrix'),
    '/api/raw': ('blocked', '任意原始字节可能改参、复位、解锁，模型不得直发'),
    '/api/send': ('blocked', '任意功能码负载，模型不得直发'),
    '/api/maps': ('pi_readonly', 'map_status（不返回凭据）'),
    '/api/maps/credentials': ('blocked', '地图密钥管理'),
    '/tiles/{src}/{z}/{x}/{y}': ('internal', '地图瓦片代理'),
    '/api/shutdown': ('blocked', '停止 LinkHub 服务，不允许模型自关闭宿主'),
    '/api/plugins': ('pi_readonly', 'workspace_inventory'),
    '/api/plugins/{mid}/enable': ('panel_action', '插件动态加载 Python 代码，由设置面板人工操作'),
    '/api/plugins/{mid}/disable': ('panel_action', '设置面板人工操作'),
    '/api/widgets': ('pi_readonly', 'workspace_inventory'),
    '/api/ext/{mid}/{sub:path}': ('panel_action', '插件自定义路由，由插件自身面板调用，不经模型'),
    '/ws': ('internal', 'WebSocket 遥测与界面增量推送通道'),
}

DBG_POLICY = {
    'health': ('readonly', 'health', '整机健康汇总'),
    'ver': ('readonly', 'ver', '固件版本与编译时间'),
    'feature': ('readonly', 'feature', '运行期开关状态'),
    'diag': ('readonly', 'diag', '查看诊断帧开关状态（无参）'),
    'help': ('readonly', 'help', '固件 DBG 命令帮助'),
    'flash stat': ('readonly', 'flash stat', 'NAND 日志计数与状态'),
    'flash id': ('readonly', 'flash id', 'NAND JEDEC ID'),
    'flash findseg': ('readonly', 'flash findseg', '查找最新段头（只读页头）'),
    'magcal': ('readonly', 'magcal', '磁标定状态与质量统计'),
    'magcal params': ('readonly', 'magcal params', '当前生效磁标定矩阵'),
    'ekf': ('readonly', 'ekf', 'EKF 协方差 sigma、GNSS 残差与门控'),
    'ekfbias': ('readonly', 'ekfbias', '陀螺零偏估计与静止零角速度统计'),
    'ubxstat': ('readonly', 'ubxstat', 'UBX 解析统计与 UART FIFO 状态'),
    'ubxcfg status': ('readonly', 'ubxcfg status', '上次 GNSS 配置结果（不重跑）'),
    'ubxcfg ant': ('confirmed', 'ubxcfg ant', '向 GNSS 接收机发 CFG-ANT 查询天线状态（不修改配置）'),
    'ubxcfg gnss': ('confirmed', 'ubxcfg gnss', '向 GNSS 接收机发 CFG-VALGET 读回星座使能（不修改配置）'),
    'ubxcfg nav5 show': ('confirmed', 'ubxcfg nav5 show', '向 GNSS 接收机读回导航引擎参数'),
    'flow': ('readonly', 'flow', '光流传感器识别与帧计数'),
    'ina226': ('readonly', 'ina226', '电流电压计读数与状态'),
    'imuraw': ('readonly', 'imuraw 8', 'IMU 原始与处理值对比（读取内存环形缓冲）'),
    'magraw': ('readonly', 'magraw', '磁力计轴向与参考场对比（只读）'),
    'magdec': ('readonly', 'magdec', '查看当前磁偏角（无参不设置）'),
    'wsstat': ('readonly', 'wsstat', 'WS2812 状态灯状态'),
    'vanes': ('readonly', 'vanes', '遥控 CH1-8、解锁、链路及输出映射（替代不存在的 rc）'),
    'nmea': ('readonly', 'nmea', 'NMEA 备用链路统计（输出前过滤经纬度行）'),
    'gpsproto': ('readonly', 'gpsproto', 'GNSS 协议模式与 NMEA 状态'),
    'id': ('readonly', 'id', '在线惯量辨识结果（只读 RAM 估计值）'),
    'rstcause': ('readonly', 'rstcause', '复位原因（读取会清 RCC RMVF 标志，上锁地面确认）'),
    'crash': ('readonly', 'crash', '上次 HardFault 崩溃寄存器记录'),
    'gpio': ('readonly', 'gpio', 'GPIO 寄存器快照（调试参考）'),
    'tim4': ('readonly', 'tim4', 'TIM4 DMA 状态寄存器'),
    'vars list': ('readonly', 'vars list', '查看通用变量注册表'),

    'tasks': ('confirmed', 'tasks', '任务时序统计（打印后清零窗口并开启 profiler，需确认）'),
    'prof': ('confirmed', 'prof on|off', '开关任务/导航性能统计'),
    'vars': ('confirmed', 'vars add/remove/clear/rate', '改变 0xF2 上报变量集合与频率'),
    'datalog': ('confirmed', 'datalog <secs>', '地面台架强制记录一段日志到 NAND（上锁）'),
    'i2cscan': ('confirmed', 'i2cscan', 'I2C 总线地址探测（主动总线事务，上锁确认）'),
    'magprobe': ('confirmed', 'magprobe', '运行期重新初始化磁力计（上锁确认）'),
    'imufifo': ('confirmed', 'imufifo', '开关 IMU FIFO 并读取测试包（触碰 IMU 寄存器）'),
    'imufifohist': ('confirmed', 'imufifohist', '200 ms FIFO 直方图自检（触碰 FIFO 寄存器）'),
    'magcal guided/start/stop/fit/save': ('confirmed', 'calibration_step', '磁标定采样、拟合、保存，需确认并配合旋转机体'),

    'rc': ('readonly', 'rc', '遥控 16 通道、链路状态与输入协议（handleRcDebugCommand 处理）'),
    'rcbaud': ('blocked', '—', '重开遥控串口改变波特率，交人工面板'),
    'rcproto set': ('blocked', '—', '切换 CRSF/MAVLink RC 输入协议，交人工面板（不带参数只查询时可选）'),
    'param': ('blocked', '—', '天枢参数走专用 E2/0x02/0xE1 与保存工具，不直发 DBG param'),
    'proto': ('blocked', '—', '切换数传下行协议 AnoCom/MAVLink，交人工面板'),
    'onboard': ('blocked', '—', '切换机载电脑链路协议 private/mavlink，交人工面板'),
    'ubxcfg 非只读设置项': ('blocked', '—', '重配 GNSS 波特率/消息率/固化闪存会阻塞数秒，交人工面板'),
    'magdec 设置项': ('blocked', '—', '修改磁偏角交人工面板'),
    'flowdump': ('panel_action', 'flowdump 在调度器中独占 UART7 最长 2 秒，仅人工面板'),
    'ws wsmode wsfault wsoff wsseq wsstatic': ('panel_action', 'WS2812 灯效测试在诊断面板执行'),
    'hil': ('blocked', '—', 'HIL 硬件注入开关会切导航传感器来源，不对模型开放'),
    'reset': ('blocked', '—', '软件复位单片机，绝不对模型开放'),
    'crash test / crash clear': ('blocked', '—', '故意触发 HardFault 或清除崩溃证据，不对模型开放'),
    'flash erase/on/off/dump/test/export': ('blocked', '—', 'NAND 擦除、开关日志、原始页导出，仅人工面板'),
    'exit': ('internal', '—', '由 DBG 会话上下文管理器自动退出，不对模型开放'),
}

VIEW_WIDGETS = {
    'overview': ('monitor', ['pfd', 'attitude', 'flightstate', 'position', 'gnss', 'power', 'map', 'trail3d', 'trend']),
    'telemetry': ('monitor', ['trend', 'imu', 'actuator', 'rc', 'target', 'velvec', 'link', 'funcs']),
    'analysis': ('analysis', ['spectrum', 'stats', 'step']),
    'params': ('params', ['params']),
    'calib': ('calib', ['calib']),
    'record': ('record', ['record', 'board-logs', 'log-quality']),
    'diag': ('diag', ['dbg', 'device', 'flash', 'hex']),
    'settings': (None, ['modules', 'mavlink', 'wiring', 'raw', 'alarm']),
}

_TOKEN_COVERAGE = {
    'health': 'health', 'ver': 'ver', 'feature': 'feature', 'diag': 'diag', 'help': 'help',
    'flash': 'flash stat', 'magcal': 'magcal', 'ekf': 'ekf', 'ekfbias': 'ekfbias', 'ubxstat': 'ubxstat',
    'ubxcfg': 'ubxcfg status', 'flow': 'flow', 'ina226': 'ina226', 'imuraw': 'imuraw', 'magraw': 'magraw',
    'magdec': 'magdec', 'wsstat': 'wsstat', 'vanes': 'vanes', 'nmea': 'nmea', 'gpsproto': 'gpsproto',
    'id': 'id', 'rstcause': 'rstcause', 'crash': 'crash', 'onboard': 'onboard', 'tasks': 'tasks',
    'prof': 'prof', 'vars': 'vars list', 'param': 'param', 'datalog': 'datalog', 'i2cscan': 'i2cscan',
    'magprobe': 'magprobe', 'imufifo': 'imufifo', 'imufifohist': 'imufifohist', 'gpio': 'gpio',
    'tim4': 'tim4',
    'ws': 'ws wsmode wsfault wsoff wsseq wsstatic', 'wsmode': 'ws wsmode wsfault wsoff wsseq wsstatic',
    'wsfault': 'ws wsmode wsfault wsoff wsseq wsstatic', 'wsoff': 'ws wsmode wsfault wsoff wsseq wsstatic',
    'wsseq': 'ws wsmode wsfault wsoff wsseq wsstatic', 'wsstatic': 'ws wsmode wsfault wsoff wsseq wsstatic',
    'proto': 'proto', 'onboard': 'onboard', 'flowdump': 'flowdump', 'rc': 'rc', 'rcbaud': 'rcbaud', 'rcproto': 'rcbaud', 'hil': 'hil', 'reset': 'reset', 'exit': 'exit',
}


def extract_firmware_dbg_tokens(source: str, extra_sources: list[str] | None = None) -> set[str]:
    """从 handleDebugConsole 及其子模块分发函数提取一级命令 token。

    必须同时识别：strcmp/strncmp(line, ...) 与字符下标判断（line[0]=='r' && line[1]=='c'），
    并包含末尾的子模块分发函数（如 rc_receiver.cpp 的 handleRcDebugCommand 处理 rc/rcbaud/rcproto）。
    """
    start = source.index('void handleDebugConsole(Uart &serial')
    end = source.index('void debugFlashCommand(Uart &serial', start)
    body = source[start:end]
    tokens = set()
    for m in re.finditer(r'str(?:n)?cmp\s*\(\s*line\s*,\s*"([^"]+)"', body):
        tok = m.group(1).split()[0]
        if tok and tok.isascii() and tok.replace('_', '').isalnum():
            tokens.add(tok)
    for extra in (extra_sources or []):
        # 子模块：解析 strncmp(line, "cmd", N) 与 line[0]=='x' && line[1]=='y' 模式
        for m in re.finditer(r'str(?:n)?cmp\s*\(\s*line\s*,\s*"([^"]+)"', extra):
            tok = m.group(1).split()[0]
            if tok and tok.isascii() and tok.replace('_', '').isalnum():
                tokens.add(tok)
        if "line[0] == 'r' && line[1] == 'c'" in extra:
            tokens.add('rc')
    return tokens


def audit(repo_root: Path | None = None, extra_routes: dict[str, tuple[str, str]] | None = None):
    """校验覆盖矩阵是否完整覆盖固件 DBG 命令和 LinkHub 全部路由。"""
    root = repo_root or Path(__file__).resolve().parents[4]
    comm = root / 'TandemVec_FCS' / 'src' / 'communication.cpp'
    server = Path(__file__).resolve().parents[1] / 'server.py'
    missing_tokens, present_tokens = [], []
    if comm.is_file():
        rc_src = comm.parent / 'rc_receiver.cpp'
        extras = [rc_src.read_text(encoding='utf-8')] if rc_src.is_file() else []
        present_tokens = sorted(extract_firmware_dbg_tokens(comm.read_text(encoding='utf-8'), extras))
        for tok in present_tokens:
            key = _TOKEN_COVERAGE.get(tok, '')
            if key not in DBG_POLICY:
                missing_tokens.append(tok)
    missing_routes, policy_routes = [], []
    if server.is_file():
        text = server.read_text(encoding='utf-8')
        for m in re.finditer(r"@app\.(?:get|post|put|delete|api_route|websocket)\('([^']+)'", text):
            path = m.group(1)
            policy_routes.append(path)
            if path not in HTTP_POLICY:
                missing_routes.append(path)
    extra_routes = extra_routes or {}
    for path, (policy, _desc) in extra_routes.items():
        if policy not in POLICY_LABEL:
            missing_routes.append(path + '(invalid policy)')
    # 返回给模型的视图清单与 observations.VIEWS 保持一致（不含 agent 自身页，允许包含）
    views = {k: dict(need=v[0], widgets=list(v[1])) for k, v in VIEW_WIDGETS.items()}
    return {
        'firmware_dbg_tokens': present_tokens,
        'firmware_dbg_token_count': len(present_tokens),
        'missing_firmware_dbg_tokens': sorted(set(missing_tokens)),
        'linkhub_routes_count': len(set(policy_routes)),
        'extra_routes_declared': len(extra_routes),
        'missing_linkhub_routes': sorted(set(missing_routes)),
        'views': views,
        'policies': POLICY_LABEL,
        'http_policy': {k: list(v) for k, v in HTTP_POLICY.items()},
        'dbg_policy': {k: list(v) for k, v in DBG_POLICY.items()},
        'complete': not missing_tokens and not missing_routes,
    }
