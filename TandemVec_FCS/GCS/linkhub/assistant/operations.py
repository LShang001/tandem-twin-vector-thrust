"""@file operations.py
@module LinkHub/天枢 本机操作
@brief 通过现有 LinkCore 和固件服务申请执行，区分离线操作与真实设备操作。
@details 写入前复核用户确认时的目标和旧值。模型不能拼接任意串口字节或调试命令。
@frame N/A @units 参数同注册表，年龄 ms
"""
from __future__ import annotations

import math
import re
import struct
import time
import uuid

from .registry import choice, number, string


def _device(ctx, allow_silent=False):
    """核验真实串口在线与上锁状态：支持带 0x06 遥测的数传口，也支持只回请求帧的纯 USB 调试口。"""
    from ..param_ops import ParamError, ensure_disarmed
    core=ctx.core
    if (not core.running or core._board_port or core.mode!='telemetry' or core.replay_state()['on']
            or core.record_state()['on'] or ctx.cancelled()):
        raise ValueError('请连接目标飞控，退出 DBG，停止录制、回放和板载读取')
    if ctx.identity != ctx.connection():
        raise ValueError('飞控连接已变化，必须重新发起请求')
    if allow_silent:
        return core  # DBG 白名单工具进入 session 后强制校验 health 的 unlock=0
    try:
        ensure_disarmed(core)
    except ParamError as exc:
        raise ValueError(str(exc)) from exc
    return core


def _param(ctx,name):
    """用固件 E2 帧核对 ID、类型与名称，拒绝同数量但顺序不同的注册表。"""
    core=_device(ctx)
    if core.protocol!='anocom':
        raise ValueError('此操作需要 AnoCom 参数通道')
    pm=ctx.host.pm
    names=list(pm.expected_names())
    if name not in names:
        raise ValueError('参数不在本地注册表中')
    index=names.index(name)
    is_float=pm.is_float_name(name)
    from ..param_ops import ParamError, read_one, verify_identity
    try:
        verify_identity(core,index,name,is_float)
    except ParamError as exc:
        raise ValueError(str(exc)) from exc
    value=read_one(core,index)
    if value is None or not math.isfinite(value):
        raise ValueError('读取当前值失败')
    return dict(id=index,name=name,value=value,is_float=is_float)


# 可在 flight_diagnostic 白名单中执行的命令。
# key 是模型传入枚举值，value 是实际发送到固件的安全命令。
DBG_WHITELIST = {
    'health': 'health',
    'ver': 'ver',
    'feature': 'feature',
    'rc': 'rc',                    # handleRcDebugCommand 处理：16 通道 + 链路状态
    'vanes': 'vanes',              # 摇杆行程百分比与执行器映射
    'flash stat': 'flash stat',
    'flash id': 'flash id',
    'magcal': 'magcal',
    'magcal params': 'magcal params',
    'ekf': 'ekf',
    'ekfbias': 'ekfbias',
    'ubxstat': 'ubxstat',
    'ubxcfg status': 'ubxcfg status',
    'flow': 'flow',
    'ina226': 'ina226',
    'imuraw': 'imuraw 8',
    'magraw': 'magraw',
    'magdec': 'magdec',
    'wsstat': 'wsstat',
    'nmea': 'nmea',
    'gpsproto': 'gpsproto',
    'id': 'id',
    'crash': 'crash',
    'vars list': 'vars list',
    'diag': 'diag',
}

# 只读但会清零统计窗口/读取即清除标志的命令，需要额外确认提示
_READ_SIDE_EFFECT = {'rstcause', 'tasks', 'prof'}


def _dbg_query(ctx, command, confirmed=False):
    from ..board_logs import session, drain_command
    if command not in DBG_WHITELIST and command not in ('rstcause', 'tasks'):
        raise ValueError('该诊断命令不在只读白名单内')
    core=_device(ctx,allow_silent=True)
    if 'diag' not in core.modules:
        raise ValueError('需要固件诊断模块')
    if command in _READ_SIDE_EFFECT and not confirmed:
        if not ctx.confirm('读取带状态清除的诊断项（会重置复位原因或任务统计窗口）',
                           dict(port=core.port, command=command), hardware=True):
            raise ValueError('未确认诊断')
    with session(core) as port:
        port.timeout = 3.5
        enter = drain_command(port, 'DBG', timeout=2.5, quiet_s=0.2)
        if b'Debug mode ON' not in enter:
            raise ValueError('进入 DBG 未收到确认（串口忙或连接异常），已自动退出')
        health = drain_command(port, 'health', timeout=3.0, quiet_s=0.25)
        match = re.search(rb'\[DBG\] veh=(\w+) mode=\d+ unlock=0 uptime_s=', health)
        if not match:
            raise ValueError('无法确认固件上锁状态')
        wire_cmd = DBG_WHITELIST.get(command, command)
        if wire_cmd == 'health':
            text = health
        else:
            text = drain_command(port, wire_cmd, timeout=3.5, quiet_s=0.22)
        if not text:
            raise ValueError('未收到诊断回复')
        rows=[]
        sensitive = re.compile(r'(?:gps_)?lat(?:itude)?\s*=|(?:gps_)?lon(?:gitude)?\s*=|uuid|serial=|token|password|key=', re.I)
        for raw in text.decode('utf-8','replace').splitlines():
            line = raw.rstrip()
            if not line or 'Debug mode ON' in line or 'Debug mode OFF' in line or 'debug console' in line:
                continue
            if sensitive.search(line):
                continue
            if line.startswith('[LOOP]'):
                continue
            if not (line.startswith('[DBG]') or line.startswith(('  ', '\t')) or re.match(r'^[A-Za-z\u4e00-\u9fff]', line)):
                continue
            rows.append(line[:320])
            if len(rows) >= 42:
                break
        return dict(source='device_dbg', vehicle=match[1].decode('ascii'), command=wire_cmd,
                    confirmed=confirmed, lines=rows[:42], note='进入与退出 DBG 会短暂暂停遥测，已自动退出恢复')


def register(reg):
    @reg.tool('actions', 'record', '回放控制', '申请回放用户选中的记录，暂停、继续、定位到相对秒数、变速或结束。需本机确认。',
              required=['action'], action=choice('start', 'stop', 'pause', 'resume', 'seek', 'speed'),
              source=choice('A', 'B', 'C', 'D'), seconds=number(0, 8640000, '从记录起点算起的秒数'),
              speed=number(0, 10, '0 为整段加载，1 为原速'))
    def playback(ctx, action, source='A', speed=1, seconds=None):
        core = ctx.core
        if core.record_state()['on']:
            raise ValueError('录制期间不可切换回放')
        previous = core.replay_state()
        if action != 'start' and not previous.get('id'):
            raise ValueError('当前没有回放')
        if action == 'seek' and seconds is None:
            raise ValueError('请指定定位秒数')
        name = ctx.file(source).name if action == 'start' else previous['file']
        title = {'start':'开始回放', 'stop':'结束回放', 'pause':'暂停回放',
                 'resume':'继续回放', 'seek':'定位回放', 'speed':'调整回放倍速'}[action]
        detail = dict(file=name)
        if action in ('start', 'speed'):
            detail['speed'] = speed
        if action == 'seek':
            detail['seconds'] = seconds
        if not ctx.confirm(title, detail):
            raise ValueError('未确认回放操作')
        if ctx.core is not core or core.record_state()['on'] or core.replay_state().get('id') != previous.get('id'):
            raise ValueError('连接或回放状态已改变')
        if action == 'start':
            core.replay_start(str(ctx.file(source)), speed)
        elif action == 'stop':
            core.replay_stop(previous['id'])
        else:
            core.replay_control(previous['id'], speed=speed if action == 'speed' else None,
                                position_ms=seconds * 1000 if action == 'seek' else None,
                                paused=action == 'pause' if action in ('pause', 'resume') else None)
        state = core.replay_state()
        return dict(replay=state['on'], speed=state['speed'], paused=state.get('paused'),
                    position_ms=state.get('position_ms'))

    @reg.tool('actions', 'record', '遥测录制', '申请开始或停止本机录制，逐帧 ULog、快照 CSV 或 MAVLink 原帧 tlog。',
              required=['action'], action=choice('start', 'stop'), format=choice('csv', 'ulg', 'tlog'))
    def recording(ctx, action, format='csv'):
        core = ctx.core
        begin = action == 'start'
        state = core.record_state()
        if state['on'] == begin or core.replay_state()['on'] or (begin and not core.running):
            raise ValueError('录制状态不适用，检查连接或回放')
        fmt = format if begin else state['format']
        if not ctx.confirm('开始本机录制' if begin else '停止本机录制', dict(format=fmt.upper())):
            raise ValueError('未确认录制操作')
        if (ctx.core is not core or core.record_state()['file'] != state['file'] or core.replay_state()['on']
                or (begin and not core.running)):
            raise ValueError('连接、回放或录制状态已变化')
        if begin:
            core.record_start(str(ctx.host.OUTPUT_DIR / f'rec_{uuid.uuid4().hex[:16]}.{fmt}'))
        else:
            core.record_stop()
        return dict(recording=core.record_state()['on'], format=fmt)

    @reg.tool('device','params','飞控参数读回','从已上锁的真实飞控读取指定名称的当前值，同时验证参数名称与类型。',
              name=string('完整参数名',40),required=['name'])
    def read_parameter(ctx,name):
        with ctx.host._link_lock, ctx.core._serial_write_lock:
            return dict(source='flight_controller',**_param(ctx,name))

    @reg.tool('device','params','申请临时调参','仅在用户明确要求具体参数和新值时申请一次 RAM 写入。需要人工确认并二次读回，不保存到 Flash。',
              name=string('完整参数名',40),value=number(-1e8,1e8,'用户明确指定的值'),required=['name','value'])
    def change_parameter(ctx,name,value):
        from ..param_ops import ParamError, set_param, validate_value
        pm=ctx.host.pm
        meta=pm.meta_for(name) or {}
        is_float=pm.is_float_name(name)
        if meta.get('readonly') or name.endswith('.enabled'):
            raise ValueError('该参数由飞控运行期逻辑接管，只读，不允许在线写入')
        if not is_float:
            raise ValueError('天枢参数写入仅开放浮点调参项，uint8 掩码/枚举请到参数面板人工修改')
        try:
            value=validate_value(name,meta,is_float,value,True)
        except ParamError as exc:
            raise ValueError(str(exc)) from exc
        if not all(isinstance(meta.get(k),(int,float)) for k in ('min','max')):
            raise ValueError('该参数缺少明确包线，请到参数面板人工核对')
        with ctx.host._link_lock, ctx.core._serial_write_lock:
            before=_param(ctx,name)
        preview=dict(**before,requested=value,min=meta['min'],max=meta['max'],unit=meta.get('unit',''),
                     port=ctx.core.port,storage='RAM，即时生效')
        if not ctx.confirm('飞控参数写入',preview,hardware=True):
            raise ValueError('未确认写入')
        with ctx.host._link_lock, ctx.core._serial_write_lock:
            if _param(ctx,name)!=before:
                raise ValueError('确认后原值或参数定义发生变化，请重新核对')
            _device(ctx)
            pid=before['id']
            try:
                response=set_param(ctx.core,pid,value,True,enforce_disarmed=True)
            except ParamError as exc:
                raise ValueError(str(exc)) from exc
            if not response.get('ok') or not response.get('verified'):
                raise ValueError('写入已尝试，回执或独立读回不一致，实际状态待人工核对，请勿重试')
            return dict(name=name,previous=before['value'],readback=response['value'],persisted=False)

    @reg.tool('device','diag','申请地面只读诊断',
              '在断动力上锁地面临时进入 DBG，查询健康、版本、遥控通道(vanes)、EKF、陀螺零偏、UBX、光流、IMU原始值或磁标定状态并自动退出。短暂暂停遥测，需确认。',
              command=choice(*tuple(DBG_WHITELIST.keys()), 'rstcause', 'tasks'),required=['command'])
    def flight_diagnostic(ctx,command):
        _device(ctx,allow_silent=True)
        if not ctx.confirm('飞控只读诊断，暂时暂停遥测',
                           dict(port=ctx.core.port,command=command,
                                impact='进入与退出 DBG 暂停数传遥测约数秒，不修改参数'),
                           hardware=True):
            raise ValueError('未确认诊断')
        with ctx.host._link_lock:
            return _dbg_query(ctx,command,confirmed=command in _READ_SIDE_EFFECT)

    @reg.tool('device','diag','申请板载日志','地面列出架次，或将指定架次下载成 ULog。仅限上锁和断动力，会暂时暂停遥测。',
              action=choice('list','download'),flight=number(1,4294967294,'架次号',True),required=['action'])
    def board_log(ctx,action,flight=None):
        from ..board_logs import fetch
        core=_device(ctx,allow_silent=True)
        if 'record' not in core.modules or (action=='download' and flight is None):
            raise ValueError('需要启用记录模块并指定要下载的架次')
        if not ctx.confirm('读取板载架次' if action=='list' else '下载板载架次',
                           dict(port=core.port,flight=flight),hardware=True):
            raise ValueError('未确认日志操作')
        _device(ctx,allow_silent=True)
        records=fetch(core,ctx.host.OUTPUT_DIR)['flights']
        if action=='list':
            return dict(total=len(records),flights=records[:50])
        record=next((r for r in records if r['flight']==flight),None)
        if not record:
            raise ValueError('未找到请求的架次')
        _device(ctx,allow_silent=True)
        result=fetch(core,ctx.host.OUTPUT_DIR,ctx.host.FlightSelection(**record))
        result.pop('name',None)
        return dict(**result,location='本机记录列表，用户可选择该记录继续分析')

    @reg.tool('device','params','保存参数到 Flash',
              '把当前 RAM 中的全部参数写入内部 Flash（bank2 扇区 0）并读回 CRC 校验。擦写约 1–4 秒、短暂暂停遥测，重启后保留。需上锁与人工确认。',
              required=[])
    def save_parameters_flash(ctx):
        from ..param_ops import ParamError, save_flash
        _device(ctx)
        if not ctx.confirm('保存全部参数到内部 Flash',
                           dict(port=ctx.core.port,storage='内部 Flash bank2 扇区 0',
                                effect='覆盖下次上电自动加载的参数值，当前 RAM 不变'),
                           hardware=True):
            raise ValueError('未确认 Flash 保存')
        with ctx.host._link_lock:
            _device(ctx)
            try:
                result = save_flash(ctx.core)
            except ParamError as exc:
                raise ValueError(str(exc)) from exc
        return result

    @reg.tool('device','params','恢复默认参数（仅 RAM）',
              '申请将飞控 RAM 参数恢复编译默认值（不写 Flash），写后抽样读回。上锁与人工确认。',
              required=[])
    def restore_parameters(ctx):
        from ..param_ops import ParamError, restore_defaults
        _device(ctx)
        if not ctx.confirm('恢复出厂默认参数（仅 RAM，不写 Flash）',
                           dict(port=ctx.core.port,scope='全部 193 项参数（RAM）',persisted=False),
                           hardware=True):
            raise ValueError('未确认恢复默认')
        with ctx.host._link_lock:
            _device(ctx)
            try:
                return restore_defaults(ctx.core)
            except ParamError as exc:
                raise ValueError(str(exc)) from exc

    @reg.tool('monitor','alarm','清空本机告警历史','申请清空 LinkHub 本机的告警事件历史（不影响飞控，不影响阈值）。需确认。',
              required=[])
    def clear_alarm_history(ctx):
        if not ctx.confirm('清空本机告警事件历史',dict(alert_count=ctx.core.alarms_state().get('events_total', 0))):
            raise ValueError('未确认清空告警历史')
        ctx.core.alarms_clear()
        return dict(cleared=True, events_total=ctx.core.alarms_state()['events_total'])

    @reg.tool('actions','mavlink','重启 MAVLink 出口','申请重启本机 LinkHub 的 MAVLink UDP 出口（不改端口/密钥配置，用于客户端掉线后恢复）。需确认。',
              required=[])
    def restart_mavlink(ctx):
        if ctx.host.mavout is None and 'mavlink' not in ctx.core.modules:
            raise ValueError('MAVLink 输出模块未启用')
        if not ctx.confirm('重启本机 MAVLink UDP 出口',dict(port=ctx.core.status().get('udp', {}),note='QGC 等地面站会在 1–2 秒后自动重连')):
            raise ValueError('未确认重启')
        return ctx.host.api_mavlink_restart()

    @reg.tool('actions','relay','断开当前串口','申请断开 LinkHub 当前串口连接（停止遥测与分发，不关闭软件）。需确认。',
              required=[])
    def disconnect_link(ctx):
        if not ctx.core.running:
            raise ValueError('当前串口未连接')
        if not ctx.confirm('断开当前串口连接',dict(port=ctx.core.port,baud=ctx.core.baud)):
            raise ValueError('未确认断开连接')
        ctx.host.api_link_disconnect()
        return dict(disconnected=not ctx.core.running)

    @reg.tool('device','record','板载日志读取进度','查询当前板载日志索引进度、页下载进度或空闲状态（只读）。',
              required=[])
    def board_log_progress(ctx):
        return dict(progress=dict(ctx.core.board_progress))

    @reg.tool('device','record','取消板载日志读取','取消正在进行的板载架次索引/下载（若正在下载）。需确认。',
              required=[])
    def board_log_cancel(ctx):
        port = ctx.core._board_port
        if not port:
            return dict(cancelled=False, reason='当前没有正在进行的板载日志读取')
        if not ctx.confirm('取消正在进行的板载日志读取',dict(port=ctx.core.port)):
            raise ValueError('未确认取消')
        port.cancel.set()
        return dict(cancelled=True, progress=dict(ctx.core.board_progress))

    @reg.tool('device','calib','执行磁标定向导步骤',
              '在断动力上锁地面按校准向导执行一步：status 查状态、guided 开始两圈引导、assess 评估结果、save 保存磁标定到 Flash。需确认。',
              action=choice('status','guided','assess','save'), required=['action'])
    def calibration_step(ctx,action):
        import calibration
        mapping = {'status':'status','guided':'guided','assess':'assess','save':'save'}
        if 'calib' not in ctx.core.modules or 'diag' not in ctx.core.modules:
            raise ValueError('需要启用固件诊断与校准模块')
        _device(ctx,allow_silent=True)
        if not ctx.confirm('执行磁标定向导步骤',
                           dict(step=action,cmd=calibration.MAG_WIZARD[{'status':0,'guided':1,'assess':2,'save':3}[action]]['cmd'],
                                hint=calibration.MAG_WIZARD[{'status':0,'guided':1,'assess':2,'save':3}[action]]['hint'],
                                storage='写入 Flash' if action=='save' else 'RAM/只读'),
                           hardware=True):
            raise ValueError('未确认校准步骤')
        from ..board_logs import session, drain_command
        step = next(s for s in calibration.MAG_WIZARD if s['id'] == mapping[action])
        with session(ctx.core) as port:
            port.timeout = 6.0
            enter = drain_command(port, 'DBG', timeout=2.5, quiet_s=0.2)
            if b'Debug mode ON' not in enter:
                raise ValueError('进入 DBG 未收到确认')
            health = drain_command(port, 'health', timeout=3.0, quiet_s=0.25)
            if b'unlock=0' not in health:
                raise ValueError('飞控未确认上锁，拒绝校准')
            text = drain_command(port, step['cmd'], timeout=6.0, quiet_s=0.5).decode('utf-8', 'replace')
            state = {}
            for line in text.splitlines():
                calibration.parse_magcal_line(line, state)
            assess = calibration.assess_magcal(state) if state else None
            lines = [l[:260] for l in text.splitlines() if '[DBG]' in l and not re.search(r'lat=|lon=', l, re.I)][:28]
        # 回写到 core 的评估缓存，让校准面板和 calibration 工具同步看到结果
        if state:
            with ctx.core._lock:
                ctx.core._calib.update(state)
                ctx.core._calib_assess = assess or {}
        return dict(action=action, cmd=step['cmd'], lines=lines, parsed=state, assessment=assess,
                    note='guided 启动后若固件仍在后台两圈引导，请缓慢转动机体并用 calibration 或校准面板查看进度')

    @reg.tool('device','calib','清空校准评估缓存','清空 LinkHub 内存中的磁标定解析缓存（不修改飞控 Flash 中的标定参数）。需确认。',
              required=[])
    def calibration_reset(ctx):
        if not ctx.confirm('清空本机磁标定评估缓存',dict(note='不影响飞控内已保存的标定参数')):
            raise ValueError('未确认清空校准缓存')
        ctx.core.calib_reset()
        return dict(reset=True)
