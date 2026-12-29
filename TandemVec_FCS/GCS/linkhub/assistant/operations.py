"""@file operations.py
@module LinkHub/Pi 本机操作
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
    core=ctx.core
    if (not core.running or core._board_port or core.mode!='telemetry' or core.replay_state()['on']
            or core.record_state()['on'] or ctx.cancelled()):
        raise ValueError('请连接目标飞控，退出 DBG，停止录制、回放和板载读取')
    if ctx.identity != ctx.connection():
        raise ValueError('飞控连接已变化，必须重新发起请求')
    mode=core.telemetry().get('6')
    if mode is None and allow_silent:
        return core  # 仅限 USB DBG，固件拒绝解锁时进入，进入后再次读 health。
    age=core.func_age_ms(6)
    if not mode or age is None or age<0 or age>=2000 or mode.get('unlocked') is not False:
        raise ValueError('缺少两秒内的上锁状态或飞控已解锁')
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


def _dbg_query(ctx, command):
    from ..board_logs import session
    from nand_log import request
    core=_device(ctx,allow_silent=True)
    if 'diag' not in core.modules:
        raise ValueError('需要固件诊断模块')
    with session(core) as port:
        request(port,'DBG',b'Debug mode ON')
        health=request(port,'health',b' uptime_s=')
        match=re.search(rb'\[DBG\] veh=(\w+) mode=\d+ unlock=0 uptime_s=',health)
        if not match:
            raise ValueError('无法确认固件上锁状态')
        # 短时只读诊断，使用原读线程投递的分片，不清除用户原有 DBG 历史。
        def receive():
            import queue
            data=bytearray(port.buf)
            port.buf.clear()
            deadline=time.monotonic()+1.4
            while time.monotonic()<deadline and len(data)<16384:
                try:
                    data.extend(port.chunks.get(timeout=.12))
                except queue.Empty:
                    break
            return bytes(data)
        text=health+receive()
        if command!='health':
            port.write(command.encode('ascii')+b'\n')
            text=receive()
        if not text or b'[DBG]' not in text:
            raise ValueError('未收到可识别的诊断回复')
        rows=[]
        for line in text.decode('utf-8','replace').splitlines():
            if re.search(r'lat=|lon=|uuid|serial=|token|password|key=',line,re.I):
                continue
            if line.startswith(('[DBG]', '  CH')):
                rows.append(line[:380])
        return dict(source='device_dbg',vehicle=match[1].decode('ascii'),command=command,lines=rows[:38])


def register(reg):
    @reg.tool('actions','record','回放控制','申请开始回放一份用户选择的日志，或结束回放。需本机确认。',
              required=['action'],action=choice('start','stop'),source=choice('A','B','C','D'),
              speed=number(0,10,'0 为最快导入，1 为原速'))
    def playback(ctx,action,source='A',speed=1):
        core=ctx.core
        if core.record_state()['on']:
            raise ValueError('录制期间不可切换回放')
        name=ctx.file(source).name if action=='start' else core.replay_state().get('file')
        if not ctx.confirm('开始回放' if action=='start' else '结束回放',dict(file=name,speed=speed)):
            raise ValueError('未确认回放操作')
        if ctx.core is not core or core.record_state()['on']:
            raise ValueError('连接或录制状态已改变')
        if action=='start':
            core.replay_start(str(ctx.file(source)),speed)
        else:
            core.replay_stop()
        return dict(replay=core.replay_state()['on'],speed=speed)

    @reg.tool('actions','record','遥测录制','申请开始或停止本机 CSV 录制，文件名由服务端生成。',
              required=['action'],action=choice('start','stop'))
    def recording(ctx,action):
        core=ctx.core
        begin=action=='start'
        if core.record_state()['on']==begin or core.replay_state()['on'] or (begin and not core.running):
            raise ValueError('录制状态不适用，检查连接或回放')
        current=core.record_state()['file']
        if not ctx.confirm('开始本机录制' if begin else '停止本机录制',dict(format='CSV')):
            raise ValueError('未确认录制操作')
        if (ctx.core is not core or core.record_state()['file']!=current or core.replay_state()['on']
                or (begin and not core.running)):
            raise ValueError('连接、回放或录制状态已变化')
        if begin:
            core.record_start(str(ctx.host.OUTPUT_DIR/('rec_'+uuid.uuid4().hex[:16]+'.csv')))
        else:
            core.record_stop()
        return dict(recording=core.record_state()['on'])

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
            raise ValueError('Pi 参数写入仅开放浮点调参项，uint8 掩码/枚举请到参数面板人工修改')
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

    @reg.tool('device','diag','申请地面诊断','在断动力地面临时进入 DBG，查询健康、版本、特性、遥控、日志或磁标定状态并退出。',
              command=choice('health','ver','feature','rc','flash stat','magcal'),required=['command'])
    def flight_diagnostic(ctx,command):
        _device(ctx,allow_silent=True)
        if not ctx.confirm('飞控只读诊断，暂时暂停遥测',dict(port=ctx.core.port,command=command),hardware=True):
            raise ValueError('未确认诊断')
        with ctx.host._link_lock:
            return _dbg_query(ctx,command)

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
