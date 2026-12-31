"""@file pilot_bench.py
@module 真遥控无输出硬件在环
@brief 以 800 批/s 向 Serial8 只发传感器，200 Hz 飞控反馈驱动执行器和共轴 6DOF。
@details 唯一遥控源为飞控 Serial1。进程与渲染解耦，写盘和可视化不在传感器循环里等待。
@frame 存档 FRD，位置速度 NED，导出高度向上。@units s、µs、m、m/s、deg、%、µT
@ref MOD-002 §0、VER-014、PROTOCOL-001
"""
from __future__ import annotations

import argparse
import binascii
import csv
import ctypes
import gc
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import re
import struct
import sys
import threading
import time

if __package__:
    from .mission_bench import Parser, Plant, Sensors, read_for, frame, channels as automatic_channels
else:
    from mission_bench import Parser, Plant, Sensors, read_for, frame, channels as automatic_channels

MARKER = b'COAX_PILOT_V2 SERIAL1_ONLY PWM_DISABLED IGNITION_LOW'
STATE = struct.Struct('<II13fI16HBBHI')
MONITOR = struct.Struct('<II13fI16HBBHI32f2d')
AUTO_MARKER = b'COAX_RTL_BENCH_V4 PWM_DISABLED IGNITION_LOW'
DETAIL = ('acc_x_ms2 acc_y_ms2 acc_z_ms2 gyro_x_dps gyro_y_dps gyro_z_dps mag_x_ut mag_y_ut mag_z_ut '
          'alt_bar_m vel_n_ms vel_e_ms vel_up_ms target_roll_deg target_pitch_deg target_yaw_rate_dps '
          'target_vx_ms target_vy_ms target_vz_ms ctrl_roll ctrl_pitch ctrl_yaw ctrl_thr_pct bat_voltage_v '
          'bat_current_a hil_valid gps_vel_n gps_vel_e gps_vel_d gps_alt_m gps_fix gps_sats gps_lat gps_lon').split()

STEP = .00125
HEADER = ('t_ms,wall_s,board_us,flags,armed,flight_mode,rc_link,ekf_static,heading_ok,gnss_anchor,'
          'cmd1_pct,cmd2_pct,cmd3_pct,cmd4_pct,rel_n_m,rel_e_m,rel_h_m,roll_deg,pitch_deg,heading_deg,'
          'gnss_age_s,imu_hz,imu_gap_s,rx_drop,gate,rc_protocol,rc_failsafe,ch6_on,rc_age_ms,rc_frames,'
          'true_n_m,true_e_m,true_h_m,true_vn_ms,true_ve_ms,true_vd_ms,true_roll_deg,true_pitch_deg,'
          'true_yaw_deg,gyro_x_rps,gyro_y_rps,gyro_z_rps,fx,fy,fz,true_mag_x_ut,true_mag_y_ut,true_mag_z_ut,'
          'rotor1_pct,rotor2_pct,tvc_roll_deg,tvc_pitch_deg').split(',') + [f'rc{i}_us' for i in range(1, 17)]


class PilotLoop:
    """硬件和宿主共用的模型、传感器与字节解析。接口没有电脑给杆或解锁参数。"""
    def __init__(self, path, noisy=True, yaw=0., seed=1230, *, monitor=False, mode='pilot', scenario='idle'):
        self.plant = Plant(Path(path), yaw)
        self.plant.dll.coax_pilot_pad.argtypes = []
        self.plant.dll.coax_pilot_pad.restype = None
        self.plant.dll.coax_pilot_pad()
        self.plant.dll.coax_actuators.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.plant.dll.coax_actuators.restype = None
        self.drive = (ctypes.c_float * 4)()
        self.sensors = Sensors(seed, noisy)
        if mode not in ('pilot', 'auto') or scenario not in ('idle','hover','leg','curve') or (mode=='pilot' and scenario!='idle'):
            raise ValueError('训练模式与场景不匹配')
        self.mode, self.scenario, self.monitor = mode, scenario, monitor
        self.parser = Parser(0x86, MONITOR) if monitor else Parser(0x85, STATE)
        self.ready_at = self.start_at = self.hover_at = self.landed_at = None
        self.complete = False
        self.tick = None
        self.elapsed_us = self.longest_us = self.gaps = 0
        self.last = None
        self.height_peak = 0.
        self.was_armed = False
        self.task_ack=Parser(0x87,struct.Struct('<55s'))
        self.task_state=None
        self.task_pending=None
        self.task_seq=0
        self.task_sent=-100000
        self.permission_ready=None
        self.permission_sent=False
        self.task_start=None
        self.task_end=None
        self.task_log=[]
        if scenario=='curve' and not monitor:
            raise ValueError('三维航线只允许自动 HIL 监控通路')

    def inject(self):
        if self.mode == 'pilot':
            return self.sensors.batch(self.plant, None)
        payload=self.sensors.batch(self.plant, self._script())
        if self.scenario=='curve':payload+=self._mission()
        return payload

    def _mission(self):
        """自动台架固定三维闭环，使用真实 F6/F7 载荷。网页无注入裸字节或遥控值入口。"""
        if self.task_end is not None or self.hover_at is None:return b''
        now=self.elapsed_us
        # 等第一次虚拟授权请求再轮询。即使中途被保护撤销，也要持续接收中止回执。
        if not self.permission_sent:return b''
        if self.task_pending:
            if now-self.task_sent>350000:raise RuntimeError('自动 HIL 航线应答超时')
            return b''
        if now-self.task_sent<100000:return b''
        op=0;body=b'';key=stamp=0
        if self.task_state:
            phase,key,stamp=self.task_state
            if phase==1 and self.task_start is None:
                op=1
                # 厘米。前两点带速通过，末点停稳，先升后降。
                points=[(100,0,25,65,255),(180,80,45,65,255),(100,160,0,65,0)]
                body=bytes((len(points),192))+b''.join(struct.pack('<hhhBB',*p) for p in points)
                self.task_start=now
            elif phase in (2,3):
                op=2
                xyz=self.task_log[-1][4:]
                error=math.dist(xyz[:3],xyz[3:])*.01
                body=bytes([max(35,min(100,round(100-65*(error-.30))))])
            elif self.task_start is not None:raise RuntimeError('轨迹未完成或飞手接管')
        self.task_seq+=1
        request=struct.pack('<BBIII',3,op,key,self.task_seq,stamp)+body
        self.task_pending=op,self.task_seq
        self.task_sent=now
        return frame(7,request+struct.pack('<H',binascii.crc_hqx(request,0xffff)))

    def _feedback(self,chunk):
        for (raw,) in self.task_ack.feed(chunk):
            v,op,result,phase,seq,stamp,key,accepted,why,index,count,*xyz=struct.unpack('<BBBBIIIIBBB6h',raw[:35])
            if (v!=3 or self.task_pending!=(op,seq) or binascii.crc_hqx(raw[:-2],0xffff)!=int.from_bytes(raw[-2:],'little')
                    or (result and phase!=6) or (op and phase!=6 and seq!=accepted)):
                raise RuntimeError(f'自动 HIL 轨迹命令被拒或回执失配 op={op} phase={phase} result={result} reason={why}')
            self.task_log.append([self.elapsed_us,phase,index,why,*xyz])
            self.task_pending=None
            self.task_state=phase,key,stamp
            if phase==6:
                if self.task_start is None or index!=2 or count!=3 or why!=0:raise RuntimeError('终点回执不完整')
                self.task_end=self.elapsed_us/1e6
            elif phase==7:raise RuntimeError(f'自动 HIL 交还控制 reason={why}')

    def _script(self):
        """仅自动台架使用内置场景。永不读入网页、用户或模型生成的原始遥控值。"""
        low = automatic_channels()
        if self.scenario == 'idle' or self.last is None:
            return low
        t = self.elapsed_us / 1e6
        r = self.last
        if self.start_at is None:
            if r[3] & 0xbe == 0x36 and abs(r[16]) < .35 and r[20] < .18:
                if self.ready_at is None:
                    self.ready_at = t
                if t-self.ready_at >= 1. and t>=5.:
                    self.start_at = t
            else:
                self.ready_at = None
            if t>20:
                raise RuntimeError('自动场景等待导航超时，已中止')
            return low
        if t-self.start_at>(65. if self.scenario=='curve' else 35.):
            raise RuntimeError('自动场景未按期落地，已中止')
        if self.landed_at is not None:
            self.complete = t-self.landed_at>.6 and not r[4]
            return low
        if not r[4] and t-self.start_at>1.:
            raise RuntimeError('未取得或丢失虚拟解锁，已停止自动场景')
        if self.hover_at is None and r[16]>2.5:
            self.hover_at=t
        if self.hover_at is None:
            return automatic_channels(True, 1000 if t-self.start_at<.5 else 1880, True)
        elapsed=t-self.hover_at
        if self.scenario=='curve':
            if self.task_end is None:
                if elapsed>19 and self.task_start is None:raise RuntimeError('自动 HIL 未取得虚拟 CH10 授权')
                # 按板端回执等定点、航向、锚点和低速稳定，不能按起飞后固定秒数预拨 CH10。
                if self.task_start is None:
                    stable=(r[5]==1 and r[8] and r[9] and not (r[3]&128) and r[20]<.2 and
                            math.hypot(*r[78:81])<.3 and 2.1<r[16]<24)
                    if not stable:self.permission_ready=None
                    elif self.permission_ready is None:self.permission_ready=t
                high=self.permission_ready is not None and t-self.permission_ready>=1.
                if self.permission_sent and not high:
                    raise RuntimeError('虚拟授权条件丢失，已停止自动场景')
                self.permission_sent |= high
                return automatic_channels(True,1500,True,high)
            elapsed=t-self.task_end+6
        if elapsed>7 and r[32]<.01 and abs(r[35])<.08:
            self.landed_at=t
            return low
        rc=automatic_channels(True, 1500 if elapsed<7 else 1100, True)
        if self.scenario=='leg' and 2<elapsed<4:
            rc[0]=1660
        return rc

    def read(self, chunk, wall_s):
        if self.scenario=='curve':self._feedback(chunk)
        for data in self.parser.feed(chunk):
            tick, flags = data[:2]
            gate, extra, age, count = data[32:36]
            detail = list(data[36:])
            if self.monitor:
                if (not all(map(math.isfinite, detail)) or int(detail[25]) != detail[25] or
                        bool(int(detail[25]) & 16) != (self.mode=='auto')):
                    raise RuntimeError('HIL 监控来源或数值不正确')
                detail[3:6] = map(math.degrees, detail[3:6])
            if (gate > 5 or extra > 7 or any(not 0 <= x <= 100 for x in data[2:6]) or
                    (flags & 1 and (gate not in (4, 5) or not count))):
                raise RuntimeError('飞控返回与真遥控协议不符')
            if self.tick is not None:
                delta = (tick - self.tick) & 0xffffffff
                if not 0 < delta <= 150_000:
                    raise RuntimeError('飞控时标停止、回退或间隔过大')
                self.elapsed_us += delta
                self.longest_us = max(self.longest_us, delta)
                self.gaps += int(delta > 7500)
            self.tick = tick
            self.plant.control[:] = data[2:6]
            a = self.plant.out
            self.plant.dll.coax_actuators(self.drive)
            if not all(map(math.isfinite, self.drive)):
                raise RuntimeError('执行器模型响应无效')
            self.height_peak = max(self.height_peak, -a[11])
            self.was_armed |= bool(flags & 1)
            # 由板时展开跨 micros() 回绕的单调时间，墙钟和原始板时另存，USB 粘包不抹平帧间距。
            self.last = (self.elapsed_us / 1000, round(wall_s, 6), tick, flags, flags & 1,
                         (flags >> 8) & 255, (flags >> 5) & 1, (flags >> 1) & 1, (flags >> 2) & 1,
                         (flags >> 4) & 1, *data[2:9], *map(math.degrees, data[9:12]), *data[12:16],
                         gate, extra & 1, (extra >> 1) & 1, (extra >> 2) & 1, age, count,
                         a[9], a[10], -a[11], *a[12:15], *map(math.degrees, a[15:18]),
                         *a[:9], *self.drive, *data[16:32], *detail)
            yield self.last
            for name, value, limit, unit in (('滚转', abs(a[15]), 1.22, '°'), ('俯仰', abs(a[16]), 1.22, '°'),
                                             ('高度', -a[11], 150., 'm'), ('水平距离', math.hypot(a[9], a[10]), 500., 'm')):
                if value > limit:
                    if unit == '°':
                        value, limit = math.degrees(value), math.degrees(limit)
                    raise RuntimeError(f'训练停止 · {name} {value:.2f}{unit} 超过 {limit:.2f}{unit}')

    def stats(self):
        return dict(mission_feedback=self.task_log,mission_complete=self.task_end is not None,frames=self.parser.frames, crc=self.parser.bad, gap_count=self.gaps,
                    max_gap_us=self.longest_us, sensor_frames=self.sensors.sent[:],
                    virtual_arm=self.was_armed, max_height_m=round(self.height_peak, 3))


def observation(row):
    """NED 场景使用同一时标的真值与机载估计。转速与舵角均来自模型状态。"""
    position = dict(p=[row[14], row[15], -row[16]], rpy=row[17:20])
    if len(row)>68:
        if int(row[93])&2:
            position['v']=[row[78],row[79],-row[80]]
        else:
            position=None  # 对准前不把占位零姿态用于真值误差统计
    return dict(t=row[0] / 1000, vehicle='coaxial', plant='dll',
                estimate=position,
                truth=dict(p=[row[30], row[31], -row[32]], v=row[33:36], rpy=row[36:39]),
                act=dict(motor1_pct=row[48], motor2_pct=row[49], roll_deg=row[50], pitch_deg=row[51]),
                pilot=dict(automatic=bool(len(row)>68 and int(row[93])&16), channels=row[52:68], gate=row[24], protocol=row[25], failsafe=row[26],
                           ch6=row[27], age_ms=row[28], count=row[29], armed=row[4], mode=row[5],
                           link=row[6], flags=row[3], imu_hz=row[21], gnss_age_s=row[20],
                           drop=row[23], commands=row[10:14]))


def usb_boards():
    """USB 转串口芯片只能作为候选。进入仿真仍须核对固件专用标识与上锁状态。"""
    from serial.tools.list_ports import comports
    return [{'port': p.device, 'serial': p.serial_number} for p in comports()
            if (p.vid, p.pid) == (0x1a86, 0x55d3) and p.serial_number]


def query(port, command, seconds=.18):
    port.write(command + b'\n')
    return read_for(port, seconds)


class OutputViolation(RuntimeError):
    """台架输出保护异常，必须立即中止。"""


def parse_mode(data):
    found = re.findall(rb'\[DBG\] RUNMODE v=1 ([^\r\n]+)', data)
    if len(found) != 1:
        raise RuntimeError('飞控未返回单镜像模式，拒绝继续')
    fields = found[0].decode('ascii').split()
    values = dict(field.split('=', 1) for field in fields)
    expected = {'mode','output','armed','failsafe','stream','rc','low','busy','consumed','fifo','hold','pwm_calls','ignition_high'}
    if (len(fields) != len(expected) or set(values) != expected or
            values['mode'] not in ('flight','auto','pilot') or
            any(v not in ('0','1') for k,v in values.items() if k not in ('mode','pwm_calls','ignition_high'))):
        raise RuntimeError('启动状态不完整或不兼容')
    result = {k:(v if k=='mode' else int(v)) for k,v in values.items()}
    if result['mode']!='flight' and any(result[k] for k in ('output','pwm_calls','ignition_high')):
        raise OutputViolation('台架的物理输出保护未通过，禁止注入')
    return result


def monitor_mode(port):
    """长 health 回包可能被其他日志打断，独立读取短状态行。仅重试查询，不重发动作。"""
    for _ in range(3):
        data = query(port, b'runmode', .12)
        try:
            return parse_mode(data)
        except OutputViolation:
            raise
        except (ValueError, RuntimeError):
            continue
    raise RuntimeError('未收到完整的台架模式回读，禁止继续')


def boot_reject(state, target=None):
    if not state['consumed']:
        return '备份寄存器未确认清除'
    if state['armed'] or state['failsafe']:
        return '已解锁或失控保护中'
    if state['stream'] or state['busy']:
        return '注入、日志录制或传输尚未结束'
    if not state['rc'] and not state['low'] and (state['mode'],target) in (('flight','auto'),('auto','flight')):
        return ''
    if not state['rc'] or not state['low']:
        return '请接通真实接收机，油门最低、CH5/6/8 低档保持 0.3 秒'
    return ''


def select_boot(device, serial, target, previous):
    """当前状态只读查询。显式选择时用短时票据申请一次复位，不能在超时后自动重发。

    复位后必须见到同一 USB 口的新启动日志和新的模式回读。仅重试读取，不重试复位。
    """
    from serial import Serial
    if target not in ('read','flight','auto','pilot') or dict(port=device, serial=serial) not in usb_boards():
        raise RuntimeError('请选择本机直连飞控的 USB 口')
    port=Serial(port=None,baudrate=4000000,timeout=0,write_timeout=.15)
    if sys.platform.startswith('linux'): port.exclusive=True
    port.port=device;port.dtr=port.rts=False;port.open()
    debug=False
    try:
        port.reset_input_buffer()
        for _ in range(2):
            query(port,b'\nDBG',.14)
            # 即使对端仍为旧镜像、没有 runmode 命令，也要退出已进入的调试会话。
            debug=True
            reply=query(port,b'runmode',.22)
            if b'[DBG] RUNMODE v=1 ' in reply:
                break
        state=parse_mode(reply)
        state['reason']=boot_reject(state, target)
        state['isolated_auto']=not state['rc'] and not boot_reject(state, 'auto' if state['mode']=='flight' else 'flight')
        if target=='read':
            return state
        if previous!=state['mode'] or target==previous:
            raise RuntimeError('当前模式已变化或与目标相同，请重新读取')
        if state['reason']:
            raise RuntimeError(state['reason'])
        isolated=not state['rc']
        ack=query(port,b'runmode prepare isolated-auto' if isolated else b'runmode prepare',.14)
        challenge=re.search(rb'\[DBG\] BOOT READY ([1-9][0-9]{0,9})\r?\n',ack)
        if not challenge:
            raise RuntimeError('飞控拒绝准备复位，请核对上锁、开关与日志状态')
        label=target.encode('ascii')
        port.write(b'runmode next '+label+b' '+challenge[1]+b'\n')
        debug=False
        boot=bytearray()
        until=time.monotonic()+22
        while time.monotonic()<until:
            boot.extend(read_for(port,.08))
            if b'BOOT DENIED' in boot:
                debug=True
                raise RuntimeError('飞控二次检查未通过，任务已取消')
            if b'System Setup Complete' in boot:
                break
        if not all(token in boot for token in (b'BOOT RESET '+label, b'[BOOT] runmode='+label,
                                               b'System Setup Complete',b'ICM-45686')):
            raise RuntimeError('没有确认新的启动身份，禁止自动重试复位。请重新读取当前模式')
        time.sleep(.55)
        query(port,b'\nDBG',.18)
        debug=True
        result=parse_mode(query(port,b'runmode',.20))
        if (result['mode']!=target or result['stream'] or result['armed'] or result['failsafe'] or
                not result['consumed'] or (target!='flight' and not result['fifo'])):
            raise RuntimeError('重启后的模式、上锁或一次性标记验证失败，请保持物理隔离')
        if isolated and target=='flight' and (not result['hold'] or result['output']):
            raise RuntimeError('未确认返回时的输出保护，保持断动力并检查飞控')
        result['reason']=boot_reject(result)
        result['isolated_auto']=not result['rc'] and not boot_reject(result,'auto' if target=='flight' else 'flight')
        return result
    finally:
        try:
            if debug:
                query(port,b'exit',.11)
        finally:
            port.close()


def open_pilot(device, serial, *, mode='pilot', monitor=False):
    from serial import Serial
    if dict(port=device, serial=serial) not in usb_boards():
        raise RuntimeError('USB 设备已变化，请重选直连飞控的 CH343')
    port = Serial(port=None, baudrate=4000000, timeout=0, write_timeout=.05)
    if sys.platform.startswith('linux'): port.exclusive=True
    port.port = device
    port.dtr = port.rts = False
    port.open()
    try:
        port.reset_input_buffer()
        query(port, b'\nDBG')
        health = query(port, b'health', .27)
        identity = MARKER if mode=='pilot' else AUTO_MARKER
        if not all(k in health for k in (identity, b'veh=CoaxialVTVL ', b'unlock=0 ', b'imu state=0 ')):
            # DBG 扫描只能从完整换行开始，遇残帧只重试只读身份查询，不重发进入命令。
            query(port, b'\nDBG', .2)
            health = query(port, b'health', .3)
        if not all(k in health for k in (identity, b'veh=CoaxialVTVL ', b'unlock=0 ', b'imu state=0 ')):
            raise RuntimeError('未确认共轴机型、上锁或传感器，请读取并切换启动模式')
        if monitor:
            state = monitor_mode(port)
            if (state['mode']!=mode or state['output'] or state['armed'] or state['failsafe'] or state['busy'] or state['stream'] or
                    not state['consumed'] or not state['fifo']):
                raise RuntimeError('台架模式、禁输出或回读状态不符，请检查后重新训练')
            command = b'hil ' + mode.encode('ascii') + b' monitor'
            expected = b'MONITOR_V1 ' + mode.encode('ascii')
        else:
            if mode!='pilot' or b'pilot_uart8_fifo=1' not in health:
                raise RuntimeError('专用训练镜像或 UART8 状态不符')
            command, expected = b'hil pilot', MARKER
        ack = query(port, command, .055)
        if b'HIL ON: ' + expected not in ack:
            ack += read_for(port, .14)
        if b'HIL ON: ' + expected not in ack:
            detail = '飞控拒绝进入训练' if b'HIL refused' in ack else '未收到飞控的训练回执'
            raise RuntimeError(detail + '，请确认内部导航、油门最低、CH5/6/8 低档')
        return port
    except BaseException:
        try:
            query(port, b'\nhil off\nexit', .1)
        finally:
            port.close()
        raise


def close_pilot(port, mode='pilot', *, monitor=False):
    """先停发传感器。退出丢包时等待板端独立超时，再用 health 交叉验证。"""
    try:
        result = query(port, b'\nhil off', .23)
        query(port, b'\nDBG', .12)
        health = query(port, b'health', .24)
        try:
            state = monitor_mode(port) if monitor else None
        finally:
            query(port, b'exit', .09)
        if (MARKER if mode=='pilot' else AUTO_MARKER) not in health or b'unlock=0 ' not in health:
            raise RuntimeError('未收到专用镜像上锁回读，请检查 USB 并保持动力断开')
        if monitor:
            if state['mode']!=mode or state['stream'] or state['armed'] or not state['consumed']:
                raise RuntimeError('未确认台架停止注入、输出禁用和上锁，请保持隔离')
        return ('auto' if b'HIL OFF (text' in result else 'pilot' if b'HIL OFF PILOT LOCKED' in result else
                'timeout' if b'HIL OFF SENSOR_TIMEOUT LOCKED' in result else 'locked')
    finally:
        port.close()


def emit(**event):
    print(json.dumps(event, separators=(',', ':'), allow_nan=False), flush=True)


class Recorder:
    """原频写 CSV，另取 50 Hz 画面。队列过载停止本轮，不能静默缺行或在闭环等待磁盘。"""
    def __init__(self, output, live, monitor=False):
        self.live = live
        self.monitor = monitor
        self.output = output
        self.partial = output.with_suffix('.part')
        self.items = queue.Queue(1200)
        self.error = None
        self.count = 0
        self.writer = threading.Thread(target=self._consume, daemon=True)
        self.writer.start()

    def enqueue(self, row):
        if self.error:
            raise RuntimeError(self.error)
        try:
            self.items.put_nowait(row)
        except queue.Full as e:
            raise RuntimeError('模拟记录积压，停止本轮以保护时序') from e

    def _consume(self):
        try:
            with self.partial.open('x', encoding='utf8', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(HEADER + (DETAIL if self.monitor else []))
                batch = []
                while (row := self.items.get()) is not None:
                    writer.writerow(row)
                    if self.live and self.monitor:
                        batch.append(row)
                        if len(batch)==4:
                            emit(type='samples', rows=batch, frame=observation(row))
                            batch=[]
                    elif self.live and self.count % 4 == 0:
                        emit(type='frame', frame=observation(row))
                    self.count += 1
                    if self.count % 200 == 0:
                        f.flush()
            if batch:
                emit(type='samples', rows=batch, frame=observation(batch[-1]))
            if self.count:
                self.partial.rename(self.output)
            else:
                self.partial.unlink()
        except Exception as e:
            self.error = f'写入或显示管道不可用，已保留临时记录 ({type(e).__name__})'

    def finish(self):
        if not self.error:
            self.items.put(None, timeout=2.)
        self.writer.join(3.)
        if self.writer.is_alive() or self.error:
            raise RuntimeError(self.error or '写入未完成，临时记录已保留')


def _fast_cpu():
    """异构 Linux 仅将当前注入线程留在一颗大核。记录和心跳线程已先启动，保持原调度。"""
    if not sys.platform.startswith('linux'):
        return None
    try:
        allowed = os.sched_getaffinity(0)
        speeds = {cpu: int(Path(f'/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq').read_text())
                  for cpu in allowed}
        if len(set(speeds.values())) > 1:
            os.sched_setaffinity(0, {max(allowed, key=lambda cpu:(speeds[cpu],cpu))})
            return allowed
    except (OSError, ValueError, AttributeError):
        pass
    return None


def drive(loop, port, log, stop, seconds, timing=None):
    """控制计算全部留在串口所在电脑，远端只看输出。发生长时间调度暂停时不补发过期数据。"""
    # Linux 的 pyserial 在写入成功后仍 select 等待下次可写。CH343/CDC ACM
    # 约 2 ms 才唤醒，慢于 1.25 ms 模型步长。使用现有非阻塞 fd，仍严格核对写入字节数。
    write = port.write
    if sys.platform.startswith('linux') and hasattr(port,'fileno'):
        fd = port.fileno()
        if not os.get_blocking(fd):
            def write(buf):
                try:
                    return os.write(fd,buf)
                except BlockingIOError as exc:
                    raise RuntimeError('USB 发送积压，已停止注入') from exc
    affinity = _fast_cpu()
    # 800 Hz 时步。大核上缩短睡眠，给调度唤醒留余量，不更改系统优先级。
    margin = .00065 if affinity else .00016
    start = time.perf_counter()
    i = 0
    t = worst = latest = 0.
    was_gc = gc.isenabled()
    gc.disable()
    try:
        while not stop.is_set() and not loop.complete:
            t = time.perf_counter() - start
            if seconds and t >= seconds:
                break
            lag = t - i * STEP
            if lag < 0:
                if lag < -margin - .00006:
                    time.sleep(-lag - margin)
                continue
            worst = max(worst, lag)
            if lag > .065:
                raise RuntimeError('电脑调度中断超过 65 ms，已停止仿真')
            n = port.in_waiting
            if n:
                for row in loop.read(port.read(n), t):
                    latest = t
                    log.enqueue(row)
            if t - latest > (.12 if loop.last else .25):
                raise RuntimeError('飞控反馈超时，已停止模拟传感器')
            chunk = loop.inject()
            if write(chunk) != len(chunk):
                raise RuntimeError('传感器数据未完整写入')
            i += 1
        return dict(max_lag_ms=round(worst * 1000, 3), batches=i, duration_s=round(t, 5))
    finally:
        if was_gc:
            gc.enable()
        if timing is not None:
            timing.update(max_lag_ms=round(worst*1000,3), fast_core=bool(affinity))
        if affinity:
            os.sched_setaffinity(0,affinity)


def run(args):
    if any(args.output.with_suffix(ext).exists() for ext in ('.csv', '.pilot.json', '.part')) or args.output.exists():
        raise RuntimeError('请为本次训练选择新记录文件')
    if not math.isfinite(args.seconds) or not 0 <= args.seconds <= 86400 or (not args.pipe and not args.seconds):
        raise ValueError('请指定合理的台架秒数')
    stop = threading.Event()
    if args.pipe:
        # 管道只接受存活符号和停止。SSH 无声断开、主程序异常退出也必须独立终止。
        deadline = [time.monotonic() + 8.]
        def guard():
            while not stop.wait(.25):
                if time.monotonic() > deadline[0]:
                    stop.set()
                    return
        def monitor():
            try:
                while os.read(sys.stdin.fileno(), 1) == b'.':
                    deadline[0] = time.monotonic() + 5.
            finally:
                stop.set()
        threading.Thread(target=monitor, daemon=True).start()
        threading.Thread(target=guard, daemon=True).start()
    loop = PilotLoop(args.plant, noisy=args.noisy, yaw=args.yaw_deg, seed=args.seed,
                     monitor=args.monitor, mode=args.mode, scenario=args.scenario)
    gc.collect()
    log = Recorder(args.output, args.pipe, args.monitor)
    marker = MARKER if args.mode=='pilot' else AUTO_MARKER
    stats = dict(marker=marker.decode(), source='serial1' if args.mode=='pilot' else 'serial8',
                 mode=args.mode, scenario=args.scenario, noisy=args.noisy, seed=args.seed,
                 yaw_deg=args.yaw_deg, locked=False, file=args.output.name, exit='not_started')
    try:
        if not stop.is_set():
            port = open_pilot(args.port, args.serial, mode=args.mode, monitor=args.monitor)
            try:
                emit(type='start', marker=marker.decode(), mode=args.mode)
                stats.update(drive(loop, port, log, stop, args.seconds, stats))
            finally:
                stats['exit'] = close_pilot(port, args.mode, monitor=args.monitor)
                stats['locked'] = True
    except Exception as e:
        stats['error'] = str(e) if isinstance(e, RuntimeError) else f'台架通信异常 ({type(e).__name__})'
    finally:
        try:
            log.finish()
        except Exception as e:
            stats['error'] = str(e)
        stats.update(loop.stats(), rows=log.count)
        if loop.last:
            stats.setdefault('duration_s', loop.last[1])
            stats.setdefault('batches', loop.sensors.i // 2)
        if not log.count:
            stats['file'] = None
        elif log.count != stats['frames'] or not args.output.is_file():
            stats['error'] = '写盘未完成，请检查训练记录'
            stats['file'] = None
        if stats['file']:
            with args.output.open('rb') as trace:
                stats['sha256'] = hashlib.file_digest(trace, 'sha256').hexdigest()
            stats['rx_drop'] = loop.last[23]
            stats['rc_frames'] = loop.last[29]
            with args.output.with_suffix('.pilot.json').open('x', encoding='utf8') as f:
                json.dump(stats, f, ensure_ascii=False, indent=2)
        emit(type='finish', **stats)
    return int('error' in stats)


def main(argv=None):
    if (sys.argv[1:] if argv is None else argv) == ['--devices']:
        emit(devices=usb_boards())
        return 0
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--boot', choices=['read','flight','auto','pilot'])
    ap.add_argument('--previous', choices=['flight','auto','pilot'])
    ap.add_argument('--plant', type=Path)
    ap.add_argument('--output', type=Path)
    ap.add_argument('--port', required=True)
    ap.add_argument('--serial', required=True)
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--yaw-deg', type=float, default=0)
    ap.add_argument('--seed', type=int, default=1230)
    ap.add_argument('--mode', choices=['pilot','auto'], default='pilot')
    ap.add_argument('--scenario', choices=['idle','hover','leg','curve'], default='idle')
    ap.add_argument('--monitor', action='store_true')
    ap.add_argument('--noisy', action='store_true')
    ap.add_argument('--pipe', action='store_true', help='LinkHub 子进程，随父进程管道关闭退出')
    try:
        args=ap.parse_args(argv)
        if args.boot:
            emit(type='boot', status=select_boot(args.port,args.serial,args.boot,args.previous))
            return 0
        if not args.plant or not args.output:
            ap.error('请指定模型和输出路径')
        return run(args)
    except Exception as e:
        emit(type='finish', error=str(e), locked=False)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
