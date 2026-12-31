"""@file mission.py
@module LinkHub/本机飞行任务
@brief 交互共轴 SIL 和串口复用同一套任务载荷及确认逻辑，拒绝陈旧的窗口或串口。
@details 服务没有后台续租线程，只有前台本机操作者的逐次请求才可推进任务或手动位移。
@frame NED 的 D 取反，授权点局部北东上
@units m、s、ms
@ref PROTOCOL-001
"""
from __future__ import annotations

import math
import binascii
import struct
import queue
import secrets
import subprocess
import threading
import time

import anocom
from . import twin_sil
from .mission_plan import encode_plan, encode_return
from .mission_transport import ReplyTimeout

OPS = ('query', 'start', 'beat', 'pause', 'resume', 'stop', 'body_jog')
FAILURES = ('', '任务载荷不合法', '指令已过期，请检查授权和链路延迟', '当前阶段不接受此操作',
            '飞控拒绝航段，请检查高度、禁入区和当前位置', '尚未停稳', '本次地面解锁没有可信起飞点，禁止返航',
            '起飞点超出授权悬停点 30 m 范围', '返航净空或时间不足，原任务状态保持')


class Console:
    """独立子进程中的真实共轴控制、导航、传感器和六自由度模型，固定入口，不转交外部命令行。"""
    def __init__(self, seed=1, *, yaw_deg=0):
        if type(yaw_deg) not in (float,int) or not -360 <= yaw_deg <= 360:
            raise ValueError('仿真初始航向超限')
        path = twin_sil._program('coaxial')
        if not path:
            raise RuntimeError('共轴 SIL 不可用或源码已更新，请重建桌面包或执行 build_twin_sil.sh')
        self.process = subprocess.Popen([
            str(path), '--real-nav', '--ekf', '--profile', 'mag_clean', '--seed', str(seed),
            '--seconds', '960', '--alt', '10', '--wind-force', '0', '--pos-hold', '--pos-hold-at', '20',
            '--heading-aid-mode', '0', '--coax-plant-model', 'rigorous', '--initial-yaw-deg', str(yaw_deg), '--mission-console'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        self.replies = queue.Queue()
        self.last = None
        self.reader = threading.Thread(target=self._read, name='mission-sil', daemon=True)
        self.reader.start()

    def _read(self):
        try:
            for line in self.process.stdout:
                if line.startswith(b'MS '):
                    self.replies.put(line.split())
        finally:
            self.replies.put(None)

    def exchange(self, payload, ticks=None):
        now = time.perf_counter()
        if ticks is None:
            # 取实际流逝时间，累积小数拍。切后台回来至少让固件看到超时，严禁把旧心跳抢先送入。
            if self.last is None:
                ticks = 1
            else:
                ticks = max(1, min(200, round((now - self.last) * 200)))
                self.last += ticks / 200
        self.process.stdin.write(f'{ticks} {payload.hex()}\n'.encode('ascii'))
        self.process.stdin.flush()
        try:
            reply = self.replies.get(timeout=5 if self.last is None else 1)
        except queue.Empty as exc:
            raise RuntimeError('共轴仿真响应超时') from exc
        if not reply or len(reply) != (8 if payload[0] >= 2 else 5):
            raise RuntimeError('仿真已结束或程序与任务版本不匹配')
        if self.last is None:
            self.last = time.perf_counter()
        data = anocom.mission_reply(bytes.fromhex(reply[1].decode('ascii')))
        if data:
            data['truth'] = [float(v) for v in reply[2:5]]
            if len(reply) == 8:
                data['truth_launch'] = [float(v) for v in reply[5:]]
        return data

    def close(self):
        try:
            self.process.stdin.close()
            self.process.wait(timeout=.6)
        except (OSError, subprocess.TimeoutExpired):
            self.process.kill()
            self.process.wait(timeout=2)
        self.reader.join(timeout=1)
        self.process.stdout.close()


def _exchange_once(link, port, payload, op, seq, timeout):
    """复用 LinkCore 唯一读取线程，只认本帧的命令与回显序号。

    串口写锁只用于核对链路与原子写帧，不在整段回执等待期间持有：
    虚拟摇杆/心跳与参数读写并发时，回执由 _waiters 按 op+seq（任务）和参数 ID（参数）各自匹配，
    实现单串口上的全双工并发，避免参数操作拖垮摇杆心跳。
    """
    def matches(p):
        r = anocom.mission_reply(p)
        return r.get('op') == op and r.get('echo') == seq

    with link._serial_write_lock:
        if (port is None or link._ser is not port or not port.is_open or not link.running or
                link.protocol not in ('anocom','mavlink') or link._mode != 'telemetry' or link._board_port or
                link._replay is not None or 'monitor' not in link.modules):
            raise RuntimeError('需要同一条已连接的实时链路，退出回放、调试和板载读取后重试')
    # 释放串口写锁后再发帧并等待回执，避免阻塞其他并发上行帧
    if link.protocol=='mavlink':
        from .mission_transport import control
        return control(link,payload,matches,timeout)
    frame = link.request(anocom.encode_frame(anocom.FUNC_MISSION, payload),
                         anocom.FUNC_MISSION_STATUS, timeout=timeout, match=matches)
    if not frame:
        raise ReplyTimeout('未收到 F7 确认，已停止续租。请核实串口、统一固件与飞手接管状态')
    return anocom.mission_reply(frame.payload)


def serial_exchange(link, port, payload, op, seq):
    """只给 v2/v3 普通心跳有限冗余，保留原序号和飞控时标，不延长原有效期。"""
    if op != 2 or payload[:2] not in (b'\x02\x02',b'\x03\x02'):
        return _exchange_once(link, port, payload, op, seq, .23)
    sent = time.monotonic()
    # 三次共用原来的 230 ms 等待预算，错开电台发送相位。接收端对同一序号最多续租一次。
    for attempt, limit in enumerate((.065, .08, .085)):
        remaining = .23 - (time.monotonic() - sent)
        if remaining < .025:
            break
        try:
            current = _exchange_once(link, port, payload, op, seq, min(limit, remaining))
        except ReplyTimeout:
            continue
        if attempt:
            if current.get('result') and current.get('phase') in (2,3,4):
                raise ReplyTimeout('重复心跳需要核实板端已接收的序号')
            current['heartbeat_repeat'] = attempt
        return current
    raise ReplyTimeout('未收到心跳回执，需只读核实')


def check_anchor(link, anchor, state):
    """地图作相对任务背景。实机需验证地图原点与本次授权悬停点一致，禁止静默搬移航线。"""
    ages=[link.func_age_ms(code) for code in (48,5)]
    if any(a is None or not 0<=a<800 for a in ages) or link._replay is not None:
        raise ValueError('缺少新鲜 GNSS 和高度，地图任务被拒绝')
    with link._lock:
        gps,alt=link._latest.get(48,{}),link._latest.get(5,{})
    if gps.get('gps_fix',0)<3 or not (gps.get('gps_lat') or gps.get('gps_lon')):
        raise ValueError('没有有效三维定位')
    pos=state.get('position',[])
    if len(pos)!=3 or any(v is None for v in pos):
        raise ValueError('飞控没有回传授权坐标')
    # @formula 北东距离使用 WGS84 子午圈及卯酉圈曲率半径。 @ref REF-120
    lat=math.radians(anchor['lat'])
    k=1-.00669437999014*math.sin(lat)**2
    radius=6378137/math.sqrt(k)
    n=math.radians(gps['gps_lat']-anchor['lat'])*radius*(1-.00669437999014)/k
    e=math.radians(gps['gps_lon']-anchor['lon'])*radius*math.cos(lat)
    if not (math.hypot(n-pos[0],e-pos[1])<=1 and abs(alt.get('alt_fu_m',math.inf)-anchor['alt']-pos[2])<=.5):
        raise ValueError('实测悬停点与地图原点相差超过 1 m 或高度差超过 0.5 m，拒绝下发')


def guidance_rate(position, target):
    """机载前向进度调节。只降低已核验参考的推进上限，姿态、路径和保护仍由飞控执行。"""
    if not all(isinstance(v,list) and len(v)==3 and all(type(x) in (float,int) and math.isfinite(x) for x in v)
               for v in (position,target)):
        raise RuntimeError('缺少有效三维回执，停止制导')
    # @formula 位置误差 0.30 m 内全速，至 1.30 m 线性降至 35%，板端仍可进一步降至零。
    # @ref FlightMission.h 时间伸缩，单位 m，控制量为整数百分比。
    return max(35, min(100,round(100-65*(math.dist(position,target)-.30))))


class Workstation:
    """单操作者、单通道、单笔在途。句柄与飞控授权号分离，连接改变后不能复用。"""
    def __init__(self):
        # 同一时刻只允许一个业务请求。回收计时器只持状态锁，短暂重排定时器不代表飞控在忙。
        self.guided = False
        self.commands = threading.Lock()
        self.lock = threading.RLock()
        self.sid = None
        self.timer = None
        self.console = None
        self.port = None
        self.last = 0.
        self.state = {}

    def _expire(self):
        with self.lock:
            if self.sid:
                remaining = 8 - (time.monotonic() - self.last)
                if remaining > 0:
                    self._schedule(remaining)
                else:
                    self.close()

    def _schedule(self, delay):
        self.timer = threading.Timer(delay, self._expire)
        self.timer.daemon = True
        self.timer.start()

    def close(self):
        with self.lock:
            self.guided = False
            self.sid = self.port = None
            self.state = {}
            if self.timer:
                self.timer.cancel()
                self.timer = None
            if self.console:
                self.console.close()
                self.console = None

    def request(self, link, action, sid='', data=None):
        if not self.commands.acquire(blocking=False):
            raise RuntimeError('上一条指令尚未确认，请勿并发操作')
        try:
            with self.lock:
                return self._request_locked(link, action, sid, data)
        finally:
            self.commands.release()

    def _request_locked(self, link, action, sid, data):
        if action in ('simulate', 'connect'):
            if self.sid:
                raise RuntimeError('已有窗口占用任务控制，请关闭该会话或等待空闲释放')
            if action == 'simulate':
                if data is not None and (type(data) is not dict or set(data) != {'yaw_deg'}):
                    raise ValueError('只允许指定仿真初始航向')
                self.console = Console(yaw_deg=(data or {}).get('yaw_deg',0))
            elif not link or data != {'confirm': 'UART8' if getattr(link,'gateway',False) is True else 'UART6'}:
                raise ValueError('实机通道需按当前链路重新确认')
            else:
                self.port = link._ser
            self.sid = secrets.token_hex(16)
            self.seq = secrets.randbelow(1 << 26) + 1
            self._schedule(8)
            action, data = 'query', None
        elif not self.sid or sid != self.sid:
            raise RuntimeError('控制会话已释放，请重新接入')
        if action == 'close':
            self.close()
            return {'ok': True}
        if action == 'return':
            if type(data) is not dict or set(data) != {'zones'}:
                raise ValueError('返航只接受禁入区，目标由飞控记录的起飞点确定')
            if self.state.get('version') not in (2,3) or self.state.get('home_status') != 1:
                raise ValueError('飞控没有可用的起飞点或不支持返航')
            if self.state.get('rtl') in (2, 3) or self.state['phase'] not in (1, 2, 3, 4, 5):
                raise ValueError('当前状态不能再次返航')
            # 已启动的航线始终沿用板内冻结的禁区。单独返航带上编辑器中的禁区。
            zones = data['zones']
            if self.state['phase'] in (2, 3, 4) and zones != []:
                raise ValueError('任务中禁止替换已生效的禁区')
            return self._send(link, 10, encode_return(zones))
        if action in ('stick', 'jog'):
            raise ValueError('旧版手动坐标已停用，请刷新 LinkHub 页面并确认机头方向')
        if action in ('body_stick','body_jog') and (
                self.state.get('version') != 3 or self.state.get('heading_deg') is None):
            raise ValueError('需要支持机身方向的 v3 固件与有效航向')
        if action == 'body_stick':
            if (type(data) is not list or len(data)!=3 or any(type(x) is not int or abs(x)>1000 for x in data)
                    or data[0]**2+data[1]**2>1002000):
                raise ValueError('摇杆输入超出范围')
            return self._send(link,7,struct.pack('<hhh',*data))
        if action not in OPS:
            raise ValueError('不支持的任务操作')
        op = OPS.index(action)
        body = b''
        if action == 'start':
            body = encode_plan(data)
            if data.get('guided') and (self.state.get('version')!=3 or
                    (not self.console and not (getattr(link,'gateway',False) is True and link.protocol=='anocom'))):
                raise ValueError('反馈制导仅支持机载 UART8 直连和共轴仿真，需新版 v3 固件')
            if data.get('continuous') and self.state.get('version') != 3:
                raise ValueError('连续航线需要支持飞越的 v3 固件，拒绝降级为逐点停稳')
            if data.get('return_home'):
                if self.state.get('version') not in (2,3) or self.state.get('home_status') != 1:
                    raise ValueError('飞控没有可用的起飞点，禁止启动带返航的航线')
                op = 11
            if not self.console and 'anchor' in data:
                check_anchor(link,data['anchor'],self.state)
        elif action == 'body_jog':
            if type(data) is not int or not 0 <= data <= 6:
                raise ValueError('请选择有效方向')
            body = bytes([data])
        elif data is not None:
            raise ValueError('该命令不接受参数')
        if action=='beat' and self.guided and self.state.get('rtl',0)<2:
            body=bytes([guidance_rate(self.state.get('position'),self.state.get('target'))])
        if action=='start' and len(body)>112:
            crc=binascii.crc_hqx(body,0xffff)
            for offset in range(0,len(body),96):
                r=self._send(link,8,struct.pack('<HHH',len(body),offset,crc)+body[offset:offset+96])
                if r['state']['phase']!=1 or r['state']['result']:
                    return r
            response=self._send(link,12 if op == 11 else 9,struct.pack('<H',crc))
        else:
            response=self._send(link,op,body)
        if action=='start' and not response['rejection']:
            self.guided=bool(data.get('guided'))
        if self.guided and action=='beat' and body:
            response['state']['guidance_pct']=body[0]
        return response

    def _send(self,link,op,body):
        prev = self.state
        if op and not prev.get('key'):
            raise RuntimeError('等待飞手重新授权')
        if op and not self.console and time.monotonic() - self.last > .4:
            self.close()
            raise RuntimeError('状态过期，已停止续租，请飞手接管')
        self.seq += 1
        version = prev.get('version', 3)
        payload = anocom.mission_payload(op, prev.get('key', 0), self.seq, prev.get('stamp', 0), body, version=version)
        sent = time.monotonic()
        expected_reply = op
        accepted_seq = self.seq
        try:
            if self.console:
                current = self.console.exchange(payload)
            else:
                try:
                    current = serial_exchange(link, self.port, payload, op, self.seq)
                except ReplyTimeout as err:
                    # 仅首个只读查询允许探测 v1。普通心跳丢回执，另发一次不续租的同版本查询，
                    # 必须确认原序号已在同一授权下生效。运动、手动和停止指令永不重发。
                    reconcile = op==2 and version>=2 and prev.get('phase') in (2,3,4)
                    if not reconcile and (op or prev):
                        raise
                    expected_reply = 0
                    # 只读能力探测逐级回退，已连接会话绝不切换版本。普通航线可用旧版，机身手动只用 v3。
                    for candidate in ((version,) if reconcile else (2,1)):
                        self.seq += 1
                        version = candidate
                        query = anocom.mission_payload(0, 0, self.seq, 0, version=version)
                        try:
                            current = serial_exchange(link, self.port, query, 0, self.seq)
                            break
                        except ReplyTimeout:
                            if reconcile or candidate == 1:
                                raise
                    if reconcile:
                        if (not current or current.get('result') != 0 or current.get('seq') != accepted_seq or
                                current.get('key') != prev['key'] or current.get('phase') not in (2,3,4) or
                                time.monotonic()-sent >= .4 or (current['stamp']-prev['stamp'])%2**32 >= 700):
                            raise RuntimeError('未能核实原心跳，已停止续租，请飞手接管') from err
                        current['heartbeat_verified'] = True
            if not current or current.get('version', version) != version:
                raise RuntimeError('飞控任务回执版本不匹配')
            if current.get('echo') != self.seq or current.get('op') != expected_reply:
                raise RuntimeError('回执与本次请求不一致')
            if not op and current['phase'] in (2, 3, 4, 5) and not prev.get('key'):
                raise RuntimeError('飞控已有任务，请飞手先行接管')
            if op and current['phase'] in (1, 2, 3, 4, 5) and current['key'] != prev['key']:
                raise RuntimeError('授权已变更，禁止自动接续')
            if op==2 and current['result'] and current['phase'] not in (6,7):
                raise RuntimeError('飞控未接受心跳，已停止续租，请飞手接管')
            if op and not current['result'] and current['seq'] != accepted_seq:
                raise RuntimeError('飞控未确认本次指令序号')
        except Exception:
            self.close()
            raise
        self.last, self.state = time.monotonic(), current
        info = {k: v for k, v in current.items() if k not in ('key', 'seq', 'echo')}
        return dict(ok=True, sid=self.sid, simulated=bool(self.console), state=info,
                    rejection=FAILURES[current['result']] if current['phase'] not in (6, 7) else '')
