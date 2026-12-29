"""@file mission.py
@module LinkHub/本机飞行任务
@brief 交互共轴 SIL 和串口复用同一套任务载荷及确认逻辑，拒绝陈旧的窗口或串口。
@details 服务没有后台续租线程，只有前台本机操作者的逐次请求才可推进任务或手动位移。
@frame NED 的 D 取反，授权点局部北东上
@units m、s、ms
@ref PROTOCOL-001
"""
from __future__ import annotations

import binascii
import struct
import queue
import secrets
import subprocess
import threading
import time

import anocom
from . import twin_sil
from .mission_plan import encode_plan

OPS = ('query', 'start', 'beat', 'pause', 'resume', 'stop', 'jog')
FAILURES = ('', '任务载荷不合法', '指令已过期，请检查授权和链路延迟', '当前阶段不接受此操作',
            '飞控拒绝航段，请检查高度、禁入区和当前位置', '尚未停稳')


class Console:
    """独立子进程中的真实共轴控制、导航、传感器和六自由度模型，固定入口，不转交外部命令行。"""
    def __init__(self, seed=1):
        path = twin_sil._program('coaxial')
        if not path:
            raise RuntimeError('共轴 SIL 不可用或源码已更新，请重建桌面包或执行 build_twin_sil.sh')
        self.process = subprocess.Popen([
            str(path), '--real-nav', '--ekf', '--profile', 'mag_clean', '--seed', str(seed),
            '--seconds', '960', '--alt', '10', '--wind-force', '0', '--pos-hold', '--pos-hold-at', '20',
            '--heading-aid-mode', '0', '--coax-plant-model', 'rigorous', '--mission-console'],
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
        if not reply or len(reply) != 5:
            raise RuntimeError('仿真已结束或程序与任务版本不匹配')
        if self.last is None:
            self.last = time.perf_counter()
        data = anocom.mission_reply(bytes.fromhex(reply[1].decode('ascii')))
        if data:
            data['truth'] = [float(v) for v in reply[2:]]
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


def serial_exchange(link, port, payload, op, seq):
    """复用 LinkCore 唯一读取线程，只认本帧的命令与回显序号。"""
    def matches(p):
        r = anocom.mission_reply(p)
        return r.get('op') == op and r.get('echo') == seq

    with link._serial_write_lock:
        if (port is None or link._ser is not port or not port.is_open or not link.running or
                link.protocol not in ('anocom','mavlink') or link._mode != 'telemetry' or link._board_port or
                link._replay is not None or 'monitor' not in link.modules):
            raise RuntimeError('需要同一条已连接的 UART6 实时链路，退出回放、调试和板载读取后重试')
        if link.protocol=='mavlink':
            from .mission_transport import control
            return control(link,payload,matches)
        frame = link.request(anocom.encode_frame(anocom.FUNC_MISSION, payload),
                             anocom.FUNC_MISSION_STATUS, timeout=.23, match=matches)
        if not frame:
            raise RuntimeError('未收到 F7 确认，已停止续租。请核实 UART6、实验固件与飞手接管状态')
        return anocom.mission_reply(frame.payload)


class Workstation:
    """单操作者、单通道、单笔在途。句柄与飞控授权号分离，连接改变后不能复用。"""
    def __init__(self):
        # 同一时刻只允许一个业务请求。回收计时器只持状态锁，短暂重排定时器不代表飞控在忙。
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
                self.console = Console()
            elif not link or data != {'confirm': 'UART6'}:
                raise ValueError('实机通道需在本机单独确认')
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
        if action == 'stick':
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
        elif action == 'jog':
            if type(data) is not int or not 0 <= data <= 6:
                raise ValueError('请选择有效方向')
            body = bytes([data])
        elif data is not None:
            raise ValueError('该命令不接受参数')
        if action=='start' and len(body)>112:
            crc=binascii.crc_hqx(body,0xffff)
            for offset in range(0,len(body),96):
                r=self._send(link,8,struct.pack('<HHH',len(body),offset,crc)+body[offset:offset+96])
                if r['state']['phase']!=1 or r['state']['result']:
                    return r
            return self._send(link,9,struct.pack('<H',crc))
        return self._send(link,op,body)

    def _send(self,link,op,body):
        prev = self.state
        if op and not prev.get('key'):
            raise RuntimeError('等待飞手重新授权')
        if op and not self.console and time.monotonic() - self.last > .4:
            self.close()
            raise RuntimeError('状态过期，已停止续租，请飞手接管')
        self.seq += 1
        payload = anocom.mission_payload(op, prev.get('key', 0), self.seq, prev.get('stamp', 0), body)
        try:
            current = (self.console.exchange(payload) if self.console else
                       serial_exchange(link, self.port, payload, op, self.seq))
            if current.get('echo') != self.seq or current.get('op') != op:
                raise RuntimeError('回执与本次请求不一致')
            if not op and current['phase'] in (2, 3, 4, 5) and not prev.get('key'):
                raise RuntimeError('飞控已有任务，请飞手先行接管')
            if op and current['phase'] in (1, 2, 3, 4, 5) and current['key'] != prev['key']:
                raise RuntimeError('授权已变更，禁止自动接续')
            if op and not current['result'] and current['seq'] != self.seq:
                raise RuntimeError('飞控未确认本次指令序号')
        except Exception:
            self.close()
            raise
        self.last, self.state = time.monotonic(), current
        info = {k: v for k, v in current.items() if k not in ('key', 'seq', 'echo')}
        return dict(ok=True, sid=self.sid, simulated=bool(self.console), state=info,
                    rejection=FAILURES[current['result']] if current['phase'] not in (6, 7) else '')
