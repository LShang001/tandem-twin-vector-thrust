"""@file pilot_bench.py
@module 真遥控无输出硬件在环
@brief 以 800 批/s 向 Serial8 只发传感器，200 Hz 飞控反馈驱动执行器和共轴 6DOF。
@details 唯一遥控源为飞控 Serial1。进程与渲染解耦，写盘和可视化不在传感器循环里等待。
@frame 存档 FRD，位置速度 NED，导出高度向上。@units s、µs、m、m/s、deg、%、µT
@ref MOD-002 `0、VER-014、PROTOCOL-001
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import gc
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import struct
import sys
import threading
import time

if __package__:
    from .mission_bench import Parser, Plant, Sensors, read_for
else:
    from mission_bench import Parser, Plant, Sensors, read_for

MARKER = b'COAX_PILOT_V2 SERIAL1_ONLY PWM_DISABLED IGNITION_LOW'
STATE = struct.Struct('<II13fI16HBBHI')
STEP = .00125
HEADER = ('t_ms,wall_s,board_us,flags,armed,flight_mode,rc_link,ekf_static,heading_ok,gnss_anchor,'
          'cmd1_pct,cmd2_pct,cmd3_pct,cmd4_pct,rel_n_m,rel_e_m,rel_h_m,roll_deg,pitch_deg,heading_deg,'
          'gnss_age_s,imu_hz,imu_gap_s,rx_drop,gate,rc_protocol,rc_failsafe,ch6_on,rc_age_ms,rc_frames,'
          'true_n_m,true_e_m,true_h_m,true_vn_ms,true_ve_ms,true_vd_ms,true_roll_deg,true_pitch_deg,'
          'true_yaw_deg,gyro_x_rps,gyro_y_rps,gyro_z_rps,fx,fy,fz,mag_x_ut,mag_y_ut,mag_z_ut,'
          'rotor1_pct,rotor2_pct,tvc_roll_deg,tvc_pitch_deg').split(',') + [f'rc{i}_us' for i in range(1, 17)]


class PilotLoop:
    """硬件和宿主共用的模型、传感器与字节解析。接口没有电脑给杆或解锁参数。"""
    def __init__(self, path, noisy=True, yaw=0., seed=1230):
        self.plant = Plant(Path(path), yaw)
        self.plant.dll.coax_pilot_pad.argtypes = []
        self.plant.dll.coax_pilot_pad.restype = None
        self.plant.dll.coax_pilot_pad()
        self.plant.dll.coax_actuators.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.plant.dll.coax_actuators.restype = None
        self.drive = (ctypes.c_float * 4)()
        self.sensors = Sensors(seed, noisy)
        self.parser = Parser(0x85, STATE)
        self.tick = None
        self.elapsed_us = self.longest_us = self.gaps = 0
        self.last = None
        self.height_peak = 0.
        self.was_armed = False

    def inject(self):
        return self.sensors.batch(self.plant, None)

    def read(self, chunk, wall_s):
        for data in self.parser.feed(chunk):
            tick, flags = data[:2]
            gate, extra, age, count = data[32:]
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
                         *a[:9], *self.drive, *data[16:32])
            yield self.last
            for name, value, limit, unit in (('滚转', abs(a[15]), 1.22, '°'), ('俯仰', abs(a[16]), 1.22, '°'),
                                             ('高度', -a[11], 150., 'm'), ('水平距离', math.hypot(a[9], a[10]), 500., 'm')):
                if value > limit:
                    if unit == '°':
                        value, limit = math.degrees(value), math.degrees(limit)
                    raise RuntimeError(f'训练停止 · {name} {value:.2f}{unit} 超过 {limit:.2f}{unit}')

    def stats(self):
        return dict(frames=self.parser.frames, crc=self.parser.bad, gap_count=self.gaps,
                    max_gap_us=self.longest_us, sensor_frames=self.sensors.sent[:],
                    virtual_arm=self.was_armed, max_height_m=round(self.height_peak, 3))


def observation(row):
    """NED 场景使用同一时标的真值与机载估计。转速与舵角均来自模型状态。"""
    return dict(t=row[0] / 1000, vehicle='coaxial', plant='dll',
                estimate=dict(p=[row[14], row[15], -row[16]], rpy=row[17:20]),
                truth=dict(p=[row[30], row[31], -row[32]], v=row[33:36], rpy=row[36:39]),
                act=dict(motor1_pct=row[48], motor2_pct=row[49], roll_deg=row[50], pitch_deg=row[51]),
                pilot=dict(channels=row[52:68], gate=row[24], protocol=row[25], failsafe=row[26],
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


def open_pilot(device, serial):
    from serial import Serial
    if dict(port=device, serial=serial) not in usb_boards():
        raise RuntimeError('USB 设备已变化，请重选直连飞控的 CH343')
    port = Serial(port=None, baudrate=4000000, timeout=0, write_timeout=.05)
    port.port = device
    port.dtr = port.rts = False
    port.open()
    try:
        port.reset_input_buffer()
        query(port, b'\nDBG')
        health = query(port, b'health', .27)
        if MARKER not in health:
            # DBG 扫描只能从完整换行开始，遇残帧只重试只读身份查询，不重发进入命令。
            query(port, b'\nDBG', .2)
            health = query(port, b'health', .3)
        if not all(k in health for k in (MARKER, b'veh=CoaxialVTVL ', b'unlock=0 ', b'imu state=0 ',
                                         b'pilot_uart8_fifo=1')):
            raise RuntimeError('未确认真遥控训练镜像、上锁和 IMU 正常，已拒绝注入')
        # 不让主机选择协议、切换模式或发送任何通道。进入时由固件二次检查实际开关。
        ack = query(port, b'hil pilot', .055)
        if b'HIL ON: ' + MARKER not in ack:
            ack += read_for(port, .14)
        if b'HIL ON: ' + MARKER not in ack:
            detail = '飞控拒绝进入训练' if b'HIL refused' in ack else '未收到飞控的训练回执'
            raise RuntimeError(detail + '，请确认内部导航、油门最低、CH5/6/8 低档')
        return port
    except BaseException:
        try:
            query(port, b'\nhil off\nexit', .1)
        finally:
            port.close()
        raise


def close_pilot(port):
    """先停发传感器。退出丢包时等待板端独立超时，再用 health 交叉验证。"""
    try:
        result = query(port, b'\nhil off', .23)
        query(port, b'\nDBG', .12)
        health = query(port, b'health', .24)
        query(port, b'exit', .09)
        if MARKER not in health or b'unlock=0 ' not in health:
            raise RuntimeError('未收到专用镜像上锁回读，请检查 USB 并保持动力断开')
        return ('pilot' if b'HIL OFF PILOT LOCKED' in result else
                'timeout' if b'HIL OFF SENSOR_TIMEOUT LOCKED' in result else 'locked')
    finally:
        port.close()


def emit(**event):
    print(json.dumps(event, separators=(',', ':'), allow_nan=False), flush=True)


class Recorder:
    """原频写 CSV，另取 50 Hz 画面。队列过载停止本轮，不能静默缺行或在闭环等待磁盘。"""
    def __init__(self, output, live):
        self.live = live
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
                writer.writerow(HEADER)
                while (row := self.items.get()) is not None:
                    writer.writerow(row)
                    if self.live and self.count % 4 == 0:
                        emit(type='frame', frame=observation(row))
                    self.count += 1
                    if self.count % 200 == 0:
                        f.flush()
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


def drive(loop, port, log, stop, seconds):
    """控制计算全部留在串口所在电脑，远端只看输出。发生长时间调度暂停时不补发过期数据。"""
    start = time.perf_counter()
    i = 0
    t = worst = latest = 0.
    was_gc = gc.isenabled()
    gc.disable()
    try:
        while not stop.is_set():
            t = time.perf_counter() - start
            if seconds and t >= seconds:
                break
            lag = t - i * STEP
            if lag < 0:
                if lag < -.00022:
                    time.sleep(-lag - .00016)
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
            if port.write(chunk) != len(chunk):
                raise RuntimeError('传感器数据未完整写入')
            i += 1
        return dict(max_lag_ms=round(worst * 1000, 3), batches=i, duration_s=round(t, 5))
    finally:
        if was_gc:
            gc.enable()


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
    loop = PilotLoop(args.plant, noisy=args.noisy, yaw=args.yaw_deg, seed=args.seed)
    gc.collect()
    log = Recorder(args.output, args.pipe)
    stats = dict(marker=MARKER.decode(), source='serial1', noisy=args.noisy, seed=args.seed,
                 yaw_deg=args.yaw_deg, locked=False, file=args.output.name, exit='not_started')
    try:
        if not stop.is_set():
            port = open_pilot(args.port, args.serial)
            try:
                emit(type='start', marker=MARKER.decode())
                stats.update(drive(loop, port, log, stop, args.seconds))
            finally:
                stats['exit'] = close_pilot(port)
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
    ap.add_argument('--plant', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--port', required=True)
    ap.add_argument('--serial', required=True)
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--yaw-deg', type=float, default=0)
    ap.add_argument('--seed', type=int, default=1230)
    ap.add_argument('--noisy', action='store_true')
    ap.add_argument('--pipe', action='store_true', help='LinkHub 子进程，随父进程管道关闭退出')
    try:
        return run(ap.parse_args(argv))
    except Exception as e:
        emit(type='finish', error=str(e), locked=False)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
