# -*- coding: utf-8 -*-
"""
datalog.py — 实时遥测记录（CSV）与回放数据源

@file    datalog.py
@module  GCS/数据记录与回放
@brief   把遥测快照写 CSV，并按行回放为快照（复用前端渲染管线）
@details 输入：main.py 的 g.snap（已解码、带单位后缀的字段）；处理：固定列顺序追加写、
         缺列填空；回放时逐行读 CSV 并按后端推送周期广播；
         输出：output/*.csv 与 replay 快照。
         不变量：RECORD_FIELDS 与列顺序保持一致（前端/工具按列名消费）。
@theory  N/A
@ref     COMM-001 §4（遥测 50Hz 推送）、GCS-001 §上位机（记录/回放页）
@frame   N/A
@units   列名自带单位后缀；t_ms 为 ms（相对记录起点的快照时间）
@note    回放与实时遥测共用同一 telemetry 消息结构，前端零分支

- CsvRecorder: 把遥测快照 dict 追加写 CSV（列固定，缺列填空；时间戳 t_ms）
- ReplaySource: 读 CSV 按行推送快照（供前端复用仪表渲染管线回放）
"""
import csv
import os
import time

# 记录列（AnoCom 可得字段全集；与黑匣子通道语义对齐，缺失字段填空）
RECORD_FIELDS = [
    't_ms', 'roll_deg', 'pitch_deg', 'heading_deg',
    'acc_x_ms2', 'acc_y_ms2', 'acc_z_ms2',
    'gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps',
    'vel_n_ms', 'vel_e_ms', 'vel_up_ms',
    'rel_n_m', 'rel_e_m', 'rel_h_m',
    'alt_bar_m', 'alt_fu_m', 'imu_rate_hz',
    'imu_prof_total_us', 'imu_prof_mag_us', 'imu_prof_madg_us',
    'imu_prof_pre_us', 'imu_prof_delta_us', 'imu_prof_spi_us', 'imu_ring_drop', 'link_seq', 'link_uptime_ms', 'ano_skip', 'ano_proto_drop', 'mav_skip', 'nav_gap_ms', 'isr_empty', 'imu_isr_empty',
    'flight_mode', 'unlocked',
    'ctrl_roll', 'ctrl_pitch', 'ctrl_thr_pct', 'ctrl_yaw',
    'ctrl_roll_dps2', 'ctrl_pitch_dps2', 'ctrl_yaw_dps2',
    'tvc_upper_deg', 'tvc_lower_deg', 'motor_front_pct', 'motor_rear_pct',
    'sat_df', 'sat_dt', 'sat_dw',
    'target_roll_deg', 'target_pitch_deg', 'target_yaw_rate_dps',
    'rc1', 'rc2', 'rc3', 'rc4', 'rc5', 'rc6', 'rc7', 'rc8',
    'p1_mpa', 'p2_mpa', 'bat_voltage_v',
    'gps_fix', 'gps_sats', 'gps_lat', 'gps_lon', 'gps_alt_m',
    # 尾部追加，保持既有列序。0x20 遥测量是 0.01%，与板载 PWM 脉宽分开。
    'bat_current_a', 'power_state', 'target_vx_ms', 'target_vy_ms', 'target_vz_ms',
    'rc9', 'rc10', 'qw', 'qx', 'qy', 'qz', 'mag_x_ut', 'mag_y_ut', 'mag_z_ut',
    'mag_norm_ut', 'temp_c', 'mag_sta', 'fusion_sta', 'shock', 'alt_sta',
    *[f'motor_pwm{i}' for i in range(1, 9)],
]


class CsvRecorder:
    """遥测 CSV 记录器：按 RECORD_FIELDS 固定列追加写，缺列填空。

    @brief  打开/关闭 CSV 文件并按快照写一行
    @param  path 输出 CSV 路径（output/ 下）
    @note   t_ms 为快照时间戳（ms），由调用方保证单调
    """
    def __init__(self, path, *, fields=None):
        self.fields = RECORD_FIELDS if fields is None else fields
        self.path = path
        self._f = None
        self._w = None

    @property
    def active(self):
        return self._f is not None

    def start(self, *, exclusive=False):
        if self._f:
            return
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self._f = open(self.path, 'x' if exclusive else 'w', newline='', encoding='utf-8')
        self._w = csv.DictWriter(self._f, fieldnames=self.fields,
                                 extrasaction='ignore', restval='')
        try:
            self._w.writeheader()
        except Exception:
            self.stop()
            raise

    def flush(self):
        if self._f:
            self._f.flush()

    def write(self, snap: dict):
        if not self._w:
            return
        # 经纬度保留协议的 1e-7 度分辨率，四位小数会把短距离运动量化成跳变。
        row = {k: f'{v:.7f}' if k in ('gps_lat', 'gps_lon') and isinstance(v, float)
               else _fmt(v) for k, v in snap.items()}
        self._w.writerow(row)

    def stop(self):
        if self._f:
            self._f.close()
            self._f = None
            self._w = None


def _fmt(v):
    if isinstance(v, bool):
        return '1' if v else '0'
    if isinstance(v, float):
        return f'{v:.4f}'
    return v


class TlogReplaySource:
    """MAVLink tlog 回放：与 ReplaySource 同接口（open/next_row/close）

    @details 为什么复用 MavlinkService：回放与实时必须走同一套字段映射，
             否则同一个 .tlog 回放出来的字段名会和实时链路不一致，图上就会出现
             "回放看得到、实时看不到"的诡异现象。
    @note  LinkHub 多主题回放只取当前消息写入的字段，保留低频通道的实际更新次数。
    """

    def __init__(self, path, *, sparse=False):
        self.multi_topic = sparse
        self.path = str(path)
        self._conn = None
        self._mav = None

    def open(self):
        # GCS 以包名导入，LinkHub 源码与桌面发行包也支持顶层模块入口。
        if __package__:
            from .mavlink_service import MavlinkService
        else:
            from mavlink_service import MavlinkService
        from pymavlink import mavutil

        if not os.path.isfile(self.path):
            raise ValueError('未找到遥测文件')
        self._mav = MavlinkService()
        self._conn = mavutil.mavlink_connection(self.path)

    def next_row(self):
        if self._conn is None or self._mav is None:
            return None
        while True:
            msg = self._conn.recv_match(blocking=False)
            if msg is None:
                return None
            if msg.get_type() == 'BAD_DATA':
                continue
            if self.multi_topic:
                if self._mav.active_sys and msg.get_srcSystem() != self._mav.active_sys:
                    continue
                self._mav.snap.clear()
            try:
                self._mav.feed_message(msg)
            except Exception:
                continue
            row = dict(self._mav.snap)
            if self.multi_topic:
                if 'yaw_deg' in row:
                    row.setdefault('heading_deg', row['yaw_deg'])
                if msg.get_type() == 'SYS_STATUS':
                    if msg.current_battery == -1:
                        row.pop('bat_current_a', None)
                    if msg.voltage_battery == 65535:
                        row.pop('bat_voltage_v', None)
                if msg.get_type() == 'SERVO_OUTPUT_RAW':
                    for i in range(1, 17):
                        value = getattr(msg, f'servo{i}_raw', None)
                        if value is not None and 0 < value < 65535:
                            row[f'pwm{msg.port * 8 + i}_us'] = value
            if row:
                ts = getattr(msg, '_timestamp', None)
                row['t_ms'] = ts * 1000.0 if ts is not None else time.time() * 1000.0
                return row

    def progress(self):
        """@brief 进度：tlog 是流式读取，没有可靠总行数，用文件读取位置估算
        @note  这里宁可给 0 也不编一个假百分比——进度条卡在 0 比给出错误进度好。
        """
        try:
            size = os.path.getsize(self.path)
            f = getattr(self._conn, 'f', None)
            pos = f.tell() if f is not None else 0
            pct = (pos / size * 100.0) if size else 0.0
            return {'index': pos, 'total': size, 'pct': round(min(100.0, pct), 1)}
        except Exception:
            return {'index': 0, 'total': 0, 'pct': 0.0}

    def close(self):
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None


def list_recordings(dir_path, extensions=('.csv',)):
    """列出记录目录下的日志（按修改时间倒序）"""
    if not os.path.isdir(dir_path):
        return []
    out = []
    for fn in sorted(os.listdir(dir_path)):
        if fn.lower().endswith(extensions):
            p = os.path.join(dir_path, fn)
            if not os.path.isfile(p):
                continue
            out.append({'name': fn, 'size': os.path.getsize(p),
                        'mtime': os.path.getmtime(p)})
    out.sort(key=lambda x: x['mtime'], reverse=True)
    return out


class ReplaySource:
    """CSV 回放：next_row() 逐行返回 dict（含 t_ms）"""

    def __init__(self, path, *, count_rows=True):
        self.count_rows = count_rows
        self.path = path
        self._f = None
        self._r = None
        self._t0 = None
        self._total = 0
        self._index = 0

    def open(self):
        self._f = open(self.path, 'r', newline='', encoding='utf-8-sig')
        # 预数总行数用于进度显示。大文件会有一点启动延迟（顺序读一遍），
        # 换来的是进度条能显示真实百分比而不是估算——对复盘场景值得。
        try:
            if self.count_rows:
                with open(self.path, 'r', encoding='utf-8', errors='ignore') as f:
                    self._total = max(0, sum(1 for _ in f) - 1)
        except Exception:
            self._total = 0
        self._index = 0
        self._r = csv.DictReader(self._f)
        self._t0 = None

    def next_row(self):
        row = next(self._r, None)
        if row is None:
            return None
        out = {}
        for k, v in row.items():
            if v is None or v == '':
                out[k] = None
            else:
                try:
                    out[k] = float(v)
                except ValueError:
                    out[k] = v
        if self._t0 is None and out.get('t_ms') is not None:
            self._t0 = out['t_ms']
        return out

    def close(self):
        if self._f:
            self._f.close()
            self._f = None
