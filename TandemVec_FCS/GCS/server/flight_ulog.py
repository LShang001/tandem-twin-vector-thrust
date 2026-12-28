"""@file flight_ulog.py
@module GCS/板载飞行日志
@brief 流式导出 ULog v1，LinkHub 使用 PX4 pyulog 读取标准文件。
@details 每个 I 帧对应一条完整样本。仅在有原始 PWM 的架次发布 actuator_outputs。
@ref MOD-002 §0（姿态、速度和角速度约定）
@see https://docs.px4.io/main/en/dev_log/ulog_file_format.html
@see https://github.com/PX4/PX4-Autopilot/blob/main/msg/ActuatorOutputs.msg
@frame 固件存档系 {A}，导航北、东、升，见 MOD-002 §0
@units timestamp 为设备启动后 µs，源分辨率 ms。PWM 命令 µs。
"""
from __future__ import annotations

import math
from pathlib import Path
import struct

PORTS = (1, 2, 3, 4, 7)
FLIGHT = 'unignc_flight'


def write_ulog(stream, columns, samples, report):
    """写小端定义、订阅和数据。结束帧读完再回填完整性与实际行数。"""
    def message(kind, data):
        stream.write(struct.pack('<Hc', len(data), kind) + data)

    def info(key, value):
        name = key.encode('ascii')
        message(b'I', bytes([len(name)]) + name + value)

    def text(key, value):
        info(f'char[{len(value)}] {key}', value.encode('ascii'))

    stream.write(b'ULog\x01\x12\x35\x01' + struct.pack('<Q', report['start_ms'] * 1000))
    message(b'B', bytes(40))
    text('sys_name', 'UniGNC')
    info('uint32_t unignc_flight_id', struct.pack('<I', report['flight']))
    info('uint32_t unignc_rows', bytes(4))
    row_pos = stream.tell() - 4
    info('uint8_t unignc_complete', bytes(1))
    complete_pos = stream.tell() - 1
    fields = ''.join(f'float {name};' for name in columns)
    message(b'F', f'{FLIGHT}:uint64_t timestamp;uint16_t seq;{fields}'.encode('ascii'))
    pwm = []
    if report['raw_pwm']:
        pwm = [columns.index(f'pwm{i}_us') for i in PORTS]
        text('unignc_pwm_ports', ','.join(map(str, PORTS)))
        message(b'F', b'actuator_outputs:uint64_t timestamp;uint32_t noutputs;float[16] output;')
    message(b'A', struct.pack('<BH', 0, 0) + FLIGHT.encode('ascii'))
    if pwm:
        message(b'A', struct.pack('<BH', 0, 1) + b'actuator_outputs')
    pack_sample = struct.Struct(f'<HQH{len(columns)}f').pack
    padding = [math.nan] * (16 - len(pwm))
    for seq, _, extended, values in samples:
        stamp = extended * 1000
        message(b'D', pack_sample(0, stamp, seq, *values))
        if pwm:
            message(b'D', struct.pack('<HQI16f', 1, stamp, len(pwm),
                                     *(values[i] for i in pwm), *padding))
    if not report['rows']:
        raise ValueError('no flight samples')
    stream.seek(row_pos)
    stream.write(struct.pack('<I', report['rows']))
    stream.seek(complete_pos)
    stream.write(bytes([report['complete']]))
    stream.seek(0, 2)


class ULogReplaySource:
    """按原始时标回放 UniGNC 的完整样本，也接受 PX4 常用主题的主实例。"""
    def __init__(self, path):
        self.path = str(path)
        self._index = self._total = 0
        self._rows = None
        self.complete = None

    def open(self):
        import heapq
        from pyulog import ULog
        from pyulog.px4 import PX4ULog

        topics = [FLIGHT, 'vehicle_attitude', 'vehicle_angular_velocity',
                  'vehicle_local_position', 'battery_status', 'actuator_outputs']
        log = ULog(self.path, message_name_filter_list=topics)
        if log.file_corruption:
            raise ValueError('ULog 文件损坏')
        datasets = {d.name: d.data for d in log.data_list if d.multi_id == 0}
        if FLIGHT in datasets:
            data = datasets[FLIGHT]
            self.complete = log.msg_info_dict.get('unignc_complete')
            total = len(data['timestamp'])
            if total != log.msg_info_dict.get('unignc_rows', total):
                raise ValueError('ULog 样本数与声明不符')
            if 'unignc_pwm_ports' in log.msg_info_dict and (
                    'actuator_outputs' not in datasets or
                    len(datasets['actuator_outputs']['timestamp']) != total):
                raise ValueError('ULog 输出记录不完整')
            # 设备时钟以整数 timestamp 为准。旧日志里的控制量保持原名，不换算 PWM。
            data = {k: v for k, v in data.items() if k != 't_ms'}
            if 'armed' in data:
                data['unlocked'] = data['armed']
            if 'rc_throttle' in data:
                data['rc3'] = data['rc_throttle']
            sources = [data]
        else:
            self.multi_topic = True
            if 'vehicle_attitude' in datasets:
                PX4ULog(log).add_roll_pitch_yaw()
            sources = list(_px4_sources(datasets))
        self._total = sum(len(data['timestamp']) for data in sources)
        if not self._total:
            raise ValueError('未找到可回放的 UniGNC 或 PX4 主题')
        self._rows = heapq.merge(*(_rows(data) for data in sources), key=lambda r: r['t_ms'])

    def next_row(self):
        row = next(self._rows, None)
        if row is not None:
            self._index += 1
        return row

    def progress(self):
        return dict(file=Path(self.path).name, index=self._index, total=self._total,
                    pct=round(100 * self._index / max(1, self._total), 1), complete=self.complete)

    def close(self):
        self._rows = None


def _rows(data):
    fields = [(name, values) for name, values in data.items() if name != 'timestamp']
    for i, stamp in enumerate(data['timestamp']):
        row = {'t_ms': int(stamp) / 1000}
        for name, values in fields:
            value = float(values[i])
            if math.isfinite(value):
                row[name] = value
        yield row


def _px4_sources(datasets):
    """PX4 原生文件按主题分别保留采样率。外部输出单位由原设备定义。"""
    import numpy as np
    mappings = {
        'vehicle_attitude': {'roll': 'roll_deg', 'pitch': 'pitch_deg', 'yaw': 'heading_deg'},
        'vehicle_angular_velocity': {f'xyz[{i}]': f'gyro_{axis}_dps' for i, axis in enumerate('xyz')},
        'vehicle_local_position': {'x': 'rel_n_m', 'y': 'rel_e_m', 'z': 'rel_h_m',
                                   'vx': 'vel_n_ms', 'vy': 'vel_e_ms', 'vz': 'vel_up_ms'},
        'battery_status': {'voltage_v': 'bat_voltage_v', 'current_a': 'bat_current_a'},
        'actuator_outputs': {f'output[{i}]': f'output{i+1}_raw' for i in range(16)},
    }
    for topic, fields in mappings.items():
        data = datasets.get(topic)
        if not data:
            continue
        result = {'timestamp': data['timestamp']}
        for i, (src, dest) in enumerate(fields.items()):
            if src not in data:
                continue
            values = data[src]
            if topic in ('vehicle_attitude', 'vehicle_angular_velocity'):
                values = np.rad2deg(values)
            elif src in ('z', 'vz'):
                values = -values
            elif topic == 'actuator_outputs' and 'noutputs' in data:
                values = np.where(data['noutputs'] > i, values, np.nan)
            result[dest] = values
        if len(result) > 1:
            yield result
