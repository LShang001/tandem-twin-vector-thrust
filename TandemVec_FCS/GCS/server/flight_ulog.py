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
# 逐帧遥测使用独立主题，保留不同功能码各自的频率。记录端与回放端共享同一份定义。
TELEMETRY_FIELDS = {
    0x01: 'acc_x_ms2 acc_y_ms2 acc_z_ms2 gyro_x_dps gyro_y_dps gyro_z_dps shock',
    0x02: ('mag_x_ut mag_y_ut mag_z_ut mag_norm_ut temp_c mag_present mag_cal_valid '
           'mag_ref_valid mag_data_fresh mag_fused_recent mag_init_done mag_sta'),
    0x03: 'roll_deg pitch_deg heading_deg fusion_sta deta100_online',
    0x04: 'qw qx qy qz quat_fusion_sta',
    0x05: 'alt_bar_m alt_add_m alt_fu_m alt_sta',
    0x06: 'flight_mode unlocked mode_cid mode_cmd0 mode_cmd1',
    0x07: 'vel_n_ms vel_e_ms vel_up_ms',
    0x08: 'rel_n_m rel_e_m rel_h_m',
    0x0a: 'target_roll_deg target_pitch_deg target_yaw_rate_dps',
    0x0b: 'target_vx_ms target_vy_ms target_vz_ms',
    0x0d: 'bat_voltage_v bat_current_a p1_mpa p2_mpa power_state',
    0x20: ' '.join(f'output{i}_raw' for i in range(1, 9)),  # 单位为 0.01%，不是脉宽
    0x21: 'ctrl_roll ctrl_pitch ctrl_yaw ctrl_thr_pct ctrl_roll_dps2 ctrl_pitch_dps2 ctrl_yaw_dps2',
    0x30: ('gps_fix gps_sats gps_lon gps_lat gps_alt_m gps_vel_n gps_vel_e gps_vel_d '
           'gps_pdop gps_sacc gps_vacc'),
    0x40: ' '.join(f'rc{i}' for i in range(1, 11)),
    # 机型相关的 0xF1 保存原载荷，不给通用机型假定摆角或差速含义。
    0xf1: ' '.join(f'f1_byte{i}' for i in range(12)),
    0xf4: ('imu_rate_hz imu_prof_total_us imu_prof_mag_us imu_prof_madg_us imu_prof_pre_us '
           'imu_prof_delta_us imu_prof_spi_us imu_ring_drop imu_isr_empty'),
    0xf5: 'link_seq link_uptime_ms ano_skip ano_proto_drop mav_skip nav_gap_ms imu_ring_drop imu_isr_empty',
    0xe3: 'dev_id hw_ver sw_ver bl_ver pt_ver',
    0xf7: ('mission_phase mission_reason mission_index mission_count mission_result '
           'mission_position_n_m mission_position_e_m mission_position_up_m '
           'mission_target_n_m mission_target_e_m mission_target_up_m '
           'mission_home_status mission_rtl mission_rtl_step mission_rtl_count '
           'mission_home_distance mission_launch_alt mission_home_n_m mission_home_e_m mission_home_up_m '
           'mission_destination_n_m mission_destination_e_m mission_destination_up_m mission_heading_deg'),
}
TELEMETRY_TOPICS = tuple(f'linkhub_{code:02x}' for code in TELEMETRY_FIELDS)
# 0x86 是独立 USB 台架帧，不属于 AnoCom 解码器。每个 GNC 拍只有一条完整快照。
# 同一拍缺失的观测写 NaN，读回时按快照替换，不延用上一拍的定位或遥控。
HIL_TOPIC = 'linkhub_hil'
HIL_PROTOCOLS = ('hil-auto', 'hil-pilot')
HIL_FIELDS = (
    'hil_time_ms hil_board_us hil_flags hil_valid hil_gate hil_rx_drop hil_rc_frames hil_rc_age_ms '
    'hil_rc_link hil_failsafe hil_ekf_static hil_heading_ok hil_gnss_age_s hil_imu_gap_s '
    'hil_truth_n_m hil_truth_e_m hil_truth_h_m hil_truth_roll_deg hil_truth_pitch_deg hil_truth_yaw_deg '
    'hil_truth_vn_ms hil_truth_ve_ms hil_truth_vd_ms hil_rotor1_pct hil_rotor2_pct hil_roll_deg hil_pitch_deg '
    'hil_out1_pct hil_out2_pct hil_out3_pct hil_out4_pct '
    'acc_x_ms2 acc_y_ms2 acc_z_ms2 gyro_x_dps gyro_y_dps gyro_z_dps imu_rate_hz '
    'mag_x_ut mag_y_ut mag_z_ut mag_norm_ut mag_present mag_data_fresh '
    'roll_deg pitch_deg heading_deg alt_bar_m alt_fu_m flight_mode unlocked '
    'vel_n_ms vel_e_ms vel_up_ms rel_n_m rel_e_m rel_h_m '
    'target_roll_deg target_pitch_deg target_yaw_rate_dps target_vx_ms target_vy_ms target_vz_ms '
    'ctrl_roll ctrl_pitch ctrl_yaw ctrl_thr_pct ctrl_roll_dps2 ctrl_pitch_dps2 ctrl_yaw_dps2 '
    'bat_voltage_v bat_current_a power_state gps_fix gps_sats gps_lon gps_lat gps_alt_m gps_vel_n gps_vel_e gps_vel_d '
    + ' '.join(f'rc{i}' for i in range(1, 17))
).split()
REPLAY_TOPICS = TELEMETRY_TOPICS + (HIL_TOPIC, FLIGHT, 'vehicle_attitude', 'vehicle_angular_velocity',
                 'vehicle_local_position', 'battery_status', 'actuator_outputs')


class TelemetryULog:
    """地面接收 ULog v1。单调微秒时标与起录 UTC 分开，不能混用飞控启动时刻。"""

    def __init__(self, stream, protocol, start_us):
        self.stream = stream
        self.formats = {}
        stream.write(b'ULog\x01\x12\x35\x01' + struct.pack('<Q', 0))
        self._message(b'B', bytes(40))
        self._info('char[7] sys_name', b'LinkHub')
        self._info(f'char[{len(protocol)}] linkhub_protocol', protocol.encode('ascii'))
        self._info('uint64_t linkhub_utc_us', struct.pack('<Q', start_us))
        self.counters = (self._info('uint64_t linkhub_written', bytes(8)),
                         self._info('uint64_t linkhub_dropped', bytes(8)),
                         self._info('uint8_t linkhub_closed', bytes(1)))
        layouts = ([(0x86, HIL_TOPIC, HIL_FIELDS)] if protocol in HIL_PROTOCOLS else
                   [(c, topic, TELEMETRY_FIELDS[c].split()) for c, topic in zip(TELEMETRY_FIELDS, TELEMETRY_TOPICS)])
        if protocol in HIL_PROTOCOLS:
            self._info('char[8] linkhub_clock', b'board_us')
        for code, topic, keys in layouts:
            fields = ''.join(f'double {name};' for name in keys)
            self._message(b'F', f'{topic}:uint64_t timestamp;{fields}'.encode('ascii'))
            self.formats[code] = keys, struct.Struct(f'<HQ{len(keys)}d').pack
        for code, topic, _ in layouts:
            self._message(b'A', struct.pack('<BH', 0, code) + topic.encode('ascii'))

    def _message(self, kind, data):
        self.stream.write(struct.pack('<Hc', len(data), kind) + data)

    def _info(self, key, value):
        name = key.encode('ascii')
        self._message(b'I', bytes([len(name)]) + name + value)
        return self.stream.tell() - len(value)

    def write(self, stamp_us, code, values):
        keys, pack = self.formats[code]
        if code == 0x20:
            row = [values[f'motor_pwm{i}'] for i in range(1, 9)]
        elif code == 0xf1:
            row = list(values[:12]) + [math.nan] * (12 - len(values))
        else:
            row = [values[key] if values.get(key) is not None else math.nan for key in keys]
        self._message(b'D', pack(code, stamp_us, *row))

    def finish(self, written, dropped):
        # 先刷数据和计数，最后标记收尾。中途断电仍可按未收尾日志打开。
        for pos, fmt, value in zip(self.counters, ('<Q', '<Q', '<B'), (written, dropped, 1)):
            self.stream.seek(pos)
            self.stream.write(struct.pack(fmt, value))
        self.stream.seek(0, 2)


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
    # 只有读到 E 帧才能断言原始请求数与记录时长。未收尾时保留未知值。
    info('uint8_t unignc_closed', b'\xff')  # 旧输入没有收尾信息时不能当成未收尾
    closed_pos = stream.tell() - 1
    info('uint32_t unignc_requested', bytes(4))
    requested_pos = stream.tell() - 4
    info('uint32_t unignc_duration_ms', bytes(4))
    duration_pos = stream.tell() - 4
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
    if 'closed' in report:
        stream.seek(closed_pos)
        stream.write(bytes([report['closed']]))
    if report.get('closed'):
        stream.seek(requested_pos)
        stream.write(struct.pack('<I', report['samples']))
        stream.seek(duration_pos)
        stream.write(struct.pack('<I', report['duration_ms']))
    stream.seek(0, 2)


def read_topics(path, topics=REPLAY_TOPICS):
    """读取回放主题。UniGNC 同一帧的两份输出必须一致，独立 PX4 主题不受此约束。"""
    from pyulog import ULog
    import numpy as np

    log = ULog(str(path), message_name_filter_list=topics)
    if log.file_corruption:
        raise ValueError('ULog 文件损坏')
    datasets = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    meta = log.msg_info_dict
    if meta.get('linkhub_closed') == 1:
        hil = meta.get('linkhub_protocol') in HIL_PROTOCOLS
        if (HIL_TOPIC in datasets) != hil or (hil and any(k in datasets for k in TELEMETRY_TOPICS)):
            raise ValueError('HIL 主题与日志来源不一致')
        count = sum(len(datasets[k]['timestamp']) for k in (*TELEMETRY_TOPICS, HIL_TOPIC) if k in datasets)
        if count != meta.get('linkhub_written'):
            raise ValueError('遥测日志记录数与收尾计数不一致')
    if FLIGHT not in datasets:
        if 'unignc_rows' in meta:
            raise ValueError('缺少 UniGNC 采样主题')
        return log, datasets
    data = datasets[FLIGHT]
    stamp = data['timestamp']
    if len(stamp) != meta.get('unignc_rows', len(stamp)):
        raise ValueError('ULog 样本数与声明不符')
    fields = [f'pwm{i}_us' for i in PORTS]
    if 'unignc_pwm_ports' in meta or any(key in data for key in fields):
        if meta.get('unignc_pwm_ports') != ','.join(map(str, PORTS)):
            raise ValueError('ULog 输出端口映射缺失或不匹配')
        outputs = datasets.get('actuator_outputs', {})
        if not np.array_equal(stamp, outputs.get('timestamp')):
            raise ValueError('ULog 输出样本数或时标与原始记录不一致')
        if 'noutputs' not in outputs or not np.all(outputs['noutputs'] == len(PORTS)):
            raise ValueError('ULog 输出数量与端口映射不一致')
        for index, key in enumerate(fields):
            other = outputs.get(f'output[{index}]')
            if other is None or key not in data or not np.array_equal(data[key], other, equal_nan=True):
                raise ValueError(f'ULog 输出 {key} 与 actuator_outputs 不一致')
    return log, datasets


def _topic_timing(data):
    """各实例只使用自身时标。时间跳变和序号缺口分别报告，间隔不换算丢帧数。"""
    import numpy as np
    stamp = data['timestamp']
    # 先转有符号再差分，避免时钟回退被 uint64 下溢解释成数百年的空档。
    if np.any(stamp > np.iinfo(np.int64).max):
        raise ValueError('ULog 时标超出可分析范围')
    ts = stamp.astype(np.int64)
    dt = np.diff(ts)
    positive = dt[dt > 0]
    span = int(ts[-1]) - int(ts[0])
    valid = len(positive) == len(dt) and span > 0
    # @formula 平均频率为 (N−1) / (t末−t首)，每帧记录的是采样时刻。
    # 设备单调时钟使用 µs，所有统计都在原始时间轴完成。
    result = dict(rows=len(ts), span_s=span/1e6 if valid else None,
                  hz=round(len(dt)*1e6/span, 3) if valid else None,
                  duplicate=int(np.count_nonzero(dt == 0)), backward=int(np.count_nonzero(dt < 0)),
                  p99_ms=float(np.percentile(positive, 99, method='inverted_cdf'))/1000 if positive.size else None,
                  max_ms=int(positive.max())/1000 if positive.size else None)
    sample = data.get('timestamp_sample')
    if sample is not None:
        good = (sample > 0) & (sample <= stamp)
        result['age_invalid'] = int(len(ts) - np.count_nonzero(good))
        if good.any():
            age = stamp[good] - sample[good]
            result['age_p99_ms'] = float(np.percentile(age, 99, method='inverted_cdf'))/1000
    return result


def inspect_ulog(path):
    """全文件检查。O 标记、logger_status 和 UniGNC 计数各有口径，不能相加。"""
    import numpy as np
    log, datasets = read_topics(path, REPLAY_TOPICS + ('logger_status', 'sensor_combined', 'vehicle_imu'))
    meta = log.msg_info_dict
    times = []
    logger = []
    for topic in log.data_list:
        data = topic.data
        if not len(data['timestamp']):
            continue
        times.append(dict(name=topic.name, instance=topic.multi_id, **_topic_timing(data)))
        if topic.name == 'logger_status':
            # 计数可能因状态查询或重启清零。取观测到的峰值，不对每条快照求和。
            logger.append(dict(instance=topic.multi_id, **{
                k: int(data[k].max()) for k in ('dropouts', 'message_gaps') if k in data}))
    if not times:
        raise ValueError('没有可分析的日志主题')
    result = dict(topics=times, logger=logger, dropout_count=len(log.dropouts),
                  dropout_ms=sum(int(o.duration) for o in log.dropouts),
                  system=str(meta.get('sys_name', '未知'))[:64],
                  software=str(meta.get('ver_sw', ''))[:64],
                  params=len(log.initial_parameters), changes=len(log.changed_parameters))
    if 'linkhub_closed' in meta:
        result['telemetry'] = dict(protocol=meta.get('linkhub_protocol'),
                                   closed=bool(meta['linkhub_closed']),
                                   rows=sum(t['rows'] for t in times),
                                   dropped=meta.get('linkhub_dropped') if meta['linkhub_closed'] else None)
    if FLIGHT in datasets:
        data = datasets[FLIGHT]
        seq = data['seq'].astype(np.int64)
        # 16 位序号按 65535 → 0 正常回绕。第一条非零也算一个断点。
        breaks = np.flatnonzero((np.diff(seq, prepend=-1) & 0xffff) != 1)
        closed = meta.get('unignc_closed')
        requested = meta.get('unignc_requested') if closed == 1 else None
        if requested is not None and requested < len(seq):
            raise ValueError('ULog 结束帧样本数小于实际行数')
        result['flight'] = dict(id=meta.get('unignc_flight_id'),
                                complete=meta.get('unignc_complete'),
                                closed=closed if closed in (0, 1) else None,
                                rows=len(seq), requested=requested,
                                missing=requested-len(seq) if requested is not None else None,
                                duration_ms=meta.get('unignc_duration_ms') if closed == 1 else None,
                                breaks=int(breaks.size), first_break=int(breaks[0])+1 if breaks.size else None,
                                ports=meta.get('unignc_pwm_ports'))
    return result


class ULogReplaySource:
    """按原始时标回放 UniGNC 的完整样本，也接受 PX4 常用主题的主实例。"""
    def __init__(self, path):
        self.path = str(path)
        self._index = self._total = 0
        self._rows = None
        self.complete = None

    def open(self):
        import heapq
        from pyulog.px4 import PX4ULog

        log, datasets = read_topics(self.path)
        if FLIGHT in datasets:
            data = datasets[FLIGHT]
            self.complete = log.msg_info_dict.get('unignc_complete')
            # 设备时钟以整数 timestamp 为准。旧日志里的控制量保持原名，不换算 PWM。
            data = {k: v for k, v in data.items() if k != 't_ms'}
            if 'armed' in data:
                data['unlocked'] = data['armed']
            if 'rc_throttle' in data:
                data['rc3'] = data['rc_throttle']
            sources = [data]
        elif 'linkhub_closed' in log.msg_info_dict:
            self.protocol = log.msg_info_dict.get('linkhub_protocol')
            self.multi_topic = self.protocol not in HIL_PROTOCOLS
            self.complete = int(bool(log.msg_info_dict['linkhub_closed']) and
                                not log.msg_info_dict.get('linkhub_dropped'))
            sources = ([datasets[k] for k in TELEMETRY_TOPICS if k in datasets] if self.multi_topic
                       else [datasets[HIL_TOPIC]] if HIL_TOPIC in datasets else [])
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
