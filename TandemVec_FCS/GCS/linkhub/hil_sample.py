"""@file hil_sample.py
@module LinkHub/HIL 观测契约
@brief 把 0x86 和同格式的原频训练文件转换为监测通道。无串口、时钟或控制副作用。
@details 前 68 列为原频训练字段，之后为板端快照。仿真真值只用 hil_truth_ 前缀。
@frame 见 MOD-002 `0 @units ms、µs、度、m、m/s、m/s²、°/s @ref VER-014
"""
import math


def decode(row, mode):
    """0x86 经上位机保存为 68 列运动与遥控信息及 34 列飞控监控快照。"""
    if (mode not in ('auto', 'pilot') or not isinstance(row, (tuple, list)) or len(row) != 102 or
            not all(type(v) in (float, int) and math.isfinite(v) for v in row)):
        raise ValueError('HIL 监控记录长度或数值无效')
    d = row[68:]
    valid = int(d[25])
    if (valid != d[25] or not 0 <= valid <= 63 or (mode=='auto') != bool(valid&16) or
            row[0] < 0 or row[4] not in (0,1) or row[5] not in range(4) or row[6] not in (0,1) or
            row[24] not in range(6) or any(v < 0 or v > 100 for v in row[10:14]) or
            not (0 <= d[30] <= 8 and 0 <= d[31] <= 127 and abs(d[32]) <= 90 and abs(d[33]) <= 180)):
        raise ValueError('HIL 监控会话或有效位不匹配')
    groups={
        6: dict(flight_mode=int(row[5]), unlocked=bool(row[4])),
        0xf4: dict(imu_rate_hz=row[21]),
        0x86: dict(hil_time_ms=row[0], hil_board_us=row[2], hil_flags=row[3], hil_rc_link=row[6],
                   hil_ekf_static=row[7], hil_heading_ok=row[8], hil_gnss_age_s=row[20], hil_imu_gap_s=row[22],
                   hil_failsafe=row[26], hil_truth_vn_ms=row[33], hil_truth_ve_ms=row[34], hil_truth_vd_ms=row[35],
                   hil_truth_n_m=row[30],hil_truth_e_m=row[31],hil_truth_h_m=row[32],
                   hil_truth_roll_deg=row[36],hil_truth_pitch_deg=row[37],hil_truth_yaw_deg=row[38],
                   hil_rotor1_pct=row[48],hil_rotor2_pct=row[49],hil_roll_deg=row[50],hil_pitch_deg=row[51],
                   hil_rc_frames=row[29],
                   hil_rx_drop=row[23],hil_gate=row[24],hil_valid=valid,
                   **{f'hil_out{i+1}_pct':v for i,v in enumerate(row[10:14])}),
    }
    if row[28] != 65535:
        groups[0x86]['hil_rc_age_ms'] = row[28]
    if valid&32:
        groups[1]=dict(zip(('acc_x_ms2','acc_y_ms2','acc_z_ms2','gyro_x_dps','gyro_y_dps','gyro_z_dps'),d[:6]))
    if valid&4:
        groups[2]=dict(mag_x_ut=d[6],mag_y_ut=d[7],mag_z_ut=d[8],mag_norm_ut=math.hypot(*d[6:9]),
                       mag_present=True,mag_data_fresh=True)
    if valid&8:
        groups[5]=dict(alt_bar_m=d[9])
    if valid&2:
        groups[3]=dict(roll_deg=row[17],pitch_deg=row[18],heading_deg=row[19])
        groups.setdefault(5,{})['alt_fu_m']=row[16]
        groups[7]=dict(vel_n_ms=d[10],vel_e_ms=d[11],vel_up_ms=d[12])
        groups[8]=dict(rel_n_m=row[14],rel_e_m=row[15],rel_h_m=row[16])
        groups[10]=dict(target_roll_deg=d[13],target_pitch_deg=d[14],target_yaw_rate_dps=d[15])
        groups[11]=dict(target_vx_ms=d[16],target_vy_ms=d[17],target_vz_ms=d[18])
        groups[0x21]=dict(ctrl_roll=d[19],ctrl_pitch=d[20],ctrl_yaw=d[21],ctrl_thr_pct=d[22],
                          ctrl_roll_dps2=math.degrees(d[19]),ctrl_pitch_dps2=math.degrees(d[20]),
                          ctrl_yaw_dps2=math.degrees(d[21]))
    if valid&1:
        groups[13]=dict(bat_voltage_v=d[23],bat_current_a=d[24],power_state=1)
    groups[0x30]=dict(gps_fix=int(d[30]),gps_sats=int(d[31]))
    if d[30]>=3:
        groups[0x30].update(gps_lat=d[32],gps_lon=d[33],gps_alt_m=d[29],gps_vel_n=d[26],
                            gps_vel_e=d[27],gps_vel_d=d[28])
    if row[6] and not row[26] and row[29] and 0 <= row[28] <= (500 if mode == 'auto' else 300):
        groups[0x40]={f'rc{i+1}':int(v) for i,v in enumerate(row[52:68])}
    return groups


# 版本 1 原频文件。按列名索引，允许列重排。测试逐项对照独立训练进程的 IPC 顺序。
HEADER = ('t_ms,wall_s,board_us,flags,armed,flight_mode,rc_link,ekf_static,heading_ok,gnss_anchor,'
          'cmd1_pct,cmd2_pct,cmd3_pct,cmd4_pct,rel_n_m,rel_e_m,rel_h_m,roll_deg,pitch_deg,heading_deg,'
          'gnss_age_s,imu_hz,imu_gap_s,rx_drop,gate,rc_protocol,rc_failsafe,ch6_on,rc_age_ms,rc_frames,'
          'true_n_m,true_e_m,true_h_m,true_vn_ms,true_ve_ms,true_vd_ms,true_roll_deg,true_pitch_deg,'
          'true_yaw_deg,gyro_x_rps,gyro_y_rps,gyro_z_rps,fx,fy,fz,true_mag_x_ut,true_mag_y_ut,true_mag_z_ut,'
          'rotor1_pct,rotor2_pct,tvc_roll_deg,tvc_pitch_deg').split(',') + [f'rc{i}_us' for i in range(1, 17)]
DETAIL = ('acc_x_ms2 acc_y_ms2 acc_z_ms2 gyro_x_dps gyro_y_dps gyro_z_dps mag_x_ut mag_y_ut mag_z_ut '
          'alt_bar_m vel_n_ms vel_e_ms vel_up_ms target_roll_deg target_pitch_deg target_yaw_rate_dps '
          'target_vx_ms target_vy_ms target_vz_ms ctrl_roll ctrl_pitch ctrl_yaw ctrl_thr_pct bat_voltage_v '
          'bat_current_a hil_valid gps_vel_n gps_vel_e gps_vel_d gps_alt_m gps_fix gps_sats gps_lat gps_lon').split()
TRAINING_FIELDS = HEADER + DETAIL


def training_format(record):
    """原频 CSV 有独立的仿真机真值、接收机统计与板时，普通任务 CSV 不匹配。"""
    if not {'board_us','rc_frames','true_roll_deg','rc16_us','gate','rotor1_pct'} <= record.keys():
        return None
    if 'hil_valid' in record:
        return 'v1'
    # 不能把丢掉有效位的新版文件按旧版解释。
    if 'acc_x_ms2' in record or 'gps_fix' in record:
        raise ValueError('HIL 监控文件缺少有效位')
    return 'legacy'


def training_snapshot(record, layout='v1'):
    """将原频 CSV 还原到同一套有效位规则，禁止用未初始化的 0 或最后一次 RC 充填。"""
    try:
        if layout == 'legacy':
            # 历史 0x85 只有接收机、虚拟输出和飞控姿态位置。仿真机原始磁场等不能冒充板端接收值。
            raw = [record[k if k in record else k.removeprefix('true_')] for k in HEADER]
            if not all(type(v) in (float,int) and math.isfinite(v) for v in raw):
                raise ValueError('旧版 HIL 记录缺失数值')
            fields = dict(hil_time_ms=raw[0], hil_board_us=raw[2], hil_flags=raw[3], unlocked=raw[4],
                          flight_mode=raw[5], hil_rc_link=raw[6], hil_ekf_static=raw[7], hil_heading_ok=raw[8],
                          hil_gnss_age_s=raw[20], imu_rate_hz=raw[21], hil_imu_gap_s=raw[22],hil_rx_drop=raw[23],
                          hil_gate=raw[24],hil_failsafe=raw[26],hil_rc_frames=raw[29],hil_legacy=1,
                          hil_truth_n_m=raw[30],hil_truth_e_m=raw[31],hil_truth_h_m=raw[32],
                          hil_truth_vn_ms=raw[33],hil_truth_ve_ms=raw[34],hil_truth_vd_ms=raw[35],
                          hil_truth_roll_deg=raw[36],hil_truth_pitch_deg=raw[37],hil_truth_yaw_deg=raw[38],
                          hil_rotor1_pct=raw[48],hil_rotor2_pct=raw[49],hil_roll_deg=raw[50],hil_pitch_deg=raw[51])
            fields.update({f'hil_out{i+1}_pct':v for i,v in enumerate(raw[10:14])})
            if raw[28]!=65535:
                fields['hil_rc_age_ms']=raw[28]
            if raw[6] and not raw[26] and raw[29] and 0 <= raw[28] <= 300:
                fields.update({f'rc{i+1}':v for i,v in enumerate(raw[52:68])})
            if raw[9] or raw[7]:
                fields.update(rel_n_m=raw[14], rel_e_m=raw[15], rel_h_m=raw[16], alt_fu_m=raw[16],
                              roll_deg=raw[17], pitch_deg=raw[18], heading_deg=raw[19])
            return fields
        raw = [record[k] for k in TRAINING_FIELDS]
        mode = 'auto' if int(record['hil_valid']) & 16 else 'pilot'
        groups = decode(raw, mode)
    except (TypeError, KeyError, ValueError, OverflowError) as exc:
        raise ValueError('HIL 原频 CSV 缺列、数值无效或来源不符') from exc
    sample = {k:v for snapshot in groups.values() for k,v in snapshot.items()}
    # 保留原频文件中的独立仿真机真值，避免把真值当作板端采样。
    sample.update({k:v for k,v in record.items() if k.startswith('true_')})
    return sample
