# -*- coding: utf-8 -*-
"""
anocom.py — AnoCom（匿名地面站协议）编解码

@file    anocom.py
@module  GCS/协议（AnoCom 帧编解码，PC 侧唯一事实源）
@brief   打包/解析 AnoCom 帧，并把遥测 DATA 区按协议缩放解码为结构化字段
@details 输入：串口字节流；处理：AB 05 FF 帧头同步 → 长度切帧 → SC/AC 双校验 →
         按功能码解码 → 除以各字段缩放因子；输出：Frame 列表与遥测 dict。
         不变量：帧格式与缩放必须与固件 lib/AnoComProtocol 的 buildFrame 及
         src/communication.cpp 发送实现逐字节一致；任何改动须同步 tests/test_anocom.py。
@theory  N/A（协议实现，非理论模型）
@ref     PROTOCOL-001 §1（帧格式与校验算法）、§2（遥测帧 DATA 布局）、
         §3（0xF1 灵活格式帧）、§4（0xE0-0xE3 参数链路）、
         COMM-001 §3（双环频率表）、GCS-001 §2（参数在线读写）
@frame   N/A（协议字段语义见各解码函数；速度/位置由固件取反后以"向上为正"发送）
@units   线缆单位：加速度 cm/s²、陀螺 int16/16.384、角度 0.01deg、高度/位置 cm、
         速度 cm/s、GPS 经纬度 1e-7deg、PDOP/SACC/VACC 0.1、0x21 角加速度 0.1rad/s²、
         0x0D 电压电流 0.01、0x02 磁三轴 0.1µT/温度 0.1°C、
         0xF1 摆角 0.01deg·电机 0.1%·差速 0.001
@note    本工程对官方手册的占用约定：0x0D 的 fc 字段承载 P1/P2 氧压、0xF1 承载执行器帧
         （2026-08-10 由 0x40 迁入）、0x40 恢复手册遥控语义；0x21 线缆保持 rad/s² 并派生 deg/s²。
@see     PROTOCOL-001「本工程与官方手册差异对照」、tests/test_anocom.py

与固件 lib/AnoComProtocol 逐字节对齐：
  - 帧格式：AB | src(0x05) | dst(0xFF) | func | len_lo len_hi(LE) | data[len] | SC | AC
  - SC = 逐字节和 & 0xFF；AC = 累加和 & 0xFF（sum += b; add += sum）
  - 遥测字段缩放与 src/communication.cpp 发送实现一致（见各解码函数注释）
"""
import math
import binascii
import struct
from dataclasses import dataclass

FRAME_HEAD = 0xAB
# ★ 2026-11-06 审计记录（不改代码）：AnoCom 官方手册要求上位机→飞控的帧为
#   S_ADDR=0xFE、D_ADDR=0x05；本实现沿用源地址 0x05、目标 0xFF，方向与手册相反。
#   但匿名助手 2.0.11 与固件解析器均只认帧头 `AB 05 FF`（固件侧按 data[] 内容分派，
#   不校验源地址），实机链路已验证可用。改成本按手册发帧会同时影响两代上位机，
#   故保持现状，仅在此记录偏离，改动需与固件解析侧一起评估。
LOCAL_ADDR = 0x05   # 飞控
GND_ADDR = 0xFF     # 地面站

# ---- 功能码 ----
FUNC_DATA_CHECK = 0x00
FUNC_IMU_DATA = 0x01
FUNC_MAG_PRESS_TEMP = 0x02
FUNC_ATTITUDE_EULER = 0x03
FUNC_ATTITUDE_QUAT = 0x04
FUNC_ALTITUDE_DATA = 0x05
FUNC_FLIGHT_MODE = 0x06
FUNC_FLIGHT_SPEED = 0x07
FUNC_POS_OFFSET = 0x08
FUNC_WIND_EST = 0x09
FUNC_TARGET_ATTITUDE = 0x0A
FUNC_TARGET_SPEED = 0x0B
FUNC_RETURN_INFO = 0x0C
FUNC_VOLT_CURR = 0x0D
FUNC_EXT_MODULE = 0x0E
FUNC_PWM_OUTPUT = 0x20
FUNC_ATTITUDE_CONTROL = 0x21
FUNC_GPS_INFO1 = 0x30
FUNC_RC_DATA = 0x40            # 遥控器数据（手册定义：10×int16 us）
FUNC_ACTUATOR_OUT = 0xF1       # 本工程自定义（手册灵活格式帧）：执行器输出（TVC 摆角/电机推力/差速）
FUNC_VARS_VALUE = 0xF2         # 本工程自定义（手册灵活格式帧）：通用变量值帧 [id u16 LE] + [float LE]
FUNC_VARS_LIST = 0xF3          # 本工程自定义（手册灵活格式帧）：变量清单请求/应答（仿 0xE0/0xE2）
FUNC_IMU_HEALTH = 0xF4
FUNC_MISSION = 0xF6
FUNC_MISSION_STATUS = 0xF7
FUNC_LINK_DIAG = 0xF5         # 本工程自定义：链路诊断 8×u32
FUNC_PARAM_CMD = 0xE0
FUNC_PARAM_WRITE_READ = 0xE1
FUNC_PARAM_INFO = 0xE2
FUNC_DEVICE_INFO = 0xE3

FUNC_NAMES = {
    0x00: '数据校验', 0x01: 'IMU数据', 0x02: '磁力/气压/温度', 0x03: '姿态欧拉',
    0x04: '姿态四元数', 0x05: '高度数据', 0x06: '飞行模式', 0x07: '飞行速度',
    0x08: '位置偏移', 0x09: '风速估计', 0x0A: '目标姿态', 0x0B: '目标速度',
    0x0C: '回航信息', 0x0D: '电压电流', 0x0E: '外接模块状态', 0x20: 'PWM输出',
    0x21: '姿态控制输出', 0x30: 'GPS信息1', 0x40: '遥控器数据', 0xF1: '执行器输出',
    0xF2: '变量值', 0xF3: '变量清单', 0xE0: '参数命令', 0xE1: '参数读写',
    0xE2: '参数信息', 0xE3: '设备信息', 0xF6: '局部任务', 0xF7: '任务状态',
}

# 参数类型（与固件 AnoDataType 枚举一致，E2 信息帧 PAR_TYPE）
ANO_UINT8 = 0
ANO_FLOAT = 8


@dataclass
class Frame:
    """一个已切出的 AnoCom 帧（payload 为未解码的 DATA 区原始字节）。

    @brief 帧容器：功能码 + DATA 区 + 帧尾 SC/AC + 校验结论
    @note  valid=False 的帧仍保留 sc/ac，便于诊断链路坏帧
    """
    func: int
    payload: bytes
    sc: int
    ac: int
    valid: bool


def sum_check(data: bytes) -> int:
    """和校验 SC（与固件 calculateSumCheck 一致）"""
    s = 0
    for b in data:
        s = (s + b) & 0xFF
    return s


def add_check(data: bytes) -> int:
    """附加校验 AC（与固件 calculateAddCheck 一致：add += sum）"""
    s = 0
    a = 0
    for b in data:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    return a


def encode_frame(func: int, payload: bytes, dst: int = GND_ADDR) -> bytes:
    """构造完整发送帧（模拟固件 sendData）"""
    head = bytes([FRAME_HEAD, LOCAL_ADDR, dst, func,
                  len(payload) & 0xFF, (len(payload) >> 8) & 0xFF])
    body = head + payload
    return body + bytes([sum_check(body), add_check(body)])


def extract_frames(buf: bytes):
    """逐字节扫描 AB 05 FF 帧头切帧；返回 (frames, consumed)。

    consumed = 最后一个完整帧的结束偏移。调用方 del buf[:consumed] 即可
    保留尾部半帧——流式场景下避免整体清空缓冲导致半帧丢失，也避免
    缓冲无限膨胀后反复全量扫描的 O(n²) 退化（错波特率/DBG 文本流场景
    曾致上位机卡死）。帧头匹配但长度不足（半帧）时停在原地等下一块。"""
    frames = []
    i = 0
    n = len(buf)
    consumed = 0
    while i + 8 <= n:  # 最小帧 = 6B 头 + 0 数据 + 2B 校验
        if buf[i] == FRAME_HEAD and buf[i + 1] == LOCAL_ADDR and buf[i + 2] == GND_ADDR:
            func = buf[i + 3]
            length = buf[i + 4] | (buf[i + 5] << 8)
            end = i + 6 + length + 2
            if end <= n:
                payload = buf[i + 6:i + 6 + length]
                sc, ac = buf[end - 2], buf[end - 1]
                body = buf[i:i + 6 + length]
                valid = (sum_check(body) == sc and add_check(body) == ac)
                frames.append(Frame(func, payload, sc, ac, valid))
                i = end
                consumed = end
                continue
            break  # 半帧：保留在缓冲尾部，等后续字节
        i += 1
    return frames, consumed


def find_frames(buf: bytes):
    """兼容包装：逐字节扫描 AB 05 FF 帧头切帧；返回 Frame 列表（校验不过的标 valid=False）"""
    return extract_frames(buf)[0]


# ========================================================================
#  遥测帧解码 — 缩放与 src/communication.cpp 发送实现逐字节对齐
# ========================================================================

def decode_imu(p: bytes) -> dict:
    """0x01: acc 3×int16 (÷100 → m/s²), gyr 3×int16 (÷16.384 → deg/s), shock u8"""
    if len(p) < 13:
        return {}
    ax, ay, az = struct.unpack('<3h', p[0:6])
    gx, gy, gz = struct.unpack('<3h', p[6:12])
    return {
        'acc_x_ms2': ax / 100.0, 'acc_y_ms2': ay / 100.0, 'acc_z_ms2': az / 100.0,
        'gyro_x_dps': gx / 16.384, 'gyro_y_dps': gy / 16.384, 'gyro_z_dps': gz / 16.384,
        'shock': p[12],
    }


def decode_mag(p: bytes) -> dict:
    """0x02: 磁力计/温度帧（9B）——MAG_X/Y/Z int16 (÷10 → µT), TMP int16 (÷10 → °C), MAG_STA u8

    @note 固件 2026-11-19 起 5Hz 发送。三轴为椭球标定后的机体系 FRD 量（µT），
          与 EKF 消费同一份 sampleFRD()；模长由三轴派生，便于直接判"场强对不对"。
          MAG_STA 位：bit0 样本有效｜bit1 标定有效｜bit2 站点磁参考有效｜
          bit3 数据新鲜(<500 ms)｜bit4 自上帧以来有融合成功｜bit5 航向已初始对准。
          bit4 是"自上一帧是否增长"的窗口标志，不是累计值；累计融合/拒绝看 AnoVars。
    """
    if len(p) < 9:
        return {}
    mx, my, mz, tmp = struct.unpack('<4h', p[0:8])
    sta = p[8]
    x, y, z = mx / 10.0, my / 10.0, mz / 10.0
    return {
        'mag_x_ut': x, 'mag_y_ut': y, 'mag_z_ut': z,
        'mag_norm_ut': math.sqrt(x * x + y * y + z * z),
        'temp_c': tmp / 10.0,
        'mag_present': bool(sta & 0x01),
        'mag_cal_valid': bool(sta & 0x02),
        'mag_ref_valid': bool(sta & 0x04),
        'mag_data_fresh': bool(sta & 0x08),
        'mag_fused_recent': bool(sta & 0x10),
        'mag_init_done': bool(sta & 0x20),
        'mag_sta': sta,
    }


def decode_euler(p: bytes) -> dict:
    """0x03: roll/pitch/yaw 3×int16 (÷100 → deg), fusion u8（bit7=DETA100, bit6=数据源）"""
    if len(p) < 7:
        return {}
    r, p_, y = struct.unpack('<3h', p[0:6])
    fusion = p[6]
    return {
        'roll_deg': r / 100.0, 'pitch_deg': p_ / 100.0, 'heading_deg': y / 100.0,
        'fusion_sta': fusion,
        'deta100_online': bool(fusion & 0x80),
    }


def decode_altitude(p: bytes) -> dict:
    """0x05: 3×int32 (÷100 → m) alt_bar/alt_add/alt_fu, altSta u8。

    alt_sta 自 2026-12-30 起为本工程位图（PROTOCOL-001 §5）：bit0 气压新鲜有效、
    bit1 融合相对高度有效（真实原点或气压相对基准就绪）、bit2 气压健康疑似；旧固件恒发 1。前端据位显示来源与告警。
    """
    if len(p) < 13:
        return {}
    ab, aa, af = struct.unpack('<3i', p[0:12])
    return {'alt_bar_m': ab / 100.0, 'alt_add_m': aa / 100.0,
            'alt_fu_m': af / 100.0, 'alt_sta': p[12]}


def decode_quaternion(p: bytes) -> dict:
    """0x04: w/x/y/z 4×int16 (÷10000)，融合标志 u8。"""
    if len(p) < 9:
        return {}
    w, x, y, z = struct.unpack_from('<4h', p)
    return dict(qw=w / 10000, qx=x / 10000, qy=y / 10000, qz=z / 10000,
                quat_fusion_sta=p[8])


def decode_flight_mode(p: bytes) -> dict:
    """0x06: mode u8, sFlag u8, cId/cmd0/cmd1"""
    if len(p) < 5:
        return {}
    return {'flight_mode': p[0], 'unlocked': bool(p[1]),
            'mode_cid': p[2], 'mode_cmd0': p[3], 'mode_cmd1': p[4]}


def decode_speed(p: bytes) -> dict:
    """0x07: 3×int16 (÷100 → m/s)；固件已把向下速度取反（向上为正）"""
    if len(p) < 6:
        return {}
    vn, ve, vd = struct.unpack('<3h', p[0:6])
    return {'vel_n_ms': vn / 100.0, 'vel_e_ms': ve / 100.0, 'vel_up_ms': vd / 100.0}


def decode_pos(p: bytes) -> dict:
    """0x08: 3×int32 (÷100 → m)；固件已把向下取反（rel_d 为高度向上）"""
    if len(p) < 12:
        return {}
    pn, pe, pd = struct.unpack('<3i', p[0:12])
    return {'rel_n_m': pn / 100.0, 'rel_e_m': pe / 100.0, 'rel_h_m': pd / 100.0}


def decode_target_attitude(p: bytes) -> dict:
    """0x0A: 3×int16 (÷100)；roll/pitch 目标角 deg，yaw 目标角速率 deg/s"""
    if len(p) < 6:
        return {}
    tr, tp, ty = struct.unpack('<3h', p[0:6])
    return {'target_roll_deg': tr / 100.0, 'target_pitch_deg': tp / 100.0,
            'target_yaw_rate_dps': ty / 100.0}


def decode_target_speed(p: bytes) -> dict:
    """0x0B: 3×int16 (÷100 → m/s)"""
    if len(p) < 6:
        return {}
    tx, ty, tz = struct.unpack('<3h', p[0:6])
    return {'target_vx_ms': tx / 100.0, 'target_vy_ms': ty / 100.0,
            'target_vz_ms': tz / 100.0}


def decode_volt_curr(p: bytes) -> dict:
    """0x0D: 4×u16 (÷100) + power_state u16
    ★ 本工程占用约定（communication.cpp）：fc_voltage=P1氧压, fc_current=P2氧压；
      电池侧优先使用 INA226 的电压及放电电流，离线时回退 ADC 电压，电流填 0。"""
    if len(p) < 10:
        return {}
    bv, bc, fv, fc, ps = struct.unpack('<5H', p[0:10])
    return {'bat_voltage_v': bv / 100.0, 'bat_current_a': bc / 100.0,
            'p1_mpa': fv / 100.0, 'p2_mpa': fc / 100.0, 'power_state': ps}


def decode_pwm(p: bytes) -> dict:
    """0x20: 8×u16 PWM 控制量（0.01% 油门，手册语义）——固件 2026-08-10 起传
    ch3_output/ch4_output 电机输出 %×100 → 0-10000，其余通道 0"""
    if len(p) < 16:
        return {}
    vals = struct.unpack('<8H', p[0:16])
    return {f'motor_pwm{i + 1}': int(v) for i, v in enumerate(vals)}


def decode_rc(p: bytes) -> dict:
    """0x40: 10×int16 遥控器数据（UniGNC 按 CH1–10 原序，前四项为横滚、俯仰、油门、偏航）
    ★ 2026-08-10 数据归位：0x40 恢复手册遥控帧，RC 通道显示数据源（原 0x20 承载）；
    字段名 rc1-10 保持与旧 decode_pwm 输出一致，前端 RC 条零改动"""
    if len(p) < 20:
        return {}
    vals = struct.unpack('<10h', p[0:20])
    return {f'rc{i + 1}': int(v) for i, v in enumerate(vals)}



def decode_link_diag(p: bytes) -> dict:
    """0xF5: 链路诊断遥测 [8×uint32 LE：link_seq/link_uptime_ms/ano_skip/
    ano_proto_drop/mav_skip/nav_gap_ms/imu_ring_drop/imu_isr_empty]。
    """
    if len(p) < 32:
        return {}
    vals = struct.unpack('<8I', p[0:32])
    return {'link_seq': vals[0], 'link_uptime_ms': vals[1],
            'ano_skip': vals[2], 'ano_proto_drop': vals[3],
            'mav_skip': vals[4], 'nav_gap_ms': vals[5],
            'imu_ring_drop': vals[6], 'imu_isr_empty': vals[7]}

def decode_imu_health(p: bytes) -> dict:
    """0xF4: IMU 健康遥测 [float LE imu_rate_hz]（非 DBG；用于采样率测量）。"""
    if len(p) < 4:
        return {}
    if len(p) >= 36:
        vals = struct.unpack('<9f', p[0:36])
        return {'imu_rate_hz': vals[0], 'imu_prof_total_us': vals[1],
                'imu_prof_mag_us': vals[2], 'imu_prof_madg_us': vals[3],
                'imu_prof_pre_us': vals[4], 'imu_prof_delta_us': vals[5],
                'imu_prof_spi_us': vals[6], 'imu_ring_drop': vals[7],
                'imu_isr_empty': vals[8]}
    vals = struct.unpack('<4f', p[0:16]) if len(p) >= 16 else (struct.unpack('<f', p[0:4])[0],)
    out = {'imu_rate_hz': vals[0]}
    if len(vals) >= 4:
        out.update({'imu_prof_total_us': vals[1], 'imu_prof_mag_us': vals[2],
                    'imu_prof_madg_us': vals[3]})
    return out


def decode_attitude_control(p: bytes) -> dict:
    """0x21 保持线缆协议为 rad/s²，同时派生 deg/s² 供人机界面显示。"""
    if len(p) < 8:
        return {}
    r, p_, t, y = struct.unpack('<4h', p[0:8])
    roll_radps2, pitch_radps2, yaw_radps2 = r / 10.0, p_ / 10.0, y / 10.0
    rad_to_deg = 180.0 / math.pi
    return {
        # 兼容字段：既有日志和 API 始终保持 rad/s²。
        'ctrl_roll': roll_radps2,
        'ctrl_pitch': pitch_radps2,
        'ctrl_yaw': yaw_radps2,
        'ctrl_thr_pct': t / 10.0,
        # 默认人机显示字段：与固件速率控制器角度域一致。
        'ctrl_roll_dps2': roll_radps2 * rad_to_deg,
        'ctrl_pitch_dps2': pitch_radps2 * rad_to_deg,
        'ctrl_yaw_dps2': yaw_radps2 * rad_to_deg,
    }


def decode_actuator(p: bytes) -> dict:
    """0xF1（本工程自定义，手册灵活格式帧）: 前/下摆角 int16 (÷100 → deg)，前/尾电机 u16 (÷10 → %)，
    差速 int16 (÷1000，归一化 Δω)，饱和标记 u8（bit0 δf / bit1 δt / bit2 Δω），预留 u8
    —— mix 输出级统一捕获，锁定/手动/自动全模式有效。2026-08-10 由 0x40 迁入"""
    if len(p) < 11:
        return {}
    tf, tr, dw = struct.unpack('<3h', p[0:2] + p[2:4] + p[8:10])
    m1, m2 = struct.unpack('<2H', p[4:8])
    sat = p[10]
    return {
        'tvc_upper_deg': tf / 100.0, 'tvc_lower_deg': tr / 100.0,
        'motor_front_pct': m1 / 10.0, 'motor_rear_pct': m2 / 10.0,
        'dw': dw / 1000.0,
        'sat_df': bool(sat & 0x01), 'sat_dt': bool(sat & 0x02), 'sat_dw': bool(sat & 0x04),
    }


def decode_gps(p: bytes) -> dict:
    """0x30: fix u8, sats u8, lng/lat int32 (÷1e7), alt int32 (÷100),
    n/e/d 速度 int16 (÷100), pdop/sacc/vacc u8 (÷10)
    ★ 字节位置按手册：p[21]=SACC(速度精度)、p[22]=VACC(垂直精度)。
    固件 sendGPSInfo1 的形参顺序为 (pdop, vacc, sacc) 且调用处实参 (sacc, vacc)
    双交换——字节流恰好与手册一致，仅两侧变量命名与实际内容相反"""
    if len(p) < 23:
        return {}
    fix, sats = p[0], p[1]
    lng, lat = struct.unpack('<2i', p[2:10])
    alt = struct.unpack('<i', p[10:14])[0]
    vn, ve, vd = struct.unpack('<3h', p[14:20])
    pdop, sacc, vacc = p[20], p[21], p[22]
    return {'gps_fix': fix, 'gps_sats': sats, 'gps_lon': lng / 1e7, 'gps_lat': lat / 1e7,
            'gps_alt_m': alt / 100.0, 'gps_vel_n': vn / 100.0, 'gps_vel_e': ve / 100.0,
            'gps_vel_d': vd / 100.0, 'gps_pdop': pdop / 10.0, 'gps_sacc': sacc / 10.0,
            'gps_vacc': vacc / 10.0}


def decode_device_info(p: bytes) -> dict:
    """0xE3: dev_id u8, hw/sw/bl/pt 4×int16, name 变长（≤20B，不含补零）。

    ★ 2026-11-06 审计修复：固件自 99c4fe6 起 DEV_NAME 变长（只发实际字符数，
    当前设备名 18 字符 → 帧 DATA 仅 27B）。旧实现按定长 29B 判断，任何真实帧
    都会被丢弃，device_info 永不显示。门槛降为固定段 9B，名称按剩余字节解析。
    """
    if len(p) < 9:
        return {}
    dev_id, hw, sw, bl, pt = p[0], *struct.unpack('<4h', p[1:9])
    name = p[9:29].split(b'\x00')[0].decode('ascii', errors='replace')
    return {'dev_id': dev_id, 'hw_ver': hw, 'sw_ver': sw, 'bl_ver': bl,
            'pt_ver': pt, 'dev_name': name}


def reserved_mission_bytes(data: bytes) -> bool:
    """禁止旁路发送任务帧或拆分头；对已完成的正常帧跳过整个载荷。"""
    if bytes((FRAME_HEAD, 0xfe, LOCAL_ADDR)) in data:
        return True
    prefix = bytes((FRAME_HEAD, LOCAL_ADDR, GND_ADDR))
    offset = 0
    while (i := data.find(prefix, offset)) >= 0:
        if len(data) < i + 6 or data[i + 3] in (FUNC_MISSION, FUNC_MISSION_STATUS, 0x61):
            return True
        offset = i + 8 + int.from_bytes(data[i + 4:i + 6], 'little')
        if offset > len(data) or offset > i + 264:
            return True
    return data[offset:].endswith((prefix[:1], prefix[:2]))


MISSION_REPLY_LENGTHS = {1: 37, 2: 53, 3: 55}


def mission_payload(op: int, key: int, seq: int, stamp: int, body: bytes = b'', *, version=3) -> bytes:
    """F6 帧数据，stamp 来自飞控上次确认，不使用地面系统时钟。"""
    if version not in MISSION_REPLY_LENGTHS or not 0 <= op <= (9 if version == 1 else 12):
        raise ValueError('任务版本或操作码不受支持')
    data = struct.pack('<BBIII', version, op, key, seq, stamp) + body
    return data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


def mission_reply(p: bytes) -> dict:
    """校验并拆解 F7。授权号仅在本机请求事务内使用。"""
    if (not p or len(p) != MISSION_REPLY_LENGTHS.get(p[0]) or
            binascii.crc_hqx(p[:-2], 0xffff) != int.from_bytes(p[-2:], 'little')):
        return {}
    version, op, result, phase, echo, stamp, key, seq, reason, index, count, *xyz = struct.unpack('<BBBBIIIIBBB6h', p[:35])
    if (phase > 7 or count > 128 or index >= max(1, count) or bool(key) != (1 <= phase <= 5) or
            (version == 1 and (op > 9 or result > 5 or reason > 13)) or
            (version >= 2 and (op > 12 or result > 8 or reason > 15))):
        return {}
    coords = [c / 100 if c != -32768 else None for c in xyz]
    state = dict(version=version, op=op, result=result, phase=phase, echo=echo, stamp=stamp, key=key, seq=seq,
                 reason=reason, index=index, count=count, position=coords[:3], target=coords[3:])
    if version == 3:
        yaw = int.from_bytes(p[51:53],'little')
        if yaw >= 36000 and yaw != 65535:
            return {}
        state['heading_deg'] = yaw/100 if yaw != 65535 else None
    if version >= 2:
        available, rtl, step, legs, *rest = struct.unpack('<BBBB6h', p[35:51])
        if (available > 2 or rtl > 5 or legs > 129 or step >= max(1, legs) or
                (rtl in (1, 2, 3) and phase not in (2, 3, 4)) or (rtl == 3 and not legs) or
                (rtl == 4 and (phase != 6 or not legs or step + 1 != legs)) or
                (rtl == 5 and phase != 7) or
                (available == 1 and (-32768 in rest[:3] or rest[2] >= 0)) or
                (available != 1 and rest[:3] != [-32768]*3)):
            return {}
        axes = [v / 100 if v != -32768 else None for v in rest]
        state.update(home_status=available, rtl=rtl, rtl_step=step, rtl_count=legs,
                     home=axes[:3] if available == 1 else None, destination=axes[3:])
        if state['home'] and all(v is not None for v in coords[:3]):
            state['home_distance'] = round(math.hypot(coords[0]-axes[0], coords[1]-axes[1]), 2)
            state['launch_alt'] = round(coords[2]-axes[2], 2)
    return state


def decode_mission_status(p: bytes) -> dict:
    """仅将状态与实测/参考位置送入波形与 ULog，排除会话控制字段。"""
    state = mission_reply(p)
    if not state:
        return {}
    row = {f'mission_{field}': state[field] for field in ('phase', 'reason', 'index', 'count', 'result')}
    if state.get('heading_deg') is not None:
        row['mission_heading_deg'] = state['heading_deg']
    if state['version'] >= 2:
        for key in ('home_status', 'rtl', 'rtl_step', 'rtl_count', 'home_distance', 'launch_alt'):
            if key in state:
                row['mission_' + key] = state[key]
    for name in ('position', 'target', 'home', 'destination'):
        for axis, value in zip(('n', 'e', 'up'), state.get(name) or ()):
            if value is not None:
                row[f'mission_{name}_{axis}_m'] = value
    return row


DECODERS = {
    FUNC_IMU_DATA: decode_imu,
    FUNC_MAG_PRESS_TEMP: decode_mag,
    FUNC_ATTITUDE_EULER: decode_euler,
    FUNC_ATTITUDE_QUAT: decode_quaternion,
    FUNC_ALTITUDE_DATA: decode_altitude,
    FUNC_FLIGHT_MODE: decode_flight_mode,
    FUNC_FLIGHT_SPEED: decode_speed,
    FUNC_POS_OFFSET: decode_pos,
    FUNC_TARGET_ATTITUDE: decode_target_attitude,
    FUNC_TARGET_SPEED: decode_target_speed,
    FUNC_VOLT_CURR: decode_volt_curr,
    FUNC_PWM_OUTPUT: decode_pwm,
    FUNC_ATTITUDE_CONTROL: decode_attitude_control,
    FUNC_RC_DATA: decode_rc,
    FUNC_ACTUATOR_OUT: decode_actuator,
    FUNC_IMU_HEALTH: decode_imu_health,
    FUNC_LINK_DIAG: decode_link_diag,
    FUNC_MISSION_STATUS: decode_mission_status,
    FUNC_GPS_INFO1: decode_gps,
    FUNC_DEVICE_INFO: decode_device_info,
}


def decode_frame(f: Frame) -> dict:
    """按功能码解码有效帧；未知/无效帧返回 {}"""
    if not f.valid:
        return {}
    dec = DECODERS.get(f.func)
    return dec(f.payload) if dec else {}


# ========================================================================
#  上行命令帧构造（地面站 → 飞控）
# ========================================================================

def cmd_read_param_count() -> bytes:
    """0xE0 CMD 0x01 读参数个数（手册：CMD u8 + VAL u16，VAL 无意义置 0）"""
    return encode_frame(FUNC_PARAM_CMD, bytes([0x01, 0x00, 0x00]))


def cmd_read_param_value(param_id: int) -> bytes:
    """0xE0 CMD 0x02 读参数值（VAL=ID u16 LE）"""
    return encode_frame(FUNC_PARAM_CMD, bytes([0x02, param_id & 0xFF, (param_id >> 8) & 0xFF]))


def cmd_read_param_info(param_id: int) -> bytes:
    """0xE0 CMD 0x03 读参数信息"""
    return encode_frame(FUNC_PARAM_CMD, bytes([0x03, param_id & 0xFF, (param_id >> 8) & 0xFF]))


def cmd_param_restore_defaults() -> bytes:
    """0xE0 CMD 0x10 VAL=0xAA 恢复默认（手册：VAL 为 U16，0xAA 低字节）"""
    return encode_frame(FUNC_PARAM_CMD, bytes([0x10, 0xAA, 0x00]))


def cmd_param_save() -> bytes:
    """0xE0 CMD 0x10 VAL=0xAB 保存：固件只回校验帧、不写 Flash；
    持久化需在 DBG 控制台发 `param save`（param_store，上电自动加载）"""
    return encode_frame(FUNC_PARAM_CMD, bytes([0x10, 0xAB, 0x00]))


def cmd_vars_count() -> bytes:
    """0xF3 CMD 0x01 读变量个数（AnoVars 清单）"""
    return encode_frame(FUNC_VARS_LIST, bytes([0x01]))


def cmd_vars_info(var_id: int) -> bytes:
    """0xF3 CMD 0x02 读变量信息（id u16 → 回 [id, type u8, name 16B]）"""
    return encode_frame(FUNC_VARS_LIST, bytes([0x02, var_id & 0xFF, (var_id >> 8) & 0xFF]))


def cmd_write_param(param_id: int, value, is_float: bool = True) -> bytes:
    """0xE1 参数写入：ID u16 LE + PAR_VAL（float LE 4B / uint8 1B）
    ★ 2026-08-11 全面审查修复遗漏面：uint8 参数按 0-255 值打包（原 `1 if value
    else 0` bool 语义）——固件侧 u8ptr 支持掩码 0-255 后，PC 侧打包没跟上，
    `param set inertia_comp_mask 3` 会被压成 1（enabled 0/1 语义仍兼容）"""
    if is_float:
        payload = struct.pack('<Hf', param_id & 0xFFFF, float(value))
    else:
        payload = struct.pack('<HB', param_id & 0xFFFF, int(round(value)) & 0xFF)
    return encode_frame(FUNC_PARAM_WRITE_READ, payload)


def parse_param_value(payload: bytes, is_float: bool = True):
    """解析 0xE1 回传帧 PAR_VAL（payload 已含 ID u16）"""
    if is_float and len(payload) >= 6:
        return struct.unpack('<f', payload[2:6])[0]
    if not is_float and len(payload) >= 3:
        return payload[2]
    return None
