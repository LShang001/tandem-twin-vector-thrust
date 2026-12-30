"""@file packet_fields.py
@module LinkHub/数据包检查器
@brief 按线上顺序展开原码、字段类型、偏移和工程值。
@details 仅在读取快照时解析，不重编码原帧。未知载荷保留逐字节视图。
@frame 源协议坐标系 @units 见各字段 @ref PROTOCOL-001、server/anocom.py
"""
import math
import struct
from functools import lru_cache

import anocom


# 每段依次指定小端类型、字段名、量纲和原码除数。派生值不占用线缆字节。
ANO = {
    0: ('应答', '校验应答', 'B:func,sc,ac'),
    1: ('传感器', '惯性测量', 'h:acc_x,acc_y,acc_z:m/s²:100 h:gyro_x,gyro_y,gyro_z:°/s:16.384 B:shock'),
    2: ('传感器', '磁场与温度', 'h:mag_x,mag_y,mag_z:µT:10 h:temp:°C:10 B:mag_sta'),
    3: ('导航', '姿态欧拉角', 'h:roll,pitch,heading:°:100 B:fusion_sta'),
    4: ('导航', '姿态四元数', 'h:qw,qx,qy,qz::10000 B:quat_fusion_sta'),
    5: ('导航', '高度', 'i:alt_bar,alt_add,alt_fu:m:100 B:alt_sta'),
    6: ('飞控', '飞行模式', 'B:flight_mode,unlocked,mode_cid,mode_cmd0,mode_cmd1'),
    7: ('导航', '飞行速度', 'h:vel_n,vel_e,vel_up:m/s:100'),
    8: ('导航', '位置偏移', 'i:rel_n,rel_e,rel_h:m:100'),
    9: ('导航', '风速估计', 'h:wind_x,wind_y:m/s:100'),
    10: ('飞控', '目标姿态', 'h:target_roll,target_pitch:°:100 h:target_yaw_rate:°/s:100'),
    11: ('飞控', '目标速度', 'h:target_vx,target_vy,target_vz:m/s:100'),
    12: ('导航', '回航信息', 'h:return_angle:°:10 H:return_distance:m'),
    13: ('传感器', '电源', 'H:bat_voltage:V:100 H:bat_current:A:100 H:fc_voltage,fc_current::100 H:power_state'),
    14: ('传感器', '外部模块', 'B:sta_g_vel,sta_g_pos,sta_gps,sta_alt_add'),
    15: ('输入输出', '指示灯', 'B:bri_r,bri_g,bri_b,bri_a'),
    32: ('输入输出', 'PWM 控制量', 'H:' + ','.join(f'out{i}' for i in range(1, 9)) + ':%:100'),
    33: ('飞控', '姿态控制', 'h:ctrl_roll,ctrl_pitch:rad/s²:10 h:ctrl_thr:%:10 h:ctrl_yaw:rad/s²:10'),
    48: ('导航', 'GNSS 定位', 'B:gps_fix,gps_sats i:lon,lat:°:10000000 i:alt:m:100 '
         'h:vel_n,vel_e,vel_d:m/s:100 B:pdop::10 B:sacc:m/s:10 B:vacc:m:10'),
    64: ('输入输出', '遥控通道', 'h:' + ','.join(f'rc{i}' for i in range(1, 11)) + ':µs'),
    0x60: ('任务', '航点数量', 'B:count'),
    0x61: ('任务', '航点信息', 'B:index i:lon,lat:°:10000000 i:alt:m:100 H:speed:cm/s H:yaw B:cmd,arg1,arg2,arg3,arg4'),
    0xE0: ('应答', '参数命令', 'B:command H:argument'),
    0xE1: ('应答', '参数读写', 'H:id'),
    0xE2: ('应答', '参数信息', 'H:id B:type 20s:name'),
    0xE3: ('应答', '设备信息', 'B:dev_id h:hw_ver,sw_ver,bl_ver,pt_ver'),
    0xF1: ('输入输出', '执行器', 'h:servo1,servo2:°:100 H:motor1,motor2:%:10 h:diff::1000 B:saturation,reserved'),
    0xF2: ('应答', '变量值', 'H:id f:value'),
    0xF3: ('应答', '变量清单', 'B:command H:id B:type 16s:name'),
    0xF4: ('诊断', 'IMU 运行状态', 'f:imu_rate:Hz f:total,mag,madg,pre,delta,spi:µs f:ring_drop,isr_empty'),
    0xF5: ('诊断', '链路诊断', 'I:link_seq I:uptime:ms I:ano_skip,proto_drop,mav_skip I:nav_gap:ms I:imu_ring_drop,imu_isr_empty'),
    0xF6: ('任务', '局部任务', 'B:version,op I:key,seq,stamp'),
    0xF7: ('任务', '任务状态', 'B:version,op,result,phase I:echo,stamp,key,seq B:reason,index,count '
           'h:position_n,position_e,position_up,target_n,target_e,target_up:m:100'),
}
TYPES = dict(zip('BbHhIiQqfd', 'uint8 int8 uint16 int16 uint32 int32 uint64 int64 float32 float64'.split()))
MAV = dict(zip('uint8_t int8_t uint16_t int16_t uint32_t int32_t uint64_t int64_t float double'.split(), TYPES))


def ano_format(code, data):
    spec = ANO.get(code, ('', '', ''))[2]
    n = len(data)
    if code == 0xE1:
        return {2:'B:id,value', 3:'H:id B:value', 5:'B:id f:value', 6:'H:id f:value'}.get(n, spec)
    if code == 0xE2 and n == 18:
        return 'B:id,type 16s:name'
    if code == 0xE3 and n > 9:
        return spec + f' {min(20, n-9)}s:name'
    if code == 0xF3 and n == 3:
        return 'B:command H:count'
    if code == 0xF7:
        if not anocom.mission_reply(data):
            return ''
        if data[0] >= 2:
            spec += ' B:home_status,rtl,step,legs h:home_n,home_e,home_up,dest_n,dest_e,dest_up:m:100'
        if data[0] == 3:
            spec += ' H:heading:°:100'
        spec += ' H:crc16'
    return spec


@lru_cache(maxsize=512)
def ano_layout(spec):
    result = []
    for segment in spec.split():
        fmt, names, *scale = segment.split(':')
        for name in names.split(','):
            result.append((name, fmt, scale[0] if scale else '', float(scale[1]) if len(scale) > 1 else 1))
    return result


@lru_cache(maxsize=512)
def mav_layout(cls):
    result = []
    for i, name in enumerate(cls.ordered_fieldnames):
        typ = cls.fieldtypes[cls.fieldnames.index(name)]
        count = cls.array_lengths[i] or 1
        if typ == 'char':
            result.append((name, f'{count}s', '', 1))
        elif typ in MAV:
            for j in range(count):
                label = f'{name}[{j}]' if count > 1 else name
                result.append((label, MAV[typ], cls.fieldunits_by_name.get(name, ''), 1))
        else:
            break
    return result


def safe(value):
    if isinstance(value, bytes):
        return value.split(b'\0')[0].decode('utf8', errors='replace')
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, int) and abs(value) > 2**53-1:
        return str(value)
    return value


def describe(key, sample, only=None):
    """偏移从载荷首字节起算。MAVLink 2 的尾零仅在读取字段时补齐。"""
    raw, meta = sample
    if isinstance(raw, dict):
        if only is not None:
            return {k: raw[k] for k in only if k in raw}
        return dict(group='解码数据', name=meta, code=key, route='', protocol='解码', head=0,
                    size=None, payload=None, hex='', fields=[dict(name=k, type='bool' if isinstance(v, bool) else
                    'int' if isinstance(v, int) else 'number' if isinstance(v, float) else 'text',
                    unit='', raw=safe(v), value=safe(v), offset=None, width=None) for k, v in raw.items()])
    ano, v2 = raw[0] == 0xab, raw[0] == 0xfd
    if ano:
        code = raw[3]
        group, name, _ = ANO.get(code, ('其他', anocom.FUNC_NAMES.get(code, '未知功能码'), ''))
        head, data = 6, raw[6:-2]
        layout = ano_layout(ano_format(code, data))
        if code == 0xf7 and not layout:
            name += ' · 内容无效'
        route, label, protocol = f'{raw[1]:02X} → {raw[2]:02X}', f'0x{code:02X}', 'AnoCom'
        if '/' in key:
            name += ' #' + key.split('/')[1]
    else:
        head = 10 if v2 else 6
        data = raw[head:head+raw[1]]
        group = protocol = 'MAVLink 2' if v2 else 'MAVLink 1'
        route = f'SYS {raw[5]} · COMP {raw[6]}' if v2 else f'SYS {raw[3]} · COMP {raw[4]}'
        label, name = '#' + key.split(':')[-1], getattr(meta, 'msgname', 'UNKNOWN')
        layout = mav_layout(meta) if hasattr(meta, 'ordered_fieldnames') else []
    fields, values, offset = [], {}, 0
    for field, fmt, unit, div in layout:
        if only is not None and len(values) == len(only):
            return values
        width = struct.calcsize('<'+fmt)
        if offset + width > len(data) and not v2:
            break
        if only is None or field in only:
            block = data[offset:offset+width].ljust(width, b'\0')
            val = struct.unpack('<'+fmt, block)[0]
            value = val if div == 1 else val / div
            if ano and code == 0xf7 and ((fmt == 'h' and val == -32768) or (field == 'heading' and val == 65535)):
                value = None
            if only is None:
                fields.append(dict(name=field, type=TYPES.get(fmt, f'char[{width}]'), offset=offset, width=width,
                                   raw=safe(val), value=safe(value), unit=unit))
            else:
                values[field] = value
        offset += width
    for i in range(offset, len(data)):
        field = f'byte[{i}]'
        if only is None:
            fields.append(dict(name=field, type='uint8', offset=i, width=1, raw=data[i], value=data[i], unit=''))
        elif field in only:
            values[field] = data[i]
    if only is not None:
        return values
    return dict(group=group, name=name, route=route, code=label, protocol=protocol, head=head,
                size=len(raw), payload=len(data), hex=raw.hex(' ').upper(), fields=fields)
