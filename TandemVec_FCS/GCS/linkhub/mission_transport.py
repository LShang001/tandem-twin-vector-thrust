"""@file mission_transport.py
@module LinkHub/双协议航点传输
@brief 共用 LinkCore 单读取线程与写锁，原生列表读写和授权控制分别确认。
@frame WGS84 经纬度及相对起飞点高度，局部向上与 NED 的 D 反向
@units 1e-7 度、cm、秒
@ref PROTOCOL-001
@see https://mavlink.io/en/services/mission.html
"""
from __future__ import annotations
import math
import struct
import threading
import anocom
from .mavlink_input import mavlink2 as m, complete_mavlink_datagram

PAYLOAD = 0xc731
SOURCE = (255, 190)
TARGET = (1, 1)
ANO_ROW = struct.Struct('<BiiiHH5B')


class ReplyTimeout(RuntimeError):
    """等待板端回执超时。与设备变化、权限或其他传输错误分开处理。"""


def reserved_mav(data):
    """原帧和 UDP 出口不能向飞控写入任务、虚拟摇杆或控制租约。"""
    if not complete_mavlink_datagram(data):
        return True
    start = 0
    while start < len(data):
        v2 = data[start] == 0xfd
        msg = int.from_bytes(data[start+7:start+10], 'little') if v2 else data[start+5]
        if msg in (39, 41, 44, 45, 69, 73, 385):
            return True
        start += data[start+1] + ((25 if data[start+2] & 1 else 12) if v2 else 8)
    return False


def ingest_mav(link, msg):
    if (msg.get_srcSystem(), msg.get_srcComponent()) != TARGET or (msg.target_system, msg.target_component) != SOURCE:
        return
    if msg.get_type() == 'TUNNEL':
        if msg.payload_type != PAYLOAD or msg.payload_length not in anocom.MISSION_REPLY_LENGTHS.values():
            return
        raw = bytes(msg.payload[:msg.payload_length])
        if not anocom.mission_reply(raw):
            return
        link._ingest_frame(anocom.encode_frame(0xf7, raw))
    elif msg.mission_type != 0:
        return
    with link._lock:
        pending = link._mission_wait
        if pending and pending[0](msg) and not pending[1]:
            pending[1].append(msg)
            pending[2].set()


def packet(link, msg):
    if link._mission_codec is None:
        link._mission_codec = m.MAVLink(None, srcSystem=SOURCE[0], srcComponent=SOURCE[1])
    encoder = link._mission_codec
    raw = msg.pack(encoder)
    encoder.seq = (encoder.seq + 1) & 255
    return raw


def exchange(link, msg, accept, timeout=.25, tries=6):
    event, result = threading.Event(), []
    with link._lock:
        if link._mission_wait is not None:
            raise RuntimeError('已有 MAVLink 事务')
        link._mission_wait = accept, result, event
    try:
        for _ in range(tries):
            link.send_raw(packet(link, msg))
            if event.wait(timeout):
                return result[0]
        raise ReplyTimeout('MAVLink 飞控未确认，请检查协议、地址和串口')
    finally:
        with link._lock:
            link._mission_wait = None


def control(link, data, matches, timeout=.23):
    if len(data)>128:
        raise ValueError('控制帧过长')
    cmd = m.MAVLink_tunnel_message(*TARGET, PAYLOAD, len(data), data.ljust(128, b'\0'))
    reply = exchange(link, cmd, lambda r:r.get_type()=='TUNNEL' and matches(bytes(r.payload[:r.payload_length])), timeout, 1)
    return anocom.mission_reply(bytes(reply.payload[:reply.payload_length]))


def ano(link, code, body, want, match):
    # 航点帧使用手册地址 FE→05，回执 05→FE。遥测仍为 05→FF。
    p = struct.pack('<BBBBH', 0xab, 0xfe, 5, code, len(body)) + body
    raw = p + bytes((anocom.sum_check(p), anocom.add_check(p)))
    for _ in range(4):
        r = link.request(raw, want, timeout=.25, match=match or (lambda d:d==bytes([code])+raw[-2:]))
        if r:
            return r.payload
    raise RuntimeError('ANO 航点超时，未确认写入或读回')


def validate(rows):
    if type(rows) is not list or not 1<=len(rows)<=128:
        raise ValueError('GPS 航点数量应为 1 至 128')
    out = []
    for row in rows:
        if type(row) is not dict or set(row) - {'lat','lon','alt','hold','speed'}:
            raise ValueError('GPS 航点字段不符')
        values = []
        for k,lo,hi,factor in [('lat',-90,90,1e7),('lon',-180,180,1e7),('alt',-1000,1000,100),
                               ('hold',0,20,10),('speed',.2,1,100)]:
            v = row.get(k, {'hold':0,'speed':.5}.get(k))
            if type(v) not in (float,int) or not lo<=v<=hi:
                raise ValueError('GPS 航点字段不合法 '+k)
            values.append(round(v*factor))
        out.append(tuple(values))
    return out


def gps_transfer(link, rows=None, home=None):
    """只在实时且上锁的飞控交换草案。写完逐项读回验证，任何上传均不触发飞行。"""
    with link._serial_write_lock:
        if (not link.running or link._mode!='telemetry' or link._board_port or link._replay is not None or
                not link._known_disarmed()):
            raise RuntimeError('航点交换需实时上锁状态，请退出回放/调试并检查连接')
        port=link._ser
        def ensure_ground():
            if (link._ser is not port or not link.running or not link._known_disarmed() or
                    link._mode!='telemetry' or 'monitor' not in link.modules):
                raise RuntimeError('连接或上锁状态变化，已中止航点传输')
        if link.protocol=='anocom':
            if rows is not None:
                checked = validate([home])+validate(rows)
                if any(r[3] for r in checked):
                    raise ValueError('ANO 手册未定义通用驻留指令，请将交换列表驻留设为 0')
                for i,(lat,lon,cm,_,speed) in enumerate(checked):
                    ensure_ground()
                    raw = ANO_ROW.pack(i,lon,lat,cm,speed,400,0,0,0,0,0)
                    ano(link,0x61,raw,0,None)
            count = ano(link,0x60,b'\xff',0x60,lambda p:len(p)==1)[0]
            if count>129:
                raise RuntimeError('ANO 航点数量超限')
            result = []
            for i in range(count):
                ensure_ground()
                raw = ano(link,0x60,bytes([i]),0x61,lambda p:len(p)==22 and p[0]==i)
                _,lon,lat,cm,speed,yaw,*cmd = ANO_ROW.unpack(raw)
                if rows is not None and (i>=len(checked) or (lat,lon,cm,0,speed)!=checked[i] or yaw!=400 or any(cmd)):
                    raise RuntimeError('ANO 航点读回不一致')
                result.append(dict(lat=lat/1e7,lon=lon/1e7,alt=cm/100,speed=speed/100,yaw=yaw,command=cmd))
            if rows is not None and len(result)!=len(checked):
                raise RuntimeError('ANO 航点数量不一致')
            return dict(home=result[0] if result else None,points=result[1:])
        if rows is not None:
            checked=validate(rows)
            count=len(checked)
            def requested(r):return r.get_type() in ('MISSION_REQUEST_INT','MISSION_ACK')
            reply=exchange(link,m.MAVLink_mission_count_message(*TARGET,count),requested,1.5)
            for _ in range(count*6+1):
                if reply.get_type()=='MISSION_ACK':
                    break
                ensure_ground()
                seq=reply.seq
                if seq>=count:
                    raise RuntimeError('无效航点请求')
                lat,lon,cm,hold,_=checked[seq]
                item=m.MAVLink_mission_item_int_message(*TARGET,seq,3,16,0,1,hold/10,0,0,math.nan,lat,lon,cm/100)
                reply=exchange(link,item,requested)
            if reply.get_type()!='MISSION_ACK' or reply.type!=m.MAV_MISSION_ACCEPTED:
                raise RuntimeError('MAVLink 拒绝航线或未完成传输')
        count_msg=exchange(link,m.MAVLink_mission_request_list_message(*TARGET),lambda r:r.get_type()=='MISSION_COUNT',1.5)
        if count_msg.count>128:
            raise RuntimeError('MAVLink 航点数量超限')
        result=[]
        for i in range(count_msg.count):
            ensure_ground()
            item=exchange(link,m.MAVLink_mission_request_int_message(*TARGET,i),
                          lambda r:r.get_type()=='MISSION_ITEM_INT' and r.seq==i)
            if item.frame not in (3,6) or item.command!=16 or not math.isfinite(item.z):
                raise RuntimeError('非相对高度航点')
            if rows is not None and (i>=len(checked) or (item.x,item.y,round(item.z*100),round(item.param1*10))!=checked[i][:4]):
                raise RuntimeError('MAVLink 航点读回不一致')
            result.append(dict(lat=item.x/1e7,lon=item.y/1e7,alt=round(item.z,2),hold=round(item.param1,1)))
        link.send_raw(packet(link,m.MAVLink_mission_ack_message(*TARGET,0)))
        if rows is not None and len(result)!=len(checked):
            raise RuntimeError('MAVLink 航点数量不一致')
        return dict(home=None,points=result)
