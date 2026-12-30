"""@file check_pilot_loop.py
@module 共轴真遥控双串口回归
@brief 在宿主真实 main.cpp 上重放接收机线帧与独立传感器流，绝不打开物理串口。
@frame FRD、NED，报告高度向上 @units s、m、µs @ref VER-014、MOD-002
"""
import argparse
import csv
import json
from pathlib import Path
import struct
import subprocess

if __package__:
    from .hil_proto import build_up_crsf, crc8_dvb_s2
    from .mission_bench import channels, frame
    from .pilot_bench import PilotLoop, STEP, HEADER, observation
else:
    from hil_proto import build_up_crsf, crc8_dvb_s2
    from mission_bench import channels, frame
    from pilot_bench import PilotLoop, STEP, HEADER, observation


class Host:
    """仅对接 fs_pilot 的标准输入输出，传感器口与接收机口不能混用。"""
    def __init__(self, binary, mode='pilot'):
        self.proc = subprocess.Popen([str(binary.resolve())] + ([] if mode=='pilot' else [mode]), stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.active = self.armed = False
        self.i = 0
        self.tx = bytearray()

    def send(self, usb=b'', rx=b''):
        self.proc.stdin.write(struct.pack('<HH', len(rx), len(usb)) + rx + usb)
        self.proc.stdin.flush()
        n, active, armed, sent = struct.unpack('<HHHH', self.proc.stdout.read(8))
        self.i += 1
        self.active, self.armed = bool(active), bool(armed)
        usb = self.proc.stdout.read(n)
        self.tx.extend(self.proc.stdout.read(sent))
        return usb

    def command(self, text):
        self.send(text.encode() + b'\n')
        for _ in range(30):
            self.send()

    def close(self):
        self.proc.stdin.close()
        if self.proc.wait(timeout=5) != 0:
            raise RuntimeError('宿主桥异常退出')
        self.proc.stdout.close()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def crsf(us):
    return build_up_crsf(us)[4:-2]  # 剥离旧 HIL 外壳，只给宿主 Serial1 接收机原帧


def verify_telemetry(raw, mavlink, seconds):
    """按接收机/EdgeTX 字段独立解码宿主 Serial1 TX。不能替代手台显示实测。"""
    if mavlink:
        from pymavlink.dialects.v20 import common
        decoder = common.MAVLink(None)
        messages = decoder.parse_buffer(raw) or []
        groups = {kind: [m for m in messages if m.get_type() == kind] for kind in
                  ('HEARTBEAT', 'ATTITUDE', 'BATTERY_STATUS', 'GPS_RAW_INT', 'GLOBAL_POSITION_INT', 'VFR_HUD')}
        require(all(groups.values()), 'MAVLink 回传缺少白名单帧')
        require(all(m.base_mode & common.MAV_MODE_FLAG_HIL_ENABLED for m in groups['HEARTBEAT']), '缺少 HIL 标记')
        require(any(m.satellites_visible == 18 and abs(m.lat/1e7 - 28.2) < .001 and
                    abs(m.lon/1e7 - 112.9) < .001 for m in groups['GPS_RAW_INT']), 'GPS 未使用注入定位')
        require(max(m.relative_alt for m in groups['GLOBAL_POSITION_INT']) > 3000, '缺少相对高度')
        require(max(abs(m.vz) for m in groups['GLOBAL_POSITION_INT']) > 10, '垂速没有更新')
        require(max(abs(m.roll) for m in groups['ATTITUDE']) > .01, '飞控姿态没有传给接收机')
    else:
        groups = {t: [] for t in (0x02, 0x08, 0x09, 0x1e, 0x21)}
        i = 0
        while i < len(raw):
            n = raw[i + 1] + 2
            packet = raw[i:i+n]
            require(len(packet) == n and packet[0] == 0xc8 and 4 <= n <= 64 and
                    crc8_dvb_s2(packet[2:-1]) == packet[-1], 'Serial1 回传帧校验错误')
            groups[packet[2]].append(packet[3:-1])
            i += n
        for kind in (8, 9, 0x1e):
            require(24 < len(groups[kind]) / seconds < 26, '25 Hz 定时任务未按期发送')
        require(groups[0x21] and all(p.startswith(b'SIM ') and p.endswith(b'\0') and len(p)<=14
                                    for p in groups[0x21]), '专用模式标识丢失或被截断')
        require(b'SIM POS\0' in groups[0x21] and b'SIM LOCK\0' in groups[0x21], '定点/锁定状态未回传')
        gps = [struct.unpack('>iiHHHB', p) for p in groups[2]]
        require(any(abs(m[0]/1e7 - 28.2) < .001 and abs(m[1]/1e7 - 112.9) < .001 and
                    m[5] == 18 for m in gps), 'GPS 错用了硬件无定位数据')
        require(all(m[4] == 1000 for m in gps if m[5] == 0), '失锁高度被错误解释为 −1000 m')
        baro = [struct.unpack('>Hh', p) for p in groups[9]]
        require(max(v[0]-10000 for v in baro) > 30 and max(v[1] for v in baro)>10, '高度/垂速未回传')
        require(max(abs(struct.unpack('>hhh', p)[1]) for p in groups[0x1e]) > 100, '滚转角未回传')
        require(all(len(p) == 8 for p in groups[8]), '电源帧长度错误')
    print('TX', {t:len(g) for t,g in groups.items()}, round(len(raw)/seconds,2), 'B/s', flush=True)


def verify_landing(binary, plant, noisy):
    """低空收油触地。检查速度在接地点的变化也通过模拟加速度计进入真实导航。"""
    host = Host(binary)
    loop = PilotLoop(plant, noisy=noisy)
    arm = cut = touch = None
    rc = channels()
    peak_error = speed = 0.
    try:
        host.command('DBG')
        host.command('hil pilot')
        for i in range(16000):
            t = i*STEP
            if arm is None and t>=5 and loop.last and loop.last[24]==3:
                arm=t
            if arm is not None:
                rc[4],rc[6]=2000,988
                if t-arm>.35 and cut is None:
                    rc[2]=1920
                    if loop.last[32]>=1.2:
                        cut=t
                if cut is not None:
                    rc[2]=988
            for row in loop.read(host.send(loop.inject(), crsf(rc) if i%8==0 else b''), t):
                speed=max(speed,row[35])
                if cut is not None and touch is None and row[32]==0:
                    touch=t
                if touch is not None:
                    peak_error=max(peak_error,abs(row[32]-row[16]))
            if touch is not None and t-touch>3:
                break
        require(touch is not None and speed>6 and t-touch>3, '未覆盖高速下沉触地和恢复段')
        require(peak_error<.8, f'接地后高度估计偏差过大 {peak_error:.3f} m')
        print(f'LANDING PASS impact={speed:.3f} m/s peak_error={peak_error:.3f} m',flush=True)
    finally:
        host.close()


def run(binary, plant, noisy=False, output=None, mavlink=False):
    if mavlink:
        from pymavlink.dialects.v20 import common
        sender = common.MAVLink(None, srcSystem=255, srcComponent=1)

        def encode(us):
            return sender.rc_channels_override_encode(1, 1, *us, 0, 0).pack(sender)
    else:
        encode = crsf
    loop = PilotLoop(plant, noisy=noisy)
    host = Host(binary)
    rows = []
    try:
        host.command('DBG')
        if mavlink:
            host.command('rcproto mavlink')
        host.command('hil on')
        require(not host.active, '专用镜像接受了普通注入模式')
        host.command('hil pilot')
        require(host.active, '宿主 Serial8 无法进入真遥控 HIL')
        host.tx.clear()
        hold = channels(); hold[2] = 988  # 真实 ELRS 低位，避免 CRSF 量化后出现 999 哨兵
        high = channels(True, 1900, True)
        bad = frame(2, struct.pack('<16H', *high)) + build_up_crsf(high)
        armed_at = lift = hover = None
        phase = ''
        for i in range(800 * 34):
            t = i * STEP
            us = hold[:]
            if t < 1:
                us = None
            elif t < 2:
                us = high[:]
            elif armed_at is not None:
                us = channels(True, 1500 if hover is not None else 1920, True)
                us[6] = 1900  # 实际遥控器三档开关的高位，CH6 同时为高也必须保持定点
                if t - armed_at < .5:
                    us[2] = us[5] = 1000
                if hover is not None:
                    elapsed = t - hover
                    if 2 <= elapsed < 3: us[0] = 1630
                    if 5 <= elapsed < 5.6: us = None
                    if elapsed >= 6: us = hold[:]
            elif t > 5 and loop.last and loop.last[24] == 3:
                armed_at = t
                us[4] = 1800
            usb = loop.inject() + (bad if i == 150 else b'')
            rx = encode(us) if us and i % 8 == 0 else b''
            if mavlink and i == 100:
                rx = encode([1500] + [0] * 15)  # 不完整 override 不能使旧通道续期
            tail = host.send(usb, rx)
            for r in loop.read(tail, t):
                rows.append(r)
                require(r[25] == int(mavlink), '实际解析器与回放协议不一致')
                if t < 1: require(not r[6] and not r[29], 'USB 遥控伪装成了真实接收机')
                if armed_at is None: require(not r[4], '未通过低档复位就解锁')
                if lift is None and r[32] > .5: lift = t
                if hover is None and r[16] > 4: hover = t
                current = (r[24], r[4], r[5], r[6], r[26])
                if phase != current or len(rows) % 400 == 0:
                    print(round(t,3),current,'flags',hex(r[3]),'h',round(r[32],2),round(r[16],2),
                          'rc', r[52:61], 'out', [round(v,2) for v in r[10:14]],'drop',r[23],flush=True)
                    phase = current
            if hover is not None and t - hover > 7: break
        require(hover is not None, '虚拟飞行没有达到目标高度')
        flying = [r for r in rows if hover + 1.5 <= r[1] < hover + 5.]
        require(flying and all(r[5] == 1 and r[4] for r in flying), '高档意外进入外部制导或手动')
        require(max(r[31] for r in flying) - flying[0][31] > .15 and
                max(r[50] for r in flying) > .5 and max(r[52] for r in flying) > 1600,
                '横滚杆未通过真实分配、舵机响应改变模型的横向位移')
        require(all(r[4] == 0 for r in rows if hover + 5.7 <= r[1] < hover + 6.), '断链高档重连发生重解锁')
        require(any(r[24] == 5 and r[26] for r in rows), '空中断链未进入失控计划')
        require(not rows[-1][4] and rows[-1][6], '高档重连应保持上锁')
        require(rows[-1][23] == 2 and loop.parser.bad == 0, '拒绝 USB 遥控的计数不正确')
        require(loop.sensors.sent[2] == 0 and loop.sensors.sent[4] == 0, 'PC 闭环错误生成了遥控帧')
        verify_telemetry(host.tx, mavlink, t)
        host.command('hil off')
        require(not host.active and not host.armed, '正常退出未上锁')
        # 只有连续 300 ms 新物理低档帧才允许重启训练。单帧保持不得通过。
        host.send(rx=encode(hold))
        host.command('DBG')
        host.command('hil pilot')
        require(not host.active, '单帧低档不应通过复位门')
        for i in range(320): host.send(rx=encode(hold) if i%8==0 else b'')
        host.command('hil pilot')
        require(host.active, '保持在线的接收机无法重入')
        again = PilotLoop(plant, noisy=False)
        for i in range(160):
            tail = host.send(again.inject() if i < 40 else b'', encode(hold) if i % 8 == 0 else b'')
            list(again.read(tail, i * STEP))
        require(again.last and again.last[6] and again.last[29], '接收机缺少第二个建链沿导致丢失')
        require(not host.active and not host.armed, '遥控仍在线时注入超时未上锁')
        print('PASS', loop.stats(), 'lift', lift, 'hover', hover, flush=True)
    finally:
        host.close()
        if output and rows:
            with output.open('x', newline='', encoding='utf8') as stream:
                writer = csv.writer(stream); writer.writerow(HEADER); writer.writerows(rows)
            with output.with_suffix('.json').open('x', encoding='utf8') as stream:
                json.dump(dict(schema='linkhub.twin/1', source='sil', label='宿主 Serial1 接收机线帧回放',
                               frames=[observation(row) for row in rows[::4]]), stream, ensure_ascii=False)


    if not mavlink:
        verify_landing(binary, plant, noisy)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('binary', type=Path)
    ap.add_argument('plant', type=Path)
    ap.add_argument('--mavlink', action='store_true')
    ap.add_argument('--noisy', action='store_true')
    ap.add_argument('--output', type=Path)
    run(**vars(ap.parse_args()))
