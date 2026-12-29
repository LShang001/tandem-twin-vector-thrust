# -*- coding: utf-8 -*-
"""MAVLink 出口契约测试：AnoCom 解码值 → MAVLink v2 字节，用 pymavlink 反向解析核对。

跑法：py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -v
不碰串口、不碰用户服务：假 core 注入固定遥测，端口 14650。

@file test_mavlink_out.py
@module LinkHub/协议回归
@brief 核对 MAVLink 出口编码、路由和边界。
@details 对回环 UDP 的遥测数据报执行反向解码。
@frame MAVLink 遥测坐标约定见 REF-116。
@units 按 MAVLink 公共消息定义断言。
"""
from __future__ import annotations

import io
import json
import math
import socket
import sys
import time
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # GCS 目录
from linkhub import mavlink_out as MO  # noqa: E402
from pymavlink.dialects.v20 import common as m2  # noqa: E402

PORT = 14650

# 固定遥测：每个值都选成能反推出精确期望的整数/整数倍
TELE = {
    '1': {'acc_x_ms2': 9.80665, 'acc_y_ms2': 0.0, 'acc_z_ms2': -9.80665,
          'gyro_x_dps': 57.29578, 'gyro_y_dps': 0.0, 'gyro_z_dps': -57.29578},
    '3': {'roll_deg': 28.6478898, 'pitch_deg': -14.3239449, 'heading_deg': 90.0},
    '5': {'alt_fu_m': 12.345, 'alt_bar_m': 12.0},
    '6': {'flight_mode': 3, 'unlocked': True},
    '7': {'vel_n_ms': 1.0, 'vel_e_ms': 2.0, 'vel_up_ms': 0.5},
    '8': {'rel_n_m': 1.0, 'rel_e_m': 2.0, 'rel_h_m': 12.345},
    '13': {'bat_voltage_v': 12.6, 'bat_current_a': 3.5, 'p1_mpa': 4.2, 'p2_mpa': 4.1},
    '48': {'gps_fix': 6, 'gps_sats': 12, 'gps_lat': 28.2317257,
           'gps_lon': 112.993114, 'gps_alt_m': 56.83,
           'gps_pdop': 1.3, 'gps_sacc': 1.7, 'gps_vacc': 2.1,
           'gps_vel_n': 1.0, 'gps_vel_e': 2.0},
    '64': {f'rc{i}': 1000 + i * 50 for i in range(1, 11)},
    '241': {'heading_deg': 90.0, 'motor_front_pct': 40.0, 'motor_rear_pct': 60.0},
}


class FakeCore:
    def __init__(self, tele):
        self._t = tele

    def telemetry(self):
        return self._t


def _collect(sock, seconds=3.0):
    """收包并用 pymavlink 逐条解析，返回 {消息类型: 最新消息}"""
    parser = m2.MAVLink(io.BytesIO())
    parser.robust_parsing = True
    got = {}
    t_end = time.time() + seconds
    sock.settimeout(0.3)
    while time.time() < t_end:
        try:
            data, _ = sock.recvfrom(8192)
        except socket.timeout:
            continue
        # parse_buffer 返回 None 或消息列表；半帧缓冲由 pymavlink 内部维护
        msgs = parser.parse_buffer(data)
        if not msgs:
            continue
        for msg in msgs:
            got[msg.get_type()] = msg
    return got


class MavlinkOutContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cls.cli.bind(('127.0.0.1', 0))
        cls.cli_addr = cls.cli.getsockname()
        cls.out = MO.MavlinkOut(FakeCore(TELE), port=PORT, rate_hz=20.0)
        cls.out.start()
        # 客户端先发心跳，让出口学到对端地址（pymavlink 的发送字节写在 file 对象里）
        sink = io.BytesIO()
        hb = m2.MAVLink(sink)
        hb.srcSystem = 255
        hb.srcComponent = 190
        hb.heartbeat_send(m2.MAV_TYPE_GCS, m2.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
        hb_bytes = sink.getvalue()
        for _ in range(4):
            cls.cli.sendto(hb_bytes, ('127.0.0.1', cls.out.port))
            time.sleep(0.25)
        cls.got = _collect(cls.cli, 3.0)

    @classmethod
    def tearDownClass(cls):
        cls.out.stop()
        cls.cli.close()

    def test_heartbeat_identity(self):
        hb = self.got.get('HEARTBEAT')
        self.assertIsNotNone(hb, f'未收到 HEARTBEAT，实收 {sorted(self.got)}')
        self.assertEqual(hb.type, m2.MAV_TYPE_VTOL_DUOROTOR)
        self.assertEqual(hb.custom_mode, 3)
        self.assertTrue(hb.base_mode & m2.MAV_MODE_FLAG_SAFETY_ARMED)
        self.assertTrue(hb.base_mode & m2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
        self.assertEqual(hb.mavlink_version, 3)

    def test_attitude_units_rad(self):
        a = self.got.get('ATTITUDE')
        self.assertIsNotNone(a, '未收到 ATTITUDE')
        self.assertAlmostEqual(a.roll, 0.5, places=3)          # 28.6479° = 0.5 rad
        self.assertAlmostEqual(a.pitch, -0.25, places=3)
        self.assertAlmostEqual(a.yaw, math.pi / 2, places=3)
        self.assertAlmostEqual(a.rollspeed, 1.0, places=3)      # 57.2958 °/s = 1 rad/s
        self.assertAlmostEqual(a.yawspeed, -1.0, places=3)

    def test_global_position_units(self):
        g = self.got.get('GLOBAL_POSITION_INT')
        self.assertIsNotNone(g, '未收到 GLOBAL_POSITION_INT')
        self.assertEqual(g.lat, 282317257)                      # 度×1e7
        self.assertEqual(g.lon, 1129931140)
        self.assertEqual(g.relative_alt, 12345)                 # mm
        self.assertEqual(g.vx, 100)                             # cm/s
        self.assertEqual(g.vy, 200)
        self.assertEqual(g.vz, -50)                             # 向上 0.5 → 向下 -0.5
        self.assertEqual(g.hdg, 9000)                           # cdeg

    def test_sys_status_battery(self):
        s = self.got.get('SYS_STATUS')
        self.assertIsNotNone(s, '未收到 SYS_STATUS')
        self.assertEqual(s.voltage_battery, 12600)              # mV
        self.assertEqual(s.current_battery, 350)                # cA

    def test_gps_raw_fix_and_sats(self):
        g = self.got.get('GPS_RAW_INT')
        self.assertIsNotNone(g, '未收到 GPS_RAW_INT')
        self.assertEqual(g.fix_type, m2.GPS_FIX_TYPE_RTK_FIXED)  # AnoCom fix=6 直通
        self.assertEqual(g.satellites_visible, 12)
        self.assertEqual(g.lat, 282317257)
        # 匿名帧的 PDOP 不用于代填 HDOP 或 VDOP。
        self.assertEqual(g.eph, 65535)
        self.assertEqual(g.epv, 65535)
        # gps_sacc 是速度精度 1.7 m/s → vel_acc 1700 mm/s；gps_vacc 2.1 m → v_acc 2100 mm
        self.assertEqual(g.vel_acc, 1700)
        self.assertEqual(g.v_acc, 2100)
        self.assertEqual(g.h_acc, 0)

    def test_raw_imu_mg_and_mrad(self):
        r = self.got.get('RAW_IMU')
        self.assertIsNotNone(r, '未收到 RAW_IMU')
        self.assertEqual(r.xacc, 1000)                           # 1g → 1000 mG
        self.assertEqual(r.zacc, -1000)
        self.assertEqual(r.xgyro, 1000)                          # 1 rad/s → 1000 mrad/s

    def test_rc_channels(self):
        rc = self.got.get('RC_CHANNELS')
        self.assertIsNotNone(rc, '未收到 RC_CHANNELS')
        self.assertEqual(rc.chancount, 10)
        self.assertEqual(rc.chan1_raw, 1050)
        self.assertEqual(rc.chan10_raw, 1500)

    def test_vfr_hud(self):
        v = self.got.get('VFR_HUD')
        self.assertIsNotNone(v, '未收到 VFR_HUD')
        self.assertAlmostEqual(v.groundspeed, math.hypot(1.0, 2.0), places=2)
        self.assertEqual(v.throttle, 50)                         # (40+60)/2
        self.assertAlmostEqual(v.alt, 12.345, places=2)
        self.assertAlmostEqual(v.climb, 0.5, places=2)

    def test_home_position_locked(self):
        h = self.got.get('HOME_POSITION')
        self.assertIsNotNone(h, '未收到 HOME_POSITION')
        self.assertEqual(h.latitude, 282317257)
        self.assertEqual(h.altitude, 56830)                      # mm

    def test_frequencies_and_status(self):
        st = self.out.status()
        self.assertTrue(st['running'])
        self.assertEqual(st['tx_bytes'] > 0, True)
        self.assertGreaterEqual(st['tx_pkts'], 4)
        self.assertIn('ATTITUDE', st['sent'])
        self.assertLessEqual(st['sent']['HEARTBEAT'], 6)          # 3s 内约 3 条
        self.assertGreaterEqual(st['sent']['ATTITUDE'], 20)       # 10Hz × 3s
        self.assertIsNotNone(st['home'])
        self.assertEqual(st['home']['lat'], 28.2317257)

    def test_no_pymavlink_graceful(self):
        with patch.object(MO, 'mavlink2', None):
            with self.assertRaisesRegex(RuntimeError, 'pymavlink'):
                MO.MavlinkOut(None)


class EdgeCases(unittest.TestCase):
    """边界回归：断链不发假数据 / NaN 清洗 / 角度归一 / 端口顺延。"""

    @staticmethod
    def _run(core, seconds=1.6):
        cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cli.bind(('127.0.0.1', 0))
        out = MO.MavlinkOut(core, port=0, rate_hz=20.0)
        out.start()
        sink = io.BytesIO()
        hb = m2.MAVLink(sink)
        hb.srcSystem = 255
        hb.srcComponent = 190
        hb.heartbeat_send(m2.MAV_TYPE_GCS, m2.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
        # 首拍没有客户端，先学地址再等几拍
        real_port = out.port
        cli.sendto(sink.getvalue(), ('127.0.0.1', real_port))
        time.sleep(0.2)
        cli.sendto(sink.getvalue(), ('127.0.0.1', real_port))
        got = _collect(cli, seconds)
        st = out.status()
        out.stop()
        cli.close()
        return got, st

    def test_stale_link_only_heartbeat(self):
        """链路从未收到帧：只发心跳并标 CRITICAL，绝不发 0 值假姿态。"""
        class DeadCore:
            _last_rx_ms = 0.0

            def telemetry(self):
                return {}

        got, st = self._run(DeadCore())
        self.assertIn('HEARTBEAT', got)
        self.assertNotIn('ATTITUDE', got, f'断链却发了姿态：{sorted(got)}')
        self.assertNotIn('RAW_IMU', got)
        self.assertTrue(st['stale'])
        self.assertEqual(got['HEARTBEAT'].system_status, m2.MAV_STATE_CRITICAL)

    def test_nan_inf_sanitized_and_angles_wrapped(self):
        """NaN/Inf 不能原样发出；越界航向归一化到 [-π, π]。"""
        class BadCore:
            _last_rx_ms = time.time() * 1000.0   # 链路新鲜

            def telemetry(self):
                return {'3': {'roll_deg': float('nan'), 'pitch_deg': float('inf'),
                              'heading_deg': 999.0},
                        '1': {'acc_x_ms2': float('nan'), 'gyro_y_dps': 1e9}}

        got, st = self._run(BadCore())
        att = got.get('ATTITUDE')
        self.assertIsNotNone(att, '未收到 ATTITUDE')
        self.assertEqual(att.roll, 0.0)
        self.assertEqual(att.pitch, 0.0)
        self.assertTrue(-math.pi <= att.yaw <= math.pi, f'yaw 越界 {att.yaw}')
        # 999° = 2×360° + 279°，归一到 [-π, π] 即 −81°
        self.assertAlmostEqual(att.yaw, math.radians(-81.0), places=3)
        imu = got.get('RAW_IMU')
        self.assertIsNotNone(imu)
        self.assertEqual(imu.xacc, 0)                    # NaN → 0
        self.assertEqual(imu.ygyro, 32767)               # 1e9 钳到 int16 上限
        self.assertEqual(st['errors'], [])

    def test_single_frame_type_stale_is_dropped(self):
        """链路在线但姿态帧单独断流：不再发 ATTITUDE，其余新鲜帧照常发。"""
        class PartialCore:
            _last_rx_ms = time.time() * 1000.0   # 整条链路仍在收字节

            def telemetry(self):
                return TELE

            def func_age_ms(self, func):
                return 5000.0 if func == 3 else 10.0

        got, _ = self._run(PartialCore())
        self.assertNotIn('ATTITUDE', got, '姿态帧已过期却仍在发')
        self.assertIn('RAW_IMU', got)
        self.assertIn('HEARTBEAT', got)

    def test_port_taken_falls_back(self):
        """端口被占必须真顺延（不靠 SO_REUSEADDR 假绑定）。"""
        # 让系统分配占用端口，留出顺延空间。两个独立回归进程不争抢同一编号。
        for _ in range(10):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as blocker:
                blocker.bind(('0.0.0.0', 0))
                port = blocker.getsockname()[1]
                if port > 65526:
                    continue
                out = MO.MavlinkOut(FakeCore(TELE), port=port, rate_hz=20.0)
                out.start()
                try:
                    self.assertGreater(out.port, port, '端口被占却没顺延')
                    self.assertLessEqual(out.port, port + 9)
                finally:
                    out.stop()
                return
        self.fail('没有找到可用的 UDP 测试起始端口')


class FakeSock:
    """收集 sendto 的替身：测完整「编码 → 发送」路径，不需要真占端口。"""

    def __init__(self):
        self.sent = []

    def sendto(self, data, addr):
        self.sent.append((data, addr))
        return len(data)


class Handshake(unittest.TestCase):
    """客户端握手的回包字段：TIMESYNC 必须回显 tc1，PING 必须回给发问方。"""

    def _out(self):
        out = MO.MavlinkOut(FakeCore(TELE), port=14690)
        out._sock = FakeSock()
        # 假装客户端已学：回包才能真的进发送路径
        out._clients[('127.0.0.1', 5555)] = time.time()
        return out

    def _parse(self, out):
        parser = m2.MAVLink(io.BytesIO())
        msgs = []
        for data, _ in out._sock.sent:
            msgs.extend(parser.parse_buffer(data) or [])
        return msgs

    def test_timesync_echoes_tc1(self):
        out = self._out()
        sink = io.BytesIO()
        cli = m2.MAVLink(sink)
        cli.srcSystem = 255
        cli.srcComponent = 190
        cli.timesync_send(123456789, 0)
        out._handle_incoming(sink.getvalue(), ('127.0.0.1', 5555))
        msgs = [m for m in self._parse(out) if m.get_type() == 'TIMESYNC']
        self.assertTrue(msgs, '未回 TIMESYNC')
        self.assertEqual(msgs[0].tc1, 123456789, 'tc1 未原样回显')
        self.assertGreater(msgs[0].ts1, 0, 'ts1 未填回包时刻')

    def test_ping_replies_to_asker(self):
        out = self._out()
        sink = io.BytesIO()
        cli = m2.MAVLink(sink)
        cli.srcSystem = 255
        cli.srcComponent = 190
        cli.ping_send(1000, 42, 1, 1)
        out._handle_incoming(sink.getvalue(), ('127.0.0.1', 5555))
        msgs = [m for m in self._parse(out) if m.get_type() == 'PING']
        self.assertTrue(msgs, '未回 PING')
        self.assertEqual(msgs[0].seq, 42)
        self.assertEqual(msgs[0].target_system, 255, 'PING 回给了自己')
        self.assertEqual(msgs[0].target_component, 190)


if __name__ == '__main__':
    unittest.main()
