"""用模拟串口与真实回环 UDP 验证 LinkHub 双协议链路。

@file test_protocol_bridge.py
@module LinkHub/协议回归
@brief 核对串口切换、协议转换、原帧转发与回程控制。
@details 测试通过真实 HTTP 切换模拟串口，并解析发到回环 UDP 的帧。
@frame 导航字段约定见 MOD-002 §0。
@units 断言按目标协议对应的缩放单位。
"""

import math
import socket
import struct
import time
import unittest
from collections import deque
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch

from server_fixture import LinkHubServerTest

from linkhub import core, mavlink_out
from linkhub.mavlink_input import AnoTelemetry, MavlinkStream, mavlink2 as mav
import anocom


def udp_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.settimeout(2)
    return sock


class SerialStub:
    def __init__(self, port, baud, timeout):
        if port == 'UNAVAILABLE':
            raise OSError('测试端口不可用')
        self.is_open = True
        self.rx = deque()
        self.tx = Queue()

    @property
    def in_waiting(self):
        return bool(self.rx)

    def read(self, count):
        return self.rx.popleft()

    def write(self, data):
        self.tx.put(bytes(data))
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False


class TelemetryConversion(unittest.TestCase):
    def test_crc_failure_resynchronizes_and_foreign_system_stays_native(self):
        primary = mav.MAVLink(None, srcSystem=42, srcComponent=1)
        foreign = mav.MAVLink(None, srcSystem=43, srcComponent=1)
        msg = mav.MAVLink_attitude_message(1, 0.3, 0, 0, 0, 0, 0)
        packet = msg.pack(primary)
        broken = packet[:-1] + bytes([packet[-1] ^ 1])
        parser = MavlinkStream()
        parsed = list(parser.feed(broken + packet + msg.pack(foreign)))
        self.assertEqual(parser.bad, 1)
        self.assertEqual([m.get_srcSystem() for m in parsed], [42, 43])
        converter = AnoTelemetry()
        self.assertEqual(len(converter.frames(parsed[0])), 1)
        self.assertEqual(converter.frames(parsed[1]), [])

    def test_imu_battery_gps_and_quaternion_units(self):
        sender = mav.MAVLink(None, srcSystem=42, srcComponent=1)
        converter = AnoTelemetry()
        messages = (
            mav.MAVLink_raw_imu_message(1, 1000, 0, -1000, 500, 0, -500, 0, 0, 0),
            mav.MAVLink_sys_status_message(0, 0, 0, 0, 12340, 257, 50, 0, 0, 0, 0, 0, 0),
            mav.MAVLink_gps_raw_int_message(1, 6, 282317257, 1129931140, 56830, 50, 60,
                                           400, 9000, 15, v_acc=1200, vel_acc=500),
            mav.MAVLink_attitude_quaternion_message(1, 0.8, 0.6, 0, 0, 0, 0, 0),
        )
        for msg in messages:
            wire = converter.frames(mav.MAVLink(None).parse_char(msg.pack(sender)))[0]
            frame = anocom.extract_frames(wire)[0][0]
            self.assertTrue(frame.valid)
            values = anocom.decode_frame(frame)
            if frame.func == anocom.FUNC_IMU_DATA:
                self.assertAlmostEqual(values['acc_z_ms2'], -9.81, places=2)
                self.assertAlmostEqual(values['gyro_x_dps'], math.degrees(0.5), delta=0.04)
            elif frame.func == anocom.FUNC_VOLT_CURR:
                self.assertEqual((values['bat_voltage_v'], values['bat_current_a']), (12.34, 2.57))
            elif frame.func == anocom.FUNC_GPS_INFO1:
                self.assertEqual((values['gps_fix'], values['gps_vel_e'], values['gps_vacc']), (6, 4.0, 1.2))
            else:
                self.assertEqual((values['qw'], values['qx']), (0.8, 0.6))


class ProtocolBridge(LinkHubServerTest):
    def setUp(self):
        self.enterContext(patch.object(core, 'serial', SimpleNamespace(Serial=SerialStub)))
        self.ano_client = self.enterContext(udp_socket())
        self.mav_client = self.enterContext(udp_socket())
        self.client_addr = self.mav_client.getsockname()
        link = core.LinkCore('FAKE', udp_local=self.ano_client.getsockname()[1],
                             udp_assistant=9, udp_cmd=0, enable_broadcast=False)
        link.set_modules(['relay', 'monitor', 'mavlink'])
        self.service.core = link
        self.service.mavout = mavlink_out.MavlinkOut(link, port=0, extra_targets=[self.client_addr])
        self.service.mavout.start()
        self.service.core.start()
        self.addCleanup(self._stop_bridge)
        self.sender = mav.MAVLink(None, srcSystem=42, srcComponent=1)

    def _stop_bridge(self):
        self.service.mavout.stop()
        self.service.core.stop()
        self.service.mavout = None
        self.service.core = None

    def _recv_message(self, name):
        parser = MavlinkStream()
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            for msg in parser.feed(self.mav_client.recv(4096)):
                if msg.get_type() == name:
                    return msg
        self.fail(f'未收到 {name}')

    def _switch(self, protocol, port='FAKE'):
        return self.post('/api/link/connect', {'port': port, 'protocol': protocol, 'baud': 57600})

    def test_mavlink_native_and_anocom_output_then_switch_back(self):
        endpoint = self.service.mavout.port
        self.assertEqual(self._switch('mavlink')[0], 200)
        self.assertEqual(self.service.mavout.port, endpoint)
        serial = self.service.core._ser
        attitude = mav.MAVLink_attitude_message(1, math.pi / 6, -math.pi / 9, 0.5, 0, 0, 0)
        # v1 与签名 v2 都必须保持原样，且不受串口分片边界影响。
        v1 = attitude.pack(self.sender, force_mavlink1=True)
        self.sender.signing.secret_key = b'K' * 32
        self.sender.signing.sign_outgoing = True
        position = mav.MAVLink_local_position_ned_message(2, 4, -5, -6, 1, 2, -3)
        signed = position.pack(self.sender)
        for part in (v1[:4], v1[4:] + signed[:9], signed[9:]):
            serial.rx.append(part)
        self.assertEqual(bytes(self._recv_message('ATTITUDE').get_msgbuf()), v1)
        self.assertEqual(bytes(self._recv_message('LOCAL_POSITION_NED').get_msgbuf()), signed)
        decoded = {}
        while len(decoded) < 3:
            frames, _ = anocom.extract_frames(self.ano_client.recv(4096))
            decoded.update({frame.func: anocom.decode_frame(frame) for frame in frames if frame.valid})
        self.assertEqual(decoded[3]['roll_deg'], 30)
        self.assertEqual(decoded[3]['pitch_deg'], -20)
        self.assertEqual(decoded[8]['rel_h_m'], 6)
        self.assertEqual(decoded[7]['vel_up_ms'], 3)
        status = self.get('/api/status')
        self.assertEqual(status['mavlink_rx'], {'ATTITUDE': 1, 'LOCAL_POSITION_NED': 1})
        self.assertEqual(self.get('/api/config')['config']['protocol'], 'mavlink')

        self.assertEqual(self._switch('anocom', port='UNAVAILABLE')[0], 500)
        self.assertEqual(self.get('/api/status')['protocol'], 'mavlink')
        self.assertTrue(self.get('/api/status')['running'])
        self.assertEqual(self._switch('anocom')[0], 200)
        self.assertEqual(self.service.mavout.port, endpoint)
        self.service.core._ser.rx.append(anocom.encode_frame(3, struct.pack('<3hB', 1250, 0, 0, 0)))
        result = self._recv_message('ATTITUDE')
        self.assertAlmostEqual(math.degrees(result.roll), 12.5, places=4)
        self.assertEqual(self.get('/api/status')['mavlink_rx'], {})

    def test_native_uplink_is_opt_in_and_forwards_complete_packets(self):
        self.assertEqual(self._switch('mavlink')[0], 200)
        serial = self.service.core._ser
        ping = mav.MAVLink_ping_message(1, 2, 0, 0).pack(self.sender)
        endpoint = ('127.0.0.1', self.service.mavout.port)
        self.mav_client.sendto(ping, endpoint)
        deadline = time.monotonic() + 2
        while self.service.mavout.rx_pkts == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.service.mavout.rx_pkts, 1)
        self.assertTrue(serial.tx.empty())
        status, body = self.post('/api/mavlink/config', {
            'port': endpoint[1], 'native_uplink': True,
            'targets': f'{self.client_addr[0]}:{self.client_addr[1]}'})
        self.assertEqual(status, 200, body)
        self.assertTrue(body['ok'], body)
        self.assertTrue(self.get('/api/mavlink')['native_uplink'])
        self.mav_client.sendto(ping[:-1], endpoint)
        self.mav_client.sendto(ping + ping, endpoint)
        self.assertEqual(serial.tx.get(timeout=2), ping + ping)
        self.assertTrue(serial.tx.empty())
