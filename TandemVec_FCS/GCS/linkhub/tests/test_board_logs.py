"""@file test_board_logs.py
@module LinkHub/板载日志回归
@brief 通过真实 HTTP 和 LinkCore 读线程验证分包、导出、回放与错误恢复。
@details 串口应答刻意在文本中间切开，最后一段同时包含二进制页面。
@frame N/A
@units 毫秒、PWM 微秒
"""
from collections import deque
import binascii
import struct
import time
from types import SimpleNamespace
from unittest.mock import patch
from urllib.request import urlopen

from server_fixture import LinkHubServerTest
from linkhub import core


def make_page():
    def seal(data):
        return data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))

    cols = 'roll_deg,pwm1_us,pwm2_us,pwm3_us,pwm4_us,pwm7_us,armed,' + ','.join(f'v{i}' for i in range(15))
    payload = seal(struct.pack('<3sHI225s', b'\xaa\x55S', 9, 120, cols.encode()))
    for i in range(8):
        payload += seal(struct.pack('<3sHI22f', b'\xaa\x55I', i, 120 + 5*i,
                                    -i, 500+i, 1250, 1500, 1900, 2500-i, 0, *([0] * 15)))
    payload += seal(struct.pack('<3sHII', b'\xaa\x55E', 9, 40, 8))
    header = seal(struct.pack('<4sIIIHHBB', b'UGL3', 31, 9, 120, 64, 24+len(payload), 1, 22))
    return (header + payload).ljust(2048, b'\xff')


class LogPort:
    def __init__(self, *args, **kwargs):
        self.rx = deque()
        self.sent = []
        self.is_open = True
        self.page = make_page()
        self.armed = 0
        self.nav_print = 0

    @property
    def in_waiting(self):
        return len(self.rx[0]) if self.rx else 0

    def read(self, n):
        return self.rx.popleft()

    def close(self):
        self.is_open = False

    def write(self, data):
        line = data.decode().strip()
        self.sent.append(line)
        if line == 'DBG':
            resp = b'[DBG] Debug mode ON\r\n'
        elif line == 'health':
            resp = f'[DBG] veh=CoaxialVTVL mode=0 unlock={self.armed} uptime_s=58\r\n'.encode()
        elif line == 'flash stat':
            resp = f'[DBG] ready=1 enabled=1\r\n[DBG] navPrint={self.nav_print}\r\n[DBG] busy=NO\r\n'.encode()
        elif line.startswith('flash index '):
            resp = b'[DBG] block=1 gen=31 flight=9 tms=120\r\n' if line == 'flash index 0' else b''
            resp += b'[DBG] index end\r\n'
        elif line == 'flash export 64 8':
            resp = b'[DBG] export start=64 count=8\r\n' + self.page + b'\xff' * (2048 * 7) + b'\r\n'
        elif line == 'exit':
            return len(data)
        else:
            raise AssertionError(line)
        self.rx.extend([resp[:10], resp[10:41], resp[41:]])
        while self.rx and not self.rx[-1]:
            self.rx.pop()
        return len(data)


class BoardLogs(LinkHubServerTest):
    def setUp(self):
        self.enterContext(patch.object(core, 'serial', SimpleNamespace(Serial=LogPort)))
        self.out = self.service._app_data_dir() / self._testMethodName
        self.out.mkdir(parents=True)
        self.service.OUTPUT_DIR = self.out
        self.link = self.service.core = core.LinkCore('FAKE', 4000000, udp_cmd=0, enable_broadcast=False)
        self.link.set_modules(['relay', 'monitor', 'record', 'analysis', 'diag'])
        self.link.start()
        self.port = self.link._ser
        self.addCleanup(self.link.stop)

    def test_usb_without_telemetry_download_and_replay(self):
        status, res = self.post('/api/flash/flights')
        self.assertEqual(status, 200, res)
        self.assertEqual(res['flights'], [dict(flight=9, generation=31, start_ms=120, blocks=1)])
        pick = res['flights'][0]
        for fmt in ['ulg', 'csv']:
            status, result = self.post('/api/flash/download', dict(pick, format=fmt))
            self.assertEqual(status, 200, result)
            self.assertEqual((result['rows'], result['complete'], result['raw_pwm']), (8, True, True))
            name = result['name']
            self.assertTrue(name.endswith('.'+fmt))
            with urlopen(self.base + '/download/' + name, timeout=5) as response:
                self.assertEqual(response.read(), (self.out / name).read_bytes())
            self.assertIn(name, [item['name'] for item in self.get('/api/record/list')['files']])
            status, replay = self.post('/api/record/replay', dict(file=name, speed=0))
            self.assertEqual(status, 200, replay)
            self.link._replay_thread.join(timeout=2)
            self.assertTrue(self.link.replay_state()['finished'])
            values = self.get('/api/analysis/series?channels=pwm7_us')['series']['pwm7_us']
            self.assertEqual(values, [[(120+i*5)/1000, 2500-i] for i in range(8)])
            self.post('/api/record/replay_stop')
            self.assertEqual(self.port.sent[-1], 'exit')
            self.assertEqual(self.link.mode, 'telemetry')
            self.assertIs(self.link._ser, self.port)

    def test_inspection_is_offline_and_keeps_replay(self):
        import nand_log
        raw = self.out / 'test.bin'
        raw.write_bytes(self.port.page)
        nand_log.decode(raw, self.out / 'test.ulg')
        self.link.replay_start(str(self.out / 'test.ulg'), 0)
        self.link._replay_thread.join(timeout=2)
        before = self.link.replay_state()
        status, result = self.post('/api/record/inspect', {'file': 'test.ulg'})
        self.assertEqual(status, 200, result)
        self.assertEqual(result['flight']['ports'], '1,2,3,4,7')
        self.assertEqual(result['flight']['requested'], 8)
        self.assertEqual([t['hz'] for t in result['topics']], [200, 200])
        self.assertEqual(self.link.replay_state(), before)
        self.assertFalse(self.port.sent)
        for path in ('../test.ulg', 'test.csv', str(self.out / 'test.ulg')):
            self.assertEqual(self.post('/api/record/inspect', {'file': path})[0], 400)
        (self.out / 'bad.ulg').write_bytes(b'broken')
        self.assertEqual(self.post('/api/record/inspect', {'file': 'bad.ulg'})[0], 400)
        self.assertEqual(self.post('/api/record/inspect', {'file': 'test.ulg'})[0], 200)

    def test_reject_armed_and_restore_session(self):
        self.link._latest[6] = {'unlocked': True}
        self.link._func_rx[6] = time.time()
        self.assertEqual(self.post('/api/flash/flights')[0], 409)
        self.assertFalse(self.port.sent)
        self.link._latest.clear()
        self.port.armed = 1
        self.assertEqual(self.post('/api/flash/flights')[0], 409)
        self.assertEqual(self.port.sent, ['DBG', 'health', 'exit'])
        self.assertEqual(self.link.mode, 'telemetry')

    def test_stale_index_and_crc_never_publish(self):
        pick = dict(flight=9, generation=30, start_ms=120)
        self.assertEqual(self.post('/api/flash/download', pick)[0], 409)
        self.assertFalse(any(cmd.startswith('flash export') for cmd in self.port.sent))
        pick['generation'] = 31
        page = bytearray(self.port.page)
        page[282] ^= 1
        self.port.page = bytes(page)
        self.assertEqual(self.post('/api/flash/download', pick)[0], 409)
        self.assertEqual(list(self.out.iterdir()), [])
        self.assertEqual(self.port.sent[-1], 'exit')
        self.assertEqual(self.link.mode, 'telemetry')
        self.assertEqual(self.get('/api/flash/progress')['phase'], 'idle')

    def test_navigation_print_would_corrupt_usb_export(self):
        self.port.nav_print = 1
        status, result = self.post('/api/flash/flights')
        self.assertEqual(status, 409)
        self.assertIn('prof nav off', result['error'])
        self.assertEqual(self.port.sent, ['DBG', 'health', 'flash stat', 'exit'])

    def test_cancel_and_exclusive_port(self):
        from linkhub.board_logs import session
        with session(self.link) as port:
            with self.assertRaises(RuntimeError):
                self.link.send_raw(b'other')
            self.assertEqual(self.post('/api/flash/flights')[0], 409)
            self.assertEqual(self.post('/api/flash/cancel')[0], 200)
            with self.assertRaisesRegex(RuntimeError, '取消'):
                port.write(b'health\n')
        self.assertEqual(self.port.sent, ['exit'])
        self.assertEqual(self.link.mode, 'telemetry')
