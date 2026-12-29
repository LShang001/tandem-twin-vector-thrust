"""@file test_record_replay.py
@module LinkHub/记录回放回归
@brief 对拍双协议记录文件、回放控制、定位精度、写盘故障和来源隔离。
@frame 记录时钟 @units 毫秒、伏、安、度
"""
import csv
import io
from pathlib import Path
import struct
from unittest.mock import patch

from pyulog import ULog
from server_fixture import LinkHubServerTest
from linkhub import core
from linkhub.mavlink_input import mavlink2 as mav
from flight_ulog import TELEMETRY_FIELDS, inspect_ulog
import anocom as ano


def battery(current):
    return ano.encode_frame(13, struct.pack('<5H', 1235, current, 0, 0, 1))


class RecordReplay(LinkHubServerTest):
    def setUp(self):
        self.out = self.service.OUTPUT_DIR = self.service._app_data_dir() / self._testMethodName
        self.out.mkdir(parents=True, exist_ok=True)
        self.link = self.service.core = core.LinkCore('offline')
        self.link.set_modules(['monitor', 'record', 'analysis'])
        self.addCleanup(self.link.stop)

    def test_ulog_rate_and_live_roundtrip(self):
        self.assertEqual(set(TELEMETRY_FIELDS), set(ano.DECODERS))
        link = self.link
        with patch.object(self.service, '_linked', return_value=None):
            status, state = self.post('/api/record/start', {'file': '瞬态', 'format': 'ulg'})
        self.assertEqual(status, 200, state)
        for i in range(600):
            link._ingest_frame(ano.encode_frame(1, struct.pack('<6hb', i, 0, 0, 0, 0, 0, 0)))
            if i % 20 == 0:
                link._ingest_frame(battery(i))
        link._ingest_frame(ano.encode_frame(0x20, struct.pack('<8H', 1300, 2500, 0, 0, 0, 0, 0, 0)))
        link._ingest_frame(ano.encode_frame(0xf1, bytes(range(12))))
        stopped = self.post('/api/record/stop')[1]['last']
        self.assertEqual((stopped['written'], stopped['dropped']), (632, 0))
        path = self.out / '瞬态.ulg'
        log = ULog(str(path))
        self.assertFalse(log.file_corruption)
        self.assertEqual(len(log.get_dataset('linkhub_01').data['timestamp']), 600)
        self.assertEqual(inspect_ulog(path)['telemetry']['rows'], 632)
        self.assertEqual(log.get_dataset('linkhub_f1').data['f1_byte11'][0], 11)
        state = link.replay_start(str(path), 0)
        link._replay_thread.join(2)
        self.assertTrue(link.replay_state()['finished'])
        self.assertEqual([v for _, v in link.hist_raw('bat_current_a')], [i/100 for i in range(0,600,20)])
        self.assertEqual([v for _, v in link.hist_raw('acc_x_ms2')], [i/100 for i in range(600)])
        self.assertEqual(link.telemetry()['replay']['output1_raw'], 1300)
        self.assertNotIn('pwm1_us', link.telemetry()['replay'])
        link.replay_control(state['id'], paused=True, step=-1)
        self.assertNotIn('f1_byte11', link.telemetry()['replay'])
        self.assertEqual(link.replay_state()['index'], 631)

    def test_seek_pause_no_future_and_invalid_replacement(self):
        p = self.out / 'old.csv'
        p.write_text('t_ms,roll_deg\n500,1\n1500,2\n5500,8\n', encoding='utf-8-sig')
        status, opened = self.post('/api/record/replay', {'file': p.name, 'speed': 1})
        self.assertEqual(status, 200, opened)
        self.assertEqual(opened['duration_ms'], 5000)
        sid = opened['id']
        def control(**fields):
            code, data = self.post('/api/record/replay_control', dict(id=sid, **fields))
            self.assertEqual(code, 200, data)
            return data
        info = control(position_ms=1290, paused=True, speed=4)
        self.assertEqual((info['index'],info['position_ms'],info['speed']), (2,1000,4))
        self.assertTrue(info['paused'])
        self.link._ingest_frame(battery(111))
        self.assertFalse(self.link.hist_raw('bat_current_a'))
        self.assertEqual(self.link.hist_raw('roll_deg'), [(.5,1),(1.5,2)])
        self.assertTrue(control(step=1)['finished'])
        self.assertFalse(control(step=-1)['finished'])
        self.assertEqual(control(position_ms=0)['index'], 1)
        self.assertEqual(self.link.hist_raw('roll_deg'), [(.5,1)])
        self.assertEqual(self.post('/api/record/replay_control', dict(id='stale', speed=2))[0],409)
        self.assertEqual(self.post('/api/record/replay_stop?session_id=stale')[0],409)
        (self.out / 'invalid.csv').write_text('time,b\n1,2\n')
        self.assertEqual(self.post('/api/record/replay', {'file':'invalid.csv'})[0],400)
        self.assertEqual(self.link.replay_state()['id'],sid)
        control(paused=False, speed=0)
        self.link._replay_thread.join(2)
        self.assertTrue(self.link.replay_state()['finished'])
        control(position_ms=0, speed=50, paused=False)
        self.link._replay_thread.join(2)
        self.assertEqual(self.link.telemetry()['replay']['roll_deg'], 8)
        self.link.replay_stop()
        self.assertNotIn('replay', self.link.telemetry())

    def test_csv_current_collision_and_busy(self):
        path = self.out / 'current.csv'
        path.write_text('original')
        new = self.link.record_start(str(path))
        self.assertNotEqual(path, Path(new))
        self.link._ingest_frame(battery(257))
        self.assertEqual(self.post('/api/record/replay', {'file':path.name})[0],409)
        with self.assertRaises(RuntimeError):
            self.link.record_start(str(path))
        self.assertTrue(self.link.record_state()['on'])
        self.link.record_stop()
        self.assertEqual(path.read_text(),'original')
        with open(new, encoding='utf8') as f:
            self.assertEqual(float(next(csv.DictReader(f))['bat_current_a']), 2.57)
        self.link.replay_start(new, 1)
        self.assertEqual(self.link.telemetry()['replay']['bat_current_a'], 2.57)

    def test_mavlink_tlog_exact_raw_and_per_message_timing(self):
        link = core.LinkCore('offline', protocol='mavlink')
        link.set_modules(['monitor','record'])
        self.addCleanup(link.stop)
        path = Path(link.record_start(str(self.out / 'mav.tlog')))
        sender = mav.MAVLink(None, srcSystem=42, srcComponent=1)
        attitude = mav.MAVLink_attitude_message(1,.2,0,.1,0,0,0).pack(sender)
        power = mav.MAVLink_sys_status_message(0,0,0,0,12340,257,50,0,0,0,0,0,0).pack(sender)
        frames = [attitude, power, attitude]
        for frame in frames:
            link._ingest_mavlink(frame[:4])
            link._ingest_mavlink(frame[4:])
        link.record_stop()
        with path.open('rb') as f:
            for frame in frames:
                self.assertGreater(struct.unpack('>Q',f.read(8))[0], 0)
                self.assertEqual(f.read(len(frame)), frame)
            self.assertEqual(f.read(), b'')
        link.replay_start(str(path), 0)
        link._replay_thread.join(2)
        self.assertEqual(len(link.hist_raw('roll_deg')), 2)
        self.assertEqual([v for _,v in link.hist_raw('bat_current_a')], [2.57])

    def test_upload_publish_and_failed_write(self):
        for expected in ['a.csv','a_1.csv']:
            record = self.service._store_upload(io.BytesIO(b't_ms,x\n12,2\n'), 'a.csv')
            self.assertEqual(record['name'],expected)
        with self.assertRaises(ValueError):
            self.service._store_upload(io.BytesIO(b'garbage'), 'a.ulg')
        self.assertEqual(len(list(self.out.iterdir())), 2)
        self.link.record_start(str(self.out / 'full.ulg'))
        with patch.object(self.link._recorder.writer, 'write', side_effect=OSError('full')):
            self.link._ingest_frame(battery(100))
            self.link.record_stop()
        result = self.link.record_state()['last']
        self.assertEqual(result['dropped'], 1)
        self.assertIn('full', result['error'])
        self.assertFalse(result['on'])
