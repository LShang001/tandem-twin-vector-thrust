"""@file test_hil_monitor.py
@module LinkHub/台架遥测验收
@brief 单镜像两种台架源、板时时间轴、原始记录与工具权限的端到端回归。
@frame 见 MOD-002 §0 @units µs、ms、m、deg、% @ref VER-014
"""
import csv
import math
from pathlib import Path
import sys
from unittest.mock import patch

from pyulog import ULog
from server_fixture import LinkHubServerTest, GCS_DIR
from linkhub import core, hil_sample
from linkhub.assistant.context import Context
from linkhub.assistant.registry import create_registry
from linkhub.hil_monitor import HilMonitor
from linkhub.replay import Timeline
from flight_ulog import HIL_FIELDS, inspect_ulog

sys.path.insert(0, str(GCS_DIR.parents[1]))
from tools.hil import pilot_bench as worker


def sample(ms, mode='pilot', *, rc=True, nav=True):
    row = [0.] * 102
    row[0:4] = [ms, 1, (0xfffff000 + round(ms * 1000)) & 0xffffffff, 0]
    row[6] = int(rc)
    row[10:14] = [45, 55, 60, 62]
    row[14:20] = [1, 2, 3, 4, 5, 6]
    row[21] = 1600
    row[28:30] = [4, 200] if rc else [65535, 0]
    row[30:33] = [11, 12, 13]
    row[36:39] = [14, 15, 16]
    row[52:68] = list(range(1000,1016))
    row[68:74] = [1.25, 0.5, -9.81, 23, 24, 25]
    row[77:81] = [2.99, -4.7, 0.5, 1.5]
    row[91:93] = [12.4, 0.05]
    row[93] = (16 if mode == 'auto' else 0) | (15 if nav else 0) | 32
    row[98:] = [3, 17, 28, 112] if nav else [0, 0, 0, 0]
    return row


class BenchTelemetry(LinkHubServerTest):
    def setUp(self):
        service = self.service
        self.out = service.OUTPUT_DIR = service._app_data_dir() / self._testMethodName
        self.out.mkdir(parents=True, exist_ok=True)
        self.link = service.core = core.LinkCore('offline')
        self.link.set_modules(['monitor','record','analysis','alarm','agent','params','diag'])
        self.addCleanup(self.link.stop)
        self.addCleanup(self.leave)

    def enter(self, mode='pilot'):
        self.leave()
        monitor = HilMonitor(mode, '123456789abcdef0', 'COM3', self.link.modules)
        self.service.pilot.monitor = monitor
        return monitor

    def leave(self):
        pilot = self.service.pilot
        if pilot.monitor:
            pilot.monitor.finish()
            pilot.monitor = None

    def test_board_samples_and_history_never_mix_with_physical(self):
        self.link._latest[3] = {'roll_deg': -90}
        self.link._record_hist({'roll_deg': -90})
        old = self.link.wave_cursor()
        for mode in ('pilot', 'auto'):
            m = self.enter(mode)
            self.assertEqual(self.get('/api/telemetry')['telemetry'], {})
            m.set_wave_wake(lambda: None)
            m.push([sample(ms, mode) for ms in (0, 5, 10, 15)])
            st = self.get('/api/status')
            self.assertEqual(st['hil']['mode'], mode)
            self.assertEqual((st['frames_total'], st['bytes_total']), (4, 1016))
            self.assertEqual(self.service._build_tick()['status']['protocol'], 'hil-'+mode)
            t = self.get('/api/telemetry')['telemetry']
            self.assertEqual((t['3']['roll_deg'],t['134']['hil_truth_roll_deg']), (4,14))
            self.assertEqual((t['5']['alt_bar_m'],t['5']['alt_fu_m']), (2.99,3))
            self.assertEqual(t['1']['gyro_x_dps'], 23)
            self.assertEqual(t['64']['rc16'], 1015)
            self.assertEqual(t['134']['hil_out1_pct'], 45)
            self.assertNotIn('32', t)  # 虚拟百分比不能标成物理 PWM
            self.assertEqual(set(m.flat_snapshot()) - set(HIL_FIELDS), set())
            wave = m.wave_delta(*old, channels={'roll_deg','hil_truth_roll_deg'})
            self.assertTrue(wave['reset'])
            self.assertEqual(len(wave['f'][0]['r']),4)
            data = self.get('/api/analysis/series?channels=roll_deg,hil_truth_roll_deg')['series']
            self.assertEqual([v for _,v in data['roll_deg']], [4]*4)
            self.assertAlmostEqual(data['roll_deg'][3][0]-data['roll_deg'][0][0], .015, places=5)
            m.push([sample(20, mode, rc=False, nav=False)])
            t = self.get('/api/telemetry')['telemetry']
            for code in ('2','3','5','7','8','13','64'):
                self.assertNotIn(code, t)
            self.assertNotIn('gps_lat',t['48'])
            self.assertEqual(t['48']['gps_fix'], 0)
            self.leave()
            self.assertEqual(self.get('/api/telemetry')['telemetry']['3']['roll_deg'], -90)
            self.assertEqual(len(self.link.hist_raw('roll_deg')),1)

    def test_legacy_record_only_uses_measured_board_fields(self):
        p = self.out / 'legacy.csv'
        row = sample(10)
        row[9] = 1
        with p.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow([k.replace('true_mag_', 'mag_') for k in worker.HEADER])
            w.writerow(row[:68])
        timeline = Timeline(p,1)
        self.assertEqual(timeline.hil,'pilot')
        info = timeline.row(0)
        self.assertEqual((info['rc3'], info['hil_truth_h_m'],info['alt_fu_m']), (1002,13,3))
        for k in ('mag_x_ut','acc_x_ms2','gyro_x_dps','bat_voltage_v','gps_lat'):
            self.assertNotIn(k,info)

    def test_stalled_source_does_not_fill_gaps(self):
        m = self.enter()
        m.push([sample(0)])
        self.assertTrue(m.telemetry())
        m._arrival -= 1
        self.assertEqual(m.status()['link_state'], 'stalled')
        self.assertEqual((m.telemetry(), m.flat_snapshot(), m.ages()), ({}, {}, {}))
        self.assertEqual(len(m.hist_raw('roll_deg')), 1)
        m.push([sample(5)])
        self.assertEqual(m.status()['link_state'], 'ok')
        self.assertEqual(len(m.hist_raw('roll_deg')), 2)

    def test_missing_rc_and_sparse_groups_one_record_per_board_tick(self):
        m = self.enter()
        code, _ = self.post('/api/record/start', {'file':'台架','format':'ulg'})
        self.assertEqual(code,200)
        for i in range(0,80,4):
            m.push([sample(5*n, rc=10<=n<60, nav=n<60) for n in range(i,i+4)])
        result = self.post('/api/record/stop')[1]['last']
        self.assertEqual((result['error'], result['written'],result['dropped']), ('',80,0))
        self.leave()
        path = Path(result['file'])
        log=ULog(str(path))
        self.assertFalse(log.file_corruption)
        self.assertEqual(log.msg_info_dict['linkhub_protocol'],'hil-pilot')
        raw=log.get_dataset('linkhub_hil').data
        self.assertEqual(list(raw['timestamp']),list(range(0,400000,5000)))
        self.assertTrue(math.isnan(raw['hil_rc_age_ms'][0]))
        self.assertEqual(raw['rc16'][11],1015)
        self.assertTrue(math.isnan(raw['roll_deg'][-1]))
        self.assertEqual(inspect_ulog(path)['topics'][0]['hz'],200)
        timeline=Timeline(path,1)
        self.assertEqual(timeline.hil,'pilot')
        self.assertNotIn('rc3',timeline.window(60,50)[1])
        self.assertIn('rc3',timeline.window(59,50)[1])
        self.assertNotIn('roll_deg',timeline.window(65,50)[1])
        self.assertEqual(timeline.row(70)['hil_truth_roll_deg'],14)
        self.assertEqual(self.post('/api/record/replay',{'file':path.name,'speed':1})[1]['hil'],'pilot')

    def test_auto_csv_and_native_training_csv_match_live(self):
        self.assertEqual(worker.HEADER+worker.DETAIL,hil_sample.TRAINING_FIELDS)
        m=self.enter('auto')
        path=m.record_start(str(self.out/'summary.csv'))
        rows=[sample(5*i,'auto',rc=i<4,nav=i<4) for i in range(9)]
        for i in range(0,9,4):
            m.push(rows[i:i+4])
        m.record_stop()
        tl=Timeline(Path(path),1)
        self.assertEqual((tl.hil,list(tl.times)),('auto',[0,20,40]))
        self.assertNotIn('rc1',tl.row(1))
        p=self.out/'full.csv'
        with p.open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(worker.HEADER+worker.DETAIL)
            w.writerows(rows)
        tl=Timeline(p,1)
        self.assertEqual((tl.hil,len(tl.times)),('auto',9))
        self.assertEqual(tl.row(2)['alt_fu_m'],3)
        self.assertEqual(tl.row(2)['rc16'],1015)
        self.assertNotIn('rc16',tl.row(4))
        self.assertNotIn('roll_deg',tl.row(4))
        self.assertEqual(tl.row(4)['hil_truth_h_m'],13)

    def test_reject_wrong_mode_time_and_bad_batch_before_publish(self):
        m=self.enter()
        bad=sample(5);bad[16]=math.nan
        for batch in ([],[sample(0)]*5,[sample(0),sample(0)],[sample(0),bad],
                      [sample(0),sample(5,'auto')],[sample(0)[:-1]]):
            with self.assertRaises(ValueError):m.push(batch)
            self.assertEqual(m.telemetry(),{})
        self.assertRaises(RuntimeError,m.start)
        self.assertEqual(self.post('/api/record/start',{'file':'bad','format':'tlog'})[0],409)

    def test_no_real_device_action_and_assistant_scope(self):
        before=Context(self.service,['monitor'],[],lambda:False,lambda *args:True)
        m=self.enter('auto');m.push([sample(0,'auto')])
        with self.assertRaises(ValueError):before.source()
        reg=create_registry()
        ctx=Context(self.service,['monitor','actions','device'],[],lambda:False,lambda *args:True)
        self.assertEqual(reg.invoke(ctx,'telemetry',{})['source'],'hil-auto')
        self.assertFalse(ctx.confirm('硬件',{},True))
        for path in ('/api/mission/control','/api/record/replay','/api/params/save','/api/link/disconnect',
                     '/api/flash/download','/api/dbg/enter','/api/modules'):
            self.assertEqual(self.post(path)[0],409,path)
        self.leave()
        with self.assertRaises(ValueError):ctx.source()

    def test_real_write_freeze_and_release_on_worker_failure(self):
        from unittest.mock import Mock
        from linkhub import pilot
        board = self.link._ser = Mock(is_open=True)
        self.link.reserve_for_bench(self)
        self.assertFalse(self.link.uplink_frame_allowed(b'health\n', ('127.0.0.1', 1)))
        self.link.release_bench(object())
        with self.assertRaises(RuntimeError): self.link.send_raw(b'health\n')
        with self.assertRaises(RuntimeError): self.link.record_start(str(self.out / 'raw.csv'))
        board.write.assert_not_called()
        self.link.release_bench(self)
        dev={'serial':'TEST','port':'COM3'}
        with patch.object(self.service.pilot,'devices',return_value=[dict(dev,busy=False)]), \
             patch.object(pilot,'PLANT',Path(__file__)), \
             patch('linkhub.pilot.subprocess.Popen',side_effect=OSError('launch')):
            self.assertEqual(self.post('/api/pilot/start',dict(dev,isolated=True))[0],503)
        self.assertIsNone(self.link._bench_owner)
        self.assertIsNone(self.service.pilot.monitor)
        self.link.send_raw(b'health\n')
        board.write.assert_called_once()
        self.link._ser=None

    def test_no_receiver_is_not_a_low_switch(self):
        base = dict(consumed=1, armed=0, failsafe=0, stream=0, busy=0, rc=0, low=0)
        for source in ('auto', 'flight', 'pilot'):
            for target in ('auto', 'flight', 'pilot'):
                state = dict(base, mode=source)
                self.assertEqual(not worker.boot_reject(state, target), {source,target} == {'auto','flight'})
                for blocked in ('armed','failsafe','stream','busy','rc','low','consumed'):
                    self.assertTrue(worker.boot_reject(dict(state, **{blocked:1-base[blocked]}), target))

    def test_curve_requires_stable_position_before_permission(self):
        with patch.object(worker,'Plant'):
            loop=worker.PilotLoop('unused',mode='auto',scenario='curve',monitor=True)
        r=loop.last=sample(0)
        r[4],r[5],r[8],r[9],r[16],r[20]=1,2,1,1,2.5,.04
        r[78:81]=[0.,0.,0.]
        loop.start_at=5.
        loop.hover_at=10.
        loop.elapsed_us=15000000
        self.assertLess(loop._script()[9],1300)
        self.assertEqual(loop._mission(),b'')
        r[5]=1
        self.assertLess(loop._script()[9],1300)
        loop.elapsed_us+=999000
        self.assertLess(loop._script()[9],1300)
        loop.elapsed_us+=1000
        self.assertGreater(loop._script()[9],1700)
        self.assertTrue(loop._mission())
        r[3]|=128
        with self.assertRaises(RuntimeError):loop._script()

    def test_boot_is_explicit_and_idle_only(self):
        dev={'serial':'TEST','port':'COM3'}
        req=dict(dev,target='auto',previous='flight')
        with patch.object(self.service.pilot,'devices',return_value=[dict(dev,busy=False)]), \
             patch('linkhub.pilot.subprocess.run') as boot:
            for extra in ({},{'confirm':True},{'isolated':True,'confirm':'true'},
                          {'confirm':True,'isolated':True,'previous':'auto'}):
                self.assertEqual(self.post('/api/pilot/boot',{**req,**extra})[0],422)
            self.link.record_start(str(self.out/'a.csv'))
            self.assertEqual(self.post('/api/pilot/boot',dict(req,confirm=True,isolated=True))[0],409)
            self.assertEqual(self.post('/api/pilot/start',dict(dev,mode='pilot',scenario='leg',isolated=True))[0],422)
            boot.assert_not_called()
