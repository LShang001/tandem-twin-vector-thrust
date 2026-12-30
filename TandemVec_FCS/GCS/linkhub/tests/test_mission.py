"""@file test_mission.py
@module LinkHub/任务飞行回归
@brief 量化及绕行、回环服务、串口回执隔离和可选的真实共轴固件 SIL。
@frame NED 垂向取反的北东上
@units m、s
@ref PROTOCOL-001
"""
import binascii
import math
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

from server_fixture import LinkHubServerTest
from linkhub.core import LinkCore, anocom
from linkhub import mission, mission_plan as mp, twin_sil


def point(n=3, e=0, up=0):
    return dict(n=n, e=e, up=up, speed=.75, hold=.5)


SAMPLE = {'points': [point(up=.5), point(e=3), point(0)]}


class Geometry(unittest.TestCase):
    def test_detour(self):
        spec = dict(points=[point(10, 0, 1)], zones=[dict(n=5, e=0, radius=1)])
        with self.assertRaises(ValueError):
            mp.plan(dict(spec, detour=False))
        plan = mp.plan(spec)
        self.assertGreater(len(plan['route']), 1)
        self.assertEqual(plan['route'][-1]['up'], 1)
        path = [(0, 0)] + [(p['n'], p['e']) for p in plan['route']]
        for a, b in zip(path, path[1:]):
            self.assertGreater(mp.distance(a, b, (5, 0)), 3)
        self.assertEqual(len(mp.encode_plan(spec)), 8 + 8 * len(plan['route']))

    def test_continuous_geometry(self):
        route=dict(continuous=True,points=[dict(point(3,0,.5),speed=.8,hold=0),dict(point(3,3,1),hold=0)])
        plan=mp.plan(route);wire=mp.encode_plan(route)
        self.assertEqual((wire[1],wire[9],wire[17]),(128,255,0))
        self.assertEqual(plan['seconds'],20.143)
        self.assertEqual(plan['route'][0]['exit'],plan['route'][1]['entry'])
        self.assertGreater(min(plan['route'][0]['exit']),0)
        self.assertTrue(plan['legs'][0]['fly'])
        self.assertFalse(plan['legs'][-1]['fly'])
        self.assertEqual(plan['legs'][0]['arrival'],plan['legs'][1]['start'])
        with self.assertRaisesRegex(ValueError,'曲线净距'):
            mp.plan(dict(route,zones=[dict(n=0,e=-3.1,radius=1)]))
        with self.assertRaisesRegex(ValueError,'折返'):
            mp.plan(dict(route,points=[route['points'][0],point(0)]))
        with self.assertRaises(ValueError):mp.plan(dict(route,continuous=1))

    def test_leg_inspection_and_clearance(self):
        spec=dict(points=[point(10,0,1),point(12,1,0)], zones=[dict(n=5,e=0,radius=1)])
        report=mp.plan(spec)
        first,last=report['legs']
        self.assertEqual(first['waypoint'],1)
        self.assertGreater(first['count'],1)
        self.assertEqual(first['count'],last['first'])
        self.assertAlmostEqual(last['start'],first['end'])
        self.assertAlmostEqual(last['end'],report['seconds'])
        self.assertAlmostEqual(last['end']-last['arrival'],1.0)
        self.assertEqual(last['count']+last['first'],len(report['route']))
        self.assertGreaterEqual(first['clearance'],2.01)
        self.assertIsNone(mp.plan(SAMPLE)['legs'][0]['clearance'])
        with self.assertRaisesRegex(ValueError,'航点 2'):
            mp.plan(dict(points=[point(),point(31)]))
        with self.assertRaisesRegex(ValueError,'禁入区 1'):
            mp.plan(dict(SAMPLE,zones=[dict(n=5,e=0,radius=-1)]))

    def test_validation(self):
        for p in (point(math.nan), point(25, 25), point(up=-6), point(e=True),
                  dict(point(), speed=0), dict(point(), hold=21)):
            with self.assertRaises(ValueError):
                mp.plan(dict(points=[p]))
        for spec in [dict(points=[]), dict(points=[point()]*129), dict(points=[point(30), point(-30)]*3),
                     dict(SAMPLE, zones=[dict(n=0, e=0, radius=1)])]:
            with self.assertRaises(ValueError):
                mp.plan(spec)
        self.assertGreaterEqual(mp.plan(dict(points=[point(0, 0, 2)]))['seconds'], 8.)


class ReturnWire(unittest.TestCase):
    @staticmethod
    def packet(version=2, status=1, rtl=3, phase=2, xyz=(-200, 400, -1000)):
        raw = struct.pack('<BBBBIIIIBBB6h', version, 2, 0, phase, 11, 3000, 7, 11, 0, 0, 0,
                          100, 0, 50, 0, 0, 0)
        if version == 2:
            raw += struct.pack('<BBBB6h', status, rtl, 0, 1, *xyz, -200, 400, 50)
        return raw + struct.pack('<H', binascii.crc_hqx(raw, 65535))

    def test_v1_v2_and_malformed(self):
        self.assertNotIn('home', anocom.mission_reply(self.packet(1)))
        frame = self.packet()
        for invalid in (self.packet(status=0), self.packet(rtl=4), self.packet(phase=5),
                        self.packet(xyz=(0,0,0)), frame[:-1], frame+b'0', frame[:37]):
            self.assertFalse(anocom.mission_reply(invalid))
        for i in range(len(frame)):
            corrupt=bytearray(frame);corrupt[i]^=4
            self.assertFalse(anocom.mission_reply(corrupt))
        self.assertEqual(anocom.mission_reply(frame)['home_distance'], 5.)
        telemetry = anocom.decode_mission_status(frame)
        self.assertEqual(telemetry['mission_launch_alt'],10.5)
        self.assertEqual(telemetry['mission_rtl'],3)
        self.assertFalse({'mission_key','mission_seq','mission_echo'} & telemetry.keys())
        with self.assertRaises(ValueError):anocom.mission_payload(10,0,0,0,version=1)
        with self.assertRaises(ValueError):mp.plan(dict(SAMPLE,return_home=1))
        with self.assertRaises(ValueError):mp.encode_return([dict(n=0,e=0,radius=math.nan)])

    def test_redundant_heartbeat_is_identical_and_other_commands_never_repeat(self):
        for op in [1,2,3,4,5,6,7,8,9,10,11,12]:
            p = anocom.mission_payload(op,7,16,1200)
            with patch.object(mission,'_exchange_once',side_effect=[mission.ReplyTimeout(),dict(result=0)]) as tx:
                if op==2:
                    self.assertTrue(mission.serial_exchange(None,None,p,op,16)['heartbeat_repeat'])
                    self.assertEqual([c.args[2] for c in tx.call_args_list],[p,p])
                else:
                    with self.assertRaises(mission.ReplyTimeout):mission.serial_exchange(None,None,p,op,16)
                    self.assertEqual(tx.call_count,1)

    def test_burst_loss_bounded_by_original_window(self):
        p = anocom.mission_payload(2,7,16,1200)
        with patch.object(mission,'_exchange_once',side_effect=mission.ReplyTimeout()) as tx:
            with self.assertRaises(mission.ReplyTimeout):mission.serial_exchange(None,None,p,2,16)
            self.assertEqual([c.args[2] for c in tx.call_args_list],[p]*3)
            self.assertLessEqual(sum(c.args[-1] for c in tx.call_args_list),.23001)
        with patch.object(mission,'_exchange_once',side_effect=mission.ReplyTimeout()) as tx, patch.object(
                mission.time,'monotonic',side_effect=[100.,100.,100.25]):
            with self.assertRaises(mission.ReplyTimeout):mission.serial_exchange(None,None,p,2,16)
            self.assertEqual(tx.call_count,1)

    def test_lost_heartbeat_readback_never_replays_command(self):
        for changes in ({}, {'key':8}, {'seq':15}, {'seq':17}, {'phase':5}, {'echo':16},
                        {'op':2}, {'version':1}, {'stamp':1800}, {'result':2}):
            with self.subTest(changes=changes):
                ws=mission.Workstation();self.addCleanup(ws.close)
                ws.sid='current';ws.seq=15;ws.last=time.monotonic()
                ws.state=dict(version=2,seq=15,key=7,phase=2,stamp=1000)
                status=dict(version=2,echo=17,seq=16,phase=2,stamp=1360,key=7,result=0,op=0)
                status.update(changes)
                with patch.object(mission,'serial_exchange',side_effect=[mission.ReplyTimeout(),status]) as tx:
                    if changes:
                        with self.assertRaises(RuntimeError):ws.request(None,'beat','current')
                        self.assertIsNone(ws.sid)
                    else:
                        self.assertTrue(ws.request(None,'beat','current')['state']['heartbeat_verified'])
                    self.assertEqual([x.args[2][1] for x in tx.call_args_list],[2,0])

    def test_legacy_probe_only_and_no_downgrade_for_motion(self):
        ws=mission.Workstation();self.addCleanup(ws.close)
        link=Mock()
        def reply(link, port, p, op, seq):
            if p[0] >= 2: raise mission.ReplyTimeout('未收到 F7 确认')
            return dict(phase=1,key=1,stamp=500,result=0,seq=0,echo=seq,op=0,version=1)
        with patch.object(mission,'serial_exchange',side_effect=reply) as tx:
            ws.request(link,'connect',data={'confirm':'UART6'})
            self.assertEqual([x.args[2][0] for x in tx.call_args_list],[3,2,1])
            with self.assertRaises(ValueError):ws.request(link,'return',ws.sid,{'zones':[]})
            with self.assertRaises(ValueError):ws.request(link,'start',ws.sid,dict(SAMPLE,return_home=True))
            for action, data in [('body_jog',1),('body_stick',[1000,0,0]),('stick',[0,0,1])]:
                with self.assertRaises(ValueError):ws.request(link,action,ws.sid,data)
            self.assertEqual(tx.call_count,3)
            ws.state['version']=2;ws.state['home_status']=1
            with self.assertRaises(RuntimeError):ws.request(link,'return',ws.sid,{'zones':[]})
            self.assertEqual(tx.call_count,4)
            self.assertIsNone(ws.sid)


class GrantSafety(unittest.TestCase):
    def test_cancel_expire_change_and_immutable_target(self):
        from linkhub.assistant.flight import FlightGrant
        from linkhub.assistant.context import Context
        link=LinkCore('mock')
        link.set_modules(['monitor','agent'])
        host=Mock(core=link)
        stop=threading.Event()
        ctx=Context(host,['flight'],[],stop.is_set,lambda *args:True)
        grants=FlightGrant()
        route={'points':[point(2)]}
        token=grants.grant(ctx,'simulate',route)
        route['points'][0]['n']=12
        self.assertEqual(grants.take(token,host)[1]['points'][0]['n'],2)
        token=grants.grant(ctx,'simulate',route)
        stop.set()
        with self.assertRaises(ValueError):grants.take(token,host)
        stop.clear()
        token=grants.grant(ctx,'simulate',route)
        with patch('linkhub.assistant.flight.time.monotonic',return_value=time.monotonic()+14):
            with self.assertRaises(ValueError):grants.take(token,host)
        token=grants.grant(ctx,'simulate',route)
        link._reconnects+=1
        with self.assertRaises(ValueError):grants.take(token,host)


class IdleTimer(unittest.TestCase):
    def test_parallel_commands_remain_blocked(self):
        ws = mission.Workstation()
        with ws.commands:
            with self.assertRaisesRegex(RuntimeError, '并发'):
                ws.request(None, 'beat', 'active')

    def test_active_heartbeat_does_not_collide_with_housekeeping(self):
        ws = mission.Workstation()
        ws.sid = 'active'
        ws.last = time.monotonic()
        ws.seq = 1
        ws.state = dict(key=7, stamp=1000)
        ws.console = Mock()
        ws.console.exchange.return_value = dict(phase=2, result=0, op=2, key=7, stamp=1100, seq=2, echo=2)
        self.addCleanup(ws.close)
        scheduled = threading.Event()
        def schedule(delay):
            scheduled.set()
            time.sleep(.02)
        ws._schedule = schedule
        t = threading.Thread(target=ws._expire)
        t.start()
        self.addCleanup(t.join)
        self.assertTrue(scheduled.wait(timeout=1))
        self.assertTrue(ws.request(None, 'beat', 'active')['ok'])


class ControlAPI(LinkHubServerTest):
    def setUp(self):
        self.link = LinkCore('mock')
        self.link.set_modules({'monitor'})
        self.service.core = self.link
        self.addCleanup(self.service.mission_station.close)
        self.path = '/api/mission/control'

    def test_route_and_guards(self):
        self.assertEqual(self.post('/api/mission/plan', SAMPLE)[1]['length'], 10.33)
        self.assertEqual(self.post(self.path, {'action': 'connect'})[0], 400)
        self.assertEqual(self.post(self.path, {'action': 'jog'})[0], 409)
        self.link._ser = Mock(is_open=True)
        cmd = anocom.encode_frame(0xf6, anocom.mission_payload(6, 42, 42, 42, b'\x01'))
        self.assertFalse(self.link.uplink_frame_allowed(cmd, ('127.0.0.1', 1)))
        for frame in (cmd, cmd[:2], cmd[:5], anocom.cmd_read_param_count() + cmd):
            self.assertEqual(self.post('/api/raw', {'hex': frame.hex()})[0], 403)
        self.assertEqual(self.post('/api/send', {'func': 246})[0], 403)
        self.link._ser.write.assert_not_called()

    def test_paired_tablet_even_when_general_write_protection_disabled(self):
        from urllib import request
        with patch.object(self.service,'_is_loopback',return_value=False), patch.object(
                self.service,'load_config',return_value={'write_protect':False,'pairing_code':'813321'}):
            self.assertEqual(self.post(self.path,{'action':'query'})[0],403)
            req=request.Request(self.base+self.path, data=b'{"action":"simulate"}',
                                headers={'content-type':'application/json','X-LinkHub-Code':'813321'})
            with patch.object(self.service.mission_station,'request',return_value={'ok':True}) as op:
                with request.urlopen(req,timeout=4) as response:
                    self.assertEqual(response.status,200)
                op.assert_called_once()
            self.assertEqual(self.post('/api/mission/dispatch',{'grant':'fake'})[0],403)

    def test_map_origin_and_stale_fix(self):
        anchor=dict(lat=30,lon=110,alt=10)
        with self.assertRaises(ValueError):
            mp.plan(dict(SAMPLE,anchor={**anchor,'alt':30}))
        status={'position':[0,0,0]}
        self.link._latest={48:{'gps_lat':30,'gps_lon':110,'gps_fix':3},5:{'alt_fu_m':10}}
        with patch.object(self.link,'func_age_ms',return_value=35):
            mission.check_anchor(self.link,anchor,status)
            with self.assertRaises(ValueError):
                mission.check_anchor(self.link,dict(anchor,lat=30.001),status)
        with patch.object(self.link,'func_age_ms',return_value=901):
            with self.assertRaises(ValueError):mission.check_anchor(self.link,anchor,status)

    def test_simulation_and_owner(self):
        if not twin_sil._program('coaxial'):
            self.skipTest('未构建交互式共轴 SIL')
        status, r = self.post(self.path, {'action': 'simulate'})
        self.assertEqual(status, 200, r)
        self.assertNotIn('key', r['state'])
        sid = r['sid']
        self.assertEqual(self.post(self.path, {'action': 'simulate'})[0], 409)
        self.assertEqual(self.post(self.path, {'action': 'start', 'sid': 'other', 'data': SAMPLE})[0], 409)
        for action, phase, data in [('start', 2, SAMPLE), ('pause', 4, None), ('resume', 2, None), ('stop', 7, None)]:
            _, result = self.post(self.path, dict(sid=sid, action=action, data=data))
            self.assertEqual(result['state']['phase'], phase, result)
        self.assertEqual(self.post(self.path, dict(sid=sid, action='close'))[0], 200)

    def test_return_control_and_forbidden_override(self):
        if not twin_sil._program('coaxial'):self.skipTest('未构建交互式共轴 SIL')
        _,r=self.post(self.path,{'action':'simulate'})
        def invoke(action, data=None):
            return self.post(self.path,dict(sid=r['sid'],action=action,data=data))
        self.assertEqual(r['state']['home_status'],1)
        self.assertEqual(invoke('return',dict(zones=[],home=[0,0,0]))[0],400)
        self.assertEqual(invoke('return',dict(zones=[dict(n=0,e=0,radius=1)]))[1]['state']['result'],8)
        self.assertEqual(invoke('start',dict(SAMPLE,return_home=True))[1]['state']['rtl'],1)
        self.assertEqual(invoke('return',dict(zones=[dict(n=5,e=0,radius=1)]))[0],400)
        self.assertEqual(invoke('return',dict(zones=[]))[1]['state']['rtl'],2)
        self.assertEqual(invoke('return',dict(zones=[]))[0],400)
        self.assertEqual(invoke('stop')[1]['state']['rtl'],5)

    def test_body_axes_and_simulated_yaw(self):
        if not twin_sil._program('coaxial'):self.skipTest('未构建交互式共轴 SIL')
        for bad in (True,'-90',1e6):
            self.assertEqual(self.post(self.path, dict(action='simulate',data=dict(yaw_deg=bad)))[0],400)
        _,r=self.post(self.path,dict(action='simulate',data={'yaw_deg':90}))
        self.assertEqual(r['state']['version'],3)
        self.assertAlmostEqual(r['state']['heading_deg'],90,delta=2)
        for key in ('stick','jog'):
            self.assertEqual(self.post(self.path,dict(action=key,sid=r['sid'],data=1))[0],400)
        for _ in range(5):
            _,r=self.post(self.path,dict(action='body_jog',sid=r['sid'],data=1))
            time.sleep(.055)
        target=r['state']['target']
        self.assertGreater(target[1],.08)
        self.assertLess(abs(target[0]),.04)
        self.assertEqual(self.post(self.path,dict(action='stop',sid=r['sid']))[1]['state']['phase'],7)

    def test_serial_ack_and_replacement(self):
        if not twin_sil._program('coaxial'):
            self.skipTest('未构建交互式共轴 SIL')
        sim = mission.Console()
        self.addCleanup(sim.close)
        commands = []

        def write(raw):
            cmd = anocom.find_frames(raw)[0]
            self.assertTrue(cmd.valid)
            self.assertEqual(cmd.func, 0xf6)
            commands.append(cmd.payload[1])
            sim.process.stdin.write(f'20 {cmd.payload.hex()}\n'.encode())
            sim.process.stdin.flush()
            reply = bytes.fromhex(sim.replies.get(timeout=3)[1].decode())
            corrupted = reply[:10] + b'\xff\xff' + reply[12:]
            self.link._ingest_frame(anocom.encode_frame(0xf7, corrupted))
            self.link._ingest_frame(anocom.encode_frame(0xf7, reply))
            return len(raw)

        self.link._ser = Mock(is_open=True, write=write)
        r = self.post(self.path, dict(action='connect', data={'confirm': 'UART6'}))[1]
        self.assertFalse(r['simulated'], r)
        self.assertNotIn('truth', r['state'])
        for code in (1, 1, 0):
            state = self.post(self.path, dict(sid=r['sid'], action='body_jog', data=code))[1]['state']
            self.assertEqual(state['phase'], 5)
        self.assertEqual(self.link._latest[0xf7]['mission_phase'], 5)
        self.link._ser = Mock(is_open=True)
        self.assertEqual(self.post(self.path, dict(sid=r['sid'], action='body_jog', data=1))[0], 409)
        self.link._ser.write.assert_not_called()
        self.assertEqual(commands, [0, 6, 6, 6])


class FirmwareLoop(unittest.TestCase):
    def setUp(self):
        if not twin_sil._program('coaxial'):
            self.skipTest('未构建交互式共轴 SIL')
        self.sim = mission.Console()
        self.addCleanup(self.sim.close)
        self.seq = 0
        self.s = dict(key=0, stamp=0)
        self.send(0)
        self.assertEqual(self.s['phase'], 1)

    def send(self, op, body=b'', ticks=20):
        self.seq += 1
        p = anocom.mission_payload(op, self.s['key'], self.seq, self.s['stamp'], body)
        self.s = self.sim.exchange(p, ticks)
        self.assertEqual(self.s['echo'], self.seq)

    def test_guided_feedback(self):
        self.assertEqual(mission.guidance_rate([0,0,0],[0,0,0]),100)
        self.assertEqual(mission.guidance_rate([0,0,0],[2,0,0]),35)
        with self.assertRaises(RuntimeError):mission.guidance_rate([0,0,0],[math.nan,0,0])
        ws=mission.Workstation();ws.console=self.sim;ws.sid='guide';ws.state=self.s;ws.seq=self.seq
        self.assertFalse(ws.request(None,'start','guide',dict(SAMPLE,guided=True))['rejection'])
        rates=[]
        for _ in range(1000):
            self.sim.last-=.095
            result=ws.request(None,'beat','guide')['state']
            rates.append(result['guidance_pct'])
            if result['phase']>=6:break
        self.assertEqual(result['phase'],6,result)
        self.assertGreaterEqual(min(rates),35);self.assertLess(min(rates),100)
        print('guided SIL',len(rates),min(rates),max(rates))

    def test_continuous_3d_firmware(self):
        points=[dict(point(*p),hold=0) for p in [(2,0,.3),(4,1,.6),(4,3,.8),(2,4,.5),(0,3,.2)]]
        self.send(1,mp.encode_plan(dict(points=points,continuous=True)))
        self.assertEqual(self.s['result'],0)
        seen=set();stops=set();errors=[];crossings=[]
        for _ in range(1100):
            prev=self.s
            self.send(2,ticks=20)
            seen.add(self.s['index'])
            if self.s['phase']==3:stops.add(self.s['index'])
            if self.s['index']!=prev['index']:
                crossings.append(math.dist(self.s['target'],prev['target'])/.1)
            errors.append(math.dist(self.s['position'],self.s['target']))
            if self.s['phase'] in (6,7):break
        self.assertEqual(self.s['phase'],6,self.s)
        self.assertEqual(seen,set(range(5)));self.assertEqual(stops,{4})
        self.assertEqual(len(crossings),4);self.assertGreater(min(crossings),0)
        self.assertLess(max(errors),2.5)
        print('3D SIL reference crossings m/s',crossings,'peak tracking m',max(errors))

    def test_closed_loop(self):
        self.send(1, mp.encode_plan(SAMPLE))
        arrived = set()
        for _ in range(600):
            self.send(2)
            if self.s['phase'] == 3:
                arrived.add(self.s['index'])
            if self.s['phase'] in (6, 7):
                break
        self.assertEqual(arrived, {0, 1, 2})
        self.assertEqual(self.s['phase'], 6, self.s)
        self.assertLess(math.hypot(*self.s['truth']), 1.6)

    def test_segmented_128(self):
        # 经正式 Workstation 分片，下发后推进 200 Hz 真固件，逐点验证连续驻留与正常结束。
        ws = mission.Workstation()
        ws.console = self.sim
        ws.state = self.s
        ws.sid, ws.seq = 'test', self.seq
        spec = {'points': [dict(point(.1*(i%3)), hold=0) for i in range(128)], 'return_home': True}
        data = ws.request(None, 'start', 'test', spec)
        self.assertEqual(data['state']['count'], 128)
        self.assertEqual(data['state']['rtl'], 1)
        self.assertEqual(data['state']['op'], 12)
        self.assertEqual(data['state']['phase'], 2)
        self.s, self.seq = ws.state, ws.seq
        reached = set()
        for _ in range(2100):
            self.send(2, ticks=60)
            if self.s['phase']==3:
                reached.add(self.s['index'])
            if self.s['phase'] in (6,7):
                break
        self.assertEqual(self.s['phase'], 6, self.s)
        self.assertEqual(reached, set(range(128)))
        self.assertEqual(self.s['rtl'],4)

    def test_manual_and_expiry(self):
        for _ in range(20):
            self.send(6, b'\x03')
        self.assertGreater(self.s['target'][1], .8)
        self.send(6, b'\0')
        self.assertEqual(self.s['target'], self.s['position'])
        self.send(6, b'\x03', 75)
        self.assertEqual((self.s['phase'], self.s['reason']), (7, 7))

    def test_long_leg_slows_reference_instead_of_losing_tracking(self):
        self.send(1, mp.encode_plan({'points': [dict(point(10), speed=1)]}))
        worst = 0.
        for _ in range(550):
            self.send(2)
            worst = max(worst, math.dist(self.s['target'], self.s['position']))
            if self.s['phase'] in (6, 7):
                break
        self.assertEqual(self.s['phase'], 6, self.s)
        self.assertLess(worst, 2.)
        self.assertGreater(self.s['truth'][0], 9.)

    def test_avoidance_flies_detour(self):
        spec = dict(points=[point(10, 0, 1)], zones=[dict(n=5, e=0, radius=1)])
        self.send(1, mp.encode_plan(spec))
        nearest = math.inf
        for _ in range(700):
            self.send(2)
            n, e, _ = self.s['truth']
            nearest = min(nearest, math.hypot(n-5, e))
            if self.s['phase'] in (6, 7):
                break
        self.assertEqual(self.s['phase'], 6, self.s)
        self.assertGreater(self.s['count'], 1)
        self.assertGreater(nearest, 1.5)

    def test_closed_loop_compass_directions(self):
        # 从实际闭环机体位移验方向，不能只看 F7 回显与地图箭头。
        for yaw,axis in [(0,0),(90,0),(90,1),(180,0),(270,1),(45,0),(-45,1)]:
            with self.subTest(yaw=yaw,axis=axis):
                self.sim=mission.Console(1,yaw_deg=yaw)
                self.addCleanup(self.sim.close)
                self.s=dict(key=0,stamp=0);self.seq=0;self.send(0)
                start=self.s['truth']
                self.assertLess(abs(math.remainder(self.s['heading_deg']-yaw,360)),2.)
                for _ in range(55):self.send(7,struct.pack('<hhh',1000*(1-axis),1000*axis,0))
                n,e,_=[x-y for x,y in zip(self.s['truth'],start)]
                self.assertGreater(math.hypot(n,e),.75)
                self.assertLess(abs(math.remainder(math.degrees(math.atan2(e,n))-yaw-90*axis,360)),12.)
                self.assertEqual(self.s['phase'],5)
                self.send(7,bytes(6));self.assertEqual(self.s['target'],self.s['position'])
                self.send(10,bytes(2));self.assertEqual(self.s['rtl'],2)

    def test_true_launch_point_instead_of_hover_origin(self):
        start=self.s['truth_launch']
        self.assertGreater(math.hypot(*start[:2]),5.)
        # 首次查询先推进 20 拍，物理位置会比授权时多移动约 2 cm。
        self.assertLess(math.hypot(*self.s['truth']),.1)
        self.send(10,mp.encode_return([]));self.assertEqual(self.s['rtl'],2)
        phases=set()
        for _ in range(600):
            self.send(2);phases.add(self.s['rtl'])
            if self.s['phase'] in (6,7):break
        self.assertTrue({2,3,4} <= phases)
        self.assertEqual(self.s['phase'],6)
        self.assertLess(math.hypot(*self.s['truth_launch'][:2]),1.6)
        self.assertGreater(math.hypot(*self.s['truth'][:2]),5.)
        self.assertLess(abs(self.s['truth_launch'][2]-start[2]),.5)
        self.assertLessEqual(self.s['home_distance'],.6)

    def test_return_follows_verified_reverse_legs(self):
        spec=dict(points=[point(12,0,1)],zones=[dict(n=6,e=0,radius=1)],return_home=True)
        self.send(11,mp.encode_plan(spec))
        legs=set();nearest=math.inf
        for _ in range(800):
            self.send(2,ticks=50)
            if self.s['rtl']==3:
                legs.add(self.s['rtl_step']);n,e,_=self.s['truth']
                nearest=min(nearest,math.hypot(n-6,e))
            if self.s['phase'] in (6,7):break
        self.assertEqual(self.s['rtl'],4)
        self.assertGreaterEqual(len(legs),2)
        self.assertGreater(nearest,1.5)
        self.assertLess(math.hypot(*self.s['truth_launch'][:2]),1.6)

    def test_return_manual_pause_and_timeout(self):
        for _ in range(14):self.send(6,b'\x03')
        self.send(6,b'\0');self.send(10,mp.encode_return([]))
        for _ in range(18):self.send(2)
        self.assertEqual(self.s['rtl'],3)
        self.send(3);self.assertEqual(self.s['phase'],4)
        for _ in range(20):self.send(2)
        self.send(4);self.assertEqual((self.s['phase'],self.s['rtl']),(2,3))
        self.send(0,ticks=155)
        self.assertEqual((self.s['phase'],self.s['reason'],self.s['rtl']),(7,7,5))

    def test_timeout(self):
        self.send(1, mp.encode_plan(SAMPLE))
        self.send(2, ticks=160)
        self.assertEqual((self.s['phase'], self.s['reason']), (7, 7))
