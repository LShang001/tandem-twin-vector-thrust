"""@file test_twin.py
@module LinkHub/孪生接口回归
@brief 对照闭环回读、只读分流、时标和会话切换，测试进程不打开设备。
@details 使用隔离配置的 HTTP 测试夹具。@frame NED @units 秒、米、度
"""
import binascii
import math
import struct
import sys
import types
from unittest.mock import patch

from server_fixture import GCS_DIR, LinkHubServerTest

sys.path.insert(0, str(GCS_DIR.parents[1] / 'tools/hil'))
import hil_proto
from linkhub_stream import LinkHubStream


def sample(t):
    return {'t':t, 'vehicle':'tandem', 'truth':{'p':[1,2,-3], 'rpy':[5,0,0]}}


class TwinTest(LinkHubServerTest):
    def test_hil_bytes_to_http(self):
        data = bytes([0x81,40]) + struct.pack('<10f', 1,2,32,35,.2,math.pi/4,0,0,9.23,0)
        wire = b'\xaa\x55' + data + struct.pack('>H',binascii.crc_hqx(data,0))
        parser = hil_proto.DownParser()
        self.assertFalse(parser.feed(wire[:11]).hil)
        status = parser.feed(wire[11:]).hil[0]
        stream = LinkHubStream(self.base)
        stream.start()
        try:
            stream.observe(.225,types.SimpleNamespace(out=[0]*9+[1,2,-9.25]),status)
        finally:
            stream.close()
        self.assertEqual(stream.delivered,1)
        result = self.get('/api/twin/hil')
        self.assertEqual(result['session'],stream.session)
        frame = result['frames'][0]
        self.assertEqual(frame['truth']['p'],[1,2,-9.25])
        self.assertAlmostEqual(frame['estimate']['rpy'][0],45,places=4)
        self.assertEqual(frame['estimate']['p'][:2],[None,None])
        self.assertAlmostEqual(frame['estimate']['p'][2],-9.23,places=5)
        self.assertIsNone(self.service.core)

    def test_cursor_and_strict_atomic_ingest(self):
        url = '/api/twin/external'
        post = lambda session, rows: self.post(url,{'session':session,'frames':rows})[0]
        self.assertEqual(post('first',[sample(1),sample(2)]),200)
        self.assertEqual(post('first',[sample(3),sample(2)]),409)
        for invalid in [sample(math.nan),sample(math.inf),sample(-1),{**sample(3),'command':'bad'},
                        {**sample(4),'truth':{'p':[1,2]}}, {**sample(3),'truth':{'rpy':[1,'two',3]}}]:
            self.assertEqual(post('first',[invalid]),422)
        self.assertEqual(post('first',[sample(i+4) for i in range(65)]),422)
        latest = self.get(url+'?session=first&after=1')
        self.assertFalse(latest['reset'])
        self.assertEqual([x['t'] for x in latest['frames']],[2])
        self.assertEqual(post('second',[{'t':0,'vehicle':'tandem','reference':{'p':[1,2,3]}}]),200)
        self.assertEqual(post('first',[sample(99)]),409)
        result = self.get(url+'?session=first&after=2')
        self.assertTrue(result['reset'])
        self.assertNotIn('truth',result['frames'][0])

    def test_local_bounded_jobs(self):
        self.assertTrue(self.get('/api/twin/status')['local'])
        for target, body in [('sil',{'seed':True}),('sil',{'seconds':99999}),('plan',{'path':'other'}),
                             ('plan',{'planner':'a'*2048})]:
            self.assertIn(self.post('/api/twin/'+target,body)[0], (413,422))
        with patch.object(self.service.twin.twin_sil,'run_sil',return_value=[sample(1)]) as run:
            code, clip = self.post('/api/twin/sil', {'seconds':12,'seed':3,'vehicle':'coaxial'})
            self.assertEqual(code,200)
            self.assertEqual(clip['frames'],[sample(1)])
            run.assert_called_once_with(seconds=12,seed=3,vehicle='coaxial',scenario='altitude',wind=0)
