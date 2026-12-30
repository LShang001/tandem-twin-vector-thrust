"""@file test_gateway.py @module LinkHub/机载网关
@brief 覆盖局域网授权隔离、串口所有权交接、镜像与故障回退。
@details 使用独立 HTTP 服务、模拟串口和本机模型替身，禁止访问实物。
@frame N/A @units Hz、秒 @ref VER-014
"""
import json
import socket
import threading
import time
from urllib import request,error
from unittest.mock import patch, Mock
from http.server import ThreadingHTTPServer

from server_fixture import LinkHubServerTest
from test_pi_runtime import Model
from linkhub.core import anocom
from linkhub import pilot


class Gateway(LinkHubServerTest):
    def setUp(self):
        self.link=self.service.core=self.service.LinkCore('COM3',4000000,enable_broadcast=False)
        self.link.set_modules(self.service.M.profile_modules('full'))
        self.link.gateway=True
        self.link.gateway_serial='TEST'
        self.service.update_config(dict(pairing_code='234567',write_protect=False))
        self.enterContext(patch.dict(self.service.runtime,gateway=True,gateway_serial='TEST'))
        self.addCleanup(self.link.stop)
        self.addCleanup(self.service.agent_hub.close)

    def remote(self,path,body=None,client='a',code='234567'):
        headers={'Content-Type':'application/json','X-LinkHub-Workspace':client*32,
                 'X-LinkHub-Operator':client*32,'X-LinkHub-Code':code}
        data=None if body is None else json.dumps(body).encode()
        with patch.object(self.service,'_is_loopback',return_value=False),patch.object(self.service,'LOOPBACK_HOSTS',()):
            try:
                with request.urlopen(request.Request(self.base+'/api/'+path,headers=headers,data=data),timeout=6) as r:
                    return r.status,json.load(r)
            except error.HTTPError as e:
                with e:return e.code,json.load(e)

    def test_lan_assistant_and_independent_records(self):
        srv=ThreadingHTTPServer(('127.0.0.1',0),Model);srv.inputs=[]
        self.addCleanup(srv.server_close);self.addCleanup(srv.shutdown)
        threading.Thread(target=srv.serve_forever,daemon=True).start()
        self.assertEqual(self.post('/api/agent/providers/save',dict(provider='local',model='test',
            baseUrl='http://127.0.0.1:'+str(srv.server_port)+'/v1'))[0],200)
        self.assertEqual(self.remote('agent/status',code='')[0],403)
        status,d=self.remote('agent/status')
        self.assertEqual(status,200,d)
        self.assertFalse(d['local']);self.assertNotIn('baseUrl',str(d['providers']))
        for path,body in [('agent/providers/save',{}),('agent/run',dict(text='x',groups=['flight'])),
                          ('agent/run',dict(text='x',groups=['device'])),('raw',{}),('pairing',None)]:
            self.assertEqual(self.remote(path,body)[0],403,path)
        status,run=self.remote('agent/run',dict(text='tools',groups=['monitor']))
        self.assertEqual(status,200,run)
        path='agent/run/'+run['run']
        self.assertEqual(self.remote(path,client='b')[0],404)
        for _ in range(90):
            d=self.remote(path+'?since=-1')[1]
            if d['finished']:break
            time.sleep(.1)
        self.assertTrue(d['finished']);self.assertIn('本机测试',str(d));self.assertGreaterEqual(len(srv.inputs),2)
        self.assertEqual(len(self.remote('agent/sessions')[1]['items']),1)
        self.assertFalse(self.remote('agent/sessions',client='b')[1]['items'])
        self.assertFalse(self.get('/api/agent/sessions')['items'])

    def test_gateway_fences(self):
        self.assertEqual(self.remote('pilot/status',code='wrong')[0],403)
        self.assertEqual(self.remote('pilot/status')[0],200)
        self.assertEqual(self.remote('pilot/devices',{'site':'remote'})[0],403)
        self.assertEqual(self.remote('link/connect',dict(port='COM3',baud=921600))[0],409)
        self.assertEqual(self.remote('mission/control',dict(action='connect',data={'confirm':'UART6'}))[0],400)
        with patch.dict(self.service.runtime,gateway=False):
            self.assertEqual(self.remote('pilot/status')[0],403)
            self.assertEqual(self.remote('agent/status')[0],200)
        with patch.object(self.service.pilot,'operator','b'*32):
            self.assertEqual(self.remote('pilot/pulse',dict(session='a'*16))[0],403)
        self.assertFalse(self.service._gateway_client(Mock(host='8.8.8.8')))
        self.assertTrue(self.service._gateway_client(Mock(host='192.168.1.8')))

    def test_handoff_error_restores_reader(self):
        link=self.link
        link._ser=first=Mock(is_open=True,in_waiting=0)
        second=Mock(is_open=True,in_waiting=0)
        dev=dict(serial='TEST',port='COM3')
        link._threads=[threading.Thread(target=link._read_loop,daemon=True)]
        link._threads[0].start()
        def failure(*args,**kw):
            first.close.assert_called_once()
            self.assertTrue(link._parked.is_set());self.assertIsNone(link._ser)
            with self.assertRaises(RuntimeError):link.send_raw(b'x')
            raise OSError('fixture')
        with patch.object(link,'_open_port',return_value=second),patch.object(self.service.pilot,'devices',return_value=[dict(dev,busy=False)]),patch.object(pilot.subprocess,'run',side_effect=failure):
            self.assertEqual(self.post('/api/pilot/boot',dict(dev,target='read'))[0],503)
        self.assertIs(link._ser,second);self.assertIsNone(link._bench_owner);self.assertFalse(link._park.is_set())
        self.assertFalse(self.service.pilot.switching)
        link._latest[6]={'unlocked':True}
        for _ in range(20):
            if not link._parked.is_set():break
            time.sleep(.005)
        self.assertFalse(link._parked.is_set())
        link.reserve_for_bench(self)
        with self.assertRaises(RuntimeError):link.park_usb(self)
        link.release_bench(self)
        second.close.assert_not_called()

    def test_mirror_receives_without_write_or_serial(self):
        link=self.link
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            s.bind(('127.0.0.1',0));link.mirror=s.getsockname()[1]
        with patch.object(link,'_open_port',side_effect=AssertionError('不得打开串口')):
            link.start()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as out:
            out.sendto(anocom.encode_frame(6,bytes(5)),('127.0.0.1',link.mirror))
        for _ in range(40):
            if link._frames_total: break
            time.sleep(.01)
        self.assertEqual(link._frames_total,1)
        self.assertEqual(link._pkt_total,0)
        with (patch.object(self.service.pilot,'devices',return_value=[dict(port='COM3',serial='TEST')]),
              patch('linkhub.usb_guard.require_free',side_effect=RuntimeError('occupied'))):
            self.assertEqual(self.remote('link/connect',dict(port='COM3',baud=4000000))[0],409)
            self.assertTrue(link.running)
            self.assertIs(self.service.core,link)
        self.assertEqual(self.remote('pilot/boot',{})[0],409)
        self.assertEqual(self.remote('mission/control',dict(action='connect',data={'confirm':'UART8'}))[0],409)
        with self.assertRaises(RuntimeError):link.send_raw(b'x')
