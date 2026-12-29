"""@file test_pi_runtime.py
@module LinkHub/Pi 服务回归
@brief 使用临时配置和本地模型验证多轮调用、确认、取消、权限与会话管理。
@details 不使用 API 密钥，不发出真实串口命令。Pi 进程测试需要在 pi 目录执行 npm ci。
@frame N/A @units ms
"""
import json
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch
from urllib.error import HTTPError

from server_fixture import LinkHubServerTest
from linkhub.assistant.runtime import command


class Model(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def do_POST(self):
        payload=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        self.server.inputs.append(payload)
        self.send_response(200)
        self.send_header('Content-Type','text/event-stream')
        self.end_headers()
        def send(delta,reason=None):
            body={'id':'test','object':'chat.completion.chunk','model':'local','choices':[{'index':0,'delta':delta,'finish_reason':reason}]}
            self.wfile.write(('data: '+json.dumps(body)+'\n\n').encode())
        send({'role':'assistant'})
        last=payload['messages'][-1]
        content=last['content']
        if isinstance(content,list):
            content=''.join(item.get('text','') for item in content)
        if last['role']=='user' and content=='fly':
            args={'target':'simulate','points':[{'n':1,'e':1,'up':0}],'return_home':True}
            send({'tool_calls':[dict(index=0,type='function',id='q',function=dict(name='fly_waypoints',arguments=json.dumps(args)))]})
            send({},'tool_calls')
        elif last['role']=='user' and content in ('tools','play','stop'):
            play=content!='tools'
            args={'action':'start','source':'A','speed':0} if play else {}
            send({'tool_calls':[dict(index=0,type='function',id='q',function=dict(name='playback' if play else 'link_status',arguments=json.dumps(args)))]})
            send({},'tool_calls')
        else:
            send({'content':'本机测试'})
            send({},'stop')
        self.wfile.write(b'data: [DONE]\n\n')


class PiRuntime(LinkHubServerTest):
    def setUp(self):
        self.link=self.service.core=self.service.LinkCore('offline',enable_broadcast=False)
        self.link.set_modules(self.service.M.profile_modules('full'))
        self.service.OUTPUT_DIR=self.service._app_data_dir()/'records'
        self.service.OUTPUT_DIR.mkdir(exist_ok=True,parents=True)
        (self.service.OUTPUT_DIR/'a.csv').write_text('t_ms,roll_deg\n5,1\n10,2\n')
        self.addCleanup(self.link.replay_stop)
        self.addCleanup(self.service.agent_hub.close)

    def _model(self):
        try: command()
        except ValueError as exc:self.skipTest(str(exc))
        srv=ThreadingHTTPServer(('127.0.0.1',0),Model)
        srv.inputs=[]
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        threading.Thread(target=srv.serve_forever,daemon=True).start()
        status,data=self.post('/api/agent/providers/save',dict(provider='local',model='test',
                              baseUrl='http://127.0.0.1:'+str(srv.server_port)+'/v1'))
        self.assertEqual(status,200,data)
        return srv

    def _wait(self,task,stage=None):
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            state=self.get('/api/agent/run/'+task+'?since=-1')
            if state['finished'] or state['state']==stage:return state
            time.sleep(.05)
        self.fail('Pi 任务未结束')

    def test_single_flight_grant(self):
        from linkhub.twin_sil import _program
        if not _program('coaxial'):self.skipTest('需共轴 SIL')
        self._model()
        self.addCleanup(self.service.mission_station.close)
        _,run=self.post('/api/agent/run',dict(text='fly',groups=['flight']))
        state=self._wait(run['run'],'confirm')
        approval=state['approval']
        self.assertEqual(approval['tool'],'fly_waypoints')
        self.assertIs(approval['details']['return_home'],True)
        path='/api/agent/run/'+run['run']+'/confirm'
        body=dict(token=approval['id'],allow=True)
        self.assertEqual(self.post(path,body)[0],409)
        self.assertEqual(self.post(path,dict(**body,flight=True))[0],200)
        state=self._wait(run['run'])
        grant=state['flightGrant']
        self.assertNotIn(grant,json.dumps(state['messages']))
        url='/api/mission/dispatch'
        self.assertEqual(self.post(url,dict(grant=grant,points=[]))[0],403)
        status,data=self.post(url,dict(grant=grant))
        self.assertEqual(status,200,data)
        self.assertEqual(data['state']['phase'],2)
        self.assertEqual(data['state']['rtl'],1)
        self.assertTrue(data['simulated'])
        self.assertEqual(self.post(url,dict(grant=grant))[0],409)
        self.assertFalse(self.link.running)

    def test_inventory_and_guards(self):
        self.assertIn('/api/agent/run',{r['path'] for r in self.get('/api/caps')['http']})
        self.assertTrue(self.get('/api/agent/status')['tools'])
        with patch.object(self.service,'_is_loopback',return_value=False):
            with self.assertRaises(HTTPError):self.get('/api/agent/status')
            self.assertEqual(self.post('/api/agent/providers/select',{'id':'deepseek'})[0],403)
        self.link.set_modules(['relay'])
        self.assertEqual(self.post('/api/agent/run',dict(text='x'))[0],403)

    def test_tools_history_and_branch(self):
        srv=self._model()
        status,run=self.post('/api/agent/run',dict(text='tools',groups=['monitor']))
        self.assertEqual(status,200,run)
        r=self._wait(run['run'])
        self.assertEqual(r['code'],'ok',r)
        self.assertEqual(r['messages'][1]['result']['source'],'offline')
        self.assertEqual(len(srv.inputs),2)
        self.assertNotIn('change_parameter',[t['function']['name'] for t in srv.inputs[0]['tools']])
        url='/api/agent/sessions/'+run['session']
        self.assertEqual(self.get(url)['messages'][-1]['text'],'本机测试')
        cloned=self.post(url+'/fork')[1]['id']
        self.assertNotEqual(cloned,run['session'])
        self.assertEqual(self.post(url+'/rename',dict(title='新名称'))[1]['title'],'新名称')
        self.assertEqual(self.post(url+'/delete')[0],200)
        self.assertEqual(self.get('/api/agent/sessions/'+cloned)['title'][:2],'分支')

    def test_confirmation_is_once_and_bound(self):
        self._model()
        for allow in (False,True):
            status,run=self.post('/api/agent/run',dict(text='play',groups=['records','actions'],files=['a.csv']))
            self.assertEqual(status,200,run)
            url='/api/agent/run/'+run['run']+'/confirm'
            state=self._wait(run['run'],'confirm')
            self.assertIsNotNone(state['approval'],state)
            self.assertFalse(self.link.replay_state()['on'])
            self.assertEqual(self.post(url,dict(token='wrong',allow=True))[0],409)
            body=dict(token=state['approval']['id'],allow=allow)
            self.assertEqual(self.post(url,body)[0],200)
            self.assertEqual(self.post(url,body)[0],409)
            self.assertEqual(self._wait(run['run'])['code'],'ok')
            self.assertEqual(self.link.replay_state()['on'],allow)

    def test_cancel_approval(self):
        self._model()
        status,run=self.post('/api/agent/run',dict(text='stop',groups=['records','actions'],files=['a.csv']))
        self.assertEqual(status,200,run)
        self.assertEqual(self._wait(run['run'],'confirm')['state'],'confirm')
        self.post('/api/agent/run/'+run['run']+'/cancel')
        self.assertEqual(self._wait(run['run'])['code'],'cancelled')
        self.assertFalse(self.link.replay_state()['on'])
