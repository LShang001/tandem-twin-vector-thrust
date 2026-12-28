"""@file test_pi_tools.py
@module LinkHub/Pi 工具测试
@brief 检查模拟飞控参数身份、上锁保护、模型权限、文件隔离与真实计算。
@details 只调用模拟串口对象及本地合成记录，无硬件动作。
@frame N/A @units s、µs
"""
import math
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from linkhub.core import LinkCore
from linkhub.assistant.registry import create_registry, GROUPS
from linkhub.assistant.context import Context
import params


class Tools(unittest.TestCase):
    def setUp(self):
        root=Path(__file__).resolve().parents[4]/'tmp'
        root.mkdir(exist_ok=True)
        folder=Path(self.enterContext(TemporaryDirectory(dir=root)))
        core=self.core=LinkCore('TEST',4000000,enable_broadcast=False)
        core.set_modules(['relay','record','monitor','analysis','diag','params','calib','alarm'])
        self.host=SimpleNamespace(core=core,OUTPUT_DIR=folder,pm=params,_link_lock=threading.Lock(),
                                  ParamSetReq=SimpleNamespace,api_param_set=Mock(return_value={'value':1.25}),
                                  _read_param=Mock(return_value=1.0))
        self.confirm=Mock(return_value=True)
        for index in (1,2):
            path=folder/f'sample{index}.csv'
            path.write_text('t_ms,gyro_x_dps,pwm7_us\n'+''.join(
                f'{i*5},{index*math.sin(2*math.pi*i/20)},{1000+index}\n' for i in range(1200)))
        self.ctx=Context(self.host,GROUPS,['sample1.csv','sample2.csv'],lambda:False,self.confirm)
        self.reg=create_registry()

    def call(self,tool,**kwargs):
        return self.reg.invoke(self.ctx,tool,kwargs)

    def test_two_records_and_spectrum(self):
        comparison=self.call('compare_records',channel='pwm7_us')
        self.assertEqual(comparison['records']['B']['mean'],1002)
        self.assertEqual(self.ctx.plots[0]['n'],1200)
        self.assertEqual(self.call('channels',source='A')['channels']['gyro_x_dps'],1200)
        self.assertEqual(self.call('channel_stats',names=['pwm7_us'],source='B',start=1,end=2)['channels']['pwm7_us']['n'],201)
        self.assertAlmostEqual(self.call('spectrum',channel='gyro_x_dps',source='A')['peaks'][0]['freq_hz'],10,delta=.3)
        self.assertFalse(self.core.replay_state()['on'])
        self.assertFalse(self.core.running)

    def test_replay_is_separate_and_permissions_are_enforced(self):
        self.core._latest={3:{'roll_deg':1,'lat':34}}
        self.core._func_rx[3]=time.time()
        self.core._ser=SimpleNamespace(is_open=True)
        self.assertEqual(self.call('telemetry')['frames']['3']['values'],{'roll_deg':1})
        self.core._func_rx[3]-=3
        self.assertFalse(self.call('telemetry')['frames'])
        self.core._replay=object()
        self.core._replay_snap={'pitch_deg':3}
        self.assertEqual(self.call('telemetry')['values'],{'pitch_deg':3})
        self.ctx.groups={'workspace'}
        for tool,args in [('telemetry',{}),('shell',{}),('workspace',{'extra':1}),('open_panel',{'view':'/etc'})]:
            with self.assertRaises(ValueError):self.call(tool,**args)

    def test_moved_file_and_module_switch(self):
        self.ctx.file('A').write_text('changed')
        with self.assertRaises(ValueError):self.call('channels',source='A')
        self.core.modules.remove('record')
        with self.assertRaises(ValueError):self.call('channels',source='B')
        with self.assertRaises(ValueError):self.call('channel_stats',names=['gps_lat'])

    def _connected(self):
        self.core._ser=SimpleNamespace(is_open=True)
        self.core._latest[6]={'unlocked':False}
        self.core._func_rx[6]=time.time()
        self.ctx.identity=self.ctx.connection()
        self.name='att_roll.kp'
        self.pid=list(params.expected_names()).index(self.name)
        self.core.request=Mock(return_value=SimpleNamespace(payload=struct.pack('<HB20s',self.pid,8,self.name.encode())))

    def test_write_confirmation_and_independent_readback(self):
        self._connected()
        self.host._read_param.side_effect=[1.,1.,1.25]
        result=self.call('change_parameter',name=self.name,value=1.25)
        self.assertEqual(result['readback'],1.25)
        self.assertEqual(self.host._read_param.call_count,3)
        self.assertEqual(self.confirm.call_count,1)
        self.host.api_param_set.assert_called_once()

    def test_ground_interlocks(self):
        self._connected()
        def attempt():
            with self.assertRaises(ValueError):self.call('change_parameter',name=self.name,value=1.25)
            self.host.api_param_set.assert_not_called()
        self.confirm.return_value=False
        attempt()
        self.confirm.return_value=True
        self.core._latest[6]['unlocked']=True
        attempt()
        self.core._latest[6]['unlocked']=False
        self.core._func_rx[6]-=3
        attempt()
        self.core._func_rx[6]=time.time()
        self.host._read_param.side_effect=[1.,2.]
        attempt()
        self.core.request.return_value.payload=struct.pack('<HB20s',self.pid,8,b'other')
        attempt()
        self.core._ser=SimpleNamespace(is_open=True)
        attempt()

    def test_reject_unsafe_value_and_wrong_type(self):
        self._connected()
        for name,value in [(self.name,1e8),('att_roll.enabled',1),(self.name,float('nan')),(self.name,True)]:
            with self.assertRaises(ValueError):self.call('change_parameter',name=name,value=value)
        self.confirm.assert_not_called()
        self.host.api_param_set.assert_not_called()
