"""@file test_mission_bench.py
@module 共轴台架/宿主回归
@brief 无串口验证共轴 RK4 悬停、传感器时序、返回帧及台架判据的正反例。
@frame 存档机体系 FRD，地理 NED
@units m、m/s²、rad、s
@ref VER-014、PROTOCOL-001
"""
import csv
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tools.hil import mission_bench as bench

ROOT=Path(__file__).resolve().parents[2]


class BenchContracts(unittest.TestCase):
    def test_short_mode_query_retries_only_incomplete_readback(self):
        from unittest.mock import patch
        from tools.hil import pilot_bench as pilot
        status = (b'[DBG] RUNMODE v=1 mode=auto output=0 armed=0 failsafe=0 stream=0 rc=0 low=0 '
                  b'busy=0 consumed=1 fifo=1 hold=0 pwm_calls=0 ignition_high=0\r\n')
        broken = status.replace(b'armed=0', b'armed=[LOOP]')
        port = object()
        with patch.object(pilot, 'query', side_effect=[broken, status]) as query:
            self.assertEqual(pilot.monitor_mode(port)['mode'], 'auto')
            self.assertEqual([x.args[1] for x in query.call_args_list], [b'runmode'] * 2)
        with patch.object(pilot, 'query', return_value=broken) as query:
            with self.assertRaises(RuntimeError):
                pilot.monitor_mode(port)
            self.assertEqual(query.call_count, 3)
        for field in (b'output', b'pwm_calls', b'ignition_high'):
            violation = status.replace(field+b'=0', field+b'=1')
            with patch.object(pilot, 'query', side_effect=[violation, status]) as query:
                with self.assertRaises(pilot.OutputViolation):
                    pilot.monitor_mode(port)
                query.assert_called_once()

    def test_imu_packets_and_clock(self):
        class Dummy:
            control=[50,50,0,0]
            @staticmethod
            def step(dt):
                if dt!=.000625:raise AssertionError('子样时钟漂移')
                return [0.]*18
        sensors=bench.Sensors(1,False)
        for _ in range(800):
            sensors.batch(Dummy(),bench.channels())
        self.assertEqual(sensors.sent,[0,1600,50,20,0,50,100])
        for _ in range(800):
            sensors.batch(Dummy(),bench.channels(),'gnss')
        self.assertEqual(sensors.sent,[0,3200,100,20,0,100,200])
        self.assertLessEqual(bench.channels()[4],1500)
        self.assertLessEqual(bench.channels()[5],1500)

    def test_feedback_crc_and_frame_boundaries(self):
        self.assertEqual(bench.STATE.size,64)
        data=bench.frame(0x84,bench.STATE.pack(123,77,*range(13),4))
        bad=bytearray(data);bad[-1]^=1
        for cut in range(len(data)):
            p=bench.Parser()
            self.assertEqual(list(p.feed(b'health'+bad+data[:cut])),[])
            self.assertEqual(list(p.feed(data[cut:]))[0][:3],(123,77,0.))
            self.assertEqual((p.bad,p.frames),(1,1))
        with self.assertRaises(RuntimeError):
            list(bench.Parser().feed(bench.frame(0x84,bench.STATE.pack(0,0,*([math.nan]*13),0))))

    def test_acceptance_rejects_stale_or_unrelated_terminal(self):
        def row(t,phase,rtl,**fields):
            values=dict(wall_s=t,phase=phase,rtl=rtl,**fields)
            return [values.get(key,0) for key in bench.HEADER]
        stale=row(.5,6,4)
        route=[stale,row(1,1,0),row(2,2,1),row(7,2,3)]
        good=row(10,6,4,true_e_m=.5)
        self.assertEqual(bench.verify_return([*route,good])['arrival_error_m'],.5)
        for invalid in ([stale],route,route[:-1]+[good],route+[row(10,6,4,true_e_m=2)],
                        route+[row(11,6,4,true_h_m=2)],route+[row(11,7,5,reason=7)]):
            with self.assertRaises(RuntimeError):bench.verify_return(invalid)
        for reason in (4,14):
            observed=row(10,7,5,reason=reason,gnss_age_s=.5)
            self.assertEqual(bench.verify_return([*route,observed],'gnss',7.5)['exit'],reason)
            for test in ([*route,row(10,7,5,reason=reason,gnss_age_s=.01)],
                         [*route,row(8,7,5,reason=reason,gnss_age_s=.5)],
                         [*route,row(10,7,5,reason=7,gnss_age_s=.5)]):
                with self.assertRaises(RuntimeError):bench.verify_return(test,'gnss',7.5)

    def test_body_motion_is_independent_of_return_and_estimated_heading(self):
        # 机头向东前推，途中转向南，随后回到起飞点。两段都要沿各自机头。
        def trace(points):
            rows=[]
            for i,(phase,rtl,n,e,yaw) in enumerate(points):
                values=dict(wall_s=.005*i,board_us=(2**32-7500+i*5000)%2**32,phase=phase,rtl=rtl,
                            true_n_m=n,true_e_m=e,true_yaw=math.radians(yaw),yaw_rad=0)
                rows.append([values.get(key,0) for key in bench.HEADER])
            return rows
        east=[(1,0,0,0,90),(5,0,0,0,90),(5,0,0,.6,90)]
        end=[(2,2,-.6,.6,180),(2,3,-.6,.5,180),(6,4,0,0,180)]
        good=trace(east+[(5,0,0,.6,180),(5,0,-.6,.6,180)]+end)
        result=bench.verify_return(good,expect_body='forward')
        self.assertAlmostEqual(result['along_body_m'],1.2)
        self.assertAlmostEqual(result['across_body_m'],0.)
        # 返航终态完全相同，错误的北向、反向、无移动、无独立微调段均不得通过。
        wrong=trace([east[0],east[1],(5,0,.6,0,90)]+end)
        self.assertEqual(bench.verify_return(wrong)['arrival_error_m'],0.)
        for invalid in [wrong,trace(east[:2]+[(5,0,0,-.6,90)]+end),trace(east[:2]+[east[1]]+end),
                        trace([east[0]]+end),trace(east+[(1,0,0,0,90)]+end)]:
            with self.assertRaises(RuntimeError):bench.verify_return(invalid,expect_body='forward')
        for direction,n,e in [('right',-.6,0),('left',.6,0),('backward',0,-.6)]:
            rows=trace(east[:2]+[(5,0,n,e,90)]+end)
            result=bench.verify_return(rows,expect_body=direction)
            self.assertAlmostEqual(result['along_body_m'],.6)
        south=trace([east[0],(5,0,0,0,179),(5,0,-.9,0,-179)]+end)
        self.assertAlmostEqual(bench.verify_return(south,expect_body='forward')['along_body_m'],.9)
        for name,value in [('true_yaw',math.nan),('true_n_m',math.inf),('board_us',12345678),('rx_drop',1)]:
            broken=[row.copy() for row in good]
            broken[2][bench.HEADER.index(name)]=value
            with self.assertRaises(RuntimeError):bench.verify_return(broken,expect_body='forward')
        (ROOT/'tmp').mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            path=Path(folder)/'trace.csv'
            with path.open('w',newline='',encoding='utf8') as out:
                csv.writer(out).writerows([bench.HEADER,*good])
            self.assertEqual(bench.read_trace(path),good)
            with path.open('a',newline='',encoding='utf8') as out:
                csv.writer(out).writerow(good[0])
            with self.assertRaises(ValueError):bench.read_trace(path)
            path.write_text('wall_s,phase\n1,1\n',encoding='utf8')
            with self.assertRaises(ValueError):bench.read_trace(path)

    def test_rk4_stationary_and_hover(self):
        compiler=shutil.which('g++')
        if not compiler:self.skipTest('共轴台架需要 g++')
        (ROOT/'tmp').mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            lib=Path(folder)/'coax.dll'
            subprocess.run([compiler,'-O2','-std=c++17','-shared','-fPIC','-ITandemVec_FCS/include',
                            '-ITandemVec_FCS/test_host/fw_sil','tools/hil/coaxial_plant.cpp',
                            '-o',str(lib.relative_to(ROOT))],cwd=ROOT,check=True)
            p=bench.Plant(lib)
            try:
                self.assertAlmostEqual(p.out[5],-9.79171,places=4)
                self.assertEqual(list(p.out[9:15]),[0.]*6)
                # 只旋转机体初始姿态，注入后的磁矢量应与独立旋转的真值一致。
                p.dll.coax_reset(math.pi/2)
                p.step(.000625)
                self.assertAlmostEqual(p.out[6],-2.523,places=3)
                self.assertAlmostEqual(p.out[7],-35.075,places=3)
                self.assertAlmostEqual(p.out[17],math.pi/2,places=5)
                p.control[:]=[50,50,85,85]
                for _ in range(340):p.step(.005)
                self.assertLess(p.out[11],-.3)
                self.assertAlmostEqual(math.hypot(*p.out[9:11]),0.,places=5)
                self.assertAlmostEqual(math.hypot(*p.out[:3]),0.,places=5)
                p.control[3]=float('nan')
                with self.assertRaises(RuntimeError):p.step(.005)
            finally:
                # Windows 不允许删除本进程已加载的 DLL。
                import os
                if os.name=='nt':
                    import _ctypes
                    _ctypes.FreeLibrary(p.dll._handle)
