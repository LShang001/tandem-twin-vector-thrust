"""@file test_mission_bench.py
@module 共轴台架/宿主回归
@brief 无串口验证共轴 RK4 悬停、传感器时序、返回帧及台架判据的正反例。
@frame 存档机体系 FRD，地理 NED
@units m、m/s²、rad、s
@ref VER-014、PROTOCOL-001
"""
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tools.hil import mission_bench as bench

ROOT=Path(__file__).resolve().parents[2]


class BenchContracts(unittest.TestCase):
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
