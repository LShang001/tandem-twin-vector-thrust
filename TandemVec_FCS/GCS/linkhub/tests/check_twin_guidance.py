"""@file check_twin_guidance.py
@module LinkHub/制导联仿验证
@brief 用真实宿主 SIL、仓内规划与 MPC 跑一条圆形航路，核对 LinkHub 观测和原 CSV。
@details 全部使用一次性回环测试端口，运行结束后退出。生成可在孪生页导入的逐帧存档。
@frame NED，制导桥日志为上东北，按 MOD-002 §0 转换。@units m、s、deg
"""
import csv
import json
import math
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from server_fixture import GCS_DIR, LinkHubServerTest

ROOT = GCS_DIR.parents[1]
SIL = GCS_DIR.parent / 'test_host/fw_sil'
sys.path.insert(0, str(SIL))
sys.path.insert(0, str(ROOT / 'tools/hil'))
from guidance_bridge import Bridge
from linkhub_stream import LinkHubStream


class GuidanceTest(LinkHubServerTest):
    def test_closed_loop(self):
        path = ROOT / 'tmp/linkhub-guidance/fw_sil_guidance.exe'
        self.assertTrue(path.is_file(), '先运行 build_and_run_guidance.sh --build-only')
        screens = ROOT / 'tmp/screens/linkhub'
        screens.mkdir(parents=True, exist_ok=True)
        out = Path(tempfile.mkdtemp(dir=screens, prefix='flight-twin-mpc-'))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(('127.0.0.1',0))
            tx = reserve.getsockname()[1]
            bridge = Bridge(None,0,tx,[10,0,0],planner_kind='minsnap',minsnap_path='circle',tracker='mpc')
            self.addCleanup(bridge.sock.close)
            rx = bridge.sock.getsockname()[1]
        observer = LinkHubStream(self.base,source='external')
        cmd = [str(path),str(tx),str(rx),'1','1','0','0','0','0','auto','36']
        with subprocess.Popen(cmd, cwd=out, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as proc:
            try:
                observer.start()
                # 起始悬停阶段持续消费状态，不把积压的 t=0 帧用作规划起点。
                deadline=time.monotonic()+15
                while time.monotonic()<deadline and proc.poll() is None:
                    state=bridge.recv_state()
                    if state and state['t']>=5:
                        break
                else:
                    self.fail('未收到准备阶段的末帧')
                bridge.run(33,str(out/'circle.csv'),observer)
                self.assertEqual(proc.wait(timeout=12),0)
            finally:
                observer.close()
                if proc.poll() is None:
                    proc.terminate()
        result = self.get('/api/twin/external')
        frames = result['frames']
        self.assertEqual(result['session'],observer.session)
        self.assertEqual(len(frames),observer.delivered)
        self.assertGreater(len(frames),500)
        self.assertEqual(len(frames),len(bridge.rows))
        self.assertGreaterEqual(frames[0]['t'],5)
        self.assertLess(max(b['t']-a['t'] for a,b in zip(frames,frames[1:])),.5)
        self.assertGreater(frames[-1]['t']-frames[0]['t'],24)
        with (out/'circle.csv').open(encoding='utf-8') as fp:
            log = {round(float(r['t_sil']),6):r for r in csv.DictReader(fp)}
        for frame in frames:
            row = log[round(frame['t'],6)]
            for kind, key in [('truth','r'), ('reference','rref')]:
                expected = [float(row[key+'_n']),float(row[key+'_e']),-float(row[key+'_up'])]
                self.assertLess(math.dist(frame[kind]['p'], expected),1e-6)
            self.assertTrue(all(map(math.isfinite, frame['truth']['rpy'])))
        archive = out/'MPC-圆形航路-固件联仿.json'
        with archive.open('x',encoding='utf-8') as fp:
            json.dump({'schema':'linkhub.twin/1','source':'external','frames':frames},fp,allow_nan=False)
        print('archive',archive,'csv',len(log),'delivered',len(frames),'t',frames[0]['t'],frames[-1]['t'])


if __name__=='__main__':
    unittest.main()
