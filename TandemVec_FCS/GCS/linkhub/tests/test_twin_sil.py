"""@file linkhub/tests/test_twin_sil.py
@module LinkHub/数字孪生测试
@brief 检查 PC 固件 SIL 的输入限制、追踪抽样、缺失量和进程生命周期。
@details 无编译产物时仍执行契约测试。手动构建后另跑三种机型的真实宿主程序。
@ref linkhub/twin_sil.py、MOD-002 §0
@frame NED，固件存档系姿态。
@units s、m、m/s、度、百分比。
"""
from __future__ import annotations

import io
import json
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from linkhub import twin_sil as sil  # noqa: E402


class TwinSilContract(unittest.TestCase):
    """不依赖编译器、网络或硬件的输入和帧格式测试。"""

    def test_reject_untrusted_parameters_before_launch(self):
        with patch.object(sil, '_program') as program:
            for field, values in {
                'seconds': (0, 61, -1, True, 40.0, '40'),
                'seed': (0, False, 2**31, 1.2, '1'),
                'wind': (-1, 2.1, float('nan'), float('inf'), True, '1'),
                'scenario': ('--manual', 'manual', None),
                'vehicle': ('../tandem', 'fw_real.exe', None, []),
            }.items():
                for value in values:
                    with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                        sil.run_sil(**{'seconds': 40, 'seed': 1, field: value})
            for changes in ({'seed': 2}, {'seconds': 39}, {'wind': 1}, {'scenario': 'leg'}):
                with self.subTest(edf=changes), self.assertRaises(ValueError):
                    sil.run_sil(**{'vehicle': 'edf', 'seconds': 40, 'seed': 1, **changes})
            program.assert_not_called()

    def test_programs_and_arguments(self):
        args = sil._arguments('tandem', 'leg', 60, 2**31 - 1, 2)
        self.assertIn('--real-nav', args)
        self.assertIn('--ekf', args)
        self.assertIn('--trace-ctrl', args)
        self.assertEqual(args[args.index('--pos-leg') + 1], '10:0')
        self.assertEqual(args[args.index('--pos-hold-at') + 1], '20')
        self.assertEqual(args[args.index('--wind-force') + 1], '2')
        self.assertLess(args.index('--profile'), args.index('--wind-force'))
        coax = sil._arguments('coaxial', 'position', 40, 1, 0)
        self.assertIn('rigorous', coax)
        self.assertIn('--pos-hold', coax)
        self.assertEqual(coax[coax.index('--trace-ctrl') + 1], 'ctrl.csv')
        self.assertEqual(sil._arguments('edf', 'manual', 40, 1, 0), ['--manual'])
        self.assertEqual(sil._arguments('edf', 'altitude', 40, 1, 0), [])

    def test_unavailable_and_busy_do_not_start_process(self):
        with patch.object(sil, '_program', return_value=None), patch.object(subprocess, 'run') as run:
            self.assertFalse(sil.sil_status()['available'])
            with self.assertRaisesRegex(RuntimeError, '不可用'):
                sil.run_sil(seconds=40, seed=1)
            run.assert_not_called()
        with sil._BUSY, patch.object(sil, '_program', return_value=Path('unused')):
            with self.assertRaisesRegex(RuntimeError, '正在运行'):
                sil.run_sil(seconds=40, seed=1)

    def test_failed_build_stale_and_frozen_paths(self):
        with patch.object(Path, 'is_file', return_value=True), patch.object(sil.os, 'access', return_value=True), \
                patch.object(Path, 'stat', return_value=Mock(st_size=1024, st_mtime_ns=1)), \
                patch.object(Path, 'exists', return_value=True) as exists:
            self.assertFalse(sil.sil_status()['available'])
            exists.return_value = False
            # 即使旧程序仍存在，只要源码的时间比它新，就不能启动。
            with patch.object(Path, 'stat', side_effect=[Mock(st_size=1024, st_mtime_ns=1),
                                                       Mock(st_mtime_ns=2)]):
                self.assertIsNone(sil._program('tandem'))
            with patch.object(sil, '_FROZEN', True):
                self.assertEqual(sil._program('tandem').parent, sil._BIN)

    def test_child_errors_leave_no_request_files_or_lock(self):
        with patch.object(sil, '_BIN', Path(__file__).resolve().parents[4] / 'tmp'), \
                patch.object(sil, '_program', return_value=Path('unused')):
            sil._BIN.mkdir(exist_ok=True)
            for error, reason in [(subprocess.TimeoutExpired('unused', 30), '终止'),
                                  (subprocess.CalledProcessError(7, 'unused'), '退出码 7'),
                                  (PermissionError(), '不可访问'), (None, '不可访问')]:
                with patch.object(subprocess, 'run', side_effect=error) as run:
                    with self.assertRaisesRegex(RuntimeError, reason):
                        sil.run_sil(seconds=40, seed=1)
                    options = run.call_args.kwargs
                    self.assertFalse(options.get('shell', False))
                    self.assertEqual(options['timeout'], 30)
                    self.assertFalse(options['cwd'].exists())
                    self.assertFalse(sil._BUSY.locked())

    def test_trace_samples_preserve_last_and_check_skipped_ticks(self):
        def parse(text):
            source = Mock()
            source.open.return_value = io.StringIO(text)
            source.stat.return_value.st_size = len(text)
            return sil._trace(source, 'value', 6)

        text = 'value,t\n1,0\n2,0.005\n3,0.010\n4,0.015\n5,0.020\n6,0.025\n'
        self.assertEqual(parse(text), [[0, 1], [0.02, 5], [0.025, 6]])
        for bad in (text.replace('2,0.005', '2,0.010'), text.replace('3,0.010\n', ''),
                    text + '7,0.030\n', text.replace('6,0.025', 'nan,0.025')):
            with self.assertRaises(RuntimeError):
                parse(bad)

    def test_ned_and_unavailable_signals(self):
        truth = [[0, 1, 2, 3, 4, 5, 6, 7], [0.02, 2, 3, 4, 5, 6, 7, -8]]
        nav = [[0, 0] + [0] * 9, [0.02, 1, 11, 12, -13, 14, 15, 16, 17, 18, 19]]
        ctrl = [[0, 0, 0, 0, 0], [0.02, 49, 51, 7, -8]]
        with patch.object(sil, '_trace', side_effect=[truth, nav, ctrl]):
            first, last = sil._real_nav(Path('.'), 'tandem', 1)
            self.assertIsNone(first['estimate'])
            self.assertEqual(first['truth'], {'p': [1, 2, -3], 'rpy': [4, 5, 6], 'v': [None, None, -7]})
            self.assertEqual(last['estimate'], {'p': [11, 12, -13], 'rpy': [14, 15, 16], 'v': [17, 18, 19]})
            self.assertEqual(last['act'], {'front_pct': 49, 'rear_pct': 51, 'upper_deg': 7, 'lower_deg': -8})
            self.assertNotIn('wind', last)

    def test_coaxial_uses_final_channels_not_tandem_angles(self):
        # 纵列两列特意给非零值，列顺序打散，验证共轴只消费四个最终输出。
        data = ('ch4,delta_t,ch1,t,ch3,delta_f,ch2\n'
                '0,12,50,0,0,-14,50\n'
                '41,12,58.33335,0.005,39,-14,54.166675\n')
        source = Mock()
        source.open.return_value = io.StringIO(data)
        source.stat.return_value.st_size = len(data)
        ctrl = sil._trace(source, 'ch1 ch2 ch3 ch4', 2, optional_outputs=True)
        self.assertEqual(sil._coaxial_outputs(ctrl[0]), dict(front_pct=0, rear_pct=0, upper_deg=0, lower_deg=0))
        act = sil._coaxial_outputs(ctrl[1])
        self.assertEqual((act['front_pct'], act['rear_pct']), (39, 41))
        self.assertAlmostEqual(act['upper_deg'], 7.5)
        self.assertAlmostEqual(act['lower_deg'], -3.75)

    def test_coaxial_missing_outputs_keep_null(self):
        data = 't,ch1,ch2,ch4,delta_f,delta_t\n0,0,,74,12,-14\n'
        source = Mock()
        source.open.return_value = io.StringIO(data)
        source.stat.return_value.st_size = len(data)
        ctrl = sil._trace(source, 'ch1 ch2 ch3 ch4', 1, optional_outputs=True)
        self.assertEqual(sil._coaxial_outputs(ctrl[0]),
                         dict(front_pct=None, rear_pct=74, upper_deg=None, lower_deg=None))

    def test_single_edf_output_has_no_horizontal_or_estimated_pose(self):
        data = ''.join(f't= {i}.0 alt= -2.00 roll= 3.00 pitch= 4.00 yaw= 5.00 vane=(50,50,50,50)\n'
                       for i in range(40))
        source = Mock()
        source.stat.return_value.st_size = len(data)
        source.read_text.return_value = data
        self.assertEqual(sil._edf(source)[-1], {'vehicle': 'edf', 't': 39, 'estimate': None,
                                              'truth': {'p': [None, None, 2], 'rpy': [3, 4, 5]}})
        source.read_text.return_value = data.splitlines()[0]
        with self.assertRaisesRegex(RuntimeError, '缺帧'):
            sil._edf(source)


class BuiltSilSmoke(unittest.TestCase):
    """使用项目脚本提供的程序验证真实输出，未构建的机型明确跳过。"""

    def run_vehicle(self, vehicle, scenario):
        if vehicle not in sil.sil_status()['vehicles']:
            self.skipTest(f'未构建 {vehicle} SIL')
        frames = sil.run_sil(seconds=40, seed=1, vehicle=vehicle, scenario=scenario)
        json.dumps(frames, allow_nan=False)
        self.assertEqual(frames[0]['t'], 0)
        self.assertTrue(all(f['vehicle'] == vehicle for f in frames))
        self.assertEqual(len(frames), 40 if vehicle == 'edf' else 2001)
        self.assertEqual(frames[-1]['t'], 39 if vehicle == 'edf' else 39.995)
        self.assertGreater(-frames[-1]['truth']['p'][2], 8)
        self.assertLess(-frames[-1]['truth']['p'][2], 11)
        return frames

    def test_tandem(self):
        frames = self.run_vehicle('tandem', 'leg')
        self.assertIsNone(frames[0]['estimate'])
        self.assertGreater(frames[-1]['truth']['p'][0], 5)
        self.assertGreater(frames[-1]['act']['front_pct'], 0)
        self.assertIsNotNone(frames[-1]['estimate'])

    def test_coaxial(self):
        frames = self.run_vehicle('coaxial', 'position')
        self.assertIsNotNone(frames[-1]['estimate'])
        self.assertEqual(frames[0]['act'], dict(front_pct=0, rear_pct=0, upper_deg=0, lower_deg=0))
        for field in ('front_pct', 'rear_pct', 'upper_deg', 'lower_deg'):
            values = [f['act'][field] for f in frames]
            self.assertNotIn(None, values)
            self.assertGreater(max(values) - min(values), 0.1)
        self.assertTrue(any(f['act']['front_pct'] != f['act']['rear_pct'] for f in frames))

    def test_edf(self):
        frames = self.run_vehicle('edf', 'altitude')
        self.assertIsNone(frames[-1]['estimate'])
        self.assertEqual(frames[-1]['truth']['p'][:2], [None, None])
