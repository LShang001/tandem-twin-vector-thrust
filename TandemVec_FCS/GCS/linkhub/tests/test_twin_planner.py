"""@file test_twin_planner.py
@module LinkHub/飞行数字孪生测试
@brief 核查离线航路、凸优化、标称跟踪和回放帧。
@details 以已知航点独立核对轴序、时间和单位。依赖齐备时运行真实规划和跟踪，
         缺少可选库时仍检查状态、参数限制和错误处理。
@theory 双积分的恒加速度解析解。@ref test_host/fw_sil/mpc_tracker.py、MOD-002 §0
@frame NED 惯性系
@units s、m、m/s、m/s²
"""
from __future__ import annotations

from importlib import util
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from linkhub import twin_planner as planner  # noqa: E402

_NUMPY = bool(util.find_spec('numpy'))
_MPC = _NUMPY and bool(util.find_spec('scipy'))
_CONVEX = _MPC and bool(util.find_spec('clarabel'))
_DURATIONS = {'circle': 24, 'figure8': 32, 'square': 20}


class PlannerContract(unittest.TestCase):
    """固定试验选项，防止缺少依赖时静默换用另一种规划器。"""

    def test_invalid_choices_rejected_before_loading(self):
        with patch.object(planner, '_load') as load:
            for key in ('planner', 'path', 'tracker'):
                for item in ('', '../file.py', 'auto', True, None, [], {}):
                    with self.subTest(key=key, item=item), self.assertRaises(ValueError):
                        planner.run_plan(**{key: item})
            load.assert_not_called()

    def test_optional_dependencies_and_missing_assets(self):
        with patch.object(planner, '_present', return_value=False):
            self.assertFalse(planner.plan_status()['available'])
            with self.assertRaisesRegex(RuntimeError, '模板'):
                planner.run_plan()
        with patch.object(planner.util, 'find_spec', side_effect=lambda name: name == 'numpy'):
            status = planner.plan_status()
            self.assertTrue(status['available'])
            self.assertEqual(status['planners'], ['minsnap'])
            self.assertEqual(status['trackers'], ['none'])
            self.assertEqual(status['paths'], list(_DURATIONS))
            self.assertIn('双积分', status['model'])
            with self.assertRaisesRegex(RuntimeError, 'Clarabel'):
                planner.run_plan(planner='convex', tracker='none')
            with self.assertRaisesRegex(RuntimeError, 'SciPy'):
                planner.run_plan()

    def test_reject_nonfinite_observation(self):
        for bad in (math.inf, -math.inf, math.nan):
            with self.assertRaises(RuntimeError):
                planner._pose([10, 0, 0], [0, bad, 0])

    @unittest.skipUnless(_NUMPY, '缺少 NumPy')
    def test_constant_acceleration(self):
        import numpy as np

        p, v, a = np.array([[2., 1., 3.], [1., -1., 0.], [2., 0., -2.]])
        actual_p, actual_v = planner._advance(p, v, a)
        # @formula p(0.1)=p₀+0.1v₀+0.005a，v(0.1)=v₀+0.1a。@ref mpc_tracker.py
        np.testing.assert_allclose(actual_p, [2.11, 0.9, 2.99], atol=1e-12, rtol=0)
        np.testing.assert_allclose(actual_v, [1.2, -1, -0.2], atol=1e-12, rtol=0)

    @unittest.skipUnless(_CONVEX, '缺少 SciPy 或 Clarabel')
    def test_unsolved_problem_is_not_a_trajectory(self):
        import clarabel
        with patch('clarabel.DefaultSolver') as mock, self.assertRaisesRegex(RuntimeError, '最优解'):
            mock.return_value.solve.return_value.status = clarabel.SolverStatus.PrimalInfeasible
            planner.run_plan(planner='convex', tracker='none')


@unittest.skipUnless(_NUMPY, '缺少 NumPy')
class PlannerSimulation(unittest.TestCase):
    """运行真实库，逐帧比对同一时刻的参考与标称响应。"""

    def _check_path(self, method, path, duration):
        frames = planner.run_plan(planner=method, path=path, tracker='none')
        json.dumps(frames, allow_nan=False)
        self.assertEqual(len(frames), 10 * duration + 1)
        for i, row in enumerate(frames):
            self.assertEqual(set(row), {'t', 'vehicle', 'reference'})
            self.assertEqual(row['vehicle'], 'tandem')
            self.assertAlmostEqual(row['t'], i / 10)
            ref = row['reference']
            self.assertEqual(set(ref), {'p', 'v'})
            self.assertEqual((len(ref['p']), len(ref['v'])), (3, 3))
            self.assertAlmostEqual(ref['p'][2], -10)
            self.assertAlmostEqual(ref['v'][2], 0)
        for row in (frames[0], frames[-1]):
            self.assertLess(math.dist(row['reference']['p'], [0, 0, -10]), 1e-7)
            self.assertLess(math.hypot(*row['reference']['v']), 1e-7)
        # 直接对照航路的特征点，避免用适配器的轴变换函数构造预期值。
        points = {'circle': [(6, 3, 3), (12, 6, 0), (18, 3, -3)],
                  'figure8': [(4, 1.5, 3 / math.sqrt(2)), (8, 0, 3), (16, 0, 0), (24, 0, -3)],
                  'square': [(5, 5, 0), (10, 5, 5), (15, 0, 5)]}
        for t, north, east in points[path]:
            self.assertLess(math.dist(frames[10 * t]['reference']['p'], [north, east, -10]), 1e-7)
        return frames

    def test_minsnap_reference(self):
        for path, duration in _DURATIONS.items():
            with self.subTest(path=path):
                self._check_path('minsnap', path, duration)

    @unittest.skipUnless(_CONVEX, '缺少 SciPy 或 Clarabel')
    def test_convex_reference(self):
        # 以同一组约束的 CVXPY 独立建模结果核对整段位置和速度范数。
        baseline = {'circle':(168.5961065845,12.8382880633), 'square':(158.5547374164,17.4467607164),
                    'figure8':(184.1231831755,11.1000809813)}
        for path, duration in _DURATIONS.items():
            with self.subTest(path=path):
                optimized = self._check_path('convex', path, duration)
                for key, norm in zip(('p','v'),baseline[path]):
                    actual = math.hypot(*(x for f in optimized for x in f['reference'][key]))
                    self.assertAlmostEqual(actual, norm, delta=1e-6)
                other = planner.run_plan(path=path, tracker='none')
                self.assertGreater(max(math.dist(x['reference']['p'], y['reference']['p'])
                                       for x, y in zip(optimized, other, strict=True)), 0.01)

    @unittest.skipUnless(_MPC, '缺少 SciPy')
    def test_mpc_nominal_response(self):
        for method in (('minsnap', 'convex') if _CONVEX else ('minsnap',)):
            for path in _DURATIONS:
                with self.subTest(method=method, path=path):
                    frames = planner.run_plan(planner=method, path=path)
                    json.dumps(frames, allow_nan=False)
                    expected = planner.run_plan(planner=method, path=path, tracker='none')
                    errors = []
                    for row, ref in zip(frames, expected, strict=True):
                        self.assertEqual(set(row), {'t', 'vehicle', 'reference', 'truth'})
                        self.assertEqual(row['t'], ref['t'])
                        self.assertEqual(set(row['truth']), {'p', 'v'})
                        for key in ('p', 'v'):
                            self.assertLess(math.dist(row['reference'][key], ref['reference'][key]), 1e-8)
                        errors.append(math.dist(row['truth']['p'], row['reference']['p']))
                    self.assertLess(errors[0], 1e-7)
                    self.assertGreater(max(errors), 1e-6)
                    self.assertLess(max(errors), 0.05)

    @unittest.skipUnless(_MPC, '缺少 SciPy')
    def test_default_run_repeatable(self):
        first = planner.run_plan()
        again = planner.run_plan(planner='minsnap', path='circle', tracker='mpc')
        self.assertEqual(first, again)
        self.assertIsNot(first[0]['truth']['p'], again[0]['truth']['p'])
