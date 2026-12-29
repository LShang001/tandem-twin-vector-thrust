"""@file twin_planner.py
@module LinkHub/飞行数字孪生
@brief 生成低空多航点参考轨迹及可选的 MPC 标称响应。
@details 复用宿主规划器的三条固定航路，按跟踪器的预测步长采样并保留末帧。
         truth 仅为理想平动模型的闭环响应，无刚体、执行器、导航或固件环节。
@theory 最小 snap 与双积分跟踪 @ref test_host/fw_sil/minsnap_planner.py、mpc_tracker.py
@frame 宿主规划器采用 [上, 东, 北]，输出为惯性系 NED。@ref MOD-002 §0
@units 时间 s，位置 m，速度 m/s，加速度 m/s²。
"""
from __future__ import annotations

from importlib import import_module, util
import math
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
_ASSETS = (_HERE / 'planner_assets' if getattr(sys, 'frozen', False)
           else _HERE.parents[1] / 'test_host' / 'fw_sil')
_PATHS = ('circle', 'figure8', 'square')
_DT = 0.1  # 与 MPCTracker 默认预测采样间隔一致
_MODEL = 'MPC 标称双积分模型，RK4 积分，无姿态、刚体或固件仿真'


def _present(source: Path) -> bool:
    return source.is_file() and source.resolve() == source


def plan_status() -> dict:
    """@brief 只探测固定源码和可选依赖，轮询状态时不初始化数值库或求解器。"""
    planners, trackers, missing = [], [], []
    if not _present(_ASSETS / 'minsnap_planner.py') or not util.find_spec('numpy'):
        missing.append('规划需要仓内航路模板和 NumPy')
    else:
        planners.append('minsnap')
        if util.find_spec('scipy') and util.find_spec('clarabel'):
            planners.append('convex')
        else:
            missing.append('凸优化需要 SciPy 和 Clarabel')
        if _present(_ASSETS / 'mpc_tracker.py') and util.find_spec('scipy'):
            trackers.append('mpc')
        else:
            missing.append('MPC 需要仓内跟踪器和 SciPy')
        trackers.append('none')
    return {'available': bool(planners), 'planners': planners, 'paths': list(_PATHS),
            'trackers': trackers, 'model': _MODEL,
            'detail': '。'.join(missing) or '低空离线规划可用'}


def _load(name: str):
    """仅加载调用方指定的仓内模块，不将宿主脚本目录加入服务进程的搜索路径。"""
    source = _ASSETS / f'{name}.py'
    spec = util.spec_from_file_location(name, source)
    if not _present(source) or not spec or not spec.loader:
        raise RuntimeError('离线规划模块不可用')
    module = util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _convex_plan(waypoints, durations) -> dict:
    """@brief 固定过点时刻，凸二次规划求水平面最小 jerk 轨迹，首末静止。
    @formula min ∑‖a[k+1]−a[k]‖²，等间隔下与分段线性加速度的 jerk 平方积分成正比。
    @ref Boyd & Vandenberghe, Convex Optimization §4.4.1（二次规划）
    @ref test_host/fw_sil/minsnap_planner.py make_plan（采样量、重力前馈及轴序）
    """
    np = import_module('numpy')
    sparse, solver = import_module('scipy.sparse'), import_module('clarabel')
    knots = np.rint(np.r_[0, np.cumsum(durations)] / _DT).astype(int)
    times = np.arange(knots[-1] + 1) * _DT
    # 两个水平轴相互独立。每轴变量按整段 p、v、a 排列，复用同一份稀疏等式和目标矩阵。
    n = len(times)
    eye = sparse.eye(n, format='csc')
    left, right = eye[:-1], eye[1:]
    diff = right-left
    ends = eye[[0, n-1]]
    objective = sparse.block_diag([sparse.csc_matrix((2*n,2*n)), 2*(diff.T @ diff)], format='csc')
    # 对区间内线性变化的加速度套用 RK4，合并四级斜率后得到以下线性等式。
    # @formula Δv=h(a₀+a₁)/2，Δp=hv₀+h²(2a₀+a₁)/6。@ref MOD-001 §9
    constraints = sparse.bmat([
        [eye[knots], None, None], [None, ends, None], [None, None, ends],
        [None, diff, -_DT*(left+right)/2],
        [diff, -_DT*left, -_DT**2*(2*left+right)/6],
    ], format='csc')
    settings = solver.DefaultSettings()
    settings.verbose, settings.max_iter = False, 100
    b = np.zeros(constraints.shape[0])
    solution = np.empty((3*n,2))
    for axis in range(2):
        b[:len(knots)] = waypoints[:,axis+1]
        result = solver.DefaultSolver(objective, np.zeros(3*n), constraints, b,
                                      [solver.ZeroConeT(len(b))], settings).solve()
        if result.status != solver.SolverStatus.Solved:
            raise RuntimeError('凸优化未得到最优解')
        solution[:,axis] = result.x
    p, v, a = np.split(solution, 3)
    # 三条模板航路均为等高飞行，重力前馈由 mpc_tracker.command 按同值扣除。
    g0 = 9.80665
    return {'time': times, 'position': np.column_stack((np.full_like(times, waypoints[0, 0]), p)),
            'velocity': np.column_stack((np.zeros_like(times), v)), 'g0': g0,
            'app_acc': np.column_stack((np.full_like(times, g0), a))}


def _advance(p, v, a):
    """@brief MPC 两次求解之间保持净加速度，以 4 ms 子步推进标称双积分模型。
    @formula ṗ=v，v̇=a，RK4 的速度斜率恒为 a，位置斜率的第二、三级相同。
    @ref test_host/fw_sil/mpc_tracker.py MPCTracker.__init__、MOD-001 §9
    """
    steps = math.ceil(_DT / 0.004)
    h = _DT / steps
    for _ in range(steps):
        mid = v + a * (h / 2)
        end = v + a * h
        p = p + (v + 4 * mid + end) * (h / 6)
        v = end
    return p, v


def _pose(p, v) -> dict:
    """@formula [N,E,D]=[北,东,−上]，位置与速度同向转换。@ref MOD-002 §0.1"""
    if not all(math.isfinite(x) for x in (*p, *v)):
        raise RuntimeError('离线轨迹含非有限值')
    return {'p': [float(p[2]), float(p[1]), -float(p[0])],
            'v': [float(v[2]), float(v[1]), -float(v[0])]}


def run_plan(*, planner='minsnap', path='circle', tracker='mpc') -> list[dict]:
    """@brief 返回独立的一次离线试验，tracker='none' 时每帧只有参考轨迹。
    @return 10 Hz NED 帧。参数错误抛 ValueError，依赖或计算失败抛 RuntimeError。
    """
    for value, allowed in ((planner, ('minsnap', 'convex')), (path, _PATHS), (tracker, ('mpc', 'none'))):
        if type(value) is not str or value not in allowed:
            raise ValueError('不支持的离线规划器、航路或跟踪器')
    status = plan_status()
    if planner not in status['planners'] or tracker not in status['trackers']:
        raise RuntimeError(status['detail'])
    try:
        routes = _load('minsnap_planner')
        wp, durations = routes.PATHS[path]()
        plan = (routes.make_plan(wp, durations, dt=_DT) if planner == 'minsnap'
                else _convex_plan(wp, durations))
        if tracker == 'mpc':
            tracking = _load('mpc_tracker')
            mpc = tracking.MPCTracker(dt=_DT)
            p, v = wp[0].copy(), wp[0] * 0.0
        frames = []
        for k, t in enumerate(plan['time']):
            row = {'t': float(t), 'vehicle': 'tandem',
                   'reference': _pose(plan['position'][k], plan['velocity'][k])}
            if tracker == 'mpc':
                row['truth'] = _pose(p, v)
                if k + 1 < len(plan['time']):
                    p, v = _advance(p, v, tracking.command(mpc, plan, t, p, v))
            frames.append(row)
        return frames
    except RuntimeError:
        raise
    except Exception as exc:
        raise RuntimeError('离线试验失败，请检查数值库、仓内规划器和求解器') from exc
