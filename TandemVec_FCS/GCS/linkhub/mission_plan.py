"""@file mission_plan.py
@module LinkHub/局部路径和轨迹规划
@brief 对量化后的航点和圆形禁入区求可见图路径，生成可一次下发的整条局部航线。
@details 只处理人工输入的静态约束。多边形离散的保守候选集可能无解，不放宽边界。
@frame NED 的 D 取反，北东上相对授权悬停点
@units m、m/s、s。线上为 cm、cm/s、0.1 s。
@ref PROTOCOL-001
"""
from __future__ import annotations

import heapq
import math
import struct


def number(data, field, lo, hi, scale=100):
    v = data.get(field) if type(data) is dict else None
    if type(v) not in (int, float) or not lo <= v <= hi:
        raise ValueError(f'{field} 需要 {lo} 至 {hi} 的数值')
    return round(v * scale) / scale


def distance(a, b, o):
    """圆心到水平闭线段的距离，包括零长度竖直航段。"""
    dn, de = b[0] - a[0], b[1] - a[1]
    n, e = o[0] - a[0], o[1] - a[1]
    k = max(0., min(1., (n * dn + e * de) / (dn * dn + de * de or 1)))
    return math.hypot(n - k * dn, e - k * de)


def _path(a, b, zones, detour):
    def clear(p, q):
        return all(distance(p, q, z) > z[2] + 2.01 for z in zones)

    if clear(a, b):
        return [b]
    if not clear(a, a) or not clear(b, b):
        raise ValueError('悬停原点或航点落在禁入区及其 2 m 余量内')
    if not detour:
        raise ValueError('航段穿过禁入区，请移动航点或启用绕行')
    # 圆周外的候选点先量化到厘米，再验证每一条边。边代价额外计一次停稳，减少短段。
    nodes = [a, b]
    for n, e, r in zones:
        for i in range(24):
            angle = math.tau * i / 24
            radius = (r + 2.2) / math.cos(math.pi / 24)
            p = (round(n + radius * math.cos(angle), 2), round(e + radius * math.sin(angle), 2))
            if math.hypot(*p) <= 30 and clear(p, p):
                nodes.append(p)
    queue, best, via = [(0, 0)], {0: 0}, {}
    while queue:
        cost, i = heapq.heappop(queue)
        if i == 1:
            path = []
            while i:
                path.append(nodes[i])
                i = via[i]
            return path[::-1]
        if cost != best[i]:
            continue
        for j, pt in enumerate(nodes):
            new = cost + math.dist(nodes[i], pt) + .5
            if new < best.get(j, math.inf) and clear(nodes[i], pt):
                best[j], via[j] = new, i
                heapq.heappush(queue, (new, j))
    raise ValueError('在 30 m 范围内找不到满足余量的绕行路线')


def checked_zones(obstacles):
    if type(obstacles) is not list or len(obstacles) > 4:
        raise ValueError('最多 4 个圆形禁入区')
    zones = []
    for z in obstacles:
        zone = number(z, 'n', -40, 40), number(z, 'e', -40, 40), number(z, 'radius', .5, 15)
        if math.hypot(*zone[:2]) > 40:
            raise ValueError('禁入区中心距悬停原点超过 40 m')
        zones.append(zone)
    return zones


def encode_return(zones):
    """返航报文只含禁区。HOME、返航高度和实际路径均由飞控决定。"""
    obstacles = checked_zones(zones)
    return bytes([0, len(obstacles)]) + b''.join(
        struct.pack('<hhH', *(round(v*100) for v in c)) for c in obstacles)


def plan(spec: dict) -> dict:
    if not isinstance(spec, dict) or set(spec) - {'points', 'zones', 'detour', 'anchor', 'return_home'}:
        raise ValueError('航线字段不受支持')
    if 'anchor' in spec:
        a=spec['anchor']
        number(a,'lat',-84,84,10**7)
        number(a,'lon',-179.99,179.99,10**7)
        number(a,'alt',2,30)
    points, detour = spec.get('points'), spec.get('detour', True)
    if type(points) is not list or not 1 <= len(points) <= 128:
        raise ValueError('需要 1 至 128 个航点')
    if type(detour) is not bool or type(spec.get('return_home', False)) is not bool:
        raise ValueError('绕行和结束返航开关须为布尔值')
    zones = checked_zones(spec.get('zones', []))
    start = (0., 0., 0.)
    route, length, duration = [], 0., 0.
    for i, p in enumerate(points, 1):
        end = number(p, 'n', -30, 30), number(p, 'e', -30, 30), number(p, 'up', -5, 5)
        speed, hold = number(p, 'speed', .2, 1), number(p, 'hold', 0, 20, 10)
        if 'anchor' in spec and not 2 <= spec['anchor']['alt']+end[2] <= 30:
            raise ValueError(f'航点 {i} 超出起飞点相对高度范围')
        if math.hypot(*end[:2]) > 30:
            raise ValueError(f'航点 {i} 距原点超过 30 m')
        path = _path(start[:2], end[:2], zones, detour)
        last = start
        total = sum(math.dist(a, b) for a, b in zip([start[:2], *path], path))
        passed = 0.
        for k, (n, e) in enumerate(path, 1):
            passed += math.dist(last[:2], (n, e))
            final = k == len(path)
            u = end[2] if final else round(start[2] + (end[2] - start[2]) * passed / total, 2)
            dist = math.dist(last, (n, e, u))
            # @formula 五次时间律，峰值速度 1.875 L/T、峰值加速度小于 5.774 L/T²。
            # @ref PROTOCOL-001 板端 duration 同步约束垂向速度、三维速度和加速度。
            secs = math.ceil(1000 * max(1., 1.875 * dist / speed, 3.75 * abs(u - last[2]),
                                        math.sqrt(5.774 * dist / .35))) / 1000
            wait = hold if final else 0.
            route.append(dict(n=n, e=e, up=u, speed=speed, hold=wait, waypoint=i if final else 0,
                              start=round(duration, 3), seconds=secs))
            length += dist
            duration += secs + wait + .5
            last = n, e, u
        start = end
        if len(route) > 128:
            raise ValueError('自动绕行后超过 128 个执行点，请拆分航线')
    if duration > 600:
        raise ValueError('预计用时超过 600 秒，请拆分航线')
    return dict(route=route, zones=[dict(n=n, e=e, radius=r) for n, e, r in zones],
                length=round(length, 2), seconds=round(duration, 3))


def encode_plan(spec: dict) -> bytes:
    """下发前从原始输入重新规划，不接受客户端自行指定的时间或绕行结果。"""
    checked = plan(spec)
    points, zones = checked['route'], checked['zones']
    data = bytearray([len(points), len(zones)])
    for p in points:
        data += struct.pack('<hhhBB', *(round(p[k] * 100) for k in ('n', 'e', 'up', 'speed')),
                            round(p['hold'] * 10))
    for z in zones:
        data += struct.pack('<hhH', *(round(z[k] * 100) for k in ('n', 'e', 'radius')))
    return bytes(data)
