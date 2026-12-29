"""
@file    linkhub_stream.py
@module  tools/hil/LinkHub 观测
@brief   将 HIL 回读与 plant 快照或外部观测异步发到本机 LinkHub。
@details 主循环只提交本拍快照。单个工作线程定期取出有限队列中的快照，
         批量编码并发送。队满丢最旧帧，发送失败不重放，不处理任何控制指令。
@theory  简化 plant 的四元数转欧拉角，见 @ref MOD-002 §0、§3。
@frame   存档系 {A} 姿态，位置和速度为 {I} NED。
@units   时间 s，位置 m，速度 m/s，姿态和摆角 deg，电机输出 %。
"""

from __future__ import annotations

from collections import deque
from http.client import HTTPConnection, HTTPException
from ipaddress import ip_address
import json
import math
import threading
import time
from urllib.parse import urlsplit
import uuid


def _sample(value, low=-1e7, high=1e7):
    """按 LinkHub twin.Pose/Outputs 的范围筛选。缺失、非有限或越界值留空。"""
    return value if value is not None and low <= value <= high else None


def _rpy_deg(angles):
    """逐轴从弧度转度。姿态无效时仍可保留同一帧内的其他轴。"""
    return [_sample(math.degrees(x)) if x is not None else None for x in angles]


def _simple_rpy(q):
    """取简化 plant 已归一化的 {A} 四元数 (w,x,y,z)，输出角度 [deg]。

    @formula pitch = asin(2(wy-xz))，奇异区按固件约定合并滚转与偏航。
    @ref MOD-002 §3，QuaternionMath.h::quaternionToEuler
    """
    if not all(_sample(x) is not None for x in q) or not any(q):
        return None
    w, x, y, z = q
    s = max(-1.0, min(1.0, 2 * (w*y - x*z)))
    if abs(s) >= 0.99999:
        roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (y*y + z*z))
        yaw = 0.0
    else:
        roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
        yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return _rpy_deg((roll, math.asin(s), yaw))


def _pose(p, rpy, v=None):
    """位置与姿态都无有效分量时省略该端，避免单个无效样本使整批被拒收。"""
    position = [_sample(x) for x in p]
    if not any(x is not None for x in position) and not any(x is not None for x in rpy or ()):
        return None
    pose = {"p": position, "rpy": rpy}
    if v is not None:
        pose["v"] = [_sample(x) for x in v]
    return pose


def build_frame(t: float, plant, status, vehicle: str = "tandem") -> dict:
    """复制本拍观测，调用方传入本次运行秒数、plant 和新解码的 0x81。

    开环 plant 为 None。0x81 无板端时标、水平位置、速度或风，不能由
    上一拍或其他协议补齐。两个现有闭环模型均为纵列，0x81 不带机型。
    @formula D [m] = -estimated_height [m]
    @ref MOD-002 §0，communication.cpp::buildStatus 调用处，plant_dll.cpp::hil_plant_read
    """
    if not 0 <= t <= 1e10 or vehicle not in ("tandem", "coaxial", "edf"):
        raise ValueError("无效的 HIL 时标或机型")
    frame = {"t": t, "vehicle": vehicle, "plant": "static", "truth": None, "estimate": None}
    if plant is not None:
        out = getattr(plant, "out", None)
        if out is not None:
            # DLL 的 [3:6] 是机体角速度，[6:9] 是比力，均非 NED 速度。
            frame["plant"] = "dll"
            frame["truth"] = _pose(out[9:12], _rpy_deg(out[:3]))
        else:
            frame["plant"] = "simple"
            frame["truth"] = _pose(plant.pos, _simple_rpy(plant.q), plant.vel)
    if status is not None:
        height = status.height_m
        frame["estimate"] = _pose([None, None, -height if height is not None else None],
                                  _rpy_deg((status.roll_rad, status.pitch_rad, status.yaw_rad)))
        frame["act"] = {"front_pct": _sample(status.mot_front_pct, 0, 100),
                        "rear_pct": _sample(status.mot_rear_pct, 0, 100),
                        "upper_deg": _sample(status.tvc_front_deg, -180, 180),
                        "lower_deg": _sample(status.tvc_rear_deg, -180, 180)}
    return frame


def _loopback(url: str) -> tuple[str, int]:
    """仅接受带端口的本机 HTTP 根地址。固定使用回环 IP，不走 DNS 或代理。"""
    parts = urlsplit(url)
    host = "127.0.0.1" if parts.hostname == "localhost" else parts.hostname
    if (parts.scheme != "http" or not host or not parts.port or parts.username is not None
            or parts.path not in ("", "/") or parts.query or parts.fragment
            or "%" in host or not ip_address(host).is_loopback):
        raise ValueError("LinkHub 只支持 http://127.0.0.1:端口 等回环根地址")
    return host, parts.port


class LinkHubStream:
    """每次运行创建一个会话。构造时只校验地址，start 后才有工作线程。"""

    _PERIOD = 0.05  # s，约 20 批/秒，与 HIL 积分步长无关
    _TIMEOUT = 0.15  # s，本机连接和收发的套接字超时

    def __init__(self, url: str, *, source: str = "hil"):
        if source not in ("hil", "external"):
            raise ValueError("LinkHub 观测来源仅支持 hil 或 external")
        self._path = f"/api/twin/{source}"
        self._host, self._port = _loopback(url)
        self.session = uuid.uuid4().hex
        self.delivered = 0
        self._last_t = -1.0
        self._pending = deque(maxlen=64)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"{source}-linkhub", daemon=True)

    def start(self):
        """在进入计时循环前调用一次。"""
        self._thread.start()

    def publish(self, frame: dict):
        """将现成快照直接入队。发送线程持有原字典，调用方提交后不可再修改。"""
        if not self._stop.is_set():
            self._pending.append(frame)

    def observe(self, t: float, plant, status):
        """仅接收新回读，快照出错时舍弃该拍，保持 HIL 主循环运行。"""
        if status is None or self._stop.is_set():
            return
        try:
            if t <= self._last_t:
                return
            frame = build_frame(t, plant, status)
            if frame["truth"] is not None or frame["estimate"] is not None:
                self.publish(frame)
                self._last_t = t
        except Exception:
            # 观测是附加功能，不能因模型字段变化而中断注入或串口清理。
            return

    def _post(self, frames):
        """每批直连本机一次，不跟随重定向，不消费响应中的指令或数据。"""
        body = json.dumps({"session": self.session, "frames": frames},
                          allow_nan=False, separators=(",", ":")).encode("utf-8")
        conn = HTTPConnection(self._host, self._port, timeout=self._TIMEOUT)
        try:
            conn.request("POST", self._path, body, {"Content-Type": "application/json"})
            with conn.getresponse() as response:
                if 200 <= response.status < 300:
                    self.delivered += len(frames)
        finally:
            conn.close()

    def _run(self):
        """单消费者按周期间隔取批，退出时再送一次剩余数据。"""
        # Windows Python 3.12 的 monotonic() 可能只有 15.625 ms 分辨率。
        # 用高精度单调钟排发送节拍，沿用上次计划时间，避免累计唤醒误差。
        deadline = time.perf_counter() + self._PERIOD
        while True:
            stopping = self._stop.wait(max(0.0, deadline - time.perf_counter()))
            deadline += self._PERIOD
            now = time.perf_counter()
            if deadline <= now:
                deadline = now + self._PERIOD  # 连接超时后跳过错过的周期，不连发追赶。
            # 生产者只 append，单消费者按当前长度 popleft。避免复制后 clear
            # 误删并发入队的新帧，也不让生产者在网络请求上等锁。
            batch = [self._pending.popleft() for _ in range(len(self._pending))]
            if batch:
                try:
                    self._post(batch)
                except (OSError, HTTPException, ValueError):
                    pass  # 断线丢弃本批，下批仍按原节奏连接。
            if stopping:
                return

    def close(self):
        """唤醒工作线程。调用方在清理设备之后限时等待。"""
        self._stop.set()
        self._thread.join(timeout=0.5)
