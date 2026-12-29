#!/usr/bin/env python3
"""
@file    hil_runner.py
@brief   HIL 台架主程序：Serial8 注入 IMU、回读执行器与状态
@module  tools/hil/hil-runner
@details 开环注入静止 IMU，闭环用本拍校验通过的 0x81 推进 plant。
         启用 --linkhub 时，额外复制本拍的只读观测供本机显示。
@frame   存档系 {A} 姿态，位置与速度为 {I} NED。@ref MOD-002 §0
@units   时间 s，位置 m，速度 m/s，姿态 rad，摆角 deg，电机输出 %。

链路（与固件 hil_link.h 对应）：
    电脑 --AA55/01 IMU--> 飞控（200Hz 注入）
    电脑 <--AA55/81 状态-- 飞控（50Hz 回传）

用法：
    # 开环：注入静止姿态，验证链路通、飞控认得数据
    py -3.12 tools/hil/hil_runner.py --port COM10 --mode openloop --seconds 10

    # 闭环：接 plant，看定高是否收敛
    py -3.12 tools/hil/hil_runner.py --port COM10 --mode closedloop --seconds 20

设计取舍：
- 串口 4 Mbaud：上行 30B@200Hz = 6 KB/s、下行 46B@50Hz = 2.3 KB/s，
  合计 8.3 KB/s，占 4M 的 2%，余量足够。
- 只写 Serial8，Serial4 全程不碰（用户约束：Serial4 接真实设备）。
- 闭环默认用 --plant dll 调用固件 SIL 模型，--plant simple 使用简化刚体模型。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

# 允许从 tools/hil 直接运行
sys.path.insert(0, str(Path(__file__).resolve().parent))

import hil_proto  # noqa: E402

# ------------------------------------------------------------------ GNSS 换算
# 地球半径（球近似）。HIL 只在几十米量级内用，球近似误差可忽略；
# 跨公里级或长时程要换成 WGS84 正解，别拿这个当导航精度基准。
R_EARTH_M = 6371000.0


def ned_to_lla(pos_n: float, pos_e: float, pos_d: float,
               origin_deg: tuple[float, float, float]) -> tuple[float, float, float]:
    """相对起飞点的 NED 位移 -> (lat_rad, lon_rad, alt_wgs84_m)。

    @param pos_n/pos_e/pos_d  相对原点的 NED 位移（D 向下为正）
    @param origin_deg         (纬度°, 经度°, 高度 m)
    """
    lat0_deg, lon0_deg, alt0_m = origin_deg
    lat0 = math.radians(lat0_deg)
    lat = lat0 + pos_n / R_EARTH_M
    # 经度按当前纬度缩放；极区附近 cos 趋零，本台架不适用
    lon = math.radians(lon0_deg) + pos_e / (R_EARTH_M * math.cos(lat0))
    alt = alt0_m - pos_d
    return lat, lon, alt


# ------------------------------------------------------------------ 遥控通道
# 通道索引语义见 TandemVec_FCS/include/FailsafeLinkLossPlan.h：
#   kChThrottle=2（CH3 油门）、kChArm=4（CH5 解锁，>1500）、kChMode=6（CH7 模式）
RC_MID = 1500
RC_ARM = 1800      # CH5 拉高 = 解锁
RC_DISARM = 988    # CH5 拉低 = 上锁


# ★ CH7 档位（getControlMode，math_utils.h）：
#   < 1300 = MANUAL，1300-1650 = AUTO_ALTITUDE，1650-2100 = GUIDED/AUTO_POSITION。
#   定高验收必须用 1500：2000 落进高档，GUIDED 要求上位机持续刷制导指令，
#   不发就 500 ms 超时打回 MANUAL，实测表现是油门在 0% 与 100% 之间 bang-bang。
RC_MODE_ALT_HOLD = 1500


def default_channels(arm: bool, throttle: int = RC_MID, mode: int = RC_MODE_ALT_HOLD) -> list[int]:
    """构造 16 通道默认值：杆位中位、按需解锁、模式档可选。

    @param arm       True 则 CH5 拉到 RC_ARM，False 则 RC_DISARM
    @param throttle  油门 PWM（CH3）
    @param mode      模式通道（CH7），2000=自动/制导档
    """
    ch = [RC_MID] * 16
    ch[2] = throttle
    ch[4] = RC_ARM if arm else RC_DISARM
    ch[5] = 1000      # CH6 推进开关关（地面台架）
    ch[6] = mode
    return ch


# ------------------------------------------------------------------ plant
G = 9.80665


class RigidBodyPlant:
    """极简六自由度刚体，够验证闭环，不追求与 fw_sil 逐位一致。

    参数取自 models/aircraft-model.json 的纵列双发配置：
      m=0.7 kg、力臂 0.315 m、单桨最大 13.75 N、摆角限 ±15°。
    这只用于台架闭环，不外推实飞。
    """

    def __init__(self, mass=0.7, arm=0.315, max_thrust=13.75, vane_gain=0.26):
        self.m = mass
        self.arm = arm
        self.max_thrust = max_thrust
        self.vane_gain = vane_gain  # 每度摆角产生的侧向力系数（近似）
        # 状态：位置 NED（向下为正）、速度、四元数（w,x,y,z）
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.omega = [0.0, 0.0, 0.0]  # 机体系 rad/s

    def _rot_body_to_ned(self, v):
        w, x, y, z = self.q
        # 旋转矩阵 R
        r00 = 1 - 2 * (y * y + z * z)
        r01 = 2 * (x * y - w * z)
        r02 = 2 * (x * z + w * y)
        r10 = 2 * (x * y + w * z)
        r11 = 1 - 2 * (x * x + z * z)
        r12 = 2 * (y * z - w * x)
        r20 = 2 * (x * z - w * y)
        r21 = 2 * (y * z + w * x)
        r22 = 1 - 2 * (x * x + y * y)
        return [
            r00 * v[0] + r01 * v[1] + r02 * v[2],
            r10 * v[0] + r11 * v[1] + r12 * v[2],
            r20 * v[0] + r21 * v[1] + r22 * v[2],
        ]

    def _qdot(self, q, omega):
        w, x, y, z = q
        p, qq, r = omega
        return [
            0.5 * (-x * p - y * qq - z * r),
            0.5 * (w * p + y * r - z * qq),
            0.5 * (w * qq - x * r + z * p),
            0.5 * (w * r + x * qq - y * p),
        ]

    def step(self, status: hil_proto.StatusFrame, dt: float):
        """按飞控回传的执行器状态推进一步。"""
        # 推力（两个电机平均，%→N）
        thrust = (status.mot_front_pct + status.mot_rear_pct) / 2.0 / 100.0 * self.max_thrust
        # 摆角产生的侧向力（近似线性）
        fx = status.tvc_front_deg * self.vane_gain
        fy = status.tvc_rear_deg * self.vane_gain
        # 机体系受力：推力沿 -z（向上），侧向力在 x/y
        f_body = [fx, fy, -thrust]
        f_ned = self._rot_body_to_ned(f_body)
        # 重力
        a_ned = [f_ned[0] / self.m, f_ned[1] / self.m, f_ned[2] / self.m + G]

        # 角加速度（摆角产生力矩，近似）
        alpha = [
            status.tvc_front_deg * 0.02,
            status.tvc_rear_deg * 0.02,
            status.dw * 0.5,
        ]
        self.omega = [self.omega[i] + alpha[i] * dt for i in range(3)]

        # 积分（半隐式）
        for i in range(3):
            self.vel[i] += a_ned[i] * dt
            self.pos[i] += self.vel[i] * dt
        dq = self._qdot(self.q, self.omega)
        self.q = [self.q[i] + dq[i] * dt for i in range(4)]
        n = math.sqrt(sum(v * v for v in self.q))
        self.q = [v / n for v in self.q]
        return self.sensors()

    def sensors(self):
        """给出机体系 IMU 读数（含重力比力的反作用）。"""
        # 比力 = 加速度 - 重力，再转到机体系
        acc_ned = [
            (self.vel[0] - getattr(self, "_v0", [0, 0, 0])[0]) / 0.005,
            0.0,
            0.0,
        ]
        # 简化：直接用姿态把重力投到机体系（静止时 accel≈(0,0,-g)）
        w, x, y, z = self.q
        r00 = 1 - 2 * (y * y + z * z)
        r01 = 2 * (x * y - w * z)
        r02 = 2 * (x * z + w * y)
        r10 = 2 * (x * y + w * z)
        r11 = 1 - 2 * (x * x + z * z)
        r12 = 2 * (y * z - w * x)
        r20 = 2 * (x * z - w * y)
        r21 = 2 * (y * z + w * x)
        r22 = 1 - 2 * (x * x + y * y)
        # R^T * (0,0,g) 给出机体系里的重力分量
        g_body = [r02 * G, r12 * G, r22 * G]
        # 静止悬停时推力抵消重力，比力读数接近 (0,0,-g)
        return self.omega, g_body


# ------------------------------------------------------------------ fw_sil plant
class FwSilPlant:
    """直接用固件 SIL 的 SilBody6Dof + computeWrench（编译成 DLL）。

    与 SIL 同一份实现，Python 只是调用方；不重写公式，避免符号链分叉。
    DLL 由 build_plant_dll.py 编译，不入库。
    """

    def __init__(self, dll_path: Path | None = None):
        import ctypes
        path = dll_path or (Path(__file__).resolve().parent / "plant_dll.dll")
        if not path.exists():
            raise FileNotFoundError(
                f"缺少 {path}，先跑 py -3.12 tools/hil/build_plant_dll.py")
        self.ct = ctypes
        self.dll = ctypes.CDLL(str(path))
        f = ctypes.c_float
        self.dll.hil_plant_step.argtypes = [f, f, f, f, f]
        self.dll.hil_plant_read.argtypes = [ctypes.POINTER(f)]
        self.dll.hil_plant_params.argtypes = [ctypes.POINTER(f)]
        self.out = (f * 12)()
        pp = (f * 8)()
        self.dll.hil_plant_params(pp)
        self.mass, self.w_max, self.kT, self.g = pp[0], pp[1], pp[2], pp[7]
        self.dll.hil_plant_reset()

    def hover_pct(self) -> float:
        """解析悬停油门（两电机均分重力）。"""
        return (math.sqrt(self.mass * self.g / 2.0 / self.kT) / self.w_max) ** 2 * 100.0

    def step(self, status: "hil_proto.StatusFrame", dt: float):
        """按飞控回传的执行器值推进一步，返回要注入的 (gyro, accel)。"""
        self.dll.hil_plant_step(status.tvc_front_deg, status.tvc_rear_deg,
                                status.mot_front_pct, status.mot_rear_pct, dt)
        self.dll.hil_plant_read(self.out)
        o = self.out
        return (o[3], o[4], o[5]), (o[6], o[7], o[8])


# ------------------------------------------------------------------ runner
class HilRunner:
    """管理 HIL 串口与增量解析器，每拍仅返回本次新解码的最后一帧 0x81。"""

    def __init__(self, port: str, baud: int = 4000000, rc_proto: str = "custom"):
        self.port = port
        self.baud = baud
        self.rc_proto = rc_proto      # "custom" = 0x02 直接写通道；"crsf" = 0x04 透传 CRSF 帧
        self.ser = None
        self.parser = hil_proto.DownParser()
        self.sent = 0
        self.recv = 0
        self.rc_sent = 0
        self.f1_recv = 0
        self.last_s5 = None
        self.last_diag = None
        self.last_rc_diag = None
        self.s5_recv = 0

    def open(self, timeout: float = 5.0):
        import serial
        # ★ 打开时不要拉 DTR/RTS：CH343 的这两根线会把板子复位或挂进 bootloader，
        #   实测表现为连上后 0 字节、所有波特率都静默。
        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = self.baud
        self.ser.timeout = 0.02
        self.ser.write_timeout = 0.05
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.open()
        # ★ 先尝试退出上一次可能残留的 HIL 模式（固件在 WAIT_H0 里认这条文本）。
        #   上一次会话异常退出（进程被杀、线松了、板子没复位）时，固件会停在
        #   HIL 模式并以 50 Hz 持续回帧，直接等静默只能白等 12 s，然后强发的
        #   DBG / hil on 又被二进制解析器当垃圾吃掉，连接必失败。板子正常时这行
        #   只是被 DBG 扫描器忽略，无副作用。
        try:
            self.ser.write(b"hil off\n")
            time.sleep(0.05)
        except Exception:
            pass
        # ★ 等启动日志发完再发命令：板子上电要打印 UBX 配置、磁力计、IMU 等
        #   四百多字节，固定 sleep 后发 hil on 会被日志吃掉（实测收到 481 B
        #   启动日志但无 HIL ON 回应）。判据改成「连续 0.6 s 无新字节」。
        boot = b""
        last_rx = time.time()
        t_start = time.time()
        while time.time() - t_start < 12.0:
            d = self.ser.read(4096)
            if d:
                boot += d
                last_rx = time.time()
            elif time.time() - last_rx > 0.6:
                break
            time.sleep(0.01)
        if boot:
            print(f"  启动日志 {len(boot)} B，末尾: {boot[-90:]!r}")
        # ★ 固件必须先收到 DBG\n 才进控制台；直接发 hil 没人接。
        # ★ 必须发裸 DBG\n，不能带 \r：固件判定是 dbg_line_len == 3，
        #   \r 会被计入长度变成 4，永远匹配不上（实测发 DBG\r\n 完全无响应）。
        self.ser.reset_input_buffer()
        self.ser.write(b"DBG\n")
        time.sleep(0.5)
        dbg_ack = self.ser.read(4096)
        self.ser.write(b"hil on\n")
        time.sleep(0.6)
        raw = dbg_ack + self.ser.read(4096)
        ok = b"HIL ON" in raw
        print(f"  HIL 模式: {'已进入' if ok else '未确认'}（收到 {len(raw)} B）")
        if not ok:
            print(f"  回显: {raw[-300:]!r}")
        return ok

    def step(self, gyro, accel, rc: list[int] | None = None):
        """发一帧 IMU（可选同帧发遥控），收一帧状态（非阻塞，返回最新状态或 None）。"""
        self.ser.write(hil_proto.build_up_imu(gyro, accel))
        self.sent += 1
        if rc is not None:
            if self.rc_proto == "crsf":
                # 透传原始 CRSF 帧，固件用自己实飞同款解析器解包
                self.ser.write(hil_proto.build_up_crsf(rc))
            else:
                self.ser.write(hil_proto.build_up_rc(rc))
            self.rc_sent += 1
        # ★ 非阻塞读（2026-12-05）：没有可读字节就直接返回，不要进 read()。
        #   read(1) 在缓冲区为空时会阻塞到串口 timeout（20 ms），把「这一拍没
        #   收到下行」变成「这一拍卡 20 ms」。200 Hz 下固件正好每 5 ms 回一批，
        #   每次都读得到，问题被掩盖；1 kHz 下实测 p95=9.4 ms、42% 的拍超目标
        #   2 倍，第一眼会误判成「Python 太慢要换 Rust」。
        avail = self.ser.in_waiting
        if avail <= 0:
            return None
        chunks = self.ser.read(avail)
        if not chunks:
            return None
        parsed = self.parser.feed(chunks)
        # 0xF1 与 Serial5 帧也计数，供统计判断固件是否真的在转发
        self.f1_recv += len(parsed.f1)
        self.s5_recv += len(parsed.s5)
        if parsed.s5:
            self.last_s5 = parsed.s5[-1]
        if parsed.diag:
            self.last_diag = parsed.diag[-1]
        if parsed.rc_diag:
            self.last_rc_diag = parsed.rc_diag[-1]
        if parsed.hil:
            self.recv += len(parsed.hil)
            return parsed.hil[-1]
        return None

    def close(self):
        """退出 HIL 并关闭串口。

        2026-12-05 修复：原实现只写 hil off\\n 就关闭，但 HIL 模式下 Serial8
        是二进制协议口，文本命令无人受理，固件一直停在 HIL 模式。后果不是
        多耗一点电——固件每 5 ms 回 46×3+74 字节，下一次 open() 的「等静默」
        永远等不到（12 s 超时后强发 DBG / hil on，字节又被二进制解析器当垃圾
        丢掉），实测表现就是「每次重连都必须先断电复位板子」。现在固件侧已认
        这条文本命令，这里也读回确认，不再盲发。
        """
        if self.ser:
            confirmed = False
            try:
                for _ in range(3):
                    self.ser.write(b"hil off\n")
                    time.sleep(0.15)
                    chunk = self.ser.read(4096)
                    if chunk and b"HIL OFF" in chunk:
                        confirmed = True
                        break
            except Exception:
                pass
            print(f"  退出 HIL: {'已确认' if confirmed else '未确认（固件可能仍在 HIL 模式）'}")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def stats(self):
        return {
            "sent": self.sent,
            "recv": self.recv,
            "rc_sent": self.rc_sent,
            "f1_recv": self.f1_recv,
            "s5_recv": self.s5_recv,
            "crc_err": self.parser.crc_errors,
            "dropped": self.parser.dropped_bytes,
        }


def _linkhub_observer(url: str):
    """只在显式启用时加载 HTTP 模块，在枚举串口前完成回环地址校验。"""
    if __package__:
        from .linkhub_stream import LinkHubStream
    else:
        from linkhub_stream import LinkHubStream
    try:
        return LinkHubStream(url)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("只接受带端口的 HTTP 回环地址，例如 http://127.0.0.1:8765") from exc


def main(argv):
    """运行一次 HIL，观测线程仅在显式指定 --linkhub 时启动。"""
    ap = argparse.ArgumentParser(description="HIL 台架（Serial8 注入）")
    ap.add_argument("--port", default="AUTO", help="COM 口，AUTO 自动找")
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--mode", choices=["openloop", "closedloop"], default="openloop")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--rate", type=float, default=200.0, help="注入频率 Hz")
    ap.add_argument("--timing", action="store_true",
                    help="采集主循环实际周期分布（p50/p95/p99/max 与超差占比）。"
                         "用来判断 Python 版是否够快，还是需要换编译型实现")
    ap.add_argument("--arm", action="store_true",
                    help="注入解锁通道（CH5=1800）。不解除锁飞控不会真正控制，闭环形同虚设")
    ap.add_argument("--throttle", type=int, default=RC_MID, help="油门 PWM（CH3）")
    ap.add_argument("--mode-ch", type=int, default=RC_MODE_ALT_HOLD,
                    help="模式通道 PWM（CH7）：1500=定高，2000=GUIDED/定点（需持续制导指令）")
    ap.add_argument("--rc-hz", type=float, default=50.0, help="遥控注入频率 Hz（默认 50）")
    ap.add_argument("--plant", choices=["dll", "simple"], default="dll",
                    help="闭环 plant：dll=固件 SIL 同款（默认），simple=内置简化模型")
    ap.add_argument("--rc-proto", choices=["custom", "crsf"], default="custom",
                    help="遥控注入协议：custom=0x02 直接写通道，crsf=0x04 透传 CRSF 帧（走固件真实解析器）")
    ap.add_argument("--baro", action="store_true", default=True,
                    help="注入气压高度（默认开；HIL 的气压必须来自 plant，不能用静止的真实 DPS310）")
    ap.add_argument("--no-baro", dest="baro", action="store_false")
    ap.add_argument("--gnss", action="store_true",
                    help="注入 GNSS（从 plant 位置反算）。不注入则 EKF 只能靠无 GNSS 退化路径")
    ap.add_argument("--gnss-hz", type=float, default=10.0, help="GNSS 注入频率 Hz")
    ap.add_argument("--origin", type=str, default="28.2,112.9,50",
                    help="起飞点纬度°,经度°,高度m（默认长沙附近）")
    ap.add_argument("--linkhub", type=_linkhub_observer, metavar="URL",
                    help="只读输出至本机 LinkHub，例如 http://127.0.0.1:端口（默认关闭）")
    args = ap.parse_args(argv)

    port = args.port
    if port.upper() == "AUTO":
        import serial.tools.list_ports
        cands = [p.device for p in serial.tools.list_ports.comports()]
        if not cands:
            print("找不到串口")
            return 1
        print(f"可用串口: {cands}")
        port = cands[0]

    print(f"HIL 台架 {args.mode}，{port} @ {args.baud}，{args.seconds}s，{args.rate}Hz")
    r = HilRunner(port, args.baud, rc_proto=args.rc_proto)
    if not r.open():
        print("进入 HIL 模式失败，退出")
        return 1

    channels = default_channels(args.arm, args.throttle, args.mode_ch)
    if args.arm:
        print(f"  遥控注入：CH5={channels[4]}（解锁） CH3={channels[2]} CH7={channels[6]}，{args.rc_hz}Hz")
    else:
        print("  未加 --arm：飞控不会解锁，摆角/电机不会有控制响应")
    try:
        olat, olon, oalt = [float(x) for x in args.origin.split(",")]
    except ValueError:
        print(f"--origin 格式应为 纬度,经度,高度，收到 {args.origin!r}")
        return 2
    origin = (olat, olon, oalt)
    gnss_sent = 0
    last_gnss = 0.0
    baro_sent = 0
    last_baro = 0.0
    baro_hz = 71.0
    prev_pos = [None, None, None]
    # GNSS 速度差分要用的上一帧时刻。必须在这里初始化：首次进入
    # `gdt = (now - prev_gnss_t) if prev_gnss_t is not None else 0.0`
    # 就会读它，缺这一行必报 UnboundLocalError（2026-12-05 实测抓到，
    # 之前几轮闭环验证都没开 --gnss 所以没暴露）。
    prev_gnss_t = None

    plant = None
    if args.mode == "closedloop":
        if args.plant == "dll":
            plant = FwSilPlant()
            print(f"  plant：固件 SIL 同款（m={plant.mass} kg、悬停油门 {plant.hover_pct():.1f}%）")
        else:
            plant = RigidBodyPlant()
            print("  plant：内置简化模型（仅验证闭环成立，不外推）")
    dt = 1.0 / args.rate
    stream = args.linkhub
    if stream is not None:
        try:
            stream.start()
        except RuntimeError as exc:
            print(f"  LinkHub 观测线程启动失败，继续 HIL：{exc}")
            stream = None
    t0 = time.time()
    last = t0
    timing_samples = [] if args.timing else None
    last_rc = 0.0
    last_status = None
    frames = 0
    # 初始比力必须用 plant 自己的 g：固件 TandemVec_Config.h 是 9.79，
    # 不是全球平均 9.80665。差 0.017 m/s² 看着小，但闭环里会被 EKF 读成常值偏置。
    g_ref = plant.g if isinstance(plant, FwSilPlant) else G
    gyro = (0.0, 0.0, 0.0)
    accel = (0.0, 0.0, -g_ref)  # 静止：机体系比力约 (0,0,-g)

    try:
        while time.time() - t0 < args.seconds:
            now = time.time()
            if now - last < dt:
                continue
            step_dt = now - last
            last = now
            # 时序采样：step_dt 是相邻两次注入的真实间隔，直接反映这套
            # Python 主循环（忙等 + 串口读写 + plant 积分）的时间分辨率。
            if timing_samples is not None:
                timing_samples.append(step_dt)
            rc = channels if (now - last_rc) >= 1.0 / args.rc_hz else None
            if rc is not None:
                last_rc = now
            st = r.step(gyro, accel, rc)
            if st is not None:
                last_status = st
                frames += 1
                if plant is not None:
                    # plant 积分用固定步长：真实时间差会受调度抖动影响，
                    # 拿抖动 dt 积分等于给 plant 引入随机扰动。
                    gyro, accel = plant.step(st, dt)
                    # GNSS 注入：从 plant 真值反算 LLA 与 NED 速度
                    if args.baro and (now - last_baro) >= 1.0 / baro_hz:
                        last_baro = now
                        # 气压：plant 真值转成「相对起飞点向上为正」，与固件 baro_altitude 同语义
                        r.ser.write(hil_proto.build_up_baro(-plant.out[11]))
                        baro_sent += 1
                    if args.gnss and (now - last_gnss) >= 1.0 / args.gnss_hz:
                        last_gnss = now
                        o = plant.out
                        lat, lon, alt = ned_to_lla(o[9], o[10], o[11], origin)
                        # ★ 速度必须用 GNSS 自己的采样间隔做差分，不能用 plant 步长 dt。
                        #   GNSS 默认 10 Hz（0.1 s 一次），拿 5 ms 去除等于把位置噪声
                        #   放大 20 倍——实测注入的垂速在 -1.9~+6.1 m/s 乱跳，
                        #   EKF 垂速跟着噪，垂直速度环 PID 一路撞在 -18.75/+12.5 限幅上。
                        gdt = (now - prev_gnss_t) if prev_gnss_t is not None else 0.0
                        if gdt > 0.001 and prev_pos[0] is not None:
                            vn = (o[9] - prev_pos[0]) / gdt
                            ve = (o[10] - prev_pos[1]) / gdt
                            vd = (o[11] - prev_pos[2]) / gdt
                        else:
                            vn = ve = vd = 0.0
                        prev_pos = [o[9], o[10], o[11]]
                        prev_gnss_t = now
                        r.ser.write(hil_proto.build_up_gnss(
                            lat, lon, alt, (vn, ve, vd),
                            acc=(0.5, 1.0, 0.1), fix=3, num_sv=16))
                        gnss_sent += 1
                if stream is not None:
                    # 取本拍已校验的 0x81 和推进后的快照。时间沿用主循环相对秒，
                    # 未收到新状态的拍不会推进 plant，也不重复上次估计。
                    stream.observe(now - t0, plant, st)
                if frames % int(args.rate) == 0:
                    print(
                        f"  t={now - t0:5.1f}s  vaneF={st.tvc_front_deg:+6.2f} "
                        f"vaneR={st.tvc_rear_deg:+6.2f} motF={st.mot_front_pct:5.1f}% "
                        f"motR={st.mot_rear_pct:5.1f}% alt={st.height_m:6.2f}m "
                        f"roll={math.degrees(st.roll_rad):+6.2f}° "
                        f"pitch={math.degrees(st.pitch_rad):+6.2f}°"
                    )
    finally:
        s = r.stats()
        r.close()
        if stream is not None:
            stream.close()
            print(f"  LinkHub 只读观测：已确认 {stream.delivered}/{frames} 帧")

    print(f"\n统计: IMU {s['sent']} 帧、遥控 {s['rc_sent']} 帧、"
          f"GNSS {gnss_sent} 帧、气压 {baro_sent} 帧、收到状态 {s['recv']} 帧、"
          f"0xF1 {s['f1_recv']} 帧、Serial5 {s['s5_recv']} 帧、"
          f"CRC 错 {s['crc_err']}、丢弃字节 {s['dropped']}")

    if timing_samples:
        arr = sorted(timing_samples)
        n = len(arr)

        def _pct(p):
            return arr[min(n - 1, int(n * p))]

        target = dt * 1000.0
        over20 = sum(1 for x in arr if x > dt * 1.2)
        over100 = sum(1 for x in arr if x > dt * 2.0)
        print(f"\n主循环时序（目标 {target:.2f} ms / {args.rate:.0f} Hz，样本 {n}）：")
        print(f"  p50={_pct(0.50) * 1e3:.3f} ms  p95={_pct(0.95) * 1e3:.3f} ms  "
              f"p99={_pct(0.99) * 1e3:.3f} ms  max={arr[-1] * 1e3:.3f} ms")
        print(f"  超目标 20%：{over20} 拍（{over20 * 100.0 / n:.2f}%）　"
              f"超目标 100%（丢拍）：{over100} 拍（{over100 * 100.0 / n:.2f}%）")
        # 判据：p99 落在目标周期的 1.2 倍以内 = Python 版的时间分辨率够用；
        # 超过就说明瓶颈在解释器/OS 调度，换编译型实现才有意义。
        ok = _pct(0.99) <= dt * 1.2
        print("  结论：" + ("Python 版时序够用，不必为实时性换语言"
                           if ok else "p99 超目标 20%，瓶颈在解释器/OS 调度"))

    if last_status is None:
        print("未收到任何状态帧——检查接线/波特率/是否真进了 HIL 模式")
        return 1
    print("链路通。" if s["crc_err"] == 0 else "链路通但存在 CRC 错，检查波特率与线缆。")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
