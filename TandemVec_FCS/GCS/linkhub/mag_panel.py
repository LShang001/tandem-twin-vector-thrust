"""@file mag_panel.py
@module LinkHub / 磁标定
@brief 利用现有串口读线程执行一次校准操作，退出时归还遥测。
@details 命令携带快照版本；保存及应用后另发读取，不用发送成功推断写入成功。
@frame 磁力计芯片系 @units µT、ms
"""

import math
import re
import secrets
import struct
import time
import zlib
from calibration import assess_magcal, parse_magcal_line
from .board_logs import session, drain_command

ACTIONS = {
    "status": 0,
    "assess": 0,
    "guided": 1,
    "start": 2,
    "stop": 3,
    "fit": 4,
    "save": 5,
    "load": 6,
    "apply": 17,
    "north": 0,
    "east": 0,
}
ERROR = (
    "",
    "请上锁、关闭解锁开关并退出台架或失联保护",
    "参数或采集状态已变化，请重新读取",
    "磁力计缺失或样本超过 500 ms",
    "请先停止采集",
    "需要本轮自由采集至少 30 个样本",
    "没有本轮可保存的参数",
    "写入或读回失败，请重新读取 Flash",
    "Flash 无有效标定",
    "分片中断或超时，RAM 未修改",
    "参数校验失败，请检查矩阵轴向、增益和场强",
)


def encode_params(values):
    if (
        not isinstance(values, list)
        or len(values) != 13
        or any(type(x) not in (int, float) or not math.isfinite(x) or abs(x) > 200 for x in values)
    ):
        raise ValueError("需要 13 个有限数值，硬铁各轴不超过 ±200 µT")
    if not 15 <= values[12] <= 100:
        raise ValueError("手动场强应在 15–100 µT 之间")
    raw = struct.pack("<13f", *values)
    if any(abs(x) > 1 for x in values[3:12]):
        raise ValueError("软铁矩阵元素超出范围，请检查单位")
    return raw


def decode(payload, ticket, op):
    if len(payload) != 180 or zlib.crc32(payload[:-4]) != int.from_bytes(payload[-4:], "little"):
        raise ValueError("校准响应长度或 CRC 错误，请重新读取")
    r = struct.unpack("<45I", payload)
    if r[:2] != (ticket, op):
        raise ValueError("校准事务不匹配")
    if r[2]:
        raise ValueError(ERROR[r[2]] if r[2] < len(ERROR) else "飞控拒绝校准命令")
    flags = r[8]

    def floats(index, count):
        values = list(struct.unpack_from(f"<{count}f", payload, 4 * index))
        if not all(map(math.isfinite, values)):
            raise ValueError("飞控返回非有限数据，禁止保存")
        return values

    ram = floats(17, 13) if flags & 1 else None
    flash = floats(30, 13) if flags & 2 else None
    age = None if r[4] == 0xFFFFFFFF else r[4]
    metrics = floats(11, 5)
    out = dict(
        version=2,
        chip={1: "IST8310", 2: "QMC5883L"}.get(r[3], "NONE"),
        age_ms=age,
        stage=r[5],
        reason=r[6],
        masks=[(r[7] >> i) & 255 for i in (0, 8, 16)],
        collecting=bool(flags & 4),
        guiding=bool(flags & 8),
        free_ready=bool(flags & 64),
        manual=bool(flags & 128),
        blocked=bool(flags & 256),
        samples=r[9],
        norm=metrics[4] if age is not None else None,
        ram=ram,
        flash=flash,
        same=bool(ram and flash and payload[68:120] == payload[120:172]),
        token=r[43],
        revision=r[16],
        received_ms=round(time.time() * 1000),
    )
    if flags & 16:
        out.update(
            applied=bool(flags & 32),
            samples=r[10],
            residual_rms=metrics[0],
            eig_ratio=metrics[1],
            coverage=metrics[2],
            field_mag_ut=metrics[3],
        )
    return out


def exchange(port, ticket, op, token=0, tail=bytes(8)):
    body = struct.pack("<III", ticket, op, token) + tail
    req = body + struct.pack("<I", zlib.crc32(body))
    port.write(b"magcal v2 " + req.hex().encode() + b"\n")
    port.timeout = 6 if op == 5 else 1.8
    for _ in range(32):
        line = port.read_until(b"\n", 1024)
        if b"magcal subcommands:" in line and op == 0:
            return legacy_read(port)
        if b"[DBG] MC2 " in line:
            raw = line.split(b"[DBG] MC2 ", 1)[1].strip()
            if not re.fullmatch(b"[0-9a-f]{360}", raw):
                raise ValueError("校准响应不完整，请检查串口")
            return decode(bytes.fromhex(raw.decode()), ticket, op)
    raise ValueError("未收到校准应答")


def legacy_read(port):
    text = drain_command(port, "magcal", quiet_s=0.15).decode("utf8", "replace")
    state = {}
    for line in text.splitlines():
        parse_magcal_line(line, state)
    if "chip" not in state:
        raise ValueError("未识别标定数据，请检查固件版本")
    # 老固件只打印舍入后的生效值，不把它伪装成 Flash 记录或可回写的精确备份。
    fields = re.search(r"bias\(uT\) = \(([^)]+)\).*?softIron M = \[([^\]]+)\].*?scale = ([\d.]+)", text, re.S)
    if fields:
        try:
            params = [
                float(v) for v in (fields[1] + "," + fields[2].replace(";", ",") + "," + fields[3]).split(",")
            ]
            if len(params) == 13 and all(map(math.isfinite, params)):
                state["ram"] = params
        except ValueError:
            pass
    return dict(state, version=1, received_ms=round(time.time() * 1000))


def heading(port, action, snapshot):
    """用飞控倾角补偿后的真北航向做独立方向检查，不用 EKF 当前航向作真值。"""
    if (
        snapshot.get("version") != 2
        or snapshot["age_ms"] is None
        or snapshot["age_ms"] > 500
        or snapshot["guiding"]
        or snapshot["collecting"]
        or not snapshot["ram"]
    ):
        raise ValueError("请先完成校准，确认磁样本新鲜后再检查航向")
    text = drain_command(port, "magraw", quiet_s=0.12).decode("utf8", "replace")
    m = re.search(r"\[DBG\] yaw_est=([-+\d.]+) deg [^\n]*gate=([^\r\n]+)", text)
    if not m or not math.isfinite(float(m[1])):
        raise ValueError("飞控没有返回可用的倾角补偿航向")
    target = 0 if action == "north" else 90
    yaw = float(m[1]) % 360
    result = dict(
        target=target, yaw=round(yaw, 1), error=round((yaw - target + 180) % 360 - 180, 1), gate=m[2][:48]
    )
    for name in ("chip", "FRD", "ref"):
        v = re.search(r"\[DBG\] " + name + r"\(uT\)\s*= ([-+\d.]+), ([-+\d.]+), ([-+\d.]+)", text)
        if v and all(math.isfinite(float(x)) for x in v.groups()):
            result[name] = list(map(float, v.groups()))
    return result


def execute(core, action, token=None, values=None, confirm=False):
    if action not in ACTIONS or not {"calib", "diag"} <= set(core.modules):
        raise ValueError("校准步骤不可用，请检查校准和诊断模块")
    if core.mirror or core._bench_owner is not None or core.protocol != "anocom":
        raise ValueError("请使用直连 AnoCom，退出 HIL 和只读镜像")
    op = ACTIONS[action]
    raw = encode_params(values) if op == 17 else None
    if op and (type(token) is not int or (op != 3 and confirm is not True)):
        raise ValueError("请读取参数并确认本次地面操作")
    ticket = secrets.randbits(32)
    with session(core) as port:
        port.timeout = 2
        port.write(b"DBG\n")
        if b"Debug mode ON" not in port.read_until(b"Debug mode ON", 8192):
            raise ValueError("飞控未确认 DBG，请检查串口和上锁状态")
        if op:
            health = drain_command(port, "health", quiet_s=0.1)
            if re.findall(rb"\[DBG\] veh=\w+ mode=\d+ unlock=(\d+) uptime_s=", health) != [b"0"]:
                raise ValueError("未确认飞控上锁")
        data = exchange(port, ticket, 0)
        if action in ("north", "east"):
            if data.get("token") != token:
                raise ValueError("标定已变化，请先读取")
            data["heading"] = heading(port, action, data)
        if op:
            if data["version"] != 2 or token != data.get("token") or core._ser is not port.serial:
                raise ValueError("固件不支持写入或快照已变化，请重新读取")
            if data["blocked"] or (op != 3 and (data["age_ms"] is None or data["age_ms"] > 500)):
                raise ValueError("飞控当前不可操作，请检查解锁开关、台架模式和磁样本")
            if op == 5 and not (data.get("applied") or data["manual"]):
                raise ValueError("没有本轮有效标定")
            if op == 6 and not data["flash"]:
                raise ValueError("Flash 中没有有效参数")
            if op == 17:
                for i in range(7):
                    exchange(port, ticket, 10 + i, token, raw[8 * i : 8 * i + 8].ljust(8, b"\0"))
            result = exchange(
                port, ticket, op, token, struct.pack("<II", zlib.crc32(raw), 0) if raw else bytes(8)
            )
            if op in (5, 6, 17):
                expected = raw or struct.pack("<13f", *(data["flash"] if op == 6 else data["ram"]))
                result = exchange(port, secrets.randbits(32), 0)
                if (
                    not result.get("ram")
                    or struct.pack("<13f", *result["ram"]) != expected
                    or (op in (5, 6) and not result["same"])
                ):
                    raise ValueError("独立读回与预期不一致，请保持上锁并重新读取")
                result["verified"] = action
            data = result
    assessment = assess_magcal(data) if "applied" in data else {}
    with core._lock:
        core._calib, core._calib_assess = data, assessment
    return dict(data=data, assess=assessment, id=action, phase="ack")
