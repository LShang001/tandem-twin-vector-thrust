"""
@file    test_linkhub_stream.py
@module  tools/hil/LinkHub 离线回归
@brief   用模拟对端验证 HIL 观测、原始上行字节与失败隔离。
@details 通过真实 HilRunner.step 和 DownParser 解析模拟串口字节。
         HTTP 仅在内存中截获，不枚举设备、不监听端口、不加载动态库。
@theory  N/A
@frame   存档系 {A} 姿态，位置和速度为 {I} NED。
@units   时间 s，位置 m，速度 m/s，姿态 rad 转 deg，电机输出 %。
"""

import binascii
from contextlib import redirect_stderr, redirect_stdout
import io
import itertools
import json
import math
import struct
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import uuid

if __package__:
    from . import hil_runner
    from . import linkhub_stream as stream
else:
    import hil_runner
    import linkhub_stream as stream

proto = hil_runner.hil_proto
URL = "http://127.0.0.1:8765"


def _reply(height, typ=proto.TYPE_DOWN_STATUS):
    """按固件的 10 个小端 float 和大端 CRC16 生成下行帧。"""
    payload = struct.pack("<10f", 1.5, -2.5, 30, 28, 0.01, math.pi/6, -math.pi/4, math.pi/2, height, 0)
    body = bytes([typ, len(payload)]) + payload
    return b"\xaa\x55" + body + struct.pack(">H", binascii.crc_hqx(body, 0))


class _Peer:
    """每次上行 IMU 对应一段回读，保留写入的所有原始字节。"""

    def __init__(self, replies):
        self.replies = iter(replies)
        self.writes = []
        self.closed = False
        self.buf = b""

    def write(self, data):
        self.writes.append(data)
        if data.startswith(b"\xaa\x55\x01"):
            self.buf = next(self.replies)
        elif data == b"hil off\n":
            self.buf = b"HIL OFF"

    @property
    def in_waiting(self):
        return len(self.buf)

    def read(self, size):
        result, self.buf = self.buf[:size], self.buf[size:]
        return result

    def close(self):
        self.closed = True


class _DllPlant:
    """复用同一个可变的 12 元素输出区，观察方不能把该引用留到发送时。"""

    g = 9.79
    mass = 0.7

    def __init__(self):
        self.out = [math.pi/2, -math.pi/6, 0, 4, 5, 6, 7, 8, 9, -2, 5, 0]

    def hover_pct(self):
        return 25.0

    def step(self, status, dt):
        self.out[11] -= dt
        return self.out[3:6], self.out[6:9]


class FrameTests(unittest.TestCase):
    def test_estimate_only_has_height_and_angles(self):
        status = proto.DownParser().feed(_reply(12.5)).hil[0]
        frame = stream.build_frame(0.125, None, status)
        self.assertEqual((frame["plant"], frame["vehicle"]), ("static", "tandem"))
        self.assertIsNone(frame["truth"])
        self.assertNotIn("wind", frame)
        self.assertNotIn("v", frame["estimate"])
        self.assertEqual(frame["estimate"]["p"], [None, None, -12.5])
        for actual, expected in zip(frame["estimate"]["rpy"], (30, -45, 90), strict=True):
            self.assertAlmostEqual(actual, expected, places=4)
        self.assertEqual(frame["act"], {"front_pct": 30, "rear_pct": 28,
                                       "upper_deg": 1.5, "lower_deg": -2.5})

    def test_simple_truth_is_a_snapshot(self):
        plant = hil_runner.RigidBodyPlant()
        plant.pos[:] = [1, -2, -3]
        plant.vel[:] = [4, -5, 6]
        plant.q[:] = [math.cos(math.pi/8), 0, 0, -math.sin(math.pi/8)]
        frame = stream.build_frame(0.1, plant, None)
        plant.pos[0] = plant.vel[0] = plant.q[0] = 0
        self.assertEqual(frame["plant"], "simple")
        self.assertEqual(frame["truth"]["p"], [1, -2, -3])
        self.assertEqual(frame["truth"]["v"], [4, -5, 6])
        self.assertAlmostEqual(frame["truth"]["rpy"][2], -45)
        self.assertIsNone(frame["estimate"])
        self.assertNotIn("act", frame)

    def test_nonfinite_fields_are_null(self):
        plant = _DllPlant()
        plant.out[0], plant.out[10] = math.inf, math.nan
        status = proto.StatusFrame(height_m=math.nan, roll_rad=-math.inf, mot_rear_pct=math.nan)
        frame = stream.build_frame(0, plant, status)
        json.dumps(frame, allow_nan=False)
        self.assertEqual(frame["truth"]["p"], [-2, None, 0])
        self.assertIsNone(frame["truth"]["rpy"][0])
        self.assertEqual(frame["estimate"]["p"], [None, None, None])
        self.assertEqual(frame["estimate"]["rpy"], [None, 0, 0])
        self.assertIsNone(frame["act"]["rear_pct"])


class RunnerTests(unittest.TestCase):
    def _run(self, options, enabled):
        """用可重复的时钟驱动主循环，每拍两次读时钟，间隔合计 1/64 s。"""
        second = _reply(2)
        invalid = bytearray(_reply(99))
        invalid[-1] ^= 1
        replies = [_reply(1), b"", invalid, second[:9], second[9:],
                   _reply(99, proto.TYPE_DOWN_DIAG), _reply(3) + _reply(4)]
        peer = _Peer(replies)
        ticks = itertools.count()
        clock = SimpleNamespace(time=lambda: 1000 + next(ticks)/128, sleep=lambda _: None)
        http = MagicMock()
        http.getresponse.return_value.__enter__.return_value.status = 204
        argv = ["--port", "OFFLINE", "--rate", "64", "--seconds", str(len(replies)/64), *options]
        if enabled:
            argv.extend(["--linkhub", URL])

        def attach(runner):
            runner.ser = peer
            return True

        with (patch.object(hil_runner.HilRunner, "open", attach),
              patch.object(hil_runner, "FwSilPlant", _DllPlant),
              patch.object(hil_runner, "time", clock),
              patch.object(stream, "HTTPConnection", return_value=http) as connect,
              redirect_stdout(io.StringIO())):
            self.assertEqual(hil_runner.main(argv), 0)
        self.assertTrue(peer.closed)
        self.assertEqual(peer.writes[-1], b"hil off\n")
        if not enabled:
            connect.assert_not_called()
            return peer.writes, []
        self.assertGreater(connect.call_count, 0)
        self.assertEqual(http.close.call_count, connect.call_count)
        self.assertEqual(connect.call_args.args, ("127.0.0.1", 8765))
        self.assertGreater(connect.call_args.kwargs["timeout"], 0)
        frames = []
        sessions = set()
        for call in http.request.call_args_list:
            method, path, body, headers = call.args
            self.assertEqual((method, path), ("POST", "/api/twin/hil"))
            self.assertEqual(headers["Content-Type"], "application/json")
            payload = json.loads(body)
            self.assertEqual(set(payload), {"session", "frames"})
            sessions.add(payload["session"])
            frames.extend(payload["frames"])
        self.assertEqual(len(sessions), 1)
        session = sessions.pop()
        self.assertEqual(uuid.UUID(hex=session).hex, session)
        # 空拍、坏 CRC、分片未齐、仅诊断帧都不能复用旧状态。同拍以 step 返回的末帧为准。
        self.assertEqual([f["t"] for f in frames], [1/64, 5/64, 7/64])
        self.assertEqual([f["estimate"]["p"][2] for f in frames], [-1, -2, -4])
        return peer.writes, frames

    def test_observation_preserves_all_serial_writes(self):
        for source, options in [("static", []),
                                ("simple", ["--mode", "closedloop", "--plant", "simple", "--no-baro"]),
                                ("dll", ["--mode", "closedloop", "--gnss", "--rc-proto", "crsf"])]:
            with self.subTest(source=source):
                original, _ = self._run(options, False)
                observed, frames = self._run(options, True)
                self.assertEqual(observed, original)
                self.assertEqual([f["plant"] for f in frames], [source] * 3)
                if source == "dll":
                    self.assertEqual([f["truth"]["p"][2] for f in frames], [-1/64, -2/64, -3/64])
                    self.assertNotIn("v", frames[0]["truth"])
                    self.assertAlmostEqual(frames[0]["truth"]["rpy"][1], -30)

    def test_non_loopback_rejected_before_open(self):
        with patch.object(hil_runner.HilRunner, "open") as opening, redirect_stderr(io.StringIO()):
            for url in ("http://192.0.2.1:8000", "https://127.0.0.1:8000", "http://localhost",
                        "http://user@localhost:80", "http://127.0.0.1:0", URL + "/other", URL + "?x=1"):
                with self.subTest(url=url), self.assertRaises(SystemExit) as err:
                    hil_runner.main(["--port", "OFFLINE", "--linkhub", url])
                self.assertEqual(err.exception.code, 2)
            opening.assert_not_called()


class StreamTests(unittest.TestCase):
    def test_empty_and_regressing_samples_cannot_spoil_the_batch(self):
        client = stream.LinkHubStream(URL)
        empty = proto.StatusFrame(height_m=math.nan, roll_rad=math.inf, pitch_rad=math.nan, yaw_rad=math.nan)
        valid = proto.StatusFrame(mot_front_pct=101.0, tvc_rear_deg=-181.0)
        missing = _DllPlant()
        missing.out[:] = [math.nan] * 12
        frames = []
        with patch.object(client, "_post", frames.extend):
            client.start()
            try:
                client.observe(1, missing, empty)
                client.observe(2, missing, valid)
                client.observe(2, missing, valid)
                client.observe(1, missing, valid)
                client.observe(3, _DllPlant(), empty)
            finally:
                client.close()
        self.assertEqual([f["t"] for f in frames], [2, 3])
        self.assertIsNone(frames[0]["truth"])
        self.assertIsNone(frames[0]["act"]["front_pct"])
        self.assertIsNone(frames[0]["act"]["lower_deg"])
        self.assertIsNone(frames[1]["estimate"])

    def test_blocked_sender_drops_old_frames_and_recovers(self):
        client = stream.LinkHubStream(URL)
        self.assertNotEqual(client.session, stream.LinkHubStream(URL).session)
        started, resume = threading.Event(), threading.Event()
        batches = []

        def send(frames):
            batches.append((threading.current_thread(), [f["t"] for f in frames]))
            if len(batches) == 1:
                started.set()
                resume.wait(2)
                raise TimeoutError

        with patch.object(client, "_post", send):
            client.start()
            try:
                status = proto.StatusFrame()
                client.observe(0, None, status)
                self.assertTrue(started.wait(1))
                for i in range(1, 100):
                    client.observe(i, None, status)
                client.observe(100, None, None)
            finally:
                resume.set()
                client.close()
        self.assertFalse(client._thread.is_alive())
        self.assertEqual(batches, [(client._thread, [0]), (client._thread, list(range(36, 100)))])


if __name__ == "__main__":
    unittest.main()
