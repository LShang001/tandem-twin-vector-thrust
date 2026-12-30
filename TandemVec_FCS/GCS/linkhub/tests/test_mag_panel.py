"""@file test_mag_panel.py @module LinkHub / 校准回归
@brief 通过真实 HTTP、分片串口及生产 C++ 协议验证 RAM 与 Flash 分离。
@details 传感器和 Flash 用宿主替身，不访问真实设备。
@frame 芯片系 @units µT
"""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from server_fixture import LinkHubServerTest

VALUES = [3.125, -2, 1, 0.02, 0, 0, 0, 0.02, 0, 0, 0, 0.02, 50]


class Serial:
    is_open = True
    corrupt = False
    armed = False

    def __init__(self, core, proc):
        self.core, self.proc = core, proc
        self.commands = []

    def write(self, line):
        self.commands.append(line)
        if line == b"DBG\n":
            reply = b"[DBG] Debug mode ON (USB Serial8).\r\n"
        elif line == b"health\n":
            reply = b"[DBG] veh=CoaxialVTVL mode=0 unlock=%d uptime_s=1234\n" % int(self.armed)
        elif line == b"magraw\n":
            reply = b"[DBG] FRD(uT)  = 24.00, -1.50, 32.00  |B|=40.00 uT  seq=398\n[DBG] yaw_est=-1.4 deg (true)  gate=OK\n"
        elif line == b"exit\n":
            return len(line)
        else:
            assert line.startswith(b"magcal v2 ") and len(line) < 64
            self.proc.stdin.write(line[10:])
            self.proc.stdin.flush()
            reply = self.proc.stdout.readline()
            assert reply.startswith(b"[DBG] MC2 "), reply
            if self.corrupt:
                reply = reply[:88] + (b"0" if reply[88:89] != b"0" else b"1") + reply[89:]
        for i in range(0, len(reply), 7):
            self.core._board_port.chunks.put(reply[i : i + 7])
        return len(line)


class MagPanel(LinkHubServerTest):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        f = Path(__file__).resolve().parents[3]
        if not shutil.which("g++"):
            raise unittest.SkipTest("需要 g++ 编译固件协议对端")
        tmp = Path(cls.enterClassContext(tempfile.TemporaryDirectory(dir=f.parent / "tmp")))
        cls.exe = tmp / "mag_panel.exe"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-Ilib/MagCal",
                "test_host/test_mag_panel.cpp",
                "-o",
                "../tmp/" + tmp.name + "/mag_panel.exe",
            ],
            cwd=f,
            check=True,
        )

    def setUp(self):
        from linkhub.core import LinkCore

        self.core = LinkCore("TEST", 4000000, enable_broadcast=False)
        self.core.set_modules(["relay", "monitor", "calib", "diag"])
        proc = self.enterContext(
            subprocess.Popen([str(self.exe), "--pipe"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        )
        self.core._ser = self.serial = Serial(self.core, proc)
        self.enterContext(patch.object(self.service, "core", self.core))

    def step(self, action, expect=200, **kwargs):
        code, r = self.post("/api/calib/step", dict(id=action, **kwargs))
        self.assertEqual(code, expect, r)
        self.assertEqual(self.core.mode, "telemetry")
        self.assertIsNone(self.core._board_port)
        return r.get("data", r)

    def test_round_trip(self):
        token = self.step("status")["token"]
        self.step("apply", 400, token=token, values=VALUES)
        self.step("save", 400, token=token, confirm=True)
        a = self.step("apply", token=token, values=VALUES, confirm=True)
        self.assertIsNone(a["flash"])
        self.assertEqual(a["verified"], "apply")
        self.step("save", 400, token=token, confirm=True)
        b = self.step("save", token=a["token"], confirm=True)
        self.assertEqual(b["flash"], a["ram"])
        self.assertEqual(b["verified"], "save")
        c = self.step("apply", token=b["token"], values=[4.25] + VALUES[1:], confirm=True)
        self.assertFalse(c["same"])
        d = self.step("load", token=c["token"], confirm=True)
        self.assertEqual(d["ram"], a["ram"])
        self.assertEqual(d["verified"], "load")
        self.assertEqual(self.get("/api/calib/state")["data"], d)
        check = self.step("north", token=d["token"])["heading"]
        self.assertEqual((check["yaw"], check["error"]), (358.6, -1.4))
        self.assertEqual(check["FRD"], [24, -1.5, 32])

    def test_block_and_recover(self):
        self.serial.corrupt = True
        self.assertIn("CRC", self.step("status", 400)["error"])
        self.serial.corrupt = False
        t = self.step("status")["token"]
        self.serial.armed = True
        self.step("guided", 400, token=t, confirm=True)
        self.serial.armed = False
        d = self.step("guided", token=t, confirm=True)
        self.assertEqual(d["masks"], [91, 0, 0])
        self.assertTrue(d["guiding"])
        self.assertFalse(self.step("stop", token=d["token"])["guiding"])
        self.serial.commands.clear()
        self.core._bench_owner = object()
        self.step("status", 400)
        self.assertFalse(self.serial.commands)

    def test_legacy_params(self):
        from linkhub.mag_panel import legacy_read

        text = (
            b"[DBG] MagCal: chip=IST8310 collecting=NO samples=0 cal=VALID\n"
            b"[DBG]   bias(uT) = (1.00, 2.00, 3.00)\n[DBG]   softIron M = [0.02, 0, 0;\n"
            b"            0, 0.02, 0;\n            0, 0, 0.02]\n[DBG]   scale = 50.00\n"
        )
        with patch("linkhub.mag_panel.drain_command", return_value=text):
            state = legacy_read(None)
        self.assertEqual(state["ram"], [1, 2, 3] + VALUES[3:])
        self.assertNotIn("flash", state)
        self.assertNotIn("token", state)

    def test_legacy_partial(self):
        from calibration import assess_magcal, parse_magcal_line

        state = {"samples": 40}
        self.assertFalse(assess_magcal(state)["ok"])
        self.assertTrue(parse_magcal_line("[DBG]   guided: 水平旋转(第1圈) 扇区=4/8  样本=40", state))
        self.assertEqual(state["sectors"], 4)
        self.assertFalse(assess_magcal(state)["ok"])
