"""@file test_core48.py @module 技术视频 / 定剪复用回归
@brief 核对原片拍位、可变参数、输入错误和替换素材边界。
@details 只读示例镜头表。用自造图帧验证实际文件，临时输出在当前目录的 tmp 下。
@frame 像素左上原点 @units 帧、秒、样本 @theory N/A
"""
import csv
from fractions import Fraction
from pathlib import Path
import tempfile
import unittest

from PIL import Image

import match
import retime
import video


class Core48(unittest.TestCase):
    def setUp(self):
        self.plan = video.load(Path(__file__).parent / "examples/core48.json")
        Path("tmp").mkdir(exist_ok=True)
        self.base = Path(self.enterContext(tempfile.TemporaryDirectory(dir="tmp")))
        self.cfg = dict(format="match-v1", size=[1920, 864], fps=30, length=4, x=0, y=0, angle=0, scale=1)

    def test_reference(self):
        original = self.plan
        target = retime.remap(original, 150, 30)
        self.assertEqual(target["shots"], original["shots"])
        self.assertEqual(target["cues"], original["cues"])
        self.assertEqual((len(target["shots"]),target["frames"]), (35,1440))
        self.assertIn(984, [s["start"] for s in target["shots"]])
        self.assertIn(959, video.index(target)["check_frames"])
        retime.export(target, self.base / "schedule")
        with (self.base / "schedule/cues.csv").open(encoding="utf-8-sig") as file:
            rows = list(csv.reader(file))
        self.assertIn(["960", "32.0", "1536000"], [line[:3] for line in rows])
        with self.assertRaises(FileExistsError):
            retime.export(target, self.base / "schedule")

    def test_non_integer_grid(self):
        fps = Fraction(30000,1001)
        out = retime.remap(self.plan, 128, fps, "0.12")
        self.assertEqual(out["frames"], 1689)
        self.assertEqual(self.plan["frames"], 1440)
        for old, new in zip(self.plan["shots"], out["shots"]):
            expected = (Fraction(3,25) + Fraction(old["end"],12) * Fraction(60,128)) * fps
            self.assertLessEqual(abs(expected-new["end"]), Fraction(1,2))
        self.assertEqual(out["shots"][0]["start"],0)
        self.assertIn(1127, [c["frame"] for c in out["cues"]])

    def test_refuse_bad_grid(self):
        for args in [(0,30,0),(128,0,0),(120,30,.5),(150,30,-1),(300,1,0)]:
            with self.assertRaises(ValueError):
                retime.remap(self.plan,*args)
        with self.assertRaises(ValueError):
            retime.remap(self.plan,128,30,"nan")
        self.assertTrue(retime.safe_cell("  =1+2").startswith("'"))

    def test_transform(self):
        a = Image.new("RGB", (1920,864), "black")
        a.paste("white", (1050,422,1070,442))
        b = match.place(a, dict(self.cfg, angle=90, x=-20, y=-40, scale=2), True)
        self.assertEqual(b.getpixel((940,592)),(255,255,255))
        self.assertEqual(b.getpixel((1060,432)),(0,0,0))

    def test_sequence_inputs_and_bounds(self):
        a = self.base / "a.png"
        Image.new("RGB", (60,100), "red").save(a)
        seq = self.base / "series"
        seq.mkdir()
        for i in range(3):
            Image.new("RGB", (200,90), (0,i*60,25)).save(seq / f"{i:04}.png")
        directory = self.base / "result"
        with self.assertRaises(ValueError):
            match.export(self.cfg,a,seq,directory)
        self.assertFalse(directory.exists())
        Image.new("RGB", (200,90), "blue").save(seq / "0003.png")
        match.export(self.cfg,a,seq,directory)
        for i,expected in enumerate([(255,0,0),(0,60,25),(0,120,25),(0,0,255)]):
            with Image.open(directory / f"{i:04}.png") as fr:
                self.assertEqual(fr.size,(1920,864))
                self.assertEqual(fr.getpixel((50,432)),expected)
        with self.assertRaises(FileExistsError):
            match.export(self.cfg,a,seq,directory)

    def test_empty_scan_and_invalid_settings(self):
        a,b = Image.new("RGB",(1920,864),"red"),Image.new("RGB",(1920,864),"blue")
        for t,source in [(0,a),(.001,a),(.999,b),(1,b)]:
            self.assertEqual(match.wipe(a,b,t).getpixel((960,432)),source.getpixel((960,432)))
        for key,value in [("angle",float("nan")),("length",2.2),("x",True),("scale",0),("size",[1,2])]:
            with self.assertRaises(ValueError):
                match.validate({**self.cfg,key:value})


if __name__ == "__main__":
    unittest.main()

