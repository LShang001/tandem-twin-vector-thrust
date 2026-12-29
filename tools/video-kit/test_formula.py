"""@file test_formula.py
@module 视频工具 / 公式动效回归
@brief 复核字体兼容、取整、透明像素、媒体时序和拒绝覆盖。
@details 通过已解码的像素验证动效，所有试验写入各自新目录。
@theory N/A
@frame 屏幕左上为原点 @units 帧、秒、像素
"""
import io
import json
from contextlib import redirect_stderr
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image
from matplotlib.mathtext import MathTextParser

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import formula  # noqa: E402


def specimen():
    return {'width': 512, 'height': 288, 'fps': '30000/1001', 'margin': 16,
            'groups': [{'name': '傅里叶', 'frames': 24, 'lines': [
                r'X_k=\sum_{n=0}^{N-1}x_n e^{-2\pi i kn/N}',
                {'tex': r'\sqrt{\frac{a^2+b^2}{2}}', 'color': '#80DFFF'}]}]}


class FormulaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # 复制为独立工具后，也可以在调用者目录下运行测试。
        scratch = (HERE.parents[1] if HERE.parent.name == 'tools' else Path.cwd()) / 'tmp'
        scratch.mkdir(exist_ok=True)
        cls.base = Path(tempfile.mkdtemp(dir=scratch, prefix='video-kit-formula-tests-'))

    def test_glyph_compatibility(self):
        item = MathTextParser('path').parse('$5$').glyphs[0]
        font, size, code = item[:3]
        legacy = (font, size, code, *item[-2:])
        current = (font, size, code, font.get_char_index(code), *item[-2:])
        self.assertTrue(np.array_equal(formula.glyph_outline(legacy).vertices,
                                       formula.glyph_outline(current).vertices))
        with self.assertRaises(ValueError):
            formula.glyph_outline((font, size, code))

    def test_rounded_seconds_vs_exact_frames(self):
        config = json.loads((HERE/'formulas.json').read_text(encoding='utf-8'))
        self.assertEqual([c.frames for c in formula.parse_config(config)], [105, 90])
        self.assertEqual([c.frames for c in formula.parse_config(config, '25')], [88, 90])
        self.assertEqual([c.frames for c in formula.parse_config(config, '24000/1001')], [84, 90])

    def test_rejection_before_output(self):
        for bad in [{'fps': 0}, {'fps': '1/0'}, {'duration': 2}, {'margin': 200},
                    {'groups': []}, {'groups': [{'lines': ['']}]}, {'accent': '#abc'},
                    {'groups': [{'frames': 20, 'seconds': 1, 'lines': ['x']}]},
                    {'groups': [{'frames': 2, 'lines': ['x']}]},
                    {'groups': [{'lines': [r'\missingCommand{3}']}]}]:
            with self.subTest(config=bad), self.assertRaises(ValueError):
                formula.generate({**specimen(), **bad}, self.base/'invalid', preview_only=True)
        self.assertFalse((self.base/'invalid').exists())

    def test_preview_and_duplicate_names(self):
        cfg = specimen()
        cfg['groups'][0].update(name='../x?', frames=6)
        cfg['groups'] *= 13
        folder = self.base/'preview'
        with patch.object(formula.shutil, 'which', return_value=None):
            manifest = formula.generate(cfg, folder, preview_only=True)
        self.assertEqual(len(manifest['sheets']), 2)
        self.assertEqual(len(list(folder.glob('*.png'))), 15)
        self.assertFalse(list(folder.glob('*.mov')))
        for entry in manifest['groups']:
            self.assertEqual(Path(entry['preview']).name, entry['preview'])
            with Image.open(folder/entry['preview']) as preview:
                self.assertEqual(preview.mode, 'RGBA')
                self.assertEqual(preview.getchannel('A').getextrema(), (0, 255))
                self.assertEqual(entry['bbox'], preview.getchannel('A').getbbox())
        data = (folder/'manifest.json').read_bytes()
        with self.assertRaises(FileExistsError):
            formula.generate(cfg, folder, preview_only=True)
        self.assertEqual(data, (folder/'manifest.json').read_bytes())

    def test_tall_layout_and_seek(self):
        cfg = specimen()
        cfg.update(width=356, height=462)
        cfg['groups'][0]['lines'] += [r'\int_{-\infty}^{\infty}e^{-t^2}dt=\sqrt{\pi}',
                                      r'\overline{x}=\frac{1}{N}\sum_{k=1}^{N}x_k']
        clip, = formula.parse_config(cfg)
        anim = formula.Animator(clip)
        check = anim.frame(7).tobytes()
        for i in reversed(range(clip.frames)):
            box = anim.frame(i).getchannel('A').getbbox()
            if i == 0 or i == clip.frames-1:
                self.assertIsNone(box)
            elif box:
                self.assertGreaterEqual(min(box[0],box[1],clip.width-box[2],clip.height-box[3]), clip.margin)
        self.assertEqual(anim.frame(7).tobytes(), check)

    def test_cli_failure_and_no_encoder(self):
        folder = self.base/'no-encoder'
        with patch.object(formula.shutil, 'which', return_value=None), redirect_stderr(io.StringIO()):
            self.assertNotEqual(formula.main(['--out', str(folder)]), 0)
            self.assertNotEqual(formula.main(['--out', str(folder), '--fps', 'bad']), 0)
        self.assertFalse(folder.exists())

    @unittest.skipUnless(shutil.which('ffmpeg') and shutil.which('ffprobe'), '需要 FFmpeg 和 ffprobe')
    def test_decode_integer_and_fractional(self):
        for fps in ('30', '30000/1001'):
            with self.subTest(fps=fps):
                folder = self.base/fps.replace('/', '-')
                info = formula.generate(specimen(), folder, fps=fps)
                entry, = info['groups']
                clip = folder/entry['movie']
                self.assertEqual(entry['frames'], 24)
                self.assertEqual(info['fps'], fps)
                raw = subprocess.check_output(['ffmpeg', '-v', 'error', '-i', str(clip), '-vf',
                    'alphaextract,format=gray', '-pix_fmt', 'gray', '-f', 'rawvideo', 'pipe:1'])
                alpha = np.frombuffer(raw, dtype='u1').reshape(24, 288, 512)
                self.assertFalse(alpha[[0,-1]].any())
                areas = (alpha > 8).sum(axis=(1,2))
                self.assertGreater(areas[5], 0)
                self.assertLess(areas[5], areas[12])
                self.assertGreater(areas[12], 1000)
                self.assertEqual(alpha[12].max(), 255)
                self.assertFalse(alpha[:, :16].any() or alpha[:, -16:].any())
                self.assertFalse(alpha[:, :, :16].any() or alpha[:, :, -16:].any())


if __name__ == '__main__':
    unittest.main()
