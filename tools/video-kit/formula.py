"""@file formula.py
@module 视频工具 / 公式动效
@brief 把多组 MathText 公式生成透明动画与静帧预览。
@details 输入 UTF-8 JSON，按字形实际边界统一排版，逐帧绘制透明显现与扫光。
         每组独立输出，所有文件只写入新建目录，最后写入清单。
@theory N/A
@frame Agg 左下为原点，PNG 与清单中的包围盒以左上为原点。
@units 像素、秒、帧，帧率为有理数。
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from fractions import Fraction
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import matplotlib as mpl
from matplotlib.backends.backend_agg import RendererAgg
from matplotlib.font_manager import FontProperties
from matplotlib.mathtext import MathTextParser
from matplotlib.path import Path as Outline
from matplotlib.transforms import Affine2D, Bbox
from PIL import Image, ImageDraw

try:
    from matplotlib.ft2font import LoadFlags
    NO_HINTING = LoadFlags.NO_HINTING
except ImportError:  # 旧版 Matplotlib 仅导出整数常量。
    from matplotlib.ft2font import LOAD_NO_HINTING as NO_HINTING


Color = tuple[float, float, float]
EM = 96  # 统一在 72 dpi 解析，最后一次性缩放向量轮廓。


@dataclass
class Line:
    """同一公式行中的向量路径、实际轮廓边界和正文色。"""

    shapes: list[Outline]
    box: Bbox
    color: Color


@dataclass
class Clip:
    """一组公式和对应的输出时间、画幅及安全区。"""

    name: str
    frames: int
    lines: list[Line]
    width: int
    height: int
    margin: int
    accent: Color
    fps: Fraction


def _fields(obj, allowed, where):
    if not isinstance(obj, dict):
        raise ValueError(f'{where} 需要 JSON 对象')
    extra = obj.keys() - set(allowed.split())
    if extra:
        raise ValueError(f'{where} 含未知字段 {sorted(extra)}')


def _integer(n, where, minimum=1):
    if type(n) is not int or n < minimum:
        raise ValueError(f'{where} 必须是至少为 {minimum} 的整数')
    return n


def _ratio(value, where):
    try:
        number = Fraction(str(value))
    except (ValueError, ZeroDivisionError) as exc:
        raise ValueError(f'{where} 请使用正数或分数，例如 30000/1001') from exc
    if number <= 0:
        raise ValueError(f'{where} 必须大于零')
    return number


def _color(value):
    if not isinstance(value, str) or not re.fullmatch(r'#[0-9a-fA-F]{6}', value):
        raise ValueError('颜色格式应为 #RRGGBB')
    return tuple(v / 255 for v in bytes.fromhex(value[1:]))


def glyph_outline(glyph):
    """沿用 MathText 选定的字体，优先使用新版返回的字形索引，兼容旧版字符码。"""
    if len(glyph) not in (5, 6):
        raise ValueError(f'不支持的 MathText 字形格式，实际字段数 {len(glyph)}')
    font, size, char, *tail = glyph
    font.set_size(size, 72)
    if len(tail) == 3:
        font.load_glyph(tail[0], flags=NO_HINTING)
    else:
        font.load_char(char, flags=NO_HINTING)
    return Affine2D().translate(*tail[-2:]).transform_path(Outline(*font.get_path()))


def _line(parser, prop, item, default):
    if isinstance(item, str):
        item = {'tex': item}
    _fields(item, 'tex color', '公式行')
    text = item.get('tex')
    if not isinstance(text, str) or not text.strip() or '\n' in text or '\r' in text or '$' in text:
        raise ValueError('每行需要一条非空 MathText 公式，请省略 $ 定界符')
    parsed = parser.parse(f'${text}$', dpi=72, prop=prop)
    shapes = [glyph_outline(g) for g in parsed.glyphs]
    # 分数线、根号上盖和上划线独立于字形序列。它们也必须参与边界测量。
    for x, y, w, h in parsed.rects:
        xf = Affine2D().scale(w, h).translate(x, y)
        shapes.append(xf.transform_path(Outline.unit_rectangle()))
    shapes = [p for p in shapes if len(p.vertices)]
    if not shapes:
        raise ValueError('公式没有可见字形')
    box = Bbox.union([p.get_extents() for p in shapes])
    if not (box.width > 0 and box.height > 0):
        raise ValueError('公式轮廓边界为空')
    return Line(shapes, box, _color(item.get('color', default)))


def parse_config(config, fps_override=None):
    """所有公式与时长先校验，配置错误时不打开输出文件。"""
    _fields(config, 'width height margin fps seconds color accent groups', '配置')
    width = _integer(config.get('width', 1920), 'width')
    height = _integer(config.get('height', 1080), 'height')
    margin = _integer(config.get('margin', max(2, min(width, height) // 12)), 'margin', 2)
    if min(width, height) - 2 * margin < 16:
        raise ValueError('画幅太小或留白太大')
    fps = _ratio(config.get('fps', 30) if fps_override is None else fps_override, 'fps')
    default_time = _ratio(config.get('seconds', 3.5), 'seconds')
    color = config.get('color', '#F1F7FF')
    _color(color)
    accent = _color(config.get('accent', '#54E4F4'))
    groups = config.get('groups')
    if not isinstance(groups, list) or not groups:
        raise ValueError('groups 需要至少一组公式')
    clips = []
    parser = MathTextParser('path')
    with mpl.rc_context({'mathtext.fontset': 'stix', 'text.usetex': False}):
        prop = FontProperties(size=EM)
        for i, group in enumerate(groups, 1):
            _fields(group, 'name lines seconds frames', f'第 {i} 组')
            name = group.get('name', f'formula-{i}')
            if not isinstance(name, str) or not name.strip():
                raise ValueError(f'第 {i} 组名称不能为空')
            if 'frames' in group and 'seconds' in group:
                raise ValueError(f'{name} 不能同时设置 frames 和 seconds')
            duration = _ratio(group.get('seconds', default_time), f'{name} seconds')
            # @formula N = floor(fps × seconds + 1/2)，全程按有理数取整，恰好半帧时向上。
            # @ref Python fractions.Fraction，FFmpeg image2 / rawvideo 的 framerate。
            frames = _integer(group.get('frames', int(fps * duration + Fraction(1, 2))), f'{name} frames', 3)
            items = group.get('lines')
            if not isinstance(items, list) or not items:
                raise ValueError(f'{name} 的 lines 需要至少一行')
            lines = []
            for j, item in enumerate(items, 1):
                try:
                    lines.append(_line(parser, prop, item, color))
                except (TypeError, ValueError, RuntimeError) as exc:
                    raise ValueError(f'第 {i} 组 {name} 第 {j} 行解析失败，{exc}') from exc
            clips.append(Clip(name, frames, lines, width, height, margin, accent, fps))
    return clips


def _ease(v):
    t = min(1., max(0., v))
    return t*t*(3-2*t)


class Animator:
    """从实际轮廓统一缩放多行，并用绝对帧号计算错峰显现、扫光和淡出。"""

    def __init__(self, clip):
        self.clip = clip
        self.renderer = RendererAgg(clip.width, clip.height, 72)
        self.gc = self.renderer.new_gc()
        self.gc.set_joinstyle('round')
        self.gc.set_snap(False)
        gap = EM * .45
        height = sum(row.box.height for row in clip.lines) + gap * (len(clip.lines) - 1)
        width = max(row.box.width for row in clip.lines)
        # 预留描边抗锯齿和向上浮入的起始位移。短公式字号受画幅限制，避免孤立小符号占满屏幕。
        self.scale = min((clip.width - 2*clip.margin - 6) / width,
                         (clip.height - 2*clip.margin - 6) / (height + .36*EM),
                         min(clip.width, clip.height) * .18 / EM)
        if self.scale * EM < 4:
            raise ValueError(f'{clip.name} 在本画幅字号不足 4 像素，请增大画幅或拆组')
        top = (clip.height + height*self.scale) / 2
        self.glyphs = []
        for i, row in enumerate(clip.lines):
            left = (clip.width - row.box.width*self.scale) / 2
            tx = left - row.box.x0*self.scale
            ty = top - row.box.y1*self.scale
            stagger = .33*i/max(1, len(clip.lines)-1)
            for path in row.shapes:
                fraction = (path.get_extents().x0 - row.box.x0) / row.box.width
                self.glyphs.append((path, tx, ty, row.color, stagger + .43*fraction))
            top -= (row.box.height + gap)*self.scale

    def frame(self, i):
        """返回 RGBA 静帧。首尾透明，中间完整，重取前一帧不受播放顺序影响。"""
        clip = self.clip
        if not 0 <= i < clip.frames:
            raise IndexError(i)
        self.renderer.clear()
        progress = i / (clip.frames - 1)
        fade = _ease((1-progress)/.15)
        for path, tx, ty, rgb, delay in self.glyphs:
            phase = (progress/.46 - delay) / .24
            opacity = _ease(phase*1.36) * fade
            if opacity <= 0:
                continue
            lift = .17*EM*self.scale * (1 - _ease(phase))
            xf = Affine2D().scale(self.scale).translate(tx, ty - lift)
            glint = _ease(phase*2) * (1 - _ease((phase-.46)/.54))
            color = tuple(a+(b-a)*glint for a, b in zip(rgb, clip.accent))
            self.gc.set_linewidth(1.3*glint)
            self.gc.set_foreground((*clip.accent, opacity*glint), isRGBA=True)
            self.renderer.draw_path(self.gc, path, xf, (*color, opacity))
        return Image.frombytes('RGBA', (clip.width, clip.height), bytes(self.renderer.buffer_rgba()))


def _probe(path, clip):
    result = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_frames',
                             '-show_entries', 'stream=codec_name,profile,width,height,pix_fmt,avg_frame_rate,nb_read_frames',
                             '-of', 'json', str(path)], check=True, stdout=subprocess.PIPE)
    info = json.loads(result.stdout)['streams'][0]
    if not (info['codec_name'] == 'prores' and info['profile'] == '4444' and info['pix_fmt'].startswith('yuva444')
            and (info['width'], info['height']) == (clip.width, clip.height)
            and Fraction(info['avg_frame_rate']) == clip.fps and int(info['nb_read_frames']) == clip.frames):
        raise RuntimeError(f'视频复核失败 {info}')
    return info


def encode(animator, path):
    """严格按有理帧率写 rawvideo 管道，编码和解码检查均成功后才向上层返回。"""
    clip = animator.clip
    cmd = ['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo', '-pixel_format', 'rgba',
           '-video_size', f'{clip.width}x{clip.height}', '-framerate', str(clip.fps), '-i', 'pipe:0',
           '-an', '-c:v', 'prores_ks', '-profile:v', '4', '-pix_fmt', 'yuva444p10le',
           '-alpha_bits', '16', '-threads', '4', '-video_track_timescale', str(clip.fps.numerator), str(path)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        with proc.stdin as pipe:
            still = None
            for i in range(clip.frames):
                p = i / (clip.frames - 1)
                if .46 <= p <= .85:
                    if still is None:
                        still = animator.frame(i).tobytes()
                    pipe.write(still)
                else:
                    pipe.write(animator.frame(i).tobytes())
    if proc.returncode:
        raise RuntimeError(f'FFmpeg 编码退出码 {proc.returncode}')
    return _probe(path, clip)


def generate(config, out, *, preview_only=False, fps=None):
    """输出到必须尚不存在的目录。失败时保留中间产物，不产出成功清单。"""
    out = Path(out)
    if out.exists():
        raise FileExistsError(f'输出目录已存在，避免覆盖，请换一个目录 {out}')
    clips = parse_config(config, fps)
    if not preview_only:
        for program in ('ffmpeg', 'ffprobe'):
            if not shutil.which(program):
                raise RuntimeError(f'PATH 中找不到 {program}，仅检查排版可使用 --preview-only')
    out.mkdir(parents=True, exist_ok=False)
    pages = []
    manifest = {'fps': str(clips[0].fps), 'width': clips[0].width, 'height': clips[0].height,
                'preview_only': preview_only, 'groups': [], 'sheets': pages}
    for i, clip in enumerate(clips):
        # 每页最多 12 组，组数再多也不创建无限增长的单张图。
        if i % 12 == 0:
            count = min(12, len(clips)-i)
            cols = min(2, count)
            sheet = Image.new('RGB', (cols*660, ((count+cols-1)//cols)*394), '#08131F')
        slug = re.sub(r'[^\w-]+', '-', clip.name).strip('-')[:52] or 'formula'
        prefix = f'{i+1:02d}-{slug}'
        animator = Animator(clip)
        # 取后半段的第一帧，短偶数帧片段也保证落在 46%–85% 的完整显示区间。
        frame_index = clip.frames // 2
        preview = animator.frame(frame_index)
        box = preview.getchannel('A').getbbox()
        if not box or min(box[0], box[1], clip.width-box[2], clip.height-box[3]) < clip.margin:
            raise RuntimeError(f'{prefix} 预览为空或超出安全区')
        with (out/f'{prefix}.png').open('xb') as fp:
            preview.save(fp, format='PNG')
        entry = {'name': clip.name, 'frames': clip.frames, 'duration': str(clip.frames/clip.fps),
                 'seconds': float(clip.frames/clip.fps), 'preview': f'{prefix}.png',
                 'preview_frame': frame_index, 'bbox': box, 'lines': config['groups'][i]['lines']}
        if not preview_only:
            entry['movie'] = f'{prefix}.mov'
            entry['stream'] = encode(animator, out/entry['movie'])
        manifest['groups'].append(entry)
        thumb = preview.copy()
        thumb.thumbnail((640, 350), Image.Resampling.LANCZOS)
        x, y = (i%12%cols)*660, (i%12//cols)*394
        sheet.paste(thumb, (x+(660-thumb.width)//2, y+32+(350-thumb.height)//2), thumb)
        draw = ImageDraw.Draw(sheet)
        draw.line((x+16,y+32,x+644,y+32), fill='#244659')
        draw.text((x+18,y+10), f'{i+1:02d}    /    {clip.frames} frames    /    {clip.fps} fps', fill='#73D9EC')
        if (i+1)%12 == 0 or i == len(clips)-1:
            name = f'preview-{len(pages)+1:02d}.png'
            with (out/name).open('xb') as fp:
                sheet.save(fp, format='PNG')
            pages.append(name)
    with (out/'manifest.json').open('x', encoding='utf-8') as fp:
        json.dump(manifest, fp, indent=2, ensure_ascii=False, allow_nan=False)
        fp.write('\n')
    return manifest


def main(argv=None):
    """解析命令参数，配置和渲染错误通过非零退出码报告。"""
    ap = argparse.ArgumentParser(description='生成 MathText 透明公式动画及预览。')
    ap.add_argument('--config', type=Path, default=Path(__file__).with_name('formulas.json'), help='UTF-8 JSON 配置')
    ap.add_argument('--out', type=Path, required=True, help='目标新目录，不覆盖现有目录')
    ap.add_argument('--fps', help='覆盖配置帧率，例 30 或 30000/1001')
    ap.add_argument('--preview-only', action='store_true', help='仅生成透明 PNG、拼图和清单')
    args = ap.parse_args(argv)
    try:
        config = json.loads(args.config.read_text(encoding='utf-8-sig'))
        result = generate(config, args.out, preview_only=args.preview_only, fps=args.fps)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f'公式生成失败：{exc}', file=sys.stderr)
        return 1
    print(f"{len(result['groups'])} 组，{result['fps']} fps，清单 {args.out/'manifest.json'}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
