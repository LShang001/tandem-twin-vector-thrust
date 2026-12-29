"""@file render.py @module 六秒动效样片 / 本机导出
@brief 复用页面的 Motion.create(canvas, options).draw(frame)，只读取本地资源。
@details 输出使用 FFmpeg -n，写入前解码前六秒音乐并做逐像素重复性校验。
@frame 画面左上角为原点 @units 秒、帧、BPM
"""
from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path
import re
import shutil
import subprocess


DURATION = 6
RATE = 48000
PAGE = Path(__file__).with_name('index.html').resolve()


def positive(value):
    """解析正整数参数，拒绝小数和负值。"""
    if not re.fullmatch(r'[0-9]+', value) or not 1 <= int(value) <= 2147483647:
        raise argparse.ArgumentTypeError('需要正整数')
    return int(value)


def color(value):
    """只接受六位 RGB 颜色，供绘图和透明度拼接使用。"""
    if not re.fullmatch(r'#[0-9a-fA-F]{6}', value):
        raise argparse.ArgumentTypeError('颜色须为 #RRGGBB')
    return value


def inputs():
    """校验输出位置、样式、音乐和逐帧包络。"""
    ap = argparse.ArgumentParser(description='使用本地 Edge 和 FFmpeg 导出 6 秒非匀速曲线动画')
    ap.add_argument('--out', type=Path, help='新的 .mp4 路径，父目录必须已存在')
    ap.add_argument('--orientation', choices=['landscape', 'portrait'], default='landscape')
    ap.add_argument('--fps', type=positive, default=30)
    ap.add_argument('--bpm', type=positive, default=120, help='40–240 的整数，第一拍在 0 秒')
    ap.add_argument('--music', type=Path, help='本地音频，至少 6 秒，省略则输出无音轨视频')
    ap.add_argument('--envelope', type=Path, help='可选的 video.py analyze 同帧率包络，仅控制光效强度')
    ap.add_argument('--title', default='流光')
    ap.add_argument('--primary', type=color, default='#56f2ff', help='前段主色')
    ap.add_argument('--accent', type=color, default='#ff9057', help='重拍后主色')
    ap.add_argument('--self-test', action='store_true', help='仅检查音频和跳帧一致性，不生成视频')
    args = ap.parse_args()
    if not args.self_test and not args.out:
        ap.error('请指定 --out 或 --self-test')
    if not 40 <= args.bpm <= 240:
        ap.error('--bpm 范围为 40–240')
    if args.fps>240:
        ap.error('样板支持 1–240 的整数帧率')
    if len(args.title) > 18:
        ap.error('片名最多 18 个字符')
    if args.out:
        if args.out.suffix.lower() != '.mp4':
            ap.error('输出文件名须以 .mp4 结尾')
        if args.out.exists() or args.out.is_symlink():
            ap.error(f'拒绝覆盖现有文件 {args.out}')
        if not args.out.parent.is_dir():
            ap.error(f'输出目录不存在 {args.out.parent}')
    if args.music and not args.music.is_file():
        ap.error(f'音乐文件不存在 {args.music}')
    if args.envelope:
        try:
            obj=json.loads(args.envelope.read_text(encoding='utf-8-sig'))
            if not isinstance(obj,dict) or str(obj.get('fps'))!=str(args.fps) or not isinstance(obj.get('frames'),list):
                raise ValueError('文件需有同帧率 fps 与 frames 数组')
            if len(obj['frames'])<args.fps*DURATION:
                raise ValueError('包络不足六秒')
            args.envelope={'fps':str(args.fps),'frames':obj['frames'][:args.fps*DURATION]}
            if any(not isinstance(item,dict) or any(type(item.get(k)) not in (float,int) or not 0<=item[k]<=1 for k in ('energy','hit')) for item in args.envelope['frames']):
                raise ValueError('需有限的 energy 和 hit，范围 0 到 1')
        except (OSError,ValueError) as exc:
            ap.error(f'音频包络无效，{exc}')
    if (args.music or not args.self_test) and not shutil.which('ffmpeg'):
        ap.error('请先将 FFmpeg 加入 PATH')
    return ap, args


def check_music(path: Path):
    """实际解码，避免用容器或视频时长替代音轨可用长度。"""
    args = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-xerror',
            '-protocol_whitelist', 'file,pipe', '-i', str(path.resolve()),
            '-map', '0:a:0', '-t', str(DURATION), '-ac', '1', '-ar', str(RATE),
            '-f', 's16le', 'pipe:1']
    probe = subprocess.run(args, stdout=subprocess.PIPE)
    if probe.returncode:
        raise ValueError('FFmpeg 无法解码输入音轨')
    samples = len(probe.stdout) // 2
    if samples < DURATION * RATE:
        raise ValueError(f'配乐时长不足 6 秒，可解码 {samples / RATE:.6f} 秒')


def verify(page, args):
    """先画起点，再跳到末帧、起点和中段，对原始 RGBA 字节逐一比较。"""
    config = {k: getattr(args, k) for k in ['orientation','bpm','fps','title','primary','accent','envelope']}
    summary = page.evaluate('''async options => {
      await document.fonts.ready;
      const canvas=document.getElementById('art'), ctx=canvas.getContext('2d',{alpha:false,willReadFrequently:true});
      const film=window.filmForExport=Motion.create(canvas,options);
      const rgba=i=>{film.draw(i);return new Uint32Array(ctx.getImageData(0,0,canvas.width,canvas.height).data.buffer)};
      const same=(a,b)=>a.every((val,k)=>val===b[k]);
      const start=rgba(0), end=rgba(film.count-1), replay=rgba(0);
      if(!same(start,replay) || same(start,end))throw Error('起点/末帧/起点像素校验失败');
      const f=Math.floor(film.count*.38), a=rgba(f);
      film.draw(film.cut); film.draw(1);
      if(!same(a,rgba(f)))throw Error('中段跳帧像素校验失败');
      const s=film.draw(0),e=film.draw(film.count-1);
      if(s.ratio!==0 || e.ratio!==1 || Math.hypot(e.p[0]-s.p[0],e.p[1]-s.p[1])>1e-5)
        throw Error('进度端点或闭合曲线校验失败');
      return [canvas.width,canvas.height,film.count,film.cut];
    }''', config)
    w, h, length, cut = summary
    print(f'像素复现通过 | {w}×{h} | {length} 帧 | 主重拍第 {cut} 帧（从 0 计）', flush=True)
    return length


def encode(page, args, count):
    """从离线画布读出恰好 count 帧，以无损 PNG 管道交给编码器。"""
    cmd = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-n', '-f', 'image2pipe',
           '-framerate', str(args.fps), '-vcodec', 'png', '-i', 'pipe:0']
    if args.music:
        cmd += ['-protocol_whitelist', 'file,pipe', '-i', str(args.music.resolve()),
                '-map', '0:v:0', '-map', '1:a:0', '-c:a', 'aac', '-b:a', '192k',
                '-ac', '2', '-ar', str(RATE), '-af', 'asetpts=PTS-STARTPTS']
    cmd += ['-map_metadata', '-1', '-t', str(DURATION), '-c:v', 'libx264', '-preset', 'fast',
            '-crf', '18', '-threads', '8', '-vf', 'scale=out_color_matrix=bt709,format=yuv420p',
            '-colorspace', 'bt709', '-color_trc', 'bt709', '-color_primaries', 'bt709',
            '-movflags', '+faststart', str(args.out.resolve())]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        try:
            for i in range(count):
                png = page.evaluate('''i=>{window.filmForExport.draw(i);
                  return document.getElementById('art').toDataURL('image/png').split(',')[1];}''', i)
                proc.stdin.write(base64.b64decode(png))
        finally:
            proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError('FFmpeg 编码失败')
    print('导出完成', args.out)


def main():
    """启动隔离的离线页面，先校验跳帧一致性，再按请求渲染。"""
    ap, args = inputs()
    if args.music:
        try:
            check_music(args.music)
        except ValueError as exc:
            ap.error(str(exc))
    try:
        from playwright.sync_api import sync_playwright
    except ImportError:
        ap.error('需要 Python Playwright 和本机 Microsoft Edge')
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel='msedge', args=['--disable-background-networking'])
        try:
            page = browser.new_page()
            page.context.set_offline(True)
            page.goto(PAGE.as_uri()+'?render=1')
            count = verify(page, args)
            if not args.self_test:
                encode(page, args, count)
        finally:
            browser.close()


if __name__ == '__main__':
    main()
