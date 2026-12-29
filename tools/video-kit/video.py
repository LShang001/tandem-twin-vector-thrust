"""@file video.py @module 视频制作 / 镜头表、选材和成片复核
@brief 用同一份整数帧表生成审片清单，独立测量音频峰和可见画面变化。
@details 本地只读输入。输出目录必须新建。无服务器、无项目路径依赖。
@frame 从 0 开始的成片帧，首帧 PTS 为时间原点。@units 帧、秒、毫秒、Hz
@ref README.md、FFmpeg ffprobe / loudnorm、PyAV 时间基文档
"""
from __future__ import annotations

import argparse
from fractions import Fraction
import hashlib
import html
import io
import json
import math
from pathlib import Path
import subprocess
import sys


def number(value, label):
    """按十进制表示解析有理数，避免浮点帧率累积误差。"""
    try:
        return Fraction(str(value))
    except (ValueError, ZeroDivisionError) as exc:
        raise ValueError(f'{label} 需要有限数值或分数') from exc


def integer(value, label, minimum=0):
    """检查整数帧号与尺寸，布尔值不能当作整数。"""
    if type(value) is not int or value < minimum:
        raise ValueError(f'{label} 必须为不小于 {minimum} 的整数')
    return value


def local(path):
    """检查本地输入存在且为普通文件。"""
    p = Path(path).resolve(strict=True)
    if not p.is_file():
        raise ValueError(f'需要本地文件 {p.name}')
    return p


def save(path, doc):
    """以 UTF-8 独占新建清单，拒绝非有限数值。"""
    with path.open('x', encoding='utf-8') as file:
        json.dump(doc, file, indent=2, ensure_ascii=False, allow_nan=False)
        file.write('\n')


def load(path):
    """读入镜头表，遇到重复键立即指出，避免后项遮掉早先设置。"""
    def pairs(items):
        obj = {}
        for key, value in items:
            if key in obj:
                raise ValueError(f'重复的 JSON 字段 {key}')
            obj[key] = value
        return obj
    return json.loads(local(path).read_text(encoding='utf-8-sig'), object_pairs_hook=pairs)


def parse_plan(doc):
    """@brief 场景采用 [start,end)，仅对显式指定的音乐重音计算拍点偏差。"""
    if not isinstance(doc, dict):
        raise ValueError('镜头表需为 JSON 对象')
    if not isinstance(doc.get('cues',[]),list) or not isinstance(doc.get('title',''),str):
        raise ValueError('cues 必须是数组，title 必须是文字')
    unknown = set(doc) - {'title','fps','frames','size','audio','bpm','phase_s','shots','cues'}
    if unknown:
        raise ValueError(f'未知字段 {sorted(unknown)}')
    fps = number(doc['fps'], 'fps')
    if not 0 < fps <= 240:
        raise ValueError('fps 须在 (0,240] 内')
    total = integer(doc['frames'], 'frames', 1)
    if not isinstance(doc['size'], list) or len(doc['size']) != 2:
        raise ValueError('size 格式为 [宽,高]')
    for n in doc['size']:
        integer(n, '尺寸', 1)
    if type(doc['audio']) is not bool:
        raise ValueError('audio 应为 true 或 false')
    if not isinstance(doc['shots'], list) or not doc['shots']:
        raise ValueError('shots 不能为空')
    next_frame, marks = 0, {0, total-1}
    for i, shot in enumerate(doc['shots']):
        if not isinstance(shot, dict):
            raise ValueError('每段应为 JSON 对象')
        for key in ('name','source','focus'):
            if not isinstance(shot.get(key), str) or not shot[key].strip():
                raise ValueError(f'第 {i+1} 段缺少 {key}')
        a = integer(shot['start'],'start')
        b = integer(shot['end'],'end')
        if a != next_frame or not a < b <= total:
            raise ValueError(f'第 {i+1} 段有空隙、重叠或越界，起点应为 {next_frame}')
        next_frame = b
        marks.update((a,(a+b-1)//2,b-1))
    if next_frame!=total:
        raise ValueError('尾段没有覆盖到成片结束')
    bpm = number(doc['bpm'],'bpm') if 'bpm' in doc else None
    if bpm is not None and bpm <= 0:
        raise ValueError('bpm 必须为正数')
    if bpm is None and 'phase_s' in doc:
        raise ValueError('只有固定节拍才应填写 phase_s')
    phase=number(doc.get('phase_s',0),'phase_s')
    cues,seen=[],set()
    for cue in doc.get('cues',[]):
        if not isinstance(cue,dict) or set(cue)-{'frame','kind','name','beat'}:
            raise ValueError('请检查 cues 字段')
        f=integer(cue['frame'],'frame')
        if f in seen or f>=total or cue['kind'] not in ('cut','accent','action','dissolve'):
            raise ValueError(f'事件帧重复、越界或类型不支持 {f}')
        if type(cue.get('beat',False)) is not bool or not isinstance(cue['name'],str) or not cue['name'].strip():
            raise ValueError(f'事件名或 beat 无效 {f}')
        if cue.get('beat') and not doc['audio']:
            raise ValueError('无声成片不应要求音乐检查')
        seen.add(f)
        marks.update(j for j in (f-1,f,f+1) if 0<=j<total)
        info=dict(cue,seconds=round(float(f/fps),6))
        if bpm is not None and cue.get('beat'):
            # @formula K=round((t−φ)·BPM/60)，只从绝对时标计算，避免逐拍舍入累积。
            k=round((f/fps-phase)*bpm/60)
            info['grid_ms']=round(float(1000*(f/fps-phase-k*60/bpm)),3)
        cues.append(info)
    return fps, sorted(marks), sorted(cues,key=lambda r:r['frame'])


def index(doc):
    """保留审片所需的镜头信息、取样位置和拍点注释。"""
    fps,marks,cues=parse_plan(doc)
    return dict(title=doc.get('title',''),fps=str(fps),frames=doc['frames'],shots=doc['shots'],
                seconds=round(float(doc['frames']/fps),6),check_frames=marks,cues=cues)


def run(args):
    """按参数数组执行本地工具，失败时给出退出状态和末段诊断。"""
    p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,check=False)
    if p.returncode:
        raise ValueError(f'{args[0]} 退出码 {p.returncode}，'+p.stderr.decode('utf-8','replace')[-420:])
    return p


def sheet(pairs,dest):
    """@brief 等比缩放、同一版面保留竖构图和原帧号，每张最多 12 格。"""
    from PIL import Image,ImageDraw,ImageFont,ImageOps
    if not pairs:
        return
    tall=pairs[0][1].height>pairs[0][1].width
    w,h,cols=(300,504,4) if tall else (488,276,3)
    canvas=Image.new('RGB',(cols*w,math.ceil(len(pairs)/cols)*(h+30)),(7,16,25))
    pen=ImageDraw.Draw(canvas);font=ImageFont.load_default(size=17)
    for n,(title,img) in enumerate(pairs):
        im=ImageOps.contain(img.convert('RGB'),(w-6,h-2),Image.Resampling.LANCZOS)
        x=(n%cols)*w;y=(n//cols)*(h+30)
        canvas.paste(im,(x+(w-im.width)//2,y+(h-im.height)//2))
        pen.text((x+8,y+h+3),title,fill='#a4e9ff',font=font)
    with dest.open('xb') as fp:
        canvas.save(fp,'JPEG',quality=93,subsampling=0)


def sample_file(args,folder):
    """@brief 在指定时间窗内做素材候选帧条。交付质检改用逐帧的 check。"""
    from PIL import Image
    src=local(args.source)
    start,end,step=(number(x,'时间') for x in (args.start,args.end,args.every))
    if not 0<=start<end or step<=0 or (end-start)/step>240:
        raise ValueError('无效范围，每次最多 240 个采样点')
    chunk=[];n=0
    while start+n*step<end:
        t=float(start+n*step)
        result=run(['ffmpeg','-nostdin','-v','error','-xerror','-ss',str(t),'-i',str(src),
                    '-map','0:v:0','-frames:v','1','-vf','scale=600:600:force_original_aspect_ratio=decrease',
                    '-f','image2pipe','-c:v','png','-'])
        if not result.stdout:
            raise ValueError(f'{t:.4f} s 未解码到视频帧，请检查片尾或文件完整性')
        chunk.append((f'seek  {t:.4f} s',Image.open(io.BytesIO(result.stdout))))
        n+=1
        if len(chunk)==12 or start+n*step>=end:
            sheet(chunk,folder/f'source-{(n-1)//12:03d}.jpg');chunk=[]
    return {'file':src.name,'samples':n,'note':'时间是请求的定位点，原片可变帧率时请按 PTS 精确对齐。'}


def audio_data(path):
    """@brief 用解码音频计算逐毫秒正谱通量。分批 FFT 限制中间矩阵大小。"""
    import numpy as np
    from scipy.ndimage import gaussian_filter1d
    raw=run(['ffmpeg','-nostdin','-v','error','-xerror','-i',str(path),'-map','0:a:0',
             '-ar','12000','-ac','1','-f','f32le','-']).stdout
    pcm=np.frombuffer(raw,'<f4')
    if len(pcm)<120 or not np.isfinite(pcm).all():
        raise ValueError('音轨太短或含无效数值')
    chunks=np.lib.stride_tricks.sliding_window_view(pcm,96)[::12]
    window=np.hanning(96);flux=np.zeros(len(chunks));prev=None
    for k in range(0,len(chunks),4096):
        mag=np.abs(np.fft.rfft(chunks[k:k+4096]*window))
        # @formula F[t]=Σ max(0,|X[t]|−|X[t−1]|)，时间标为当前 8 ms 窗的中心。
        delta=np.diff(mag,axis=0,prepend=mag[:1] if prev is None else prev)
        flux[k:k+len(mag)]=np.maximum(delta,0).sum(axis=1);prev=mag[-1:].copy()
    return pcm,gaussian_filter1d(flux,.88)


def analyze(path,fps):
    """@brief 从音频提取可跨画幅使用的逐帧强度，不把每次起音都解释成节拍。"""
    import numpy as np
    pcm,flux=audio_data(path)
    n=math.ceil(len(pcm)*fps/12000);rows=[]
    for i in range(n):
        start=round(i*12000/fps);end=round((i+1)*12000/fps)
        samples=pcm[start:end];peaks=flux[max(0,math.ceil(start/12)-4):max(0,math.ceil(end/12)-4)]
        rows.append([np.sqrt(np.mean(samples**2)) if samples.size else 0,peaks.max(initial=0)])
    v=np.asarray(rows);scale=np.maximum(np.percentile(v,99,axis=0),1e-8)
    return dict(fps=str(fps),seconds=len(pcm)/12000,frames=[dict(energy=float(a),hit=float(b))
                for a,b in np.clip(v/scale,0,1).round(5)])


def peak_at(values,center,radius,base,minimum,ratio):
    """@brief 搜索窗口内显著的局部峰，静音、静帧和只有边缘斜坡时返回未知。"""
    import numpy as np
    left=max(1,center-radius);right=min(len(values)-2,center+radius)
    if right<left:return None
    floor=float(np.median(values[max(0,center-base):center+base+1]))
    candidates=[k for k in range(left,right+1) if values[k]>values[k-1] and values[k]>=values[k+1]
                and values[k]>max(minimum,ratio*floor)]
    if not candidates:return None
    i=max(candidates,key=lambda k:(values[k],-abs(k-center)))
    return i


def measure(cues,fps,deltas,flux,audio_offset,search_ms):
    """@brief 区分拍点网格偏差、声音偏差、变化峰偏差。硬切以外的动作由人确认。"""
    for cue in cues:
        frame=cue['frame'];target=1000*float(frame/fps)
        if cue['kind']=='cut':
            i=peak_at(deltas,frame,int(search_ms*fps/1000),max(4,round(float(fps)*.4)),5.,2.5)
            cue['visual_delta_frames']=i-frame if i is not None else None
        if flux is not None and cue.get('beat'):
            i=peak_at(flux,round(target-audio_offset-4),search_ms,220,1e-4,2.)
            cue['audio_delta_ms']=round(i+4+audio_offset-target,3) if i is not None else None
        if 'visual_delta_frames' in cue and 'audio_delta_ms' in cue:
            f=cue['visual_delta_frames'];a=cue['audio_delta_ms']
            cue['visual_minus_audio_ms']=None if f is None or a is None else round(float(1000*f/fps)-a,3)


def loudness(path):
    """使用 FFmpeg 空输出测原始响度、真峰值和动态范围，不写回媒体。"""
    result=run(['ffmpeg','-nostdin','-hide_banner','-nostats','-i',str(path),'-map','0:a:0','-vn',
                '-af','loudnorm=print_format=json','-f','null','-'])
    text=result.stderr.decode('utf-8','replace');obj=json.loads(text[text.rindex('{'):text.rindex('}')+1])
    return dict(lufs=obj['input_i'],dBTP=obj['input_tp'],lra=obj['input_lra'])


def check(src,doc,folder,search_ms):
    """核对恒帧率视频及首条音轨，返回技术错误和独立的人工复看提示。"""
    import av
    import numpy as np
    from PIL import Image
    report=index(doc);fps=Fraction(report['fps']);expected=report['frames']
    marks=set(report['check_frames']);frames=[];page=0;deltas=[];dark=[];previous=None
    longest=still=0;errors=[];warnings=[];max_pts=0.;offset=None;quiet=[]
    with av.open(str(src)) as clip:
        v=clip.streams.video[0];v.thread_type='AUTO'
        report['file']=src.name;report['size']=[v.width,v.height];report['codec']=v.codec_context.name
        report['rate']=str(v.average_rate)
        if report['size']!=doc['size']:errors.append('画幅与计划不符')
        if v.average_rate!=fps:errors.append('平均帧率与计划不符')
        if clip.streams.audio:
            au=clip.streams.audio[0];report['audio_codec']=au.codec_context.name
            report['sample_rate']=au.rate;report['channels']=au.channels
        elif doc['audio']:errors.append('缺少计划中的音轨')
        if clip.streams.audio and not doc['audio']:errors.append('无声计划中出现音轨')
        for i,f in enumerate(clip.decode(video=0)):
            if f.pts is None:raise ValueError('无法核实时码，存在无 PTS 的视频帧')
            ts=f.pts*f.time_base
            if not i:first=ts
            if i and ts<=prev_ts and '视频时间戳不递增' not in errors:errors.append('视频时间戳不递增')
            prev_ts=ts;max_pts=max(max_pts,float(abs(ts-first-i/fps)))
            thumb=f.reformat(width=192,height=108,format='rgb24').to_ndarray().astype('float32')
            delta=float(np.abs(thumb-previous).mean()) if i else 0.
            if i and delta<.10:still+=1
            else:
                if still>=float(fps)*.5:quiet.append([i-1-still,i-1])
                still=0
            longest=max(still,longest);deltas.append(delta);previous=thumb
            if thumb.mean()<5:dark.append(i)
            if i in marks:
                preview=f.reformat(width=min(800,f.width),height=max(1,round(f.height*min(800,f.width)/f.width)),format='rgb24')
                frames.append((f'F{i:05d}    {float(i/fps):.4f} s',Image.fromarray(preview.to_ndarray())))
                if len(frames)==12:
                    sheet(frames,folder/f'frames-{page:03d}.jpg');frames=[];page+=1
        if not deltas:raise ValueError('没有可解码视频帧')
        if still>=float(fps)*.5:quiet.append([len(deltas)-1-still,len(deltas)-1])
        sheet(frames,folder/f'frames-{page:03d}.jpg')
        if len(deltas)!=expected:errors.append(f'帧数不符，实际 {len(deltas)}，预期 {expected}')
        if max_pts>max(float(v.time_base)*.51,.000001):errors.append('帧时间戳与恒定帧率计划不符')
        report.update(decoded_frames=len(deltas),max_pts_error_ms=round(max_pts*1000,4),
                      near_black_count=len(dark),near_black_first=dark[:24],longest_low_change_pairs=longest,
                      low_change_ranges_inclusive=quiet)
        if dark:warnings.append('有近黑帧，请区分片尾淡出和意外黑帧')
        if quiet:warnings.append(f'低变化区间 {quiet[:12]}，检查静止落版或卡帧')
    flux=None
    if 'audio_codec' in report:
        with av.open(str(src)) as clip:
            first_audio=next(clip.decode(audio=0),None)
            if first_audio is None or first_audio.pts is None:raise ValueError('音轨无可解码时间戳')
            offset=float(first_audio.pts*first_audio.time_base-first)*1000
        pcm,flux=audio_data(src);seconds=len(pcm)/12000
        report.update(audio_start_ms=round(offset,3),audio_seconds=seconds,loudness=loudness(src))
        if abs(offset) > 1000/float(fps):errors.append('音视频起点相差超过一帧')
        if abs(seconds+offset/1000-float(expected/fps))>1/float(fps):errors.append('解码音频末端相差超过一帧')
        if np.max(abs(pcm))<1e-6:errors.append('音频近似全静音或混为单声道后相消')
    measure(report['cues'],fps,deltas,flux,offset,search_ms)
    for c in report['cues']:
        notes=[]
        for key,limit in [('grid_ms',500/float(fps)),('audio_delta_ms',500/float(fps)),('visual_delta_frames',0),('visual_minus_audio_ms',500/float(fps))]:
            if key in c and (c[key] is None or abs(c[key])>limit+.001):
                notes.append(f"{key}={c[key]}")
        c['review']=bool(notes) or c['kind']!='cut'
        if notes:warnings.append(f"F{c['frame']} {' / '.join(notes)}，核对事件前后画面和实际听感")
    with src.open('rb') as f:report['sha256']=hashlib.file_digest(f,'sha256').hexdigest()
    report.update(errors=errors,review=warnings,search_ms=search_ms,
                  method='Audio: mono 12 kHz / 8 ms Hann / 1 ms hop / positive linear flux. Visual: adjacent RGB MAD 192x108. Candidate peaks only.')
    return report


def page(report,folder):
    """@brief 离线审片页，保留相对路径，所有外部标题转义，附候选点与原镜头观察任务。"""
    def esc(x):return html.escape(str(x))
    def text(c,key):
        if key not in c:return '—'
        return '未识别' if c[key] is None else f'{c[key]:+g}'
    verdict='需修复' if report['errors'] else '技术检查完成，待审片'
    summary=' · '.join(map(esc,[report['file'],f"{report['decoded_frames']} 帧",report['rate']+' fps',
                       ' × '.join(map(str,report['size'])),report['codec'],report.get('audio_codec','无音轨')]))
    sections=[f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>审片 · {esc(report['file'])}</title><style>
body{{color:#e5f2fb;background:#0a111b;font:16px/1.65 system-ui,sans-serif;max-width:1220px;margin:auto;padding:2rem}}h1{{font-size:clamp(23px,4vw,38px)}}h2{{margin-top:2rem;color:#89ecde}}table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}}td,th{{padding:.56em .7em;text-align:left;border-bottom:1px solid #354453;white-space:nowrap}}th{{color:#94bbd7}}tr.review,li,em{{color:#ffc377}}a{{color:#90caff}}p{{color:#bfd4e9}}img{{width:100%;margin-top:14px}}div{{overflow:auto}}code{{overflow-wrap:anywhere}}@media(max-width:640px){{body{{padding:14px}}}}
</style><h1>{esc(report['title']) or '短片'} · {verdict}</h1><p>{summary}</p>
<p>解码时间戳最大偏差 {report['max_pts_error_ms']} ms。近黑帧 {report['near_black_count']} 帧。最长低变化段 {report['longest_low_change_pairs']} 对相邻帧。</p>''']
    if 'loudness' in report:
        loud=report['loudness']
        sections.append(f"<p>综合响度 {esc(loud['lufs'])} LUFS · 真峰 {esc(loud['dBTP'])} dBTP · 首个音频时间戳相对首帧 {report['audio_start_ms']} ms</p>")
    if report['errors'] or report['review']:
        sections.append('<ul>'+''.join('<li>'+esc(s)+'</li>' for s in report['errors']+report['review'])+'</ul>')
    sections.append(f'''<h2>事件对照</h2><p>搜索计划帧前后 {report['search_ms']} ms。正值为更晚，网格列是计划帧相对最近拍点，其余单项相对计划帧。末列为画面变化峰减音频起音。— 表示未要求测量。橙色行需人工核对，闪光与运动都可能触发画面峰。</p>
<div><table><tr><th>帧号</th><th>事件</th><th>类型</th><th>网格 ms</th><th>起音 ms</th><th>画面差 帧</th><th>画面减起音 ms</th></tr>''')
    for cue in report['cues']:
        values=[cue['frame'],cue['name'],cue['kind']]+[text(cue,k) for k in ('grid_ms','audio_delta_ms','visual_delta_frames','visual_minus_audio_ms')]
        cls='review' if cue['review'] else ''
        sections.append(f'<tr class="{cls}">'+''.join(f'<td>{esc(x)}</td>' for x in values)+'</tr>')
    sections.append('</table></div><h2>每段看什么</h2><div><table><tr><th>首帧至末帧</th><th>镜头</th><th>来源</th><th>检查重点</th></tr>')
    for shot in report['shots']:
        values=[f"{shot['start']}–{shot['end']-1}",shot['name'],shot['source'],shot['focus']]
        sections.append('<tr>'+''.join(f'<td>{esc(x)}</td>' for x in values)+'</tr>')
    sections.append('</table></div><h2>成片抽帧</h2><p>点击放大。文字可读性、真实动作和混音听感需要人工确认。</p>')
    for image in sorted(folder.glob('frames-*.jpg')):
        name=esc(image.name)
        sections.append(f'<a href="{name}"><img loading="lazy" alt="审片帧条" src="{name}"></a>')
    sections.append(f"<p>SHA-256 <code>{report['sha256']}</code></p></html>")
    with (folder/'index.html').open('x', encoding='utf-8') as f:f.write('\n'.join(sections))


def main(argv=None):
    """按子命令执行，返回 0 正常、1 规格不符或 2 输入与运行错误。"""
    ap=argparse.ArgumentParser(description='本地短片工具，所有输出写入新的目录')
    sub=ap.add_subparsers(dest='cmd',required=True)
    for command,help_text in [('plan','检查镜头表并生成审片帧号'),('sheet','原片分段取样'),('analyze','提取逐帧能量和起音'),('check','按镜头表复核已编码的恒帧率成片')]:
        cmd=sub.add_parser(command,help=help_text);cmd.add_argument('--out',required=True,type=Path)
        if command!='plan':cmd.add_argument('source',type=Path)
        if command in ('plan','check'):cmd.add_argument('--plan',type=Path,required=True)
        if command=='sheet':
            cmd.add_argument('--start',default='0');cmd.add_argument('--end',required=True);cmd.add_argument('--every',required=True)
        if command=='analyze':cmd.add_argument('--fps',default='30')
        if command=='check':cmd.add_argument('--search-ms',type=int,default=100,choices=range(10,501),metavar='10..500')
    args=ap.parse_args(argv)
    try:
        if hasattr(args,'plan'):
            doc=load(args.plan);plan=index(doc)
        if hasattr(args,'source'):src=local(args.source)
        args.out.mkdir(parents=True,exist_ok=False)
        if args.cmd=='plan':result=plan
        elif args.cmd=='sheet':result=sample_file(args,args.out)
        elif args.cmd=='analyze':
            fps=number(args.fps,'fps')
            if not 0<fps<=240:raise ValueError('fps 须在 (0,240] 内')
            result=analyze(src,fps)
        else:result=check(src,doc,args.out,args.search_ms)
        name='envelope' if args.cmd=='analyze' else args.cmd
        save(args.out/f'{name}.json',result)
        if args.cmd=='check':page(result,args.out)
        print(f"{args.cmd}: {args.out}  errors={len(result.get('errors',[]))}  review={len(result.get('review',[]))}")
        if result.get('errors'):
            print(' / '.join(result['errors']),file=sys.stderr);return 1
        return 0
    except (ValueError,KeyError,TypeError,IndexError,OSError,ImportError,RuntimeError) as e:
        print(f'未完成 {args.cmd}，{e}',file=sys.stderr);return 2


if __name__=='__main__':sys.exit(main())
