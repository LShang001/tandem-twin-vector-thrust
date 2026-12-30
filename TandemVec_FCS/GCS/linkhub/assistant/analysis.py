"""@file analysis.py
@module LinkHub/天枢 数据分析
@brief 用本地数据与现有统计、频谱、阶跃算法生成可复查的量化结果。
@details 本机按授权的文件别名读取，模型只能请求汇总，波形预览留在浏览器。
@frame 固件存档系及北东升显示约定，见 MOD-002 §0 @units 时间 s、频率 Hz
"""
from __future__ import annotations

import math
from pathlib import Path

from .observations import SENSITIVE
from .registry import choice, number, string

SOURCE = choice('current','A','B','C','D')
CHANNEL = string('通道键名，例如 roll_deg、pwm7_us',80)
WINDOW = dict(source=SOURCE, start=number(0, 8640000, '相对于本段首点的秒数'),
              end=number(0,8640000,'相对于本段首点的结束秒数'))


def selected_file(directory, name):
    """路径只接受记录库中的单个文件名，禁止同名文件在分析期间替换。"""
    if not isinstance(name,str) or not name or len(name)>240 or any(c in name for c in ('/', '\\',':','\x00')):
        raise ValueError('请在本机记录库选择文件')
    path=Path(directory)/name
    if path.suffix.lower() not in ('.ulg','.csv','.tlog') or not path.is_file() or path.resolve().parent != Path(directory).resolve():
        raise ValueError('记录不存在或格式不支持')
    st=path.stat()
    return path,st.st_size,st.st_mtime_ns


def _open(path):
    from datalog import ReplaySource, TlogReplaySource
    from flight_ulog import ULogReplaySource
    cls={'.ulg':ULogReplaySource,'.csv':ReplaySource,'.tlog':TlogReplaySource}[path.suffix.lower()]
    stream = cls(str(path), sparse=True) if cls is TlogReplaySource else cls(str(path))
    stream.open()
    return stream


def _file_series(ctx, source, names, start, end, list_only=False):
    if source in ('A','B','C','D'):
        path=ctx.file(source)
    else:
        if 'library' not in ctx.groups:
            raise ValueError('读取未附加的本机记录库文件需要勾选「读取本机记录库」权限')
        if 'record' not in ctx.core.modules:
            raise ValueError('记录模块未启用')
        name=source
        path=selected_file(ctx.host.OUTPUT_DIR, name)[0]
        st_before=(path.stat().st_size, path.stat().st_mtime_ns)
    if ctx.core.record_state()['on'] and Path(ctx.core.record_state()['file'] or '').name==path.name:
        raise ValueError('文件正在录制，使用当前缓冲分析')
    data={key:[] for key in names}
    t0=None
    from ..hil_sample import training_format, training_snapshot
    training = None
    stream=_open(path)
    try:
        for i in range(2_000_001):
            if i%256==0 and ctx.cancelled():
                raise ValueError('任务已取消')
            row=stream.next_row()
            if row is None:
                break
            if training is None:
                training = (training_format(row) or False) if path.suffix.lower()=='.csv' else False
            if training:
                row = dict(training_snapshot(row, training), t_ms=row['t_ms'])
            if i==2_000_000:
                raise ValueError('超出单次扫描上限，请拆分记录')
            stamp=row.get('t_ms')
            if not isinstance(stamp,(int,float)) or not math.isfinite(stamp):
                continue
            if t0 is None:
                t0=stamp
            t=(stamp-t0)/1000
            if t < start or (end is not None and t>end):
                continue
            if list_only:
                for k,v in row.items():
                    if isinstance(k,str) and not SENSITIVE.search(k) and len(k)<=80 and isinstance(v,(int,float)) and math.isfinite(v):
                        data[k]=data.get(k,0)+1
                continue
            for key in names:
                v=row.get(key)
                if isinstance(v,(int,float)) and math.isfinite(v):
                    data[key].append((t,float(v)))
                    if len(data[key])>250000:
                        raise ValueError('区间超过 25 万点，请选择更短的时间段')
    finally:
        stream.close()
    if source in ('A','B','C','D'):
        ctx.file(source)
    else:
        path_now=Path(ctx.host.OUTPUT_DIR)/source
        st_now=(path_now.stat().st_size, path_now.stat().st_mtime_ns) if path_now.is_file() else None
        if st_now!=st_before:
            raise ValueError('文件在分析期间发生变化，结果作废')
    return data


def _series(ctx, names, source='current', start=0, end=None):
    if not names or any(SENSITIVE.search(k) for k in names):
        raise ValueError('此通道不提供给模型')
    if end is not None and end<=start:
        raise ValueError('结束时刻须大于起点')
    if source != 'current':
        if source not in ('A','B','C','D') and 'library' not in ctx.groups:
            raise ValueError('未授权读取未附加的本机记录库文件')
        data=_file_series(ctx,source,names,start,end)
    else:
        core=ctx.core
        # 同时截取关联通道，回放与实时在 LinkCore 中相互隔离。
        with core._lock:
            data={k:list(core._hist.get(k,())) for k in names}
        first=min((s[0][0] for s in data.values() if s),default=0)
        data={k:[(t-first,v) for t,v in pts if math.isfinite(v) and t-first>=start and (end is None or t-first<=end)]
              for k,pts in data.items()}
    for key, pts in data.items():
        if len(pts)<2:
            raise ValueError(f'{key} 区间内不足两个有效样本')
        if any(b[0]<a[0] for a,b in zip(pts,pts[1:])):
            raise ValueError(f'{key} 存在时标回退，先检查日志质量')
    return data


def _summary(points):
    from stats import series_stats
    stats=series_stats(points)
    if not stats.get('ok'):
        raise ValueError(stats.get('reason','统计失败'))
    stats['max_gap_ms']=round(max(y[0]-x[0] for x,y in zip(points,points[1:]))*1000,3)
    return stats


def _output(ctx,source,kind,data):
    return dict(source=ctx.source() if source=='current' else source,kind=kind,**data)


def register(reg):
    @reg.tool('records','record','所选日志','列出用户显式附加的记录，仅返回别名、类型和字节数。')
    def selected_records(ctx):
        return {k:dict(type=p[0].suffix,size=p[1]) for k,p in ctx.files.items()}

    @reg.tool('records','record','日志质量','检查所选 ULog 的全段时标、断点、中断、PWM 双主题一致性和收尾。',
              source=choice('A','B','C','D'), required=['source'])
    def log_quality(ctx,source):
        from flight_ulog import inspect_ulog
        path=ctx.file(source)
        if path.suffix.lower()!='.ulg':
            raise ValueError('质量主题只适用于 ULog，其他格式可使用通道统计')
        result=inspect_ulog(path)
        result['topics']=result['topics'][:25]
        return _output(ctx,source,'quality',result)

    @reg.tool('analysis','analysis','可用通道','列出所选记录或当前缓冲的通道与有效样本数。current 指当前缓冲。',source=SOURCE)
    def channels(ctx,source='current'):
        if source=='current':
            counts={r['name']:r['n'] for r in ctx.core.hist_channels(1) if not SENSITIVE.search(r['name'])}
        else:
            counts=_file_series(ctx,source,[],0,None,True)
        return _output(ctx,source,'channels',dict(channels=dict(list(counts.items())[:160])))

    @reg.tool('analysis','analysis','通道统计与波形','同时分析最多六路数据，返回原始样本统计，在本地绘制波形。起止秒相对文件或缓冲开头。',
              required=['names'], names=dict(type='array',items=CHANNEL,maxItems=6), **WINDOW)
    def channel_stats(ctx,names,source='current',start=0,end=None):
        data=_series(ctx,list(dict.fromkeys(names)),source,start,end)
        ctx.plot(data)
        return _output(ctx,source,'stats',dict(channels={k:_summary(v) for k,v in data.items()}))

    @reg.tool('analysis','analysis','频谱与振动','对指定通道做 Welch 频谱分析，给出峰值与频带能量，采样缺口过大时拒绝解释。',
              required=['channel'],channel=CHANNEL,**WINDOW)
    def spectrum(ctx,channel,source='current',start=0,end=None):
        from spectrum import spectrum_summary, estimate_fs
        pts=_series(ctx,[channel],source,start,end)[channel]
        fs=estimate_fs(pts)
        if len(pts)<64 or not fs or any(not 0<b[0]-a[0]<=5/fs for a,b in zip(pts,pts[1:])):
            raise ValueError('频谱需要至少 64 点，且时间递增、间隔不超过中位数的 5 倍')
        result=spectrum_summary(pts,nperseg=min(512,len(pts)//2))
        freq=result.pop('freqs',[])
        power=result.pop('psd_norm',[])
        if freq:
            ctx.plot({channel+' / Hz':list(zip(freq,power))})
        return _output(ctx,source,'spectrum',dict(channel=channel,**result))

    @reg.tool('analysis','analysis','阶跃响应','用目标值与反馈数据本地计算响应、超调、调节时间。不从恒定输入估计。',
              required=['command','feedback','threshold'],command=CHANNEL,feedback=CHANNEL,
              threshold=number(.000001,100000,'最小阶跃幅度，单位同通道'), window=number(.1,30,'阶跃后窗口秒'),**WINDOW)
    def step_response(ctx,command,feedback,threshold,source='current',start=0,end=None,window=3):
        from stepresponse import analyze_pair
        data=_series(ctx,[command,feedback],source,start,end)
        if command==feedback or min(map(len,data.values()))<20:
            raise ValueError('请选择两个不同的通道，每路至少 20 个样本')
        result=analyze_pair(data[command],data[feedback],min_delta=threshold,window_s=window)
        result['steps']=result['steps'][:6]
        ctx.plot(data)
        return _output(ctx,source,'step',result)

    @reg.tool('analysis','analysis','双架次对照','对照两份已选择记录中同名通道，区间相对于各自首点。',
              required=['channel'],channel=CHANNEL,left=choice('A','B','C','D'),right=choice('A','B','C','D'),
              start=WINDOW['start'],end=WINDOW['end'])
    def compare_records(ctx,channel,left='A',right='B',start=0,end=None):
        if left==right:
            raise ValueError('对照需要两个不同的记录')
        pts={k:_series(ctx,[channel],k,start,end)[channel] for k in (left,right)}
        ctx.plot({k+' · '+channel:v for k,v in pts.items()})
        return dict(channel=channel,alignment='各自记录起点',records={k:_summary(v) for k,v in pts.items()})

    @reg.tool('library','record','本机记录库日志分析',
              '直接按本机记录库中的精确文件名分析未附加的 ULog/CSV/tlog：quality 查日志质量，channels 列通道，stats 统计通道（最多 6 个）。需要用户开启「读取本机记录库」权限。',
              action=choice('quality','channels','stats'), filename=string('精确文件名，如 flight_10_xxx.ulg', 240),
              names=dict(type='array',items=CHANNEL,maxItems=6),
              start=number(0,8640000),end=number(0,8640000),required=['action','filename'])
    def library_log(ctx,action,filename,names=None,start=0,end=None):
        path=selected_file(ctx.host.OUTPUT_DIR,filename)[0]
        if ctx.core.record_state()['on'] and Path(ctx.core.record_state()['file'] or '').name==filename:
            raise ValueError('该文件正在录制，请选择已完成的记录')
        if action=='quality':
            if path.suffix.lower()!='.ulg':
                raise ValueError('quality 仅支持 .ulg；CSV/tlog 请用 stats')
            from flight_ulog import inspect_ulog
            result=inspect_ulog(path)
            result['topics']=result['topics'][:25]
            return dict(source='library_file',file=filename,kind='quality',**result)
        if action=='channels':
            counts=_file_series(ctx,filename,[],0,None,True)
            return dict(source='library_file',file=filename,kind='channels',channels=dict(list(counts.items())[:160]))
        if not names:
            raise ValueError('stats 模式请提供 names 列表（最多 6 个通道）')
        data=_series(ctx,list(dict.fromkeys(names)),filename,start,end)
        ctx.plot(data)
        return dict(source='library_file',file=filename,kind='stats',channels={k:_summary(v) for k,v in data.items()},start=start,end=end)
