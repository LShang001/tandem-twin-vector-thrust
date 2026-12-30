"""@file observations.py
@module LinkHub/天枢 只读工具
@brief 提供带来源与时效的遥测、设备状态、参数定义和诊断记录。
@details 不向模型暴露配置原文、原始端口路径、插件代码、访问凭据或精确定位。
@frame 遥测字段约定见 MOD-002 §0 @units 年龄 ms，通道随键名
"""
import math
import re
import time

from .registry import choice, number, string

# 飞行数据可包含任意扩展字段。只发送数值，不发送经纬度、用户标识或自由文本。
SENSITIVE = re.compile(r'(?:^|_)(?:lat|lat_d|latitude|lon|lng|longitude|id|serial|uuid|key|token)(?:_|$)|(?:^|_)(?:gps|nmea|ubx)(?:_lat|_lon)', re.I)
VIEWS = {'mission':'任务飞行与虚拟摇杆', 'overview':'总览、主飞行显示、地图与轨迹', 'telemetry':'波形、IMU、执行器、遥控',
         'analysis':'频谱、统计、阶跃响应', 'params':'按名称查看和核对参数', 'calib':'人工传感器校准',
         'record':'录制、上传、回放、板载架次和日志质量', 'diag':'诊断台、设备和原始字节监听',
         'settings':'模块、布局、串口转发、地图凭据、插件及 MAVLink 设置'}


def numeric_fields(frame):
    return {k:v for k,v in frame.items() if isinstance(v,(int,float)) and math.isfinite(v)
            and not SENSITIVE.search(k) and len(k) <= 64}


def register(reg):
    @reg.tool('workspace','','工作台能力','查询可用面板、模块、当前权限和可人工打开的工作区。')
    def workspace(ctx):
        return dict(modules=sorted(ctx.core.modules), groups=sorted(ctx.groups), views=VIEWS,
                    files=list(ctx.files), tools=[t.name for t in reg.enabled(ctx.groups,ctx.core.modules)])

    @reg.tool('workspace','','面板入口','为用户提供打开指定工作区（可选定位到具体面板）的按钮，不直接操作设备。',
              view=choice(*VIEWS), widget=string('面板英文 id，如 params、spectrum、flash、hex、mavlink', 32), required=['view'])
    def open_panel(ctx,view,widget=''):
        return dict(view=view, widget=widget, title=VIEWS[view], action='open_widget' if widget else 'open_view',
                    status='已生成本机入口，等待用户点击')

    @reg.tool('monitor','monitor','连接状态','查询串口是否连接、协议、回放与录制状态、帧率、坏帧和掉线，不扫描串口。')
    def link_status(ctx):
        status = ctx.core.status()
        result = {k:status[k] for k in ('running','baud','mode','protocol','link_state','reconnects','fps',
                  'frames_total','bad_total','bytes_total','last_rx_age_ms','uptime_s') if k in status}
        result['replay'] = {k:v for k,v in ctx.core.replay_state().items() if k in ('on','pct','speed','paused','position_ms','duration_ms','finished','complete')}
        result['recording'] = ctx.core.record_state()['on']
        result['source'] = ctx.source()
        return result

    @reg.tool('monitor','monitor','遥测快照','只读当前数据，回放时只取回放。超过两秒的实机帧不返回旧值。可按功能码筛选。',
              function=number(0,255,'十进制功能码',True))
    def telemetry(ctx,function=None):
        core = ctx.core
        tele, ages = core.telemetry(), core.ages(time.time())
        if core.replay_state()['on']:
            return dict(source='replay', values=numeric_fields(tele.get('replay',{})))
        if not core.running or core.mode != 'telemetry':
            return dict(source=ctx.source(), values={}, reason='无当前遥测')
        out, stale = {}, []
        for code,row in tele.items():
            if code=='replay' or (function is not None and code!=str(function)):
                continue
            age=ages.get(code)
            if age is None or age>2000:
                stale.append(code)
            else:
                out[code]=dict(age_ms=age,values=numeric_fields(row))
        return dict(source=ctx.source(),frames=out,stale=stale)

    @reg.tool('monitor','monitor','协议帧统计','按实机功能码检查接收数和数据年龄。离线回放不能用此推断飞控在线。')
    def frame_status(ctx):
        return dict(source='link',connected=ctx.core.running,frames=ctx.core.functions(),ages_ms=ctx.core.ages())

    @reg.tool('monitor','alarm','告警与事件','读取当前告警及最近实机链路事件，回放不产生实机告警。',
              limit=number(1,30,'最近事件数',True))
    def alarms(ctx,limit=10):
        state=ctx.core.alarms_state(limit)
        return dict(source='link',enabled=state.get('enabled'),active=state.get('active',[]),
                    events=[{k:v for k,v in e.items() if k in ('ts','level','kind','name','value','field','rule')}
                            for e in state['events'] if isinstance(e,dict)],total=state['events_total'])

    @reg.tool('monitor','mavlink','MAVLink 出口','读取出口协议状态及消息计数，过滤客户端地址和坐标。')
    def mavlink_status(ctx):
        data=ctx.host.api_mavlink()
        return {k:data[k] for k in ('enabled','running','stale','native','native_uplink','rate_hz',
                'sent','rx_pkts','tx_pkts','tx_bytes','link_age_ms') if k in data}

    @reg.tool('params','params','参数目录','按名称片段或中文组名查询本地参数 ID、单位、包线、说明。不是板上读数。',
              query=string('名称或组名'), start=number(0,4096,'匹配结果起始项',True))
    def parameter_catalog(ctx,query='',start=0):
        pm = ctx.host.pm
        entries = []
        for i,name in enumerate(pm.expected_names()):
            meta=pm.meta_for(name) or {}
            if query.casefold() not in (name+' '+str(meta.get('group',''))+' '+str(meta.get('desc',''))).casefold():
                continue
            entries.append(dict(id=i,name=name,**{k:meta[k] for k in ('min','max','unit','type','readonly','group','desc') if k in meta}))
        return dict(source='local_schema',count=len(entries),start=start,items=entries[start:start+20])

    @reg.tool('diagnostics','diag','任务与健康诊断','读取已有 DBG 中的任务、IMU、队列、日志计数等数值，不进 DBG，不发送命令。')
    def diagnostics(ctx):
        lines=ctx.core.dbg_lines(300)
        values={}
        tasks=[]
        for line in lines:
            if not line.startswith('[DBG]'):
                continue
            for k,v in re.findall(r'\b([A-Za-z_][A-Za-z0-9_]*)=(-?\d+(?:\.\d+)?)\b',line):
                if not SENSITIVE.search(k) and math.isfinite(float(v)):
                    values[k]=float(v)
            fields=line.split()
            if len(fields)>=11 and fields[1] in ('GNC','Navigation','ICM-45686','ICM-42688','DataLog','Debug'):
                if all(v.isdigit() for v in fields[2:11]):
                    tasks.append(dict(task=fields[1],**dict(zip(('nominal','hz','mean_us','max_us','min_gap_us',
                                      'mean_gap_us','max_gap_us','late','miss'),map(int,fields[2:11])))))
        return dict(source='cached_dbg',current=False,mode=ctx.core.mode,values=values,tasks=tasks[-12:],
                    note='历史诊断文本可能不完整，不代表当前状态')

    @reg.tool('diagnostics','calib','校准状态','读取校准向导及最近评估，不发命令。')
    def calibration(ctx):
        return dict(steps=[{k:v for k,v in s.items() if k in ('id','label','title','desc')} for s in ctx.core.calib_wizard()],
                    assessment=ctx.core.calib_state().get('assess'))

    @reg.tool('workspace','','插件与布局','列出已安装插件、面板和已保存的布局名称，不读取插件文件或密钥。')
    def workspace_inventory(ctx):
        plugins=ctx.host.PL.HOST.describe()
        return dict(plugins=[{k:p.get(k) for k in ('id','name','enabled')} for p in plugins[:40]],
                    layouts=list(ctx.host.load_config().get('layouts',{}))[:40],
                    widgets=[f.stem for f in sorted((ctx.host.WEB_DIR/'js/widgets').glob('*.js')) if f.stem not in ('board-logs','log-quality')])
