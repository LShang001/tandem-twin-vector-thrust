"""@file context.py
@module LinkHub/天枢 单次运行上下文
@brief 划分会话的数据范围，捕获用户选定的文件身份，生成仅在本机可见的图表。
@details 每个任务固定使用同一 LinkCore 及连接代次，工具按实际状态读取。
@frame 同源数据 @units 时间 s，幅值同字段
"""
from .analysis import selected_file


def _observation_source(host):
    """无台架管理器的宿主只提供常规链路。切换过程中不接收跨源的确认。"""
    pilot = vars(host).get('pilot')
    if pilot and pilot.switching:
        raise ValueError('飞控正在切换启动模式，请等待复位确认')
    return pilot.monitor if pilot and pilot.monitor is not None else host.core


class Context:
    def __init__(self, host, groups, filenames, cancelled, confirm):
        self.host = host
        self._core = _observation_source(host)
        self.groups = frozenset(groups)
        self.cancelled = cancelled
        self._confirm = confirm
        self.plots = []
        self.identity = self.connection()
        if not self._core:
            raise ValueError('LinkHub 尚未就绪')
        if (not isinstance(filenames,list) or len(filenames)>4 or any(not isinstance(n,str) for n in filenames)
                or len(set(filenames))!=len(filenames)):
            raise ValueError('最多选择四个不同的日志文件')
        if filenames and ('records' not in self.groups or 'record' not in self._core.modules):
            raise ValueError('未开启所选记录读取权限')
        self.files = {k:selected_file(host.OUTPUT_DIR,n) for k,n in zip('ABCD',filenames)}

    @property
    def core(self):
        if _observation_source(self.host) is not self._core:
            raise ValueError('连接已切换，请重新发起分析')
        return self._core

    def connection(self):
        core=self.core
        if not core:
            return None
        return (core.port,core.baud,core.protocol,core._ser,core.status().get('reconnects'))

    def source(self):
        if getattr(self.core, 'hil_mode', None):
            return 'hil-' + self.core.hil_mode
        if self.core.replay_state()['on']:
            return 'replay'
        return 'live' if self.core.running else 'offline'

    def file(self,key):
        if 'records' not in self.groups or 'record' not in self.core.modules or key not in self.files:
            raise ValueError('未选择对应的日志或未授权')
        original=self.files[key]
        if selected_file(self.host.OUTPUT_DIR,original[0].name)!=original:
            raise ValueError('所选记录已变化，请重新附加')
        return original[0]

    def confirm(self,title,details,hardware=False):
        if self.cancelled() or getattr(self.core, 'hil_mode', None):
            return False
        if getattr(self.host,'_open_access',lambda:False)():
            return not self.cancelled()
        return self._confirm(title,details,hardware) and not self.cancelled()

    def plot(self,channels):
        """按桶保留极值。压缩点仅供本地显示，不送往模型，不参与统计。"""
        for key,points in channels.items():
            step=max(1,(len(points)+79)//80)
            samples=[]
            for i in range(0,len(points),step):
                part=points[i:i+step]
                a=min(part,key=lambda p:p[1]);b=max(part,key=lambda p:p[1])
                samples.extend(sorted((a,b)) if a!=b else [a])
            self.plots.append(dict(name=key,n=len(points),points=samples))
