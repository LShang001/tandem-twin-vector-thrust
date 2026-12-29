"""@file mission_bench.py
@module 共轴返航硬件在环台架
@brief 专用无输出镜像与 6DOF 共轴模型闭环，实时注入、时序检查和轨迹取证。
@details 只使用隔离台架，实际任务仍从另一台电脑的 UART6 经 LinkHub 发起。
@frame 机体 FRD，导航 NED，记录位置北东上，坐标原点为仿真启动位置。
@units rad、rad/s、m、m/s、m/s²、µT、s
@ref VER-014、MOD-002、PROTOCOL-001
"""
from __future__ import annotations

import argparse
import binascii
import csv
import gc
import ctypes
import math
from pathlib import Path
import random
import struct
import time


MARKER = b'COAX_RTL_BENCH_V4 PWM_DISABLED IGNITION_LOW'
STATE = struct.Struct('<II13fI')
HEADER = ('wall_s,board_us,flags,phase,rtl,reason,mode,roll_cmd_pct,pitch_cmd_pct,motor1_pct,motor2_pct,'
          'n_m,e_m,h_m,roll_rad,pitch_rad,yaw_rad,gnss_age_s,imu_hz,imu_gap_s,rx_drop,'
          'true_n_m,true_e_m,true_h_m,true_vn,true_ve,true_vd,true_roll,true_pitch,true_yaw,'
          'gyro_x,gyro_y,gyro_z,fx,fy,fz,mag_x,mag_y,mag_z,throttle,permission').split(',')


def frame(code, payload):
    body=bytes((code,len(payload)))+payload
    return b'\xaa\x55'+body+struct.pack('>H',binascii.crc_hqx(body,0))


class Parser:
    """只接收指定版本的完整状态帧，允许交错诊断帧及任意字节分片。"""
    def __init__(self, code=0x84, state=STATE):
        self.state=state
        self.magic=bytes((0xaa,0x55,code,state.size))
        self.buf=bytearray()
        self.bad=0
        self.frames=0

    def feed(self, chunk):
        self.buf.extend(chunk)
        while len(self.buf)>=4:
            i=self.buf.find(self.magic)
            if i<0:
                del self.buf[:-3]
                return
            del self.buf[:i]
            end=4+self.state.size
            if len(self.buf)<end+2:return
            if binascii.crc_hqx(self.buf[2:end],0)!=int.from_bytes(self.buf[end:end+2],'big'):
                self.bad+=1
                del self.buf[:1]
                continue
            row=self.state.unpack_from(self.buf,4)
            del self.buf[:end+2]
            if not all(map(math.isfinite,row[2:-1])):
                raise RuntimeError('实板输出非有限')
            self.frames+=1
            yield row


class Plant:
    def __init__(self, path, yaw_deg=0.):
        self.dll=ctypes.CDLL(str(path.resolve()))
        f=ctypes.c_float
        if not math.isfinite(yaw_deg) or abs(yaw_deg)>360:raise ValueError('初始航向超出范围')
        self.dll.coax_reset.restype=None
        self.dll.coax_reset.argtypes=[f]
        self.dll.coax_step.argtypes=[ctypes.POINTER(f),f,ctypes.POINTER(f)]
        self.dll.coax_step.restype=ctypes.c_int
        self.control=(f*4)(50,50,0,0)
        self.out=(f*18)()
        self.dll.coax_reset(math.radians(yaw_deg))
        self.step(.0005)

    def step(self, dt):
        if not self.dll.coax_step(self.control,dt,self.out):
            raise RuntimeError('模型输入异常')
        return self.out


class Sensors:
    """按板端 ODR 生成 IMU 子样，GNSS 20 Hz，气压 50 Hz，磁场 100 Hz。"""
    def __init__(self, seed, noisy):
        self.rng=random.Random(seed)
        self.scale=1. if noisy else 0.
        self.i=0
        self.sent=[0]*7
        self.history=[]
        self.lat,self.lon=map(math.radians,(28.2,112.9))
        # @formula WGS84 子午圈、卯酉圈曲率半径及 50 m 椭球高，局部 N/E 反算地理坐标。
        # @ref REF-120、MOD-002
        k=1.-.00669437999014*math.sin(self.lat)**2
        radius=6378137/math.sqrt(k)
        self.meridian=radius*(1.-.00669437999014)/k+50.
        self.parallel=(radius+50.)*math.cos(self.lat)

    def noise(self, sigma):
        return self.rng.gauss(0.,sigma) if self.scale else 0.

    def batch(self, plant, rc, suppress=''):
        # 两帧一批，USB 聚合到达时仍保留全部样本，积分使用板上实际任务周期。
        result=bytearray()
        def put(code,body):
            result.extend(frame(code,body));self.sent[code]+=1
        for _ in range(2):
            a=plant.step(.000625)
            i=self.i;self.i+=1
            if suppress!='imu':
                # 假设量级，固定零偏、白噪声与转速相关振动，不冒充台架实测标定值。
                vib=self.scale*.032*(plant.control[2]/100)**2*math.sin(i*math.tau*117/1600)
                rates=[a[k]+self.scale*b+self.noise(.00065) for k,b in enumerate((.00014,-.0001,.00008))]
                acc=[a[k+3]+self.scale*b+self.noise(.019)+vib for k,b in enumerate((.002,-.002,.004))]
                put(1,struct.pack('<6f',*rates,*acc))
            if i%16==0 and suppress!='mag':
                put(6,struct.pack('<3f',*(v+self.noise(.045) for v in a[6:9])))
            if i%32==0:
                self.history.append(a[9:15]);self.history=self.history[-2:]
                if suppress!='baro':put(5,struct.pack('<f',-a[11]+self.noise(.025)))
                # 飞手训练传 None，绝不经传感器口注入遥控。
                if rc is not None and suppress!='rc':put(2,struct.pack('<16H',*rc))
            if i%80==0 and suppress!='gnss':
                n,e,d,vn,ve,vd=self.history[0 if self.scale else -1]
                put(3,struct.pack('<dd7fbb',self.lat+(n+self.noise(.038))/self.meridian,
                    self.lon+(e+self.noise(.038))/self.parallel,50.-d+self.noise(.055),
                    vn+self.noise(.009),ve+self.noise(.009),vd+self.noise(.013),.12,.18,.035,3,18))
        return result


def read_for(port, seconds):
    data=bytearray();until=time.perf_counter()+seconds
    while time.perf_counter()<until:
        data.extend(port.read(max(1,port.in_waiting)))
        time.sleep(.002)
    return bytes(data)


def open_bench(args):
    from serial import Serial
    from serial.tools.list_ports import comports
    if not any(p.device==args.port and p.serial_number==args.serial for p in comports()):
        raise RuntimeError('串口或 USB 序号不匹配')
    port=Serial(port=None,baudrate=4000000,timeout=0,write_timeout=.08)
    port.port=args.port;port.dtr=port.rts=False;port.open()
    try:
        port.reset_input_buffer();port.write(b'DBG\n');read_for(port,.22)
        port.write(b'health\n');h=read_for(port,.34)
        if not all(k in h for k in (MARKER,b'veh=CoaxialVTVL',b'unlock=0',b'imu state=0')):
            raise RuntimeError('未确认无输出共轴台架镜像、锁定或传感器状态')
        port.write(b'rc\n');rc=read_for(port,.18)
        if b'link=down' not in rc:raise RuntimeError('真实遥控未断开')
        port.write(b'hil on\n')
        if b'HIL ON: '+MARKER not in read_for(port,.09):raise RuntimeError('台架未确认进入专用 HIL')
        print('BENCH_ON',MARKER.decode(),flush=True)
        return port
    except BaseException:
        port.write(b'\nhil off\nexit\n');port.close();raise


def channels(armed=False, throttle=1500, position=False, permission=False):
    return [1500,1500,throttle if armed else 1000,1500,1800 if armed else 988,
            1800 if armed else 988,1700 if position else 1500,988,988,1900 if permission else 988]+[988]*6


BODY_AXES={'forward':0.,'right':math.pi/2,'backward':math.pi,'left':-math.pi/2}


def read_trace(path):
    """只接收本台架的原始轨迹，禁止把地面降频记录或重排的列当作模型真值。"""
    rows=[]
    with path.open(encoding='utf-8-sig',newline='') as source:
        reader=csv.reader(source)
        if next(reader,None)!=HEADER:raise ValueError('台架轨迹表头不匹配')
        for fields in reader:
            if len(fields)!=len(HEADER):raise ValueError('轨迹字段缺失或多出')
            row=[int(v) if i in (1,2,3,4,5,6,20) else float(v) for i,v in enumerate(fields)]
            if not all(map(math.isfinite,row)) or (rows and row[0]<rows[-1][0]):
                raise ValueError('轨迹数值无效或时间回退')
            rows.append(row)
    return rows


def _body_progress(samples, direction):
    """单一持续推杆试验。只用虚拟机体的实际运动，地面指令和板端航向估计不充当真值。"""
    if direction not in BODY_AXES or len(samples)<2:
        raise RuntimeError('缺少指定的连续手动平移段')
    along=across=0.
    for a,b in zip(samples,samples[1:]):
        # @formula [纵向,横向]ᵀ = Σ R(−ψ真−杆向) [ΔN,ΔE]ᵀ。角差取短弧，允许跨过 ±π。
        # @ref MOD-002 §2、VER-014。每个区间投影到当时的机头，不能用结束航向旋转整段位移。
        if not all(math.isfinite(r[i]) for r in (a,b) for i in (21,22,29)):
            raise RuntimeError('手动平移的模型真值无效')
        yaw=a[29]+.5*math.remainder(b[29]-a[29],2*math.pi)+BODY_AXES[direction]
        n,e=b[21]-a[21],b[22]-a[22]
        along+=n*math.cos(yaw)+e*math.sin(yaw)
        across+=e*math.cos(yaw)-n*math.sin(yaw)
    # 专项识别方向的门限，不改变机上控制或返航包线。
    if not (math.isfinite(along) and .5<=along and abs(across)<=along*math.tan(math.radians(15))):
        raise RuntimeError(f'手动方向与模型真值不符，沿杆 {along:.3f} m，横偏 {across:.3f} m')
    return {'along_body_m':round(along,4),'across_body_m':round(across,4)}


def verify_return(rows, fault='', fault_at=0., *, expect_body=''):
    """只认本次从就绪到执行的完整证据。失效要有真实停发时刻、板端原因及关键观测。"""
    ready=active=terminal=None
    inbound=[]
    manual=[]
    last_tick=None
    previous_phase=None
    for row in rows:
        t,phase,rtl=row[0],row[3],row[4]
        if row[20]:raise RuntimeError('轨迹含注入丢弃，不能判定通过')
        if phase==1 and ready is None:ready=t
        if ready is None:continue
        if expect_body:
            if last_tick is not None and not 0<(row[1]-last_tick)%2**32<=25000:
                raise RuntimeError('板端时间不连续，无法判断手动方向')
            last_tick=row[1]
            if phase==5:
                if rtl or previous_phase not in (1,5):
                    raise RuntimeError('手动平移段必须从就绪开始且保持连续')
                manual.append(row)
            elif phase in (0,1) and active is not None:
                raise RuntimeError('手动试验跨越控制会话')
            previous_phase=phase
        if phase in (2,3,4,5) and active is None:active=t
        if active is None:continue
        if rtl==3:inbound.append(row)
        if phase in (6,7):
            terminal=row
            break
    if terminal is None or not inbound:
        raise RuntimeError('未收到本次授权、实际返程和终态的连续记录')
    progress=_body_progress(manual,expect_body) if expect_body else {}
    t,_,flags,phase,rtl,reason=terminal[:6]
    if fault:
        # GNSS 收帧时标与导航融合年龄分别计时。两个门先后相差至多一个导航周期。
        # 禁止只比原因码，防止把早先的断链或陈旧 HOME 当作本次故障。
        reasons={'gnss':{4,14},'rc':{1},'stick':{2},'imu':{1,3,4},'baro':{1},'mag':{3,4},'heartbeat':{7}}
        if (phase!=7 or rtl!=5 or reason not in reasons[fault] or t-active<fault_at-.01 or
                (fault=='gnss' and terminal[17]<.44) or (fault=='rc' and flags&32) or
                (fault=='imu' and terminal[19]<=0)):
            raise RuntimeError('退出时刻、观测或原因与指定故障不一致')
        return {**progress,'exit':reason,'after_fault_s':round(t-active-fault_at,4)}
    if phase!=6 or rtl!=4 or reason!=0:
        raise RuntimeError('未正常完成返航')
    # 终态的虚拟机体位置独立于导航回执，不能用相对授权点的位移作返航真值。
    error=math.hypot(terminal[21],terminal[22])
    change=max(abs(row[23]-inbound[0][23]) for row in [*inbound,terminal])
    if not (error<=1.6 and change<=.5 and math.hypot(terminal[11],terminal[12])<=.61):
        raise RuntimeError('返航真值或板端导航误差超出台架验收范围')
    return {**progress,'arrival_error_m':round(error,4),'height_change_m':round(change,4),
            'inbound_s':round(t-inbound[0][0],4)}


def run(args):
    plant=Plant(args.plant,args.yaw_deg);sensor=Sensors(args.seed,args.noisy);parser=Parser()
    start_arm=airborne=hover=ready=active=finished=None
    trusted_since=None
    latest=None;last_frame=last_report=0.;next_time=0.;last_phase=None
    rc=channels();rows=[];t=0.;maxlag=0.
    if args.output.exists():raise FileExistsError(args.output)
    # Windows/Python 的分代扫描会在累积约 8000 行时造成接近一个导航拍的抖动。
    # 台架循环只持有有界的非循环标量数据，延迟到串口关闭之后再做循环垃圾回收。
    gc.collect()
    port=open_bench(args)
    was_gc=gc.isenabled()
    gc.disable()
    begin=time.perf_counter()
    try:
        while True:
            t=time.perf_counter()-begin
            if t<next_time:
                if next_time-t>.001:time.sleep(.0003)
                continue
            lag=t-next_time;maxlag=max(maxlag,lag);next_time+=.00125
            if lag>.08:raise RuntimeError('台架计算暂停超过 80 ms')
            a=plant.out
            if port.in_waiting:
                for row in parser.feed(port.read(port.in_waiting)):
                    latest=row;last_frame=t;tick,flags=row[:2]
                    mode,phase,rtl,reason=(flags>>8)&255,(flags>>16)&15,(flags>>20)&15,flags>>24
                    plant.control[:]=row[2:6]
                    rows.append([round(t,6),tick,flags&255,phase,rtl,reason,mode,*row[2:],a[9],a[10],-a[11],
                                 *a[12:18],*a[:9],rc[2],rc[9]])
                    if (phase,rtl)!=last_phase or t-last_report>1.:
                        last_phase=phase,rtl;last_report=t
                        print('t %.2f f %02x m %s p %s rtl %s why %s nav %.2f %.2f %.2f true %.2f %.2f %.2f '
                              'att %.1f %.1f motor %.1f %.1f gnss %.3f imu %.0f gap %.3f drop %d'%
                              (t,flags&255,mode,phase,rtl,reason,*row[6:9],a[9],a[10],-a[11],
                               math.degrees(a[15]),math.degrees(a[16]),*row[4:6],*row[12:]),flush=True)
                    if flags&1 and not args.closed:raise RuntimeError('静止测试出现虚拟解锁')
                    if phase==1 and ready is None:
                        ready=t;print('READY_FOR_UART6',flush=True)
                    # 上一架次的完成/交还回执会一直保留到新的 CH10 沿，不能把它当本次结果。
                    if ready is not None and phase in (2,3,4,5) and active is None:active=t
                    if active is not None and phase in (6,7) and finished is None:
                        finished=t
            if t-last_frame>.25:raise RuntimeError('未收到 200 Hz 专用台架反馈')
            if not latest:
                port.write(sensor.batch(plant,rc));continue
            flags=latest[1]&255
            if not args.closed:
                if t>=args.seconds:break
            else:
                if abs(a[15])>.40 or abs(a[16])>.40 or -a[11]>18 or math.hypot(*a[9:11])>40:
                    raise RuntimeError('仿真超出台架范围')
                if start_arm is None:
                    if flags&0xbe==0x36 and abs(latest[8])<.35 and latest[12]<.18:
                        if trusted_since is None:trusted_since=t
                        if t-trusted_since>=1 and t>=5:start_arm=t
                    else:trusted_since=None
                    if t>20:raise RuntimeError('未持续取得可信地面定位与收敛状态')
                if start_arm is not None:
                    if flags&1 and airborne is None:
                        if not flags&64:raise RuntimeError('虚拟地面解锁未锁存可信原点')
                        airborne=t
                    if airborne is None and t-start_arm>1.5:raise RuntimeError('飞控未接受虚拟解锁')
                    if airborne is not None and not flags&1 and not args.fault=='rc':raise RuntimeError('虚拟解锁丢失')
                    if hover is None and latest[8]>5.5:hover=t
                    if hover is None and t-start_arm>22:raise RuntimeError('模拟起飞未达到高度')
                    if hover is not None and t-hover>14 and ready is None:raise RuntimeError('未获板端任务授权')
                    if ready is not None and active is None and t-ready>16:raise RuntimeError('未收到 UART6 任务')
                    rc=channels(True,1500 if hover else 1930,True,hover is not None and t-hover>=5)
                    if finished is not None and t-finished>=1.:break
                    if t>args.seconds:raise RuntimeError('闭环未完成')
            fault=args.fault if ((active is not None and t-active>=args.fault_at) or
                                  (not args.closed and args.fault_at<=t<args.fault_at+1)) else ''
            if fault=='stick':rc[0]=1540
            port.write(sensor.batch(plant,rc,fault))
    finally:
        try:
            # 先撤销虚拟许可及虚拟动力，等待板端上锁，再离开注入模式。
            port.timeout=.002
            for _ in range(15):
                port.write(frame(2,struct.pack('<16H',*channels())))
                time.sleep(.01)
            tail=list(parser.feed(read_for(port,.055)))
            port.write(b'\nhil off\n');off=b'HIL OFF' in read_for(port,.32)
            print('END locked',bool(tail and not tail[-1][1]&1),'off',off,'sent',sensor.sent,'frames',parser.frames,
                  'crc_errors',parser.bad,'max_lag_ms',round(1000*maxlag,2),flush=True)
        finally:
            port.close()
            if was_gc:gc.enable()
            with args.output.open('w',encoding='utf-8',newline='') as target:
                w=csv.writer(target);w.writerow(HEADER);w.writerows(rows)
        if not tail or tail[-1][1]&1 or not off:raise RuntimeError('未核实上锁或 HIL 退出')
    if parser.bad or not rows or rows[-1][20]:
        raise RuntimeError('HIL 串口出现坏帧或上行丢弃，保留轨迹待复测')
    if args.closed:
        print('VERDICT',verify_return(rows,args.fault,args.fault_at,expect_body=args.expect_body),flush=True)


def main():
    ap=argparse.ArgumentParser(description='共轴无输出固件 HIL，另用 UART6 运行任务')
    ap.add_argument('--plant',type=Path,default=Path(__file__).with_name('coaxial_plant.dll'))
    ap.add_argument('--port');ap.add_argument('--serial')
    ap.add_argument('--output',type=Path);ap.add_argument('--seconds',type=float,default=90.)
    ap.add_argument('--replay-csv',type=Path,help='只读取已有台架 CSV，不加载动力学库或打开串口')
    ap.add_argument('--expect-body',choices=BODY_AXES,default='',help='检验单方向手动平移，再检验返航')
    ap.add_argument('--yaw-deg',type=float,default=0.,help='虚拟机体初始航向，北 0°、东 90°，姿态只经传感器传给飞控')
    ap.add_argument('--seed',type=int,default=1);ap.add_argument('--noisy',action='store_true')
    ap.add_argument('--fault',choices=['imu','rc','baro','gnss','mag','stick','heartbeat'],default='',
                    help='heartbeat 由另一端在指定时间停止续租，此处仅核实板端结果')
    ap.add_argument('--fault-at',type=float,default=3.)
    ap.add_argument('--closed',action='store_true',help='仅在确认专用硬件隔离标识、健康和断动力后模拟遥控')
    args=ap.parse_args()
    if not 1<=args.seconds<=900 or not 0<=args.fault_at<=args.seconds:ap.error('时间参数无效')
    if args.replay_csv:
        if args.closed or args.port or args.serial or args.output:ap.error('离线复核不接受上板与输出选项')
        rows=read_trace(args.replay_csv)
        print('TRACE',verify_return(rows,args.fault,args.fault_at,expect_body=args.expect_body))
        return
    if not (args.port and args.serial and args.output):ap.error('台架需要端口、设备序号和新输出路径')
    if args.expect_body and not args.closed:ap.error('手动平移验收仅用于闭环或离线轨迹')
    run(args)


if __name__=='__main__':main()
