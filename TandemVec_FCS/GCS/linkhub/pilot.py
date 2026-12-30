"""@file pilot.py
@module LinkHub/真遥控硬件在环
@brief 管理 USB 所在电脑的独立训练进程，订阅只读场景和校验原频记录。
@details 串口只交给专用进程。页面不能传路径、服务器、通道、解锁或执行器命令。
@frame NED 与存档机体系。@units s、m、deg、µs @ref VER-014、PROTOCOL-001
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import threading
import time
from collections import deque
from typing import Literal

from fastapi import HTTPException, Request
from fastapi.responses import StreamingResponse
from pydantic import Field, field_validator
from starlette.concurrency import run_in_threadpool

from .twin import Contract, _local_body
from .hil_monitor import HilMonitor

HERE = Path(__file__).resolve().parent
FROZEN = bool(getattr(sys, 'frozen', False))
DLL = 'coaxial_plant.dll' if os.name == 'nt' else 'coaxial_plant.so'
PLANT = (HERE / 'hil' if FROZEN else HERE.parents[2] / 'tmp/linkhub-sil') / DLL
WORKER = HERE.parents[2] / 'tools/hil/pilot_bench.py'
SSH_OPTIONS = ['-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=5',
               '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2']
NO_WINDOW = getattr(subprocess, 'CREATE_NO_WINDOW', 0)


class Target(Contract):
    site: Literal['local', 'remote'] = 'local'


class Device(Target):
    port: str = Field(pattern=r'^(COM[1-9][0-9]{0,3}|/dev/tty(USB|ACM)[0-9]{1,3})$')
    serial: str = Field(pattern=r'^[A-Za-z0-9_-]{1,64}$')


class SelectBoot(Device):
    target: Literal['read', 'flight', 'auto', 'pilot']
    previous: Literal['flight', 'auto', 'pilot'] | None = None
    confirm: bool = Field(default=False, strict=True)
    isolated: bool = Field(default=False, strict=True)


class Launch(Device):
    mode: Literal['pilot', 'auto'] = 'pilot'
    scenario: Literal['idle','hover','leg','curve'] = 'idle'
    noisy: bool = Field(default=True, strict=True)
    yaw: int = Field(default=0, ge=-180, le=180, strict=True)
    isolated: bool = Field(strict=True)

    @field_validator('isolated')
    @classmethod
    def require_isolation(cls, value):
        if value is not True:
            raise ValueError('需确认已断开电机、舵机和点火负载')
        return value


class Lease(Contract):
    session: str = Field(pattern='^[0-9a-f]{16}$')


def remote_config():
    """只读进程启动时由操作者给定的 SSH 别名与绝对目录。不可由请求拼接远端命令。"""
    alias = os.environ.get('LINKHUB_PILOT_SSH', '')
    base = os.environ.get('LINKHUB_PILOT_DIR', '').rstrip('/')
    if (re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,62}', alias) and
            re.fullmatch(r'[a-zA-Z]:/(?:[a-zA-Z0-9_-]+/)*[a-zA-Z0-9_-]+', base)):
        return alias, base
    return None


def call(args, timeout=12):
    return subprocess.run(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          check=True, timeout=timeout, creationflags=NO_WINDOW).stdout


class Pilot:
    """每个服务最多启动一个子进程。终止从控制管道发出，串口退出回读在子进程完成。"""
    def __init__(self, server):
        self.server = server
        self.remote = remote_config()
        self.lock = threading.RLock()
        self.session = ''
        self.thread = None
        self.process = None
        self.port = None
        self.site = 'local'
        self.state = 'idle'
        self.result = None
        self.buffer = deque(maxlen=6000)
        self.cursor = 0
        self.stamp = self.pulse = 0.
        self.stop = threading.Event()
        self.problem = ''
        self.closing = False
        self.switching = False
        self.monitor = None
        self._reserved = None
        self.operator = ''
        self.verified = False
        self.mode = 'pilot'
        self.scenario = 'idle'
        self.yaw = 0
        self.noisy = True
        self.last_record = {}

    def busy_port(self):
        with self.lock:
            return self.port if self.site == 'local' else None

    def status(self):
        with self.lock:
            return dict(state=self.state, session=self.session, site=self.site, port=self.port,
                        switching=self.switching, verified=self.verified, mode=self.mode, scenario=self.scenario,
                        yaw=self.yaw, noisy=self.noisy,
                        result=self.result, active=self.port is not None and not self.switching, remote=bool(self.remote),
                        local=PLANT.is_file() and (FROZEN or WORKER.is_file()), cursor=self.cursor,
                        age=(time.monotonic()-self.stamp if self.stamp else None))

    def command(self, site):
        if site == 'remote':
            if not self.remote:
                raise HTTPException(409, '未配置远端训练电脑')
            alias, base = self.remote
            return ['ssh', '-T', *SSH_OPTIONS, alias, 'py', '-3.13', '-X', 'utf8', '-u', base + '/pilot_bench.py']
        return ([sys.executable, '--pilot-worker'] if FROZEN else
                [sys.executable, '-X', 'utf8', '-u', str(WORKER)])

    def devices(self, site):
        try:
            if site == 'local':
                from serial.tools.list_ports import comports
                devices = [dict(port=p.device, serial=p.serial_number) for p in comports()
                           if (p.vid, p.pid) == (0x1a86, 0x55d3) and p.serial_number]
            else:
                devices = json.loads(call([*self.command(site), '--devices']))['devices']
            core = self.server.core
            current = core.port if core and core.running else None
            handoff = core and core.baud==4000000 and core.protocol=='anocom'
            bound = getattr(core,'gateway_serial',None) if getattr(core,'gateway',False) else None
            return [dict(port=d['port'], serial=d['serial'],
                         handoff=bool(site=='local' and d['port']==current and handoff),
                         busy=bool(site=='local' and (d['port']==self.busy_port() or
                                    (d['port']==current and not handoff))))
                    for d in devices if isinstance(d['port'],str) and isinstance(d['serial'],str)
                    and (not bound or (site=='local' and d['serial']==bound))]
        except (subprocess.SubprocessError, OSError, ValueError, KeyError, TypeError) as e:
            raise HTTPException(503, '无法枚举训练电脑的 USB 设备，请检查连接与训练程序') from e

    def _need_idle(self, config):
        if self.port or self.switching or self.closing:
            raise HTTPException(409, '训练、模式检查或退出流程正在占用飞控')
        core=self.server.core
        if core and (core._board_port or core.record_state()['on'] or core.replay_state()['on'] or
                     core.mode!='telemetry'):
            raise HTTPException(409, '请先结束日志、回放、板载下载或诊断会话')
        if getattr(getattr(self.server, 'mission_station', None), 'sid', None):
            raise HTTPException(409, '请先结束任务飞行会话')
        if core and core.mirror:
            raise HTTPException(409, '镜像模式不能操作台架')
        if core and core._threads and not core.running:
            raise HTTPException(409, '原链路正在重连，请先等待设备恢复')

    def _reserve(self, config):
        core = self.server.core
        if core is not None:
            try:
                core.reserve_for_bench(self)
                if config.site=='local' and core.running and core.port.casefold()==config.port.casefold():
                    core.park_usb(self)
                if config.site=='local' and (sys.platform.startswith('linux') and config.port.startswith('/dev/')):
                    from .usb_guard import require_free
                    try:
                        require_free(config.port)
                    except BaseException:
                        core.resume_usb(self)
                        raise
            except (OSError,RuntimeError,subprocess.SubprocessError) as exc:
                core.release_bench(self)
                raise HTTPException(409, str(exc)) from exc
        self._reserved = core

    def _release(self):
        if self._reserved is not None:
            self._reserved.resume_usb(self)
            self._reserved.release_bench(self)
            self._reserved = None

    def select_boot(self, config):
        if config.target!='read' and (not config.confirm or not config.isolated or not config.previous or
                                      config.previous==config.target):
            raise HTTPException(422, '请先读取当前模式，再由操作者确认隔离与复位')
        if not any(d['port']==config.port and d['serial']==config.serial and not d['busy']
                   for d in self.devices(config.site)):
            raise HTTPException(409, '目标 USB 已变更或被占用')
        with self.server._link_lock, self.lock:
            self._need_idle(config)
            self.verified=False
            self._reserve(config)
            self.switching=True
            self.port,self.site=config.port,config.site
        try:
            args=[*self.command(config.site),'--port',config.port,'--serial',config.serial,'--boot',config.target]
            if config.previous:
                args+=['--previous',config.previous]
            try:
                reply=subprocess.run(args,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
                                     timeout=36,creationflags=NO_WINDOW)
                data=json.loads(reply.stdout)
            except (subprocess.SubprocessError,OSError,ValueError) as e:
                raise HTTPException(503, '未确认复位或读取结果，请先重读模式，不要直接重试复位') from e
            if not isinstance(data, dict):
                raise HTTPException(503, '训练机状态格式错误，请核对版本')
            if reply.returncode or data.get('type')!='boot':
                raise HTTPException(409, data.get('error','飞控未确认启动模式'))
            status=data.get('status')
            if (not isinstance(status, dict) or status.get('mode') not in ('auto','pilot','flight') or
                    config.target != 'read' and status['mode'] != config.target):
                raise HTTPException(409, '启动模式与申请不一致，请保持隔离并重新读取')
            return status
        finally:
            with self.server._link_lock, self.lock:
                self._release()
                self.port=None
                self.switching=False

    def start(self, config, operator=''):
        if config.mode=='pilot' and config.scenario!='idle':
            raise HTTPException(422, '真遥控训练不能指定自动杆量场景')
        if config.site == 'local' and not self.status()['local']:
            raise HTTPException(409, '本机缺少共轴动力学库，请先构建或使用完整便携包')
        with self.lock:
            if self.port:
                raise HTTPException(409, '已有训练正在运行或结束中')
        if not any(d['port'] == config.port and d['serial'] == config.serial and not d['busy']
                   for d in self.devices(config.site)):
            raise HTTPException(409, '目标 USB 已变更或被占用，请断开同口遥测再刷新')
        with self.server._link_lock, self.lock:
            self._need_idle(config)
            core = self.server.core
            sid = secrets.token_hex(8)
            name = f'pilot-{time.strftime("%Y%m%d-%H%M%S")}-{sid}.csv'
            target = self.server.OUTPUT_DIR / name
            if config.site == 'remote':
                base = self.remote[1]
                plant, output = base + '/coaxial_plant.dll', base + '/' + name
            else:
                plant, output = str(PLANT), str(target)
            args = [*self.command(config.site), '--pipe', '--monitor', '--mode', config.mode,
                    '--scenario', config.scenario, '--plant', plant, '--output', output,
                    '--port', config.port, '--serial', config.serial, '--yaw-deg', str(config.yaw)]
            if config.noisy:
                args.append('--noisy')
            self._reserve(config)
            try:
                monitor = HilMonitor(config.mode, sid, config.port, core.modules if core else ['monitor','record','analysis'])
            except BaseException:
                self._release()
                raise
            try:
                process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                           stderr=subprocess.DEVNULL, creationflags=NO_WINDOW)
            except (OSError, ValueError, subprocess.SubprocessError) as e:
                monitor.finish()
                self._release()
                raise HTTPException(503, '无法启动训练进程') from e
            self.operator=operator
            self.session, self.port, self.site = sid, config.port, config.site
            self.mode, self.scenario = config.mode, config.scenario
            self.noisy, self.yaw = config.noisy, config.yaw
            self.monitor = monitor
            self.last_record = {}
            self.stamp = self.cursor = 0
            self.buffer.clear()
            self.verified=False
            self.state, self.result, self.process = 'starting', None, process
            self.problem = ''
            self.stop = threading.Event()
            self.pulse = time.monotonic()
            self.thread = threading.Thread(target=self._listen, args=(process, target), daemon=True)
            self.thread.start()
            threading.Thread(target=self._guard, args=(process, self.stop), daemon=True).start()
            return self.status()

    def touch(self, sid, finish=False):
        with self.lock:
            if self.session != sid:
                raise HTTPException(409, '训练会话已切换，旧页面不能影响当前训练')
            if self.port:
                if finish:
                    self.state = 'stopping'
                    self.stop.set()
                else:
                    self.pulse = time.monotonic()
            return self.status()

    def _guard(self, proc, stop):
        while proc.poll() is None and not stop.wait(.65):
            with self.lock:
                if self.process is not proc:
                    return
                if time.monotonic() - self.pulse > 8:
                    self.problem = '训练页面已离线，自动停止'
                    self.state = 'stopping'
                    stop.set()
                    break
            try:
                proc.stdin.write(b'.')
                proc.stdin.flush()
            except (OSError, ValueError):
                break
        try:
            proc.stdin.close()
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            proc.kill()
        except (ValueError, OSError):
            pass

    def _receive_record(self, target, result):
        """按预分配文件名取回原始记录。远端只传回已关闭的 CSV，校验相同才加入本地列表。"""
        if result.get('file') != target.name or result.get('rows') != result.get('frames'):
            raise ValueError('记录名称或行数不符')
        remote = self.site == 'remote'
        path = target.with_suffix('.part') if remote else target
        try:
            if remote:
                alias, base = self.remote
                call(['scp', '-q', *SSH_OPTIONS, f'{alias}:{base}/{target.name}', str(path)], timeout=120)
            with path.open('rb') as stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != result['sha256']:
                    raise ValueError('传输校验失败')
            if remote:
                path.rename(target)
                target.with_suffix('.pilot.json').write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                                             encoding='utf8')
        finally:
            if remote:
                path.unlink(missing_ok=True)

    def _listen(self, proc, target):
        result = dict(error='训练进程中断，未收到上锁确认', locked=False)
        try:
            for line in proc.stdout:
                event = json.loads(line)
                if not isinstance(event,dict):
                    raise ValueError('训练响应必须是对象')
                if event['type'] == 'finish':
                    result = event
                    break
                if event.get('type')=='samples':
                    if not self.verified:
                        raise ValueError('未确认禁输出状态')
                    self.monitor.push(event['rows'])
                elif event.get('type')!='start' or event.get('mode') != self.mode:
                    raise ValueError('训练组件不支持同拍监测')
                with self.lock:
                    if event.get('type')=='start':
                        self.verified=True  # worker 已通过 runmode 和 HIL ON 双重回读
                    if not self.stop.is_set():
                        self.state = 'running'
                    if event['type']=='samples':
                        self.cursor += 1
                        self.buffer.append((self.cursor, event['frame']))
                        self.stamp = time.monotonic()
        except (OSError, KeyError, ValueError, TypeError, OverflowError):
            result['error'] = '训练进程响应无效，请确认训练电脑上的组件版本并保持动力断开'
            self.stop.set()
        finally:
            self.stop.set()
            proc.stdout.close()
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        with self.server._link_lock:
            monitor=self.monitor
            if monitor:
                monitor.finish()
                self.last_record = monitor.record_state().get('last') or {}
                self.monitor=None
            self.verified=False
            self._release()
        if result.get('file'):
            with self.lock:
                self.state = 'saving'
            try:
                self._receive_record(target, result)
            except (ValueError, OSError, KeyError, subprocess.SubprocessError):
                result['file'] = None
                result['error'] = '记录未通过本机校验，请核对训练电脑原件 ' + target.name
        with self.lock:
            if self.last_record:
                result['record'] = {k:v for k,v in self.last_record.items() if k != 'file'}
            if result.get('error') and not result.get('locked'):
                result['error'] += '。未收到上锁回读，请保持动力隔离'
            if self.problem:
                result['reason'] = self.problem
            self.result, self.process, self.port = result, None, None
            self.state = 'error' if result.get('error') or not result.get('locked') else 'finished'

    async def stream(self, sid, after):
        while True:
            with self.lock:
                if sid != self.session:
                    return
                running = self.port is not None
                count = min(max(0, self.cursor-after), len(self.buffer))
                # 慢客户端追不上时跳至最新 2 秒，原频文件不受可视化降采样影响。
                count = min(count, 100)
                rows = [self.buffer[k] for k in range(-count, 0)]
            if rows:
                after = rows[-1][0]
                data = json.dumps([row for _, row in rows], separators=(',', ':'), allow_nan=False)
                yield f'id: {after}\ndata: {data}\n\n'
            if not running:
                return
            await asyncio.sleep(.009)

    def close(self):
        with self.lock:
            self.closing = True
            thread = self.thread
            self.stop.set()
        if thread and thread.is_alive():
            thread.join(9.)


def install(server):
    pilot = Pilot(server)
    app = server.app

    def local(request):
        if not server._is_loopback(request) and not getattr(request.state,'paired',False):
            raise HTTPException(403, '请在 LinkHub 所在电脑操作真遥控训练')

    def owner(request):
        if server._is_loopback(request):
            return ''
        token=request.headers.get('x-linkhub-operator','')
        if not re.fullmatch('[a-f0-9]{32}',token):
            raise HTTPException(403,'请从台架页面重新接入')
        return token

    def check_site(request,args):
        if not server._is_loopback(request) and args.site!='local':
            raise HTTPException(403,'网关只管理本机绑定的飞控')

    @app.get('/api/pilot/status')
    def status(request: Request):
        local(request)
        status=pilot.status()
        status['mirror']=bool(getattr(server.core,'mirror',False))
        if not server._is_loopback(request):
            if status['active'] and pilot.operator!=owner(request):
                raise HTTPException(409,'其他窗口正在管理训练，请从主页面查看遥测')
            status['remote']=False
        return status

    @app.post('/api/pilot/devices')
    async def devices(request: Request):
        args = await _local_body(request, Target, 256)
        check_site(request,args)
        return {'devices': await run_in_threadpool(pilot.devices, args.site)}

    @app.post('/api/pilot/boot')
    async def boot(request: Request):
        args = await _local_body(request, SelectBoot, 512)
        check_site(request,args)
        return await run_in_threadpool(pilot.select_boot, args)

    @app.post('/api/pilot/start')
    async def start(request: Request):
        args = await _local_body(request, Launch, 512)
        check_site(request,args)
        return await run_in_threadpool(pilot.start, args, owner(request))

    @app.post('/api/pilot/stop')
    @app.post('/api/pilot/pulse')
    async def signal(request: Request):
        args = await _local_body(request, Lease, 128)
        if not server._is_loopback(request) and pilot.operator!=owner(request):
            raise HTTPException(403,'训练只能由启动窗口续期或结束')
        return pilot.touch(args.session, request.url.path.endswith('/stop'))

    @app.get('/api/pilot/stream')
    async def stream(request: Request, session: str):
        local(request)
        try:
            after = max(0, int(request.headers.get('last-event-id', '0')))
        except ValueError:
            after = 0
        return StreamingResponse(pilot.stream(session, after), media_type='text/event-stream',
                                 headers={'Cache-Control': 'no-store', 'X-Accel-Buffering': 'no'})

    return pilot
