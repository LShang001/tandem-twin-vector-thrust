"""@file routes.py
@module LinkHub/天枢工作区接口
@brief 按模块与客户端来源开放会话、供应商及运行控制。
@details Agent 与普通遥测共享同源检查，本机凭据、会话与操作确认不随广播分发。
@frame N/A @units 进度游标为事件编号
"""
from __future__ import annotations

from collections import OrderedDict
import re
from fastapi import APIRouter, Request, HTTPException, Depends
from fastapi.responses import JSONResponse
from .providers import discover
from .registry import GROUPS
from .runtime import Hub, command

LAN_GROUPS = {k:v for k,v in GROUPS.items() if k in ('workspace','monitor','records','analysis','params')}


def install(host):
    local=Hub(host)
    peers=OrderedDict()
    local.peers=peers

    def check(request:Request):
        if not local.enabled():
            raise HTTPException(403,'请在设置中启用天枢智能助手')
        if host._is_loopback(request) or getattr(host,'_open_access',lambda:False)():
            return local
        if not getattr(request.state,'paired',False):
            raise HTTPException(403,'请先配对')
        # 随机工作区标识按客户端隔离，局域网用户不能枚举其他用户或本机的会话。
        key=request.headers.get('x-linkhub-workspace','')
        if not re.fullmatch('[a-f0-9]{32}',key):
            raise HTTPException(400,'请刷新页面，创建独立的天枢工作区')
        with local.lock:
            if key not in peers:
                if len(peers)>=32:
                    idle=next((k for k,h in peers.items() if not h.running()),None)
                    if idle is None:
                        raise HTTPException(429,'天枢工作区繁忙')
                    del peers[idle]
                peer=Hub(host,workspace=host._app_data_dir()/'assistant'/'lan'/key)
                peer.providers=local.providers
                peers[key]=peer
            peers.move_to_end(key)
            return peers[key]

    router=APIRouter(prefix='/api/agent')

    def safe(fn,*args,**kw):
        try:
            return {'ok':True,**fn(*args,**kw)}
        except (ValueError,RuntimeError,TypeError,KeyError,OSError) as exc:
            text=str(exc) if type(exc) in (ValueError,RuntimeError) else '请求无效或本机数据无法读取'
            return host._err(text,400)

    @router.get('/status')
    def status(hub=Depends(check)):
        issue=''
        try:
            command()
        except ValueError as e:
            issue=str(e)
        with hub.lock:
            current=hub.active
            groups=GROUPS if hub is local else LAN_GROUPS
            profiles=hub.providers.public()
            if hub is not local:
                profiles=dict(active=profiles['active'],profiles=[{k:p[k] for k in ('id','name','model','ready')}
                              for p in profiles['profiles']])
            return dict(ok=True,local=hub is local,runtimeError=issue,groups=groups,providers=profiles,
                        tools=[dict(name=t.name,title=t.title,group=t.group,module=t.module,description=t.description,
                                    enabled=not t.module or t.module in host.core.modules) for t in hub.registry.tools.values() if t.group in groups],
                        active=dict(run=current.id,session=current.doc['id']) if hub.running() else None)

    @router.post('/providers/{action}')
    def providers(action:str,body:dict, hub=Depends(check)):
        if hub is not local:
            return host._err('供应商和密钥仅在服务主机管理',403)
        if action=='models':
            return safe(lambda:dict(models=discover(hub.providers.runtime(body.get('id')))))
        with hub.lock:
            if hub.running():
                return host._err('请先等待当前任务完成或停止',409)
            if action=='save':
                return safe(hub.providers.save,body)
            if action in ('select','delete'):
                return safe(hub.providers.select,body.get('id'),action=='delete')
            return host._err('未知配置操作')

    @router.get('/preferences')
    def preferences(hub=Depends(check)):
        return dict(ok=True, **hub.preferences())

    @router.post('/preferences')
    def save_preferences(body:dict, hub=Depends(check)):
        with hub.lock:
            return safe(hub.save_preferences, body)

    @router.get('/sessions')
    def sessions(hub=Depends(check)):
        return dict(ok=True,items=hub.sessions.list())

    @router.get('/sessions/{sid}')
    def session(sid:str, hub=Depends(check)):
        return safe(hub.sessions.load,sid)

    @router.post('/sessions/{sid}/{action}')
    def change(sid:str,action:str,body:dict, hub=Depends(check)):
        with hub.lock:
            if hub.running() and hub.active.doc['id']==sid:
                return host._err('会话仍在运行',409)
            return safe(hub.sessions.change,sid,action,body.get('title',''))

    @router.post('/run')
    def start(body:dict, hub=Depends(check)):
        if hub is local:
            return safe(hub.start,body)
        groups=body.get('groups',[])
        if not isinstance(groups,list) or any(type(g) is not str or g not in LAN_GROUPS for g in groups):
            return host._err('远程天枢仅开放只读工具，不授予控制权限',403)
        with local.lock:
            if sum(1 for h in peers.values() if h.running())>=3:
                return host._err('远程分析正在运行，请稍后重试',429)
            return safe(hub.start,body)

    @router.get('/run/{task}')
    def poll(task:str,since:int=0, hub=Depends(check)):
        active=hub.active
        if not active or task!=active.id:
            return host._err('当前任务已更换，请从会话列表重新打开',404)
        return JSONResponse({'ok':True,**active.snapshot(since)},headers={'Cache-Control':'no-store'})

    @router.post('/run/{task}/{action}')
    def operate(task:str,action:str,body:dict, hub=Depends(check)):
        with hub.lock:
            active=hub.active
            if not hub.running() or task!=active.id:
                return host._err('任务已结束或已变更',409)
            try:
                if action=='confirm':
                    active.decide(body.get('token'),body.get('allow'),body.get('ground'),body.get('flight'))
                elif action=='cancel':
                    active.cancel()
                elif action in ('steer','followUp'):
                    active.enqueue(action,body.get('text'))
                elif action == 'mode':
                    active.set_mode(body.get('steeringMode'))
                else:
                    return host._err('未知操作')
            except (ValueError,OSError) as exc:
                return host._err(str(exc),409)
            return dict(ok=True)

    host.app.include_router(router)
    return local
