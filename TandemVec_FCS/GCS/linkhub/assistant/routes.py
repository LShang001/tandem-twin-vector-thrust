"""@file routes.py
@module LinkHub/天枢 本机接口
@brief 按模块与客户端来源开放会话、供应商及运行控制。
@details Agent 与普通遥测共享同源检查，本机凭据、会话与操作确认不随广播分发。
@frame N/A @units 进度游标为事件编号
"""
from __future__ import annotations

from fastapi import APIRouter, Request, HTTPException, Depends
from fastapi.responses import JSONResponse
from .providers import discover
from .registry import GROUPS
from .runtime import Hub, command


def install(host):
    hub=Hub(host)

    def check(request:Request):
        if not host._is_loopback(request):
            raise HTTPException(403,'天枢助手仅向 LinkHub 所在电脑开放')
        if not hub.enabled():
            raise HTTPException(403,'请在设置中启用天枢智能助手')

    router=APIRouter(prefix='/api/agent',dependencies=[Depends(check)])

    def safe(fn,*args,**kw):
        try:
            return {'ok':True,**fn(*args,**kw)}
        except (ValueError,RuntimeError,TypeError,KeyError,OSError) as exc:
            text=str(exc) if type(exc) in (ValueError,RuntimeError) else '请求无效或本机数据无法读取'
            return host._err(text,400)

    @router.get('/status')
    def status():
        issue=''
        try:
            command()
        except ValueError as e:
            issue=str(e)
        with hub.lock:
            current=hub.active
            return dict(ok=True,runtimeError=issue,groups=GROUPS,providers=hub.providers.public(),
                        tools=[dict(name=t.name,title=t.title,group=t.group,module=t.module,description=t.description,
                                    enabled=not t.module or t.module in host.core.modules) for t in hub.registry.tools.values()],
                        active=dict(run=current.id,session=current.doc['id']) if hub.running() else None)

    @router.post('/providers/{action}')
    def providers(action:str,body:dict):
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
    def preferences():
        return dict(ok=True, **hub.preferences())

    @router.post('/preferences')
    def save_preferences(body:dict):
        with hub.lock:
            return safe(hub.save_preferences, body)

    @router.get('/sessions')
    def sessions():
        return dict(ok=True,items=hub.sessions.list())

    @router.get('/sessions/{sid}')
    def session(sid:str):
        return safe(hub.sessions.load,sid)

    @router.post('/sessions/{sid}/{action}')
    def change(sid:str,action:str,body:dict):
        with hub.lock:
            if hub.running() and hub.active.doc['id']==sid:
                return host._err('会话仍在运行',409)
            return safe(hub.sessions.change,sid,action,body.get('title',''))

    @router.post('/run')
    def start(body:dict):
        return safe(hub.start,body)

    @router.get('/run/{task}')
    def poll(task:str,since:int=0):
        active=hub.active
        if not active or task!=active.id:
            return host._err('当前任务已更换，请从会话列表重新打开',404)
        return JSONResponse({'ok':True,**active.snapshot(since)},headers={'Cache-Control':'no-store'})

    @router.post('/run/{task}/{action}')
    def operate(task:str,action:str,body:dict):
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
    return hub
