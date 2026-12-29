"""@file flight.py
@module 天枢/逐航线授权
@brief 模型给出结构化目标点，地面站冻结路线，用户逐次核对并一次性转交前台控制。
@frame NED 的 D 取反，北东上相对飞手授权点
@units m、s、m/s
@ref PROTOCOL-001
"""
from __future__ import annotations

import copy
import secrets
import threading
import time

from ..mission_plan import plan
from .registry import choice, number


class FlightGrant:
    """仅保留当前一次授权。操作句柄不会进入模型上下文、会话存档或日志。"""
    def __init__(self):
        self.lock = threading.Lock()
        self.pending = None

    def grant(self, ctx, target, spec):
        with self.lock:
            token = secrets.token_urlsafe(32)
            self.pending = (token, time.monotonic()+12, ctx, target, copy.deepcopy(spec))
            return token

    def take(self, token, host):
        with self.lock:
            if (not self.pending or not isinstance(token, str) or not token.isascii() or
                    not secrets.compare_digest(token, self.pending[0])):
                raise ValueError('没有可用的天枢任务授权')
            _, expires, ctx, target, spec = self.pending
            self.pending = None
        if (time.monotonic() >= expires or ctx.host is not host or ctx.cancelled() or
                ctx.identity != ctx.connection() or not {'agent','monitor'} <= set(ctx.core.modules)):
            raise ValueError('授权已失效或连接已变化')
        if target == 'aircraft' and ctx.source() != 'live':
            raise ValueError('只允许使用已核实的实时串口')
        return target, spec


def register(reg):
    fields = dict(n=number(-30,30,'相对悬停点的北向米数'), e=number(-30,30,'东向米数'),
                  up=number(-5,5,'相对高度，向上为正'),speed=number(.2,1,'参考速度 m/s'),
                  hold=number(0,20,'驻留秒数'))
    row = dict(type='object', properties=fields, required=['n','e','up'], additionalProperties=False)

    @reg.tool('flight', 'monitor', '申请执行航点任务',
              '按用户明确给定的局部北、东、上米制目标申请一次飞行。默认选 simulate。只有用户明确要求实机才可选 aircraft。'
              '仅当用户明确要求任务完成后返航时才设置 return_home=true，保持高度返航至地面起飞点上方。不能解锁、起降或持续遥控。授权后由可见的任务页接管。不得把授权或上传描述为飞行已完成。',
              required=['target','points'], target=choice('simulate','aircraft'),
              return_home=dict(type='boolean',description='末点后原高度返回飞控起飞点上方，默认关闭'),
              points=dict(type='array',items=row,maxItems=128))
    def fly_waypoints(ctx, target, points, return_home=False):
        if getattr(ctx,'flight_asked',False):
            raise ValueError('每次提问限一次航线申请')
        ctx.flight_asked = True
        if target=='aircraft' and (ctx.source()!='live' or ctx.identity!=ctx.connection() or
                ctx.core.mode!='telemetry' or ctx.core._board_port):
            raise ValueError('请先连接实际飞控并退出回放、板载读取和 DBG')
        spec = dict(points=[{'speed':.5,'hold':0,**p} for p in points],zones=[],detour=True,return_home=return_home)
        info = plan(spec)
        # 屏幕确认、提交和飞控接收均使用同一组厘米、十分之一秒和厘米每秒量化值。
        spec['points']=[{k:p[k] for k in ('n','e','up','speed','hold')} for p in info['route']]
        real = target=='aircraft'
        details = dict(target=target, port=ctx.core.port if real else '共轴闭环 SIL',
                       protocol=ctx.core.protocol if real else 'SIL',length=info['length'],seconds=info['seconds'],
                       points=spec['points'],return_home=return_home)
        if not ctx.confirm('实机 · 授权天枢执行此航线' if real else '仿真 · 授权天枢执行此航线',details):
            raise ValueError('未取得本次航线授权')
        if ctx.identity!=ctx.connection() or ctx.cancelled():
            raise ValueError('已取消或目标设备改变')
        ctx.flight_grant=ctx.host.flight_grants.grant(ctx,target,spec)
        return dict(approved=True,target=target,points=len(points),return_home=return_home,status='已授权等待前台接管，尚未确认启动')
