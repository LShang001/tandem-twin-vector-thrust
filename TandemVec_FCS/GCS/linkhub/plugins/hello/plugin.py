# -*- coding: utf-8 -*-
"""@file plugins/hello/plugin.py
@module LinkHub/示例插件
@brief 提供回显和求和接口。
@details 通过插件宿主注册扩展，无需更改服务核心。
@frame N/A
@units N/A

@api     GET  /api/ext/hello/echo   回 {pong, tick, query}
@api     POST /api/ext/hello/sum    收 {a, b} 回 {sum}
@widget  /plugins/hello/web/hello.js  面板：tick 计数 + 两个按钮调上述接口
"""
from __future__ import annotations

import time

_STATE = {'ticks': 0, 'started': time.time()}


def _echo(req: dict, core) -> dict:
    return {'pong': True, 'tick': _STATE['ticks'],
            'uptime_s': round(time.time() - _STATE['started'], 1),
            'query': req}


def _sum(req: dict, core) -> dict:
    try:
        a, b = float(req.get('a', 0)), float(req.get('b', 0))
    except (TypeError, ValueError):
        return {'error': 'a/b 必须是数字'}
    return {'sum': a + b}


def _on_tick(msg: dict) -> None:
    _STATE['ticks'] += 1


MANIFEST = {
    'id': 'hello',
    'name': '示例插件',
    'version': '1.0.0',
    'description': '插件架构自检示例：echo/sum 接口 + 一个面板，丢目录即生效。',
    'needs': [],
    'api': [('GET', 'echo', _echo), ('POST', 'sum', _sum)],
    'widgets': [{'id': 'hello', 'name': '示例插件', 'group': '系统',
                 'need': None, 'w': 3, 'h': 1.5,
                 'url': '/plugins/hello/web/hello.js'}],
    'hooks': {'on_tick': _on_tick},
    'settings': {'greeting': {'type': 'string', 'label': '问候语',
                              'default': 'hello plugin'}},
}