"""@file registry.py
@module LinkHub/天枢 工具注册
@brief 以受控工具表连接天枢 和现有功能模块。
@details 模型只看到用户开放的数据域，每次调用都在宿主重新验证参数和模块状态。
@frame N/A @units 由工具参数描述
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import re
from typing import Callable

GROUPS = {
    'flight': '申请单次航点飞行（逐次确认）',
    'workspace': '工作台与使用说明', 'monitor': '遥测与告警', 'records': '所选记录',
    'analysis': '波形与频域', 'params': '参数目录', 'diagnostics': '诊断与校准',
    'actions': '申请本机操作', 'device': '申请飞控操作',
    'library': '读取本机记录库（按文件名自主选日志）',
}


def string(description, limit=100):
    return dict(type='string', description=description, minLength=1, maxLength=limit)


def choice(*values):
    return dict(type='string', enum=list(values))


def number(low, high, description='', integer=False):
    return dict(type='integer' if integer else 'number', minimum=low, maximum=high, description=description)


def _validate(schema, value):
    kind = schema['type']
    if kind == 'object':
        return (type(value) is dict and set(schema['required']) <= value.keys() <= schema['properties'].keys()
                and all(_validate(schema['properties'][key], item) for key,item in value.items()))
    if kind == 'string':
        return (isinstance(value, str) and schema.get('minLength', 0) <= len(value) <= schema.get('maxLength', 512)
                and ('enum' not in schema or value in schema['enum']))
    if kind == 'boolean':
        return isinstance(value, bool)
    if kind == 'array':
        return (isinstance(value, list) and 0 < len(value) <= schema['maxItems']
                and all(_validate(schema['items'], x) for x in value))
    if kind in ('number', 'integer'):
        return (type(value) in ((int,) if kind == 'integer' else (float, int))
                and schema['minimum'] <= value <= schema['maximum'] and math.isfinite(value))
    return False


@dataclass(frozen=True)
class Tool:
    name: str
    title: str
    group: str
    module: str
    description: str
    schema: dict
    fn: Callable

    def definition(self):
        return dict(name=self.name, description=self.description, parameters=self.schema)


class Registry:
    """按域注册，独立声明功能依赖。写操作由受信任宿主执行确认流程。"""
    def __init__(self):
        self.tools = {}

    def tool(self, group, module, title, description, *, required=(), **fields):
        def register(fn):
            name = fn.__name__
            if group not in GROUPS or name in self.tools or not re.fullmatch('[a-z][a-z_0-9]{1,52}', name):
                raise ValueError('无效或重复的工具注册')
            if not set(required) <= fields.keys():
                raise ValueError('必填参数未定义')
            props = {}
            for k, spec in fields.items():
                spec = dict(spec)
                if k not in required and spec.get('type') == 'string':
                    spec['minLength'] = 0
                props[k] = spec
            # 若工具没有任何参数，避免附加参数被模型伪造：保留 additionalProperties=False
            schema = dict(type='object', properties=props, required=list(required), additionalProperties=False)
            self.tools[name] = Tool(name, title, group, module, description, schema, fn)
            return fn
        return register

    def enabled(self, groups, modules):
        return [t for t in self.tools.values() if t.group in groups and (not t.module or t.module in modules)]

    def invoke(self, ctx, name, args):
        tool = self.tools.get(name)
        if not tool or tool not in self.enabled(ctx.groups, ctx.core.modules):
            raise ValueError('工具未授权或依赖模块已关闭')
        if getattr(ctx.core, 'mirror', False) is True and tool.group in ('flight','device'):
            raise ValueError('镜像模式禁止执行实机操作')
        if getattr(ctx.core, 'hil_mode', None) and tool.group in ('flight', 'device', 'actions', 'diagnostics'):
            raise ValueError('HIL 会话只允许查看和分析，不能操作飞控、回放或调试')
        schema = tool.schema
        if (not isinstance(args, dict) or not set(schema['required']) <= args.keys()
                or not args.keys() <= schema['properties'].keys()
                or not all(_validate(schema['properties'][k], v) for k,v in args.items())):
            raise ValueError('工具参数不符合约定')
        if ctx.cancelled():
            raise ValueError('任务已取消')
        result = tool.fn(ctx, **args)
        if len(json.dumps(result, ensure_ascii=False, allow_nan=False)) > 16000:
            raise ValueError('结果过长，请指定更少的通道或缩小查询范围')
        return result


def create_registry():
    from . import analysis, management, observations, operations, flight
    registry = Registry()
    for module in (observations, analysis, operations, management, flight):
        module.register(registry)
    return registry
