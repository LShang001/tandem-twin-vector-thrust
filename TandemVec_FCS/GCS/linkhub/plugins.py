# -*- coding: utf-8 -*-
"""LinkHub 插件层：把「功能模块开关」升级成可插拔插件架构。

@file    linkhub/plugins.py
@module  GCS/LinkHub（插件宿主）
@brief   三层发现（builtin 适配器 / 仓库 plugins/ / 用户目录 plugins/）+
         统一 manifest + 路由分发 + 钩子 + 面板清单，新功能=丢一个目录。
@details 外部插件目录结构：
           <plugins>/<id>/plugin.py      暴露 MANIFEST dict，可选 register(host)
           <plugins>/<id>/web/*.js       面板 ES module，挂载到 /plugins/<id>/
         MANIFEST 字段：
           id/name/version/description   基本信息
           needs                         依赖的 module id 列表（缺则拒绝启用）
           api                           [(method, subpath, handler)]，
                                         handler(req: dict, core) -> dict
           widgets                       [{id,name,group,need,w,h,url}]
           hooks                         {'on_tick': fn(msg), 'on_frame': fn(func,payload)}
           settings                      {key: {'type':'string|number|boolean',
                                         'label':..., 'default':...}}
@note    ★ 插件在进程内执行：用户目录插件等同信任本机代码，UI 必须标 source 与路径。
         ★ builtin 适配器只登记 manifest，路由仍走 server 原实现，不搬代码。
         ★ 禁用插件 = 摘路由 + 摘钩子 + 面板清单移除，存储 desired 便于恢复。
"""
from __future__ import annotations

import importlib.util
import os
import sys
import threading
from pathlib import Path

REPO_PLUGINS = Path(__file__).resolve().parent / 'plugins'


def user_plugins_dir() -> Path:
    """@brief 用户插件目录：%APPDATA%/UniGNC/linkhub/plugins（与配置同根）"""
    base = (os.environ.get('APPDATA') or os.environ.get('XDG_CONFIG_HOME')
            or str(Path.home() / '.config'))
    return Path(base) / 'UniGNC' / 'linkhub' / 'plugins'


class PluginHost:
    """插件宿主：发现 / 启停 / 分发 / 钩子 / 清单。线程安全（锁保护字典）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._plugins: dict[str, dict] = {}
        self._auto_off: set[str] = set()   # 因依赖模块关闭而被联动禁用的

    # ---------- 登记 ----------
    def register(self, manifest: dict, source: str, path: str = '',
                 module=None, enabled: bool = True) -> dict:
        mid = str(manifest.get('id') or '').strip()
        if not mid:
            raise ValueError('插件 manifest 缺 id')
        with self._lock:
            self._plugins[mid] = {
                'manifest': dict(manifest), 'source': source, 'path': path,
                'module': module, 'enabled': bool(enabled),
            }
            return self._plugins[mid]

    def register_builtin(self, mid: str, name: str, description: str = '',
                         needs: list | None = None) -> None:
        """@brief builtin 适配器：只登记能力声明，路由留在 server 原实现"""
        self.register({'id': mid, 'name': name, 'version': 'builtin',
                       'description': description, 'needs': needs or [],
                       'api': [], 'widgets': [], 'hooks': {}, 'settings': {}},
                      'builtin')

    # ---------- 发现 ----------
    def load_dirs(self, enabled_cfg: dict) -> list[dict]:
        """@brief 扫仓库与用户两层插件目录；坏插件记录错误不炸宿主"""
        found = []
        for source, root in (('repo', REPO_PLUGINS), ('user', user_plugins_dir())):
            if not root.is_dir():
                continue
            for d in sorted(root.iterdir()):
                pf = d / 'plugin.py'
                if not d.is_dir() or not pf.is_file():
                    continue
                mid = d.name
                try:
                    spec = importlib.util.spec_from_file_location(
                        f'linkhub_plugin_{mid}', pf)
                    mod = importlib.util.module_from_spec(spec)
                    sys.modules[spec.name] = mod
                    spec.loader.exec_module(mod)
                    manifest = dict(getattr(mod, 'MANIFEST', {}))
                    manifest.setdefault('id', mid)
                    manifest.setdefault('name', mid)
                    manifest.setdefault('version', '0')
                    manifest.setdefault('needs', [])
                    manifest.setdefault('api', [])
                    manifest.setdefault('widgets', [])
                    manifest.setdefault('hooks', {})
                    manifest.setdefault('settings', {})
                    if hasattr(mod, 'register'):
                        mod.register(self)
                    enabled = bool(enabled_cfg.get(mid, True))
                    self.register(manifest, source, str(d), mod, enabled)
                    found.append({'id': mid, 'source': source, 'path': str(d),
                                  'enabled': enabled})
                except Exception as exc:  # 坏插件隔离：登记错误态供 UI 显示
                    self.register({'id': mid, 'name': mid, 'version': 'error',
                                   'description': f'加载失败: {exc}',
                                   'needs': [], 'api': [], 'widgets': [],
                                   'hooks': {}, 'settings': {}},
                                  source, str(d), None, False)
                    found.append({'id': mid, 'source': source, 'path': str(d),
                                  'enabled': False, 'error': str(exc)})
        return found

    # ---------- 启停 ----------
    def set_enabled(self, mid: str, on: bool, modules: set) -> tuple[bool, str]:
        with self._lock:
            p = self._plugins.get(mid)
            if not p:
                return False, f'未知插件: {mid}'
            if on:
                missing = [n for n in p['manifest'].get('needs', [])
                           if n not in modules]
                if missing:
                    return False, '缺少依赖模块: ' + ', '.join(missing)
            p['enabled'] = bool(on)
            if on:
                self._auto_off.discard(mid)
            return True, ''

    def sync_modules(self, modules: set) -> None:
        """@brief 模块开关联动：依赖缺失自动禁用，依赖恢复自动回启"""
        with self._lock:
            for mid, p in self._plugins.items():
                needs = p['manifest'].get('needs', [])
                if not needs:
                    continue
                ok = all(n in modules for n in needs)
                if not ok and p['enabled']:
                    p['enabled'] = False
                    self._auto_off.add(mid)
                elif ok and mid in self._auto_off:
                    p['enabled'] = True
                    self._auto_off.discard(mid)

    # ---------- 查询 / 分发 ----------
    def describe(self) -> list[dict]:
        with self._lock:
            out = []
            for mid, p in self._plugins.items():
                m = p['manifest']
                out.append({
                    'id': mid, 'name': m.get('name', mid),
                    'version': m.get('version', ''),
                    'description': m.get('description', ''),
                    'source': p['source'], 'path': p['path'],
                    'needs': m.get('needs', []),
                    'enabled': p['enabled'],
                    'settings': m.get('settings', {}),
                    'widgets': [w.get('id') for w in m.get('widgets', [])],
                    'api': [{'method': a[0], 'path': f'/api/ext/{mid}/{a[1]}'}
                            for a in m.get('api', [])],
                })
            return sorted(out, key=lambda x: (x['source'] != 'builtin', x['id']))

    def dispatch(self, mid: str, subpath: str, method: str,
                 req: dict, core):
        with self._lock:
            p = self._plugins.get(mid)
            if not p or not p['enabled']:
                return None, '插件未启用或不存在'
            target = None
            for m, sp, handler in p['manifest'].get('api', []):
                if m.upper() == method.upper() and sp.strip('/') == subpath.strip('/'):
                    target = handler
                    break
        if target is None:
            return None, f'插件 {mid} 无此接口: {method} {subpath}'
        # 锁外执行：慢插件接口不能阻塞清单查询、启停与每拍的钩子分发
        return target(req, core), ''

    def tick(self, msg: dict) -> None:
        with self._lock:
            hooks = [p['manifest'].get('hooks', {}).get('on_tick')
                     for p in self._plugins.values() if p['enabled']]
        for fn in hooks:
            if not fn:
                continue
            try:
                fn(msg)
            except Exception:
                pass  # 插件钩子异常不拖垮遥测推流

    def widgets(self, builtin: list[dict]) -> list[dict]:
        out = list(builtin)
        with self._lock:
            for p in self._plugins.values():
                if p['enabled']:
                    out.extend(p['manifest'].get('widgets', []))
        return out


HOST = PluginHost()