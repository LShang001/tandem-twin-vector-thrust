"""@file build_info.py
@module LinkHub/构建指纹读取
@brief 读取发行包内的 build_info.json，为状态接口和网页顶栏提供可区分的构建身份。
@details 源码运行没有 build_info.json 时返回 kind=source、tag=src；不在服务启动时调用 git。
@frame N/A
@units N/A
@ref tools/linkhub_release.py
"""
from __future__ import annotations

import json
from pathlib import Path
import sys


def candidate_paths() -> list[Path]:
    """候选位置：PyInstaller exe 同目录、模块同目录、ARM64 网关版本目录根。"""
    here = Path(__file__).resolve()
    paths = [Path(sys.executable).resolve().parent / 'build_info.json',
             here.parent / 'build_info.json']
    if len(here.parents) > 3:
        paths.append(here.parents[3] / 'build_info.json')
    return paths


def load_build_info(app_version: str, paths: list[Path] | None = None) -> dict:
    """优先取有效 JSON；文件缺失或损坏时回退为 source 身份，不阻断服务启动。"""
    for path in paths if paths is not None else candidate_paths():
        try:
            if not path.is_file():
                continue
            data = json.loads(path.read_text(encoding='utf-8'))
            if not isinstance(data, dict) or not isinstance(data.get('version'), str):
                continue
            info = {
                'version': data['version'],
                'kind': data.get('kind') or 'test',
                'commit': data.get('commit'),
                'short': data.get('short') or 'pkg',
                'dirty': bool(data.get('dirty')),
                'built_at': data.get('built_at'),
                'shell_version': data.get('shell_version'),
                'tag': data.get('tag') or ('g' + str(data.get('short') or 'pkg')),
            }
            info['mismatch'] = (info['version'] != app_version or
                                bool(info['shell_version'] and info['shell_version'] != info['version']))
            return info
        except (OSError, ValueError):
            continue
    return {'version': app_version, 'kind': 'source', 'commit': None, 'short': 'src',
            'dirty': None, 'built_at': None, 'shell_version': None, 'tag': 'src', 'mismatch': False}
