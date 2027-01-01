#!/usr/bin/env python3
"""@file linkhub_release.py
@module 工具/LinkHub 发行版本与构建指纹
@brief 统一计算 LinkHub 构建指纹、产物命名并写出包内版本清单，防止测试包与正式包混淆。
@details 正式包要求 LinkHub 打包输入路径 git 干净；dirty 构建自动降级为 test 并进入测试目录。
@frame N/A
@units N/A
@ref TandemVec_FCS/GCS/linkhub/README.md 版本与发行管理
"""
from __future__ import annotations

import argparse
import ast
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys


APP_VERSION_REL = Path('TandemVec_FCS/GCS/linkhub/__init__.py')
SCOPED_INPUTS = (
    'TandemVec_FCS/GCS/linkhub',
    'TandemVec_FCS/GCS/server',
    'TandemVec_FCS/GCS/web',
    'TandemVec_FCS/GCS/requirements.txt',
    'TandemVec_FCS/test_host/fw_sil',
    'tools/hil/pilot_bench.py',
    'tools/hil/mission_bench.py',
    'simulations/vector-thrust-lab/src/core',
)


def app_version(root: Path) -> str:
    """静态读取包版本，不导入会读用户配置的服务模块。"""
    tree = ast.parse((root / APP_VERSION_REL).read_text(encoding='utf-8'))
    values = [node.value.value for node in tree.body
              if isinstance(node, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == '__version__' for t in node.targets)
              and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str)]
    if len(values) != 1:
        raise ValueError('__init__.py 必须包含唯一的字符串 __version__')
    return values[0]


def git_state(root: Path, paths: tuple[str, ...] = SCOPED_INPUTS) -> dict:
    """返回 HEAD 短哈希与打包输入范围内是否脏（忽略其他无关目录改动）。"""
    def run(*args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(['git', '-C', str(root), *args],
                              capture_output=True, text=True, encoding='utf-8', errors='replace')

    rev = run('rev-parse', '--verify', 'HEAD')
    if rev.returncode != 0 or not rev.stdout.strip():
        return {'commit': None, 'short': 'nogit', 'dirty': True}
    full = rev.stdout.strip()
    status = run('status', '--porcelain=v1', '--untracked-files=all', '--', *paths)
    dirty = status.returncode != 0 or bool(status.stdout.strip())
    return {'commit': full, 'short': full[:10], 'dirty': dirty}


def build_stamp(root: Path, kind: str = 'release', allow_dirty: bool = False,
                shell_version: str | None = None, built_at: str | None = None,
                git: dict | None = None) -> dict:
    """构造构建指纹；非干净代码绝不能产出 kind=release 的正式包。"""
    if kind not in ('release', 'test'):
        raise ValueError(f'未知发行类型 {kind}，只能是 release 或 test')
    state = dict(git) if git is not None else git_state(root)
    dirty = bool(state['dirty'])
    if kind == 'release' and dirty and not allow_dirty:
        raise ValueError('LinkHub 打包输入存在未提交改动，拒绝生成正式发行包；请先提交，或改用测试模式（-TwinPortable / -AllowDirty）。')
    effective_kind = 'release' if (kind == 'release' and not dirty) else 'test'
    short = str(state['short'])
    tag = f'g{short}' + ('-dirty' if dirty else '')
    version = app_version(root)
    return {
        'schema': 'linkhub.build/1',
        'version': version,
        'kind': effective_kind,
        'requested_kind': kind,
        'commit': state['commit'],
        'short': short,
        'dirty': dirty,
        'tag': tag,
        'built_at': built_at or datetime.now().astimezone().isoformat(timespec='seconds'),
        'shell_version': shell_version,
    }


def package_dirname(stamp: dict, timestamp: str | None = None) -> str:
    """正式包固定 UniGNC-LinkHub-Portable-<ver>；测试包一律 Test-Portable 开头。"""
    version = stamp['version']
    if stamp['kind'] == 'release':
        return f'UniGNC-LinkHub-Portable-{version}'
    stamp_time = timestamp or datetime.now().strftime('%Y%m%d-%H%M%S')
    dirty_part = '-dirty' if stamp['dirty'] else ''
    return f"Test-Portable-v{version}-g{stamp['short']}{dirty_part}-{stamp_time}"


def summary_text(stamp: dict) -> str:
    is_release = stamp['kind'] == 'release'
    lines = [
        'LinkHub 包构建信息（自动生成，请勿手改）',
        f"包类型：{'正式发行包' if is_release else '测试包（非正式发行，禁止冒充正式版外发）'}",
        f"应用版本：{stamp['version']}",
        f"构建标记：{stamp['tag']}",
        f"源码提交：{stamp['commit'] or '未知'}",
        f"LinkHub 输入是否含未提交改动：{'是（dirty）' if stamp['dirty'] else '否'}",
        f"构建时间：{stamp['built_at']}",
    ]
    shell_version = stamp.get('shell_version')
    if shell_version:
        lines.append(f"Tauri 壳版本：{shell_version}" + ('（与源码清单不一致，复用了旧壳！）' if shell_version != stamp['version'] else ''))
    if is_release:
        lines.append('分发方式：整个目录压成 zip 外发（或同次构建生成的 NSIS 安装器），勿单独拷 EXE。')
    return '\n'.join(lines) + '\n'


def write_stamp(dest: Path, stamp: dict) -> None:
    dest.mkdir(parents=True, exist_ok=True)
    (dest / 'build_info.json').write_text(
        json.dumps(stamp, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    (dest / '版本说明.txt').write_text(summary_text(stamp), encoding='utf-8-sig')


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)
    for name in ('stamp', 'name', 'write'):
        p = sub.add_parser(name)
        p.add_argument('--root', type=Path, required=True)
        p.add_argument('--kind', choices=('release', 'test'), default='release')
        p.add_argument('--allow-dirty', action='store_true')
        p.add_argument('--shell-version', default=None)
        if name == 'write':
            p.add_argument('--dest', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        stamp = build_stamp(args.root.resolve(), kind=args.kind, allow_dirty=args.allow_dirty,
                            shell_version=args.shell_version)
    except ValueError as exc:
        print(f'LinkHub 版本检查拒绝：{exc}', file=sys.stderr)
        return 2
    if args.cmd == 'stamp':
        print(json.dumps(stamp, ensure_ascii=False))
    elif args.cmd == 'name':
        print(package_dirname(stamp))
    else:
        write_stamp(args.dest.resolve(), stamp)
        print(json.dumps(stamp, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
