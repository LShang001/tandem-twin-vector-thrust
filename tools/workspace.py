#!/usr/bin/env python3
"""@file workspace.py
@module 工具/工作区管理
@brief 建立任务目录、检查临时目录和生成本机产物导航。默认只读，不清理文件。
@details 索引仅包含本地相对路径和实验状态。旧文件用归档的原路径清单查找，不解包也不执行。
@frame N/A @units 文件数、字节
"""
from __future__ import annotations

import argparse
import csv
from datetime import date
from html import escape
import json
import os
from pathlib import Path
import re
import tempfile
from urllib.parse import quote

if __package__:
    from . import run_evidence
else:
    import run_evidence

ROOT = Path(__file__).resolve().parents[1]
CATEGORIES = ('verify', 'experiment', 'rsi')
TMP_DIRS = {'work', 'build', 'checks', 'screens', 'logs', 'cache', 'linkhub-sil', 'linkhub-guidance', 'runs'}


def new_task(root: Path, name: str) -> Path:
    """只接受短名称，拒绝路径和已存在目录。"""
    if not re.fullmatch(r'[a-zA-Z0-9一-鿿][a-zA-Z0-9一-鿿_-]{0,47}', name):
        raise ValueError('任务名限 1 至 48 个汉字、英文字母、数字、短横线或下划线')
    parent = root / 'tmp/work'
    if parent.resolve() != parent:
        raise ValueError('任务目录不能经链接重定向')
    folder = parent / f'{date.today().isoformat()}-{name}'
    folder.mkdir(parents=True)
    return folder


def loose(root: Path) -> list[str]:
    """仅列第一层。未分类不代表可删除。"""
    tmp = root / 'tmp'
    if not tmp.is_dir():
        return []
    return sorted(p.name for p in tmp.iterdir() if p.name not in TMP_DIRS or not p.is_dir())


def lookup(root: Path, term: str):
    """从一次性历史整理清单反查旧名。不会读取归档内文件或用清单构造写入路径。"""
    for path in sorted((root / 'output/archive').glob('*/files.csv')):
        with path.open(encoding='utf-8-sig', newline='') as f:
            for row in csv.DictReader(f):
                if row['action'] != 'cache' and term.casefold() in row['original'].casefold():
                    yield row['original'], row['location']


def exe_version(exe: Path) -> str:
    """从 PE 版本资源读取 ProductVersion，不调用外部进程。"""
    data = exe.read_bytes()
    pos = data.rfind('ProductVersion'.encode('utf-16-le'))
    if pos < 0:
        return '未知'
    match = re.search(r'\d+\.\d+\.\d+(?:\.\d+)?',
                      data[pos:pos + 160].decode('utf-16-le', errors='ignore'))
    return match.group(0) if match else '未知'


def entries(root: Path):
    """快速列举项目入口与产物，跳过压缩包、构建缓存和用户数据的内部内容。"""
    for path in ('README.md', 'docs/PROJECT-MAP.md', 'docs/README.md', 'tools/README.md',
                 'TandemVec_FCS', 'TandemVec_FCS/GCS/linkhub', 'simulations', 'models', 'scripts',
                 'TandemVec-Paper', 'TandemVec-EKF-Report', 'hardware/cad', 'hardware/printing',
                 'assets/blender-render', 'assets/figures', 'assets/videos', 'scripts/matlab'):
        if (root / path).exists():
            yield '工程', path, ''
    out = root / 'output'
    # 迁移时发现的异常优先于旧清单自报的 pass，避免把历史异常展示为可用结果。
    suspect = set()
    for table in (out / 'archive').glob('*/runs.csv'):
        with table.open(encoding='utf-8-sig', newline='') as f:
            for row in csv.DictReader(f):
                if row.get('retained_reason') in ('hash-mismatch', 'invalid'):
                    suspect.add(row.get('original'))
    for folder, group in [('backups', '备份'), ('records', '采集'), ('archive', '历史')]:
        for p in sorted((out / folder).glob('*')):
            yield group, p.relative_to(root).as_posix(), ''
            if not p.is_dir() or p.resolve() != p:
                continue
            if group == '历史':
                for item in sorted(p.glob('*.csv')):
                    yield group, item.relative_to(root).as_posix(), '清单'
            else:
                for item in sorted(p.iterdir()):
                    if item.is_dir() or item.name == 'SHA256SUMS.txt' or item.suffix == '.zip':
                        yield group, item.relative_to(root).as_posix(), ''
                    if item.is_dir() and item.resolve() == item:
                        for sample in sorted(item.iterdir()):
                            if sample.suffix in ('.bin', '.csv', '.ulg'):
                                yield group, sample.relative_to(root).as_posix(), ''
    for p in sorted(out.glob('*'), key=lambda f: f.stat().st_mtime, reverse=True):
        if p.name not in ('runs','backups','records','archive','index.html') and not p.name.startswith('.'):
            yield '交付', p.relative_to(root).as_posix(), ''
    for p in sorted((root/'TandemVec_FCS/GCS/linkhub/desktop/release').glob('*')):
        if p.is_dir() and (p / 'linkhub-desktop.exe').is_file():
            version = exe_version(p / 'linkhub-desktop.exe')
            if p.name.startswith('UniGNC-LinkHub-Portable-'):
                yield '桌面版', p.relative_to(root).as_posix(), f'v{version}'
            else:
                yield '桌面测试/旧包', p.relative_to(root).as_posix(), f'壳 EXE v{version}（非标准命名，勿直接外发）'
    test_root = root / 'tmp/build/linkhub/portable'
    if test_root.is_dir():
        for p in sorted(test_root.glob('Test-Portable-*')):
            if not (p / 'linkhub-desktop.exe').is_file():
                continue
            status = '测试包（非正式发行）'
            try:
                info = json.loads((p / 'build_info.json').read_text(encoding='utf-8'))
                status = f"{info.get('tag', 'test')} · 测试包（勿外发）"
            except (OSError, ValueError):
                pass
            yield '桌面测试包', p.relative_to(root).as_posix(), status
    for kind in CATEGORIES:
        for path in run_evidence.history(kind, root):
            try:
                status = json.loads(path.read_text('utf8'))['status']
            except (ValueError, KeyError, TypeError, OSError):
                status = '未识别'
            if path.parent.relative_to(root).as_posix() in suspect:
                status = '迁移核验异常'
            yield {'verify':'验证','experiment':'实验','rsi':'RSI'}[kind], path.relative_to(root).as_posix(), str(status)


def index(root: Path) -> Path:
    """原子刷新本地 HTML。链接使用相对路径，工作区整体迁移后仍可用。"""
    out = root / 'output'
    dest = out / 'index.html'
    mark = '<!doctype html><!-- UniGNC workspace -->'
    if out.resolve() != out or dest.resolve() != dest:
        raise ValueError('索引路径不能重定向')
    if dest.exists() and not dest.read_text('utf8').startswith(mark):
        raise ValueError('已有其他 index.html，未覆盖')
    out.mkdir(exist_ok=True)
    rows = []
    for group, path, status in entries(root):
        url = quote(Path(os.path.relpath(root/path, out)).as_posix())
        label = escape(path.removesuffix('/manifest.json'))
        rows.append(f'<li><span>{group}</span><a href="{url}">{label}</a><b>{escape(status)}</b></li>')
    body = mark + '''<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>UniGNC · 工作区</title><style>
body{font:16px/1.65 system-ui;margin:4vh auto;padding:0 5vw;max-width:1080px;color:#1e364a;background:#f5f8fb}
header{position:sticky;top:0;background:#f5f8fb;padding:.6em 0}h1{margin:0;font-size:1.6rem}
input{width:100%;box-sizing:border-box;font:inherit;padding:.6em;border:1px solid #91abbe;border-radius:9px}
ul{padding:0}li:not([hidden]){display:grid;grid-template-columns:4.4em 1fr auto;gap:10px;border-bottom:1px solid #dae4ea;padding:.64em 0}
span,b{font-size:.85em;color:#35606a}a{color:#0a5f97;overflow-wrap:anywhere;text-decoration:none}a:hover{text-decoration:underline}
@media(max-width:600px){li:not([hidden]){grid-template-columns:3em 1fr}b:not(:empty){grid-column:2}b:empty{display:none}}
</style><header><h1>UniGNC · 本机工作区</h1><p>运行状态取自清单。刷新索引用 py -3.12 tools/workspace.py --index</p>
<input type="search" placeholder="筛选分区、文件名、日期或运行状态" aria-label="搜索工作区"></header><ul>'''
    body += '\n'.join(rows) + '''</ul><script>document.querySelector('input').oninput=function(){
for(const row of document.querySelectorAll('li'))row.hidden=!row.textContent.toLowerCase().includes(this.value.trim().toLowerCase());
}</script></html>'''
    (root/'tmp').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root/'tmp') as work:
        staging = Path(work) / 'index.html'
        staging.write_text(body, encoding='utf8')
        staging.replace(dest)
    return dest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--new', metavar='NAME', help='建立临时任务目录')
    mode.add_argument('--index', action='store_true', help='刷新本机 output/index.html')
    mode.add_argument('--find', metavar='NAME', help='查询历史归档的原路径清单')
    args = parser.parse_args()
    if args.new is not None:
        print(new_task(ROOT, args.new))
    elif args.index:
        print(index(ROOT))
    elif args.find:
        for old, new in lookup(ROOT, args.find):
            print(old, '→', new)
    else:
        extra = loose(ROOT)
        print(f'tmp 顶层待分类 {len(extra)} 项。以下只列位置，不判断是否可删除。')
        for name in extra:
            print(name)
        for kind in CATEGORIES:
            print(kind, len(run_evidence.history(kind, ROOT)))


if __name__ == '__main__':
    main()
