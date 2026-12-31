#!/usr/bin/env python3
"""@file run_evidence.py
@module 工具/运行记录
@brief 为一次本地实验或一组验证保存输入指纹、执行环境、独立日志和结果。
@details 只复制显式指定的仓库内输入和产物，不采集环境变量或自动重放命令。
@frame N/A
@units 超时与耗时均为秒，时间戳使用 UTC。
"""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
from importlib import metadata
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
MODEL = 'models/aircraft-model.json'


def digest(path: Path) -> str:
    """流式计算文件摘要，大日志不加载到内存。"""
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def probe(*args: str) -> str | None:
    """仅查询可用工具，缺失时明确留空。"""
    try:
        p = subprocess.run(args, cwd=ROOT, capture_output=True, timeout=8, check=True)
        return p.stdout.decode('utf-8', 'replace').strip()
    except (OSError, subprocess.SubprocessError):
        return None


def snapshot(folder: Path, group: str, names: list[str]) -> dict:
    """保留仓库相对路径，避免不同子目录同名文件互相覆盖。"""
    files = {}
    for name in names:
        src = (ROOT / name).resolve()
        relative = src.relative_to(ROOT)
        if not src.is_file() or src.is_relative_to(folder) or '.git' in relative.parts:
            raise ValueError(f'不是可归档的普通文件：{relative}')
        dest = folder / group / relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dest)
        files[dest.relative_to(folder).as_posix()] = digest(dest)
    return files


def run_root(kind: str, root: Path | None = None) -> Path:
    """按验证、实验、自动改进分区。旧运行目录仍可按原路径校验。"""
    if kind not in ('verify', 'experiment', 'rsi'):
        raise ValueError(f'未知运行类型 {kind}')
    return (ROOT if root is None else root) / 'output' / 'runs' / kind


def history(kind: str, root: Path | None = None) -> list[Path]:
    """跨新旧目录读取历史，按运行名倒序。同名时优先正式归档。"""
    base = ROOT if root is None else root
    destinations = (base / 'tmp' / 'runs', run_root(kind, base))
    paths = {p.parent.name: p for folder in destinations for p in folder.glob(f'{kind}-*/manifest.json')}
    return [paths[name] for name in sorted(paths, reverse=True)]


def start(kind: str, inputs: list[str]) -> tuple[Path, dict]:
    """每次使用独立目录，记录执行前的 Git、工具版本与参数来源分布。"""
    base = run_root(kind)
    base.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc)
    folder = Path(tempfile.mkdtemp(dir=base, prefix=now.strftime(f'{kind}-%Y%m%dT%H%M%SZ-')))
    versions = {'python': sys.version.split()[0], 'node': probe('node', '--version'),
                'g++': (probe('g++', '--version') or '').split('\n')[0] or None}
    for package in ('pytest', 'numpy', 'scipy', 'fastapi', 'uvicorn', 'pyserial'):
        try:
            versions[package] = metadata.version(package)
        except metadata.PackageNotFoundError:
            versions[package] = None
    info = {'format': 1, 'kind': kind, 'started_utc': now.isoformat(), 'status': 'running',
            'git': {'head': probe('git', 'rev-parse', 'HEAD'),
                    'changes': probe('git', '-c', 'core.quotepath=false', 'status', '--porcelain', '-uall')},
            'platform': platform.platform(), 'versions': versions, 'files': snapshot(folder, 'inputs', inputs),
            'results': []}
    if f'inputs/{MODEL}' in info['files']:
        try:
            model = json.loads((folder / 'inputs' / MODEL).read_text(encoding='utf-8'))
            info['model'] = {'version': model['version'], 'sources': Counter(
                p['source'] for s in model['sections'] for p in s['parameters'])}
        except (ValueError, KeyError, TypeError):
            # 参数校验由同步脚本负责，不能在它启动前中断其他检查。
            info['model'] = None
    save(folder, info)
    return folder, info


def save(folder: Path, info: dict) -> None:
    """每项结束后替换清单，未跑完时状态始终为 running。"""
    staged = folder / 'manifest.tmp'
    staged.write_text(json.dumps(info, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    staged.replace(folder / 'manifest.json')


def stop_tree(proc: subprocess.Popen) -> None:
    """只终止本次拉起的进程树，防止超时留下测试服务。"""
    try:
        if os.name == 'nt':
            subprocess.run(['taskkill', '/PID', str(proc.pid), '/T', '/F'],
                           capture_output=True, timeout=10, check=True)
        else:
            os.killpg(proc.pid, signal.SIGKILL)
    except (OSError, subprocess.SubprocessError) as exc:
        if proc.poll() is None:
            print(f'进程树清理异常：{exc}', file=sys.stderr)
            proc.kill()
    proc.wait(timeout=10)


def execute(folder: Path, number: int, name: str, cmd: list[str], cwd: Path,
            timeout: int, env: dict | None = None) -> dict:
    """分流原始输出，区分超时、启动错误和非零退出。"""
    out, err = (folder / f'{number:02d}.{kind}.log' for kind in ('stdout', 'stderr'))
    result = {'name': name, 'command': cmd, 'cwd': cwd.relative_to(ROOT).as_posix(),
              'timeout_s': timeout, 'returncode': None, 'stdout': out.name, 'stderr': err.name}
    t0 = time.monotonic()
    with out.open('xb') as stdout, err.open('xb') as stderr:
        try:
            proc = subprocess.Popen(cmd, cwd=cwd, stdout=stdout, stderr=stderr, env=env,
                                    start_new_session=os.name != 'nt')
            try:
                result['returncode'] = proc.wait(timeout=timeout)
                result['status'] = 'pass' if proc.returncode == 0 else 'fail'
            except subprocess.TimeoutExpired:
                stop_tree(proc)
                result.update(status='timeout', error=f'超过 {timeout} 秒')
            except KeyboardInterrupt:
                stop_tree(proc)
                raise
        except (OSError, subprocess.SubprocessError) as exc:
            result.update(status='error', error=str(exc))
    result['seconds'] = round(time.monotonic() - t0, 3)
    return result


def record(folder: Path, info: dict, result: dict) -> None:
    """登记本项产物，保留已经完成的项目。"""
    for key in ('stdout', 'stderr', 'junit'):
        if key in result:
            info['files'][result[key]] = digest(folder / result[key])
    info['results'].append(result)
    save(folder, info)


def finish(folder: Path, info: dict) -> bool:
    """输入在运行中发生变化时不能把结果归于起始快照。"""
    info['changed_inputs'] = [name for name, sha in info['files'].items() if name.startswith('inputs/')
                              and (not (ROOT / name[7:]).is_file() or digest(ROOT / name[7:]) != sha)]
    info['finished_utc'] = datetime.now(timezone.utc).isoformat()
    ok = bool(info['results']) and all(r['status'] == 'pass' for r in info['results'])
    info['status'] = 'pass' if ok and not info['changed_inputs'] else 'fail'
    save(folder, info)
    return info['status'] == 'pass'


def check(folder: Path) -> bool:
    """核验归档字节完整性，不执行清单里的命令，也不代表实验通过。"""
    # 仅兼容本仓缺失的旧运行路径。已有目录即使损坏也必须按原件报告。
    if folder.absolute().parent == ROOT / 'tmp/runs' and not os.path.lexists(folder):
        match = re.fullmatch(r'(verify|experiment|rsi)-[0-9]{8}T[0-9]{6}Z-[a-z0-9_-]+', folder.name)
        if match:
            folder = run_root(match[1]) / folder.name
    folder = folder.resolve()
    info = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    if info.get('format') != 1 or info.get('status') not in ('pass', 'fail') or not info.get('results'):
        raise ValueError('归档格式未知或运行未完成')
    files = info['files']
    if not files or ('planned' in info and info['planned'] != [r['name'] for r in info['results']]):
        raise ValueError('归档为空或执行项目与计划不符')
    if info['status'] == 'pass' and any(r['status'] != 'pass' or r.get('returncode') != 0 for r in info['results']):
        raise ValueError('成功标记与分项退出码不一致')
    required = {r[k] for r in info['results'] if r['status'] != 'error' or 'stdout' in r for k in ('stdout', 'stderr')}
    required.update(r['junit'] for r in info['results'] if 'junit' in r)
    bad = sorted(required.difference(files))
    for name, sha in files.items():
        path = (folder / name).resolve()
        if not path.is_relative_to(folder) or not path.is_file() or digest(path) != sha:
            bad.append(name)
    print(f"运行状态：{info['status']}；归档文件：{len(files)}；缺失或不一致：{bad}")
    return not bad


def main(argv: list[str]) -> int:
    """以仓库根为工作目录运行命令，或离线核查归档。"""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--check', type=Path, help='只校验指定归档目录')
    parser.add_argument('--input', action='append', default=[], help='需快照的输入，可重复')
    parser.add_argument('--output', action='append', default=[], help='命令创建的新文件，可重复')
    parser.add_argument('--timeout', type=int, default=3600)
    parser.add_argument('command', nargs=argparse.REMAINDER, help='-- 后接程序与参数，含实际种子；禁止传入凭据')
    args = parser.parse_args(argv)
    if args.check:
        if args.command or args.input or args.output:
            parser.error('--check 不接受执行参数')
        return 0 if check(args.check) else 1
    cmd = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not cmd or args.timeout <= 0:
        parser.error('需要命令和正数超时')
    for name in args.output:
        target = (ROOT / name).resolve()
        if not target.is_relative_to(ROOT) or target.exists():
            parser.error(f'输出必须是仓库内尚不存在的路径：{name}')
    folder, info = start('experiment', args.input)
    print(f'归档：{folder}', flush=True)
    result = execute(folder, 1, 'experiment', cmd, ROOT, args.timeout)
    # 实验可能只生成部分产物，逐个登记，避免单个缺项中断其余文件的归档。
    output_errors = []
    for name in args.output:
        try:
            info['files'].update(snapshot(folder, 'outputs', [name]))
        except (ValueError, OSError) as exc:
            output_errors.append(str(exc))
    if output_errors:
        result['output_error'] = '；'.join(output_errors)
        if result['status'] == 'pass':
            result['status'] = 'error'
    record(folder, info, result)
    ok = finish(folder, info)
    print(f"运行：{info['status']}，退出码：{result['returncode']}", result.get('error', ''), result.get('output_error', ''))
    return 0 if ok else 1


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit(f'归档异常：{error}')
