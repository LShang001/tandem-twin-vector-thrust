"""@file test_workspace.py @module 工具/工作区管理
@brief 在隔离目录校验归档查找、文件名转义、工作区边界与索引刷新。
@frame N/A @units N/A
"""
import csv
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from workspace import entries, exe_version, index, loose, lookup, new_task
sys.path.pop(0)


def test_new_is_exclusive(tmp_path):
    task = new_task(tmp_path, 'hil-01')
    assert task.parent == tmp_path/'tmp/work'
    assert new_task(tmp_path, '地面测试-02').is_dir()
    with pytest.raises(FileExistsError):
        new_task(tmp_path, 'hil-01')
    for name in ('..', '../escape', 'A:/base', '', 'a/b', 'a\\b'):
        with pytest.raises(ValueError):
            new_task(tmp_path, name)
    (tmp_path/'tmp/raw.bin').touch()
    assert loose(tmp_path) == ['raw.bin']


def test_offline_index(tmp_path):
    out = tmp_path/'output'
    (out/'sample & test#1').mkdir(parents=True)
    (out/'records').mkdir()
    (out/'records/SHA256SUMS.txt').touch()
    path = index(tmp_path)
    assert 'records/SHA256SUMS.txt' in path.read_text('utf8')
    assert 'sample%20%26%20test%231' in path.read_text('utf8')
    assert 'sample &amp; test' in index(tmp_path).read_text('utf8')
    path.write_text('external', encoding='utf8')
    with pytest.raises(ValueError):
        index(tmp_path)
    assert path.read_text('utf8') == 'external'


def test_find_original(tmp_path):
    folder = tmp_path/'output/archive/example'
    folder.mkdir(parents=True)
    with (folder/'files.csv').open('w', newline='', encoding='utf-8-sig') as f:
        csv.writer(f).writerows([['original','action','location'],['tmp/A.raw','archive','sample.zip'],
                                 ['tmp/A.raw.o','cache','']])
    assert list(lookup(tmp_path, 'a.raw')) == [('tmp/A.raw','sample.zip')]


def test_index_flags_known_mismatch(tmp_path):
    run = tmp_path / 'tmp/runs/verify-abc'
    run.mkdir(parents=True)
    (run/'manifest.json').write_text('{"status":"pass"}', encoding='utf8')
    history = tmp_path/'output/archive/x'
    history.mkdir(parents=True)
    with (history/'runs.csv').open('w', newline='', encoding='utf-8-sig') as f:
        csv.writer(f).writerows([['original','retained_reason'], ['tmp/runs/verify-abc','hash-mismatch']])
    html = index(tmp_path).read_text('utf8')
    assert '迁移核验异常' in html and '>pass<' not in html


def test_release_entries_distinguish_official_and_test(tmp_path):
    release = tmp_path / 'TandemVec_FCS/GCS/linkhub/desktop/release'
    version_blob = b'\x00\x00' + 'ProductVersion'.encode('utf-16-le') + '0.3.9'.encode('utf-16-le')
    for name in ('UniGNC-LinkHub-Portable-1.0.0', 'LinkHub-Twin-old'):
        folder = release / name
        folder.mkdir(parents=True)
        (folder / 'linkhub-desktop.exe').write_bytes(version_blob)
        assert exe_version(folder / 'linkhub-desktop.exe') == '0.3.9'
    desktop = [(group, path, status) for group, path, status in entries(tmp_path) if '桌面' in group]
    assert desktop == [
        ('桌面测试/旧包', 'TandemVec_FCS/GCS/linkhub/desktop/release/LinkHub-Twin-old',
         '壳 EXE v0.3.9（非标准命名，勿直接外发）'),
        ('桌面版', 'TandemVec_FCS/GCS/linkhub/desktop/release/UniGNC-LinkHub-Portable-1.0.0', 'v0.3.9'),
    ]


def test_test_portable_root_listed_separately(tmp_path):
    folder = tmp_path / 'tmp/build/linkhub/portable/Test-Portable-v1.0.0-gabc-dirty-1'
    folder.mkdir(parents=True)
    (folder / 'linkhub-desktop.exe').touch()
    (folder / 'build_info.json').write_text('{"tag":"gabc-dirty"}', encoding='utf-8')
    rows = [(group, status) for group, path, status in entries(tmp_path) if group == '桌面测试包']
    assert rows == [('桌面测试包', 'gabc-dirty · 测试包（勿外发）')]
