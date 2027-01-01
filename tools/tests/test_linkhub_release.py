"""@file test_linkhub_release.py
@module 工具/LinkHub 发行测试
@brief 校验正式/测试包隔离命名、dirty 拒绝规则、构建清单写出与运行时读取。
@frame N/A @units N/A
"""
import importlib.util
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import linkhub_release as rel
sys.path.pop(0)

REPO = Path(__file__).resolve().parents[2]


def _clean_git(short='abcdef1234'):
    return {'commit': short + '0' * 30, 'short': short, 'dirty': False}


def test_clean_release_naming():
    stamp = rel.build_stamp(REPO, kind='release', git=_clean_git())
    assert stamp['kind'] == 'release' and stamp['dirty'] is False
    assert stamp['tag'] == 'gabcdef1234'
    assert rel.package_dirname(stamp) == f"UniGNC-LinkHub-Portable-{stamp['version']}"


def test_dirty_release_rejected_or_downgraded():
    dirty_git = {'commit': '1234567890' + '0' * 30, 'short': '1234567890', 'dirty': True}
    with pytest.raises(ValueError, match='拒绝生成正式发行包'):
        rel.build_stamp(REPO, kind='release', git=dirty_git)
    stamp = rel.build_stamp(REPO, kind='release', allow_dirty=True, git=dirty_git)
    assert stamp['kind'] == 'test' and stamp['tag'] == 'g1234567890-dirty'
    name = rel.package_dirname(stamp, timestamp='20270101-120000')
    assert name == f"Test-Portable-v{stamp['version']}-g1234567890-dirty-20270101-120000"
    assert name.startswith('Test-Portable-')


def test_write_stamp_and_runtime_reader(tmp_path):
    stamp = rel.build_stamp(REPO, kind='test', git=_clean_git(), shell_version='0.3.9')
    rel.write_stamp(tmp_path, stamp)
    saved = json.loads((tmp_path / 'build_info.json').read_text(encoding='utf-8'))
    assert saved['kind'] == 'test' and (tmp_path / '版本说明.txt').is_file()

    spec = importlib.util.spec_from_file_location('linkhub_build_info', REPO / 'TandemVec_FCS/GCS/linkhub/build_info.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    info = mod.load_build_info(stamp['version'], paths=[tmp_path / 'build_info.json'])
    assert info['tag'] == stamp['tag'] and info['mismatch'] is True  # 壳 0.3.9 与包版本不一致须标出
    missing = mod.load_build_info('1.0.0', paths=[tmp_path / 'missing.json'])
    assert missing['kind'] == 'source' and missing['tag'] == 'src'


def test_real_repo_git_state_scoped():
    state = rel.git_state(REPO)
    assert len(state['short']) >= 7 and isinstance(state['dirty'], bool)
