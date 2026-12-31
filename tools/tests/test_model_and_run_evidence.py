"""@file test_model_and_run_evidence.py
@module 工具/实验归档
@brief 测试模型来源和文件摘要。
@details 在内存和测试目录内构造无效输入。
@frame N/A
@units N/A
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / 'tools') not in sys.path:
    sys.path.insert(0, str(ROOT / 'tools'))
import run_evidence  # noqa: E402


_spec = importlib.util.spec_from_file_location('sync_params', ROOT / 'tools' / 'sync-params.py')
sync_params = importlib.util.module_from_spec(_spec)
assert _spec.loader is not None
_spec.loader.exec_module(sync_params)


def test_run_paths_and_legacy_history(tmp_path):
    for kind in ('verify', 'experiment', 'rsi'):
        assert run_evidence.run_root(kind, tmp_path) == tmp_path / 'output' / 'runs' / kind
    with pytest.raises(ValueError):
        run_evidence.run_root('../other', tmp_path)
    current = run_evidence.run_root('rsi', tmp_path)
    old = tmp_path / 'tmp' / 'runs'
    for base, name in [(current, 'rsi-2'), (old, 'rsi-2'), (old, 'rsi-1'), (old, 'verify-3')]:
        path = base / name / 'manifest.json'
        path.parent.mkdir(parents=True)
        path.write_text('{}', encoding='utf8')
    assert run_evidence.history('rsi', tmp_path) == [current/'rsi-2/manifest.json', old/'rsi-1/manifest.json']


def test_missing_legacy_path_only(tmp_path, monkeypatch):
    monkeypatch.setattr(run_evidence, 'ROOT', tmp_path)
    name = 'verify-20261230T125031Z-9h3g61_t'
    folder = run_evidence.run_root('verify') / name
    folder.mkdir(parents=True)
    log = folder / 'log'
    log.write_bytes(b'original')
    run_evidence.save(folder, {'format': 1, 'status': 'pass', 'files': {'log': run_evidence.digest(log)},
                              'results': [{'name': 'test', 'status': 'pass', 'returncode': 0,
                                           'stdout': 'log', 'stderr': 'log'}]})
    old = tmp_path / 'tmp/runs' / name
    assert run_evidence.check(old)
    old.mkdir(parents=True)
    with pytest.raises(FileNotFoundError):
        run_evidence.check(old)
    with pytest.raises(FileNotFoundError):
        run_evidence.check(tmp_path / 'elsewhere' / name)


def model_copy():
    """每次单独加载当前版本，不固定来源比例。"""
    return json.loads((ROOT / 'models/aircraft-model.json').read_text(encoding='utf-8'))


def change_parameter(model, **changes):
    """使用合成参数，不依赖生产数据碰巧包含特定来源。"""
    parameter = dict(name='example', value=1, unit='m', description='样本', confidence='low', **changes)
    model['sections'] = [{'title': '测试', 'parameters': [parameter]}]
    return parameter


def test_current_model_is_valid_and_sources_are_explicit():
    model = model_copy()
    sync_params.validate_model(model)
    del model['sections'][0]['parameters'][0]['source']
    with pytest.raises(ValueError, match='source'):
        sync_params.validate_model(model)


def test_datum_requires_traceable_evidence_and_configured_applicability():
    model = model_copy()
    parameter = change_parameter(model, source='DATASHEET')
    with pytest.raises(ValueError, match='evidence 和 appliesTo'):
        sync_params.validate_model(model)
    parameter.update(evidence='README.md', appliesTo='C0')
    sync_params.validate_model(model)
    parameter['evidence'] = 'missing/source.md'
    with pytest.raises(ValueError, match='存在的仓库内文件'):
        sync_params.validate_model(model)


def test_measured_sources_require_date_and_absolute_uncertainty():
    model = model_copy()
    parameter = change_parameter(model, source='BENCH-TESTED',
                                 evidence='README.md', appliesTo='C0')
    with pytest.raises(ValueError, match='必须提供 measuredOn 和 uncertainty'):
        sync_params.validate_model(model)
    parameter.update(measuredOn='2026-02-31', uncertainty=0.0)
    with pytest.raises(ValueError, match='YYYY-MM-DD'):
        sync_params.validate_model(model)
    parameter['measuredOn'] = '2026-11-05'
    sync_params.validate_model(model)
    parameter['uncertainty'] = math.inf
    with pytest.raises(ValueError, match='有限非负数字'):
        sync_params.validate_model(model)


def test_input_changed_during_run(tmp_path, monkeypatch):
    monkeypatch.setattr(run_evidence, 'ROOT', tmp_path)
    src = tmp_path / 'example.txt'
    src.write_bytes(b'1')
    folder = tmp_path / 'archive'
    files = run_evidence.snapshot(folder, 'inputs', ['example.txt'])
    with pytest.raises(ValueError):
        run_evidence.snapshot(folder, 'inputs', ['../outside.txt'])
    src.write_bytes(b'2')
    info = {'files': files, 'results': [{'status': 'pass'}]}
    assert not run_evidence.finish(folder, info)
    assert info['changed_inputs'] == ['inputs/example.txt']


@pytest.mark.parametrize('exit_code, status', [(0, 'error'), (7, 'fail')])
def test_missing_output_keeps_other_outputs_verifiable(tmp_path, monkeypatch, exit_code, status):
    """缺项前后的产物都要归档，命令自身的失败也要保留。"""
    monkeypatch.setattr(run_evidence, 'ROOT', tmp_path)
    command = ("from pathlib import Path; Path('trace.csv').write_bytes(b'trace'); "
               "Path('summary.txt').write_bytes(b'done'); "
               f"raise SystemExit({exit_code})")
    assert run_evidence.main(['--output', 'trace.csv', '--output', 'report.json',
                              '--output', 'summary.txt', '--output', 'plot.png',
                              '--', sys.executable, '-c', command]) == 1

    folder, = (tmp_path / 'output' / 'runs' / 'experiment').iterdir()
    info = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    result, = info['results']
    assert info['status'] == 'fail'
    assert (result['returncode'], result['status']) == (exit_code, status)
    assert {p for p in info['files'] if p.startswith('outputs/')} == {
        'outputs/trace.csv', 'outputs/summary.txt'}
    assert 'report.json' in result['output_error'] and 'plot.png' in result['output_error']
    assert run_evidence.check(folder)
    (folder / 'outputs/trace.csv').write_bytes(b'changed')
    assert not run_evidence.check(folder)


def test_archive_verification_detects_tampering_and_does_not_run_commands(tmp_path, capsys):
    folder = tmp_path / 'run'
    folder.mkdir()
    log = folder / '01.stdout.log'
    log.write_text('通过\\n', encoding='utf-8')
    info = {'format': 1, 'status': 'pass', 'files': {log.name: run_evidence.digest(log)},
            'results': [{'name': '无执行', 'status': 'pass', 'returncode': 0, 'command': ['不运行'],
                         'stdout': log.name, 'stderr': '01.stderr.log'}]}
    stderr = folder / '01.stderr.log'
    stderr.write_text('', encoding='utf-8')
    info['files'][stderr.name] = run_evidence.digest(stderr)
    run_evidence.save(folder, info)
    assert run_evidence.check(folder)
    assert '缺失或不一致：[]' in capsys.readouterr().out
    log.write_text('被篡改\\n', encoding='utf-8')
    assert not run_evidence.check(folder)
    assert '01.stdout.log' in capsys.readouterr().out
