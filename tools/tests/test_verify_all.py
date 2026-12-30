"""@file test_verify_all.py
@module 工具/总验证入口
@brief 验证执行选项、异常隔离和汇总约束。
@details 用独立临时目录和短命子进程验证真实退出码，不递归运行快档。
@frame N/A
@units 秒
"""
import json
from pathlib import Path
import runpy
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
verify = runpy.run_path(str(ROOT / 'tools/verify-all.py'))


@pytest.mark.parametrize('args, code', [(['--help'], 0), (['--include-sli'], 2),
                                       (['--include-h'], 2), (['--timeout', '0'], 2),
                                       (['--quick', '--include-host'], 2)])
def test_options_do_not_start_children(args, code, monkeypatch):
    """错误参数和帮助都必须在准备运行目录之前退出。"""
    monkeypatch.setattr(verify['evidence'], 'start', lambda *a: pytest.fail('不应启动'))
    with pytest.raises(SystemExit) as ex:
        verify['main'](args)
    assert ex.value.code == code


def test_plan_contains_separate_test_suites(capsys):
    """慢档应追加，不能替换快档或遗漏单独的测试目录。"""
    quick = verify['build_checks'](False)
    full = verify['build_checks'](True, True)
    assert full[:-2] == quick
    assert [cmd[-1] for _, cmd, _ in full[-2:]] == ['test_host/fw_sil/run_all_airframes.sh', 'test_host/run_all.sh']
    assert {cmd[3] for _, cmd, _ in quick if cmd[1:3] == ['-m', 'pytest']} == {'tests/', 'linkhub/tests/', 'tools/tests/'}
    assert verify['main'](['--list']) == 0
    assert len(capsys.readouterr().out.splitlines()) == len(quick)


def test_empty_node_suite_cannot_fall_back_to_auto_discovery(tmp_path):
    """缺失目标测试时不得自动执行其他目录。"""
    result = verify['run_check'](tmp_path, 1, 'empty', ['node', '--test'], ROOT, 1)
    assert result['status'] == 'error' and result['returncode'] is None


@pytest.mark.parametrize('fails', [False, True])
def test_pytest_keeps_reports_and_only_failed_scratch(tmp_path, monkeypatch, fails):
    """用真实 pytest 子进程生成临时遥测，验证成功清理、失败留证和报告可读。"""
    sample = tmp_path / 'test_scratch.py'
    sample.write_text('def test_log(tmp_path):\n'
                      '    (tmp_path / "sample.ulg").write_bytes(b"fixture")\n'
                      f'    assert {not fails}\n', encoding='utf-8')
    monkeypatch.setitem(verify['MIN_PASS'], str(sample), 1)
    monkeypatch.setitem(verify['RUN_ENV'], 'PYTEST_DISABLE_PLUGIN_AUTOLOAD', '1')
    other = tmp_path / 'pytest-2'
    other.mkdir()
    (other / 'untouched').write_bytes(b'other')
    cmd = [sys.executable, '-m', 'pytest', str(sample), '-q']
    result = verify['run_check'](tmp_path, 1, 'sample', cmd, ROOT, 30)
    assert result['status'] == ('fail' if fails else 'pass')
    assert result['tests']['tests'] == 1
    assert all((tmp_path / result[key]).is_file() for key in ('junit', 'stdout', 'stderr'))
    assert verify['run_check'](tmp_path, 2, 'existing', cmd, ROOT, 30)['status'] == 'error'
    assert (other / 'untouched').read_bytes() == b'other'
    scratch = tmp_path / 'pytest-1'
    if fails:
        assert next(scratch.rglob('sample.ulg')).read_bytes() == b'fixture'
    else:
        assert not scratch.exists()


def test_skips_are_not_passes(tmp_path):
    """报告中测试总数充足，但真实通过数少一项。"""
    limit = verify['MIN_PASS']['tests/']
    xml = '<testsuite>' + '<testcase/>' * (limit - 1) + '<testcase><skipped/></testcase></testsuite>'
    (tmp_path / 'x.xml').write_text(xml, encoding='utf-8')
    result = {'status': 'pass', 'junit': 'x.xml'}
    verify['count_tests'](result, tmp_path, 'tests/')
    assert result['status'] == 'fail' and result['tests']['skipped'] == 1


def test_failure_timeout_and_missing_binary_do_not_stop_next_check(tmp_path, monkeypatch):
    """真实启动四个小任务，验证汇总、日志、退出码和异常后的继续执行。"""
    main = verify['main']
    ev = verify['evidence']
    plan = [('missing', [str(tmp_path / 'not-installed.exe')], ROOT),
            ('late', [sys.executable, '-c', 'import time; time.sleep(20)'], ROOT),
            ('failed', [sys.executable, '-c', 'print("PASS");raise SystemExit(3)'], ROOT),
            ('last', [sys.executable, '-c', 'import sys;print(42);print(43,file=sys.stderr)'], ROOT)]
    monkeypatch.setitem(main.__globals__, 'build_checks', lambda *a: plan)
    monkeypatch.setattr(ev, 'start', lambda *a: (tmp_path, {'format': 1, 'files': {}, 'results': []}))
    assert main(['--timeout', '1']) == 1
    info = json.loads((tmp_path / 'manifest.json').read_text(encoding='utf-8'))
    assert [r['status'] for r in info['results']] == ['error', 'timeout', 'fail', 'pass']
    assert info['results'][2]['returncode'] == 3
    assert info['status'] == 'fail' and ev.check(tmp_path)
    assert (tmp_path / '04.stdout.log').read_bytes().strip() == b'42'
    assert (tmp_path / '04.stderr.log').read_bytes().strip() == b'43'


def test_duplicate_site_output_rejected_before_render(tmp_path, monkeypatch):
    """重复页面不能覆盖上次渲染，也不能污染站点索引。"""
    build = runpy.run_path(str(ROOT / 'tools/build-docs.py'))['build_all']
    page = ('input.md', 'page.html', '标题', '摘要')
    monkeypatch.setitem(build.__globals__, 'SECTIONS', [('测试', [page, page])])
    with pytest.raises(ValueError, match='重复'):
        build(tmp_path)
