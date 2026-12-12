"""@file    tools/tests/test_linkhub_versions.py
@module  工具/LinkHub 发布检查
@brief   核对包入口、服务、网页和桌面发行版本。
@details 只解析源码与清单，不导入会读取用户配置、扫描插件的服务模块。
         pnpm-lock.yaml 只锁定 CLI 依赖，不含应用版本；Cargo.lock 有本地应用条目。
@theory  N/A
@frame   N/A
@units   N/A
"""

import ast
import json
from pathlib import Path
import re
import tomllib

import pytest


LINKHUB = Path(__file__).resolve().parents[2] / "TandemVec_FCS/GCS/linkhub"
DESKTOP = LINKHUB / "desktop"
TAURI = DESKTOP / "src-tauri"


def _package_version(source: str) -> str:
    """只认包顶层的唯一版本常量，不执行包里的代码。"""
    values = [
        node.value for node in ast.parse(source).body
        if isinstance(node, ast.Assign)
        and any(isinstance(t, ast.Name) and t.id == "__version__" for t in node.targets)
    ]
    assert len(values) == 1, "__init__.py 应有唯一的 __version__ 定义"
    version = ast.literal_eval(values[0])
    assert isinstance(version, str) and version.strip(), "__version__ 必须是非空字符串"
    return version


def _check_service(source: str) -> None:
    """服务必须直接使用包版本，防止重新引入第二份独立常量。"""
    tree = ast.parse(source)
    imports = [
        (node.level, node.module, alias.name)
        for node in tree.body if isinstance(node, ast.ImportFrom)
        for alias in node.names if (alias.asname or alias.name) == "APP_VERSION"
    ]
    assert imports == [(1, None, "__version__")], "server.py 应从本包导入 __version__ as APP_VERSION"
    assert not any(
        isinstance(n, ast.Name) and n.id == "APP_VERSION" and isinstance(n.ctx, ast.Store)
        for n in ast.walk(tree)
    ), "server.py 不能覆盖 APP_VERSION"

    # 只检查应用元数据和两条状态输出，不比较插件、布局或通信协议版本。
    api_versions = [
        ast.unparse(kw.value) for n in tree.body if isinstance(n, ast.Assign)
        and isinstance(n.value, ast.Call) and ast.unparse(n.value.func) == "FastAPI"
        for kw in n.value.keywords if kw.arg == "version"
    ]
    assert api_versions == ["APP_VERSION"], "FastAPI 未使用 APP_VERSION"
    functions = {n.name: n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    for name in ("api_status", "_build_tick"):
        writes = [
            ast.unparse(n.value) for n in functions[name].body if isinstance(n, ast.Assign)
            and any(ast.unparse(t) == "st['version']" for t in n.targets)
        ]
        assert writes == ["APP_VERSION"], f"{name} 的状态版本未使用 APP_VERSION"


def _check_desktop(version: str, package: dict, tauri: dict, cargo: dict, lock: dict) -> None:
    """按 Cargo 清单中的包名定位本地应用，排除同名的注册表或 Git 依赖。"""
    app = cargo["package"]
    local = [p for p in lock["package"] if p["name"] == app["name"] and "source" not in p]
    assert len(local) == 1, f"Cargo.lock 应有唯一的本地包 {app['name']}，实际 {len(local)} 个"
    versions = {
        "package.json": package["version"],
        "tauri.conf.json": tauri["version"],
        "Cargo.toml": app["version"],
        "Cargo.lock": local[0]["version"],
    }
    drift = {path: value for path, value in versions.items() if value != version}
    assert not drift, f"LinkHub __version__={version}，不一致的应用版本：{drift}"


def test_release_versions_agree():
    """读取工作树中的真实发布清单；升级时无需改测试里的期望版本。"""
    _check_desktop(
        _package_version((LINKHUB / "__init__.py").read_text(encoding="utf-8")),
        json.loads((DESKTOP / "package.json").read_text(encoding="utf-8")),
        json.loads((TAURI / "tauri.conf.json").read_text(encoding="utf-8")),
        tomllib.loads((TAURI / "Cargo.toml").read_text(encoding="utf-8")),
        tomllib.loads((TAURI / "Cargo.lock").read_text(encoding="utf-8")),
    )


def test_service_and_web_use_package_version():
    """网页没有独立发行号，版本栏显示的是服务推送的状态字段。"""
    _check_service((LINKHUB / "server.py").read_text(encoding="utf-8"))
    js = (LINKHUB / "web/js/core.js").read_text(encoding="utf-8")
    render = js.split("function renderTop()", 1)[-1].split("\n}", 1)[0]
    status = re.search(r"(?m)^\s*const\s+(\w+)\s*=\s*state\.status\b", render)
    assert status, "renderTop 未读取服务状态"
    display = re.search(r'''(?m)^\s*setText\(\s*\$\(['"]ver['"]\)\s*,([^;]+)\);''', render)
    assert display and re.search(rf"\b{status[1]}\.version\b", display[1]), "网页版本栏未使用状态版本"


def test_reject_independent_service_version():
    """即使保留正确导入，随后覆盖版本也必须失败。"""
    source = "from . import __version__ as APP_VERSION\nAPP_VERSION = '0.2.0'\n"
    with pytest.raises(AssertionError, match="覆盖 APP_VERSION"):
        _check_service(source)


def test_reject_stale_package_version():
    """复现包入口遗留旧值、桌面各处相互一致时的漏检。"""
    stale = _package_version("__version__ = '0.2.0'")
    desktop = {"name": "demo", "version": "0.7.1"}
    with pytest.raises(AssertionError, match=r"__version__=0\.2\.0.*package\.json"):
        _check_desktop(stale, desktop, desktop, {"package": desktop}, {"package": [desktop]})


def test_only_local_application_counts():
    """内存反例：同名第三方包不能造成误报，也不能替代过期或缺失的应用条目。"""
    version = "1.2.3"
    package = {"version": version}
    app = {"name": "demo", "version": version}
    registry = {**app, "source": "registry+example", "version": "9.0.0"}
    lock = {"version": 4, "package": [registry, app]}
    _check_desktop(version, package, package, {"package": app}, lock)
    registry["version"] = version
    lock["package"][1] = {**app, "version": "1.2.2"}
    with pytest.raises(AssertionError, match=r"Cargo\.lock.*1\.2\.2"):
        _check_desktop(version, package, package, {"package": app}, lock)
    lock["package"] = [registry]
    with pytest.raises(AssertionError, match="唯一的本地包"):
        _check_desktop(version, package, package, {"package": app}, lock)
