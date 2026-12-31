"""@file providers.py
@module LinkHub/天枢 供应商
@brief 多供应商配置、模型发现及仅供本机进程使用的密钥。
@details 官方环境变量仅对固定地址生效。Windows 用当前用户 DPAPI，Linux/macOS 用 0600 私有密钥文件（不写入 providers.json）。
@frame N/A @units 超时 s、上下文与生成上限 tokens
"""
from __future__ import annotations

import base64
import ctypes
import ipaddress
import json
import os
import re
import tempfile
import threading
from pathlib import Path
from urllib import request, parse, error
from uuid import uuid4

CHAT = 'openai-completions'
RESPONSES = 'openai-responses'
CLAUDE = 'anthropic-messages'
GEMINI = 'google-generative-ai'
APIS = (CHAT, RESPONSES, CLAUDE, GEMINI)
PRESETS = {
    'deepseek': ('DeepSeek', CHAT, 'https://api.deepseek.com', 'DEEPSEEK_API_KEY', 'deepseek-flash'),
    'openai': ('OpenAI', RESPONSES, 'https://api.openai.com/v1', 'OPENAI_API_KEY', 'gpt-5.4'),
    'anthropic': ('Anthropic', CLAUDE, 'https://api.anthropic.com', 'ANTHROPIC_API_KEY', ''),
    'google': ('Google', GEMINI, 'https://generativelanguage.googleapis.com/v1beta', 'GEMINI_API_KEY', ''),
    'local': ('本机模型', CHAT, 'http://127.0.0.1:11434/v1', '', ''),
    'custom': ('自定义', CHAT, '', '', ''),
}
LEVELS = ('off', 'low', 'medium', 'high', 'max')


def atomic_json(path: Path, doc):
    """同目录原子替换，避免并发读取半文件。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf8', dir=path.parent, delete=False) as out:
            temp = Path(out.name)
            json.dump(doc, out, ensure_ascii=False, allow_nan=False, indent=2)
        temp.replace(path)
    finally:
        if temp:
            temp.unlink(missing_ok=True)


def _protect(data: bytes, decrypt=False) -> bytes:
    """只允许当前 Windows 用户解开。密钥不落在公共配置和命令行。"""
    from ctypes import wintypes

    class Blob(ctypes.Structure):
        _fields_ = [('size', wintypes.DWORD), ('ptr', ctypes.c_void_p)]

    buf = ctypes.create_string_buffer(data)
    src = Blob(len(data), ctypes.addressof(buf))
    dst = Blob()
    api = ctypes.windll.crypt32
    fn = api.CryptUnprotectData if decrypt else api.CryptProtectData
    if not fn(ctypes.byref(src), None, None, None, None, 1, ctypes.byref(dst)):
        raise ValueError('Windows 无法读取或保护凭据，请重新填写密钥')
    try:
        return ctypes.string_at(dst.ptr, dst.size)
    finally:
        ctypes.windll.kernel32.LocalFree(ctypes.c_void_p(dst.ptr))


def endpoint(url):
    """明文 HTTP 仅用于本机开发服务器。禁止在 URL 中夹带密钥。"""
    if not isinstance(url, str) or not url or len(url) > 400 or re.search(r'[\s\\?#@]', url):
        raise ValueError('请填写不含账号、查询参数或空格的 API 基址')
    parts = parse.urlsplit(url)
    if not parts.hostname or parts.username or parts.password or parts.port == 0:
        raise ValueError('供应商地址不完整')
    try:
        local = ipaddress.ip_address(parts.hostname).is_loopback
    except ValueError:
        local = parts.hostname.lower() == 'localhost'
    if parts.scheme != 'https' and not (parts.scheme == 'http' and local):
        raise ValueError('远程模型地址须使用 HTTPS，本机服务可使用 HTTP')
    return url.rstrip('/'), local


def model_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9@._:/+~-]{0,159}', value) or '..' in value:
        raise ValueError('请填写模型 ID，例如 deepseek-flash')
    return value


def _number(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'请填写 {low} 至 {high} 之间的整数')
    return value


class _Direct(request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def discover(config):
    """请求模型清单，仅向已保存的供应商地址发送该供应商的凭据。"""
    headers = {'Accept': 'application/json'}
    route = '/models'
    if config['api'] == CLAUDE:
        route = '/v1/models'
        headers['anthropic-version'] = '2023-06-01'
        headers['x-api-key'] = config['key']
    elif config['api'] == GEMINI:
        headers['x-goog-api-key'] = config['key']
    elif config['key']:
        headers['Authorization'] = 'Bearer ' + config['key']
    try:
        req = request.Request(config['baseUrl'] + route, headers=headers)
        with request.build_opener(_Direct).open(req, timeout=12) as res:
            doc = json.loads(res.read(2_000_000))
        items = doc.get('data', doc.get('models', []))
        values = set()
        for item in items[:1500]:
            if isinstance(item, dict):
                value = item.get('id') or item.get('name') or ''
                if isinstance(value, str):
                    try:
                        values.add(model_id(value.removeprefix('models/')))
                    except ValueError:
                        continue
        if values:
            return sorted(values, key=str.casefold)
    except error.HTTPError as exc:
        raise ValueError(f'模型列表请求返回 HTTP {exc.code}，可手动填写模型 ID') from None
    except Exception:
        pass
    raise ValueError('未能读取模型列表，检查 API 地址或手动填写模型 ID')


class Providers:
    def __init__(self, directory):
        self.path = Path(directory) / 'providers.json'
        self.key_path = Path(directory) / 'keys.json'
        self.lock = threading.RLock()
        self.keys = {}

    def _read_posix_keys(self) -> dict:
        """读取 POSIX 0600 私有密钥库；文件不存在或损坏时返回空表。"""
        try:
            data = json.loads(self.key_path.read_text(encoding='utf8'))
            return data if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def _write_posix_keys(self, keys: dict) -> None:
        """原子写入私有密钥库并收紧为仅当前用户可读写（0600）。"""
        atomic_json(self.key_path, keys)
        try:
            os.chmod(self.key_path, 0o600)
        except OSError:
            pass

    def _read(self):
        if not self.path.exists():
            return {'active': 'deepseek', 'profiles': {'deepseek': dict(
                id='deepseek', name='DeepSeek', provider='deepseek', api=CHAT,
                baseUrl=PRESETS['deepseek'][2], model='deepseek-flash', thinking='off',
                contextWindow=65536, maxTokens=4096, auth='env')}}
        return json.loads(self.path.read_text(encoding='utf8'))

    def _key(self, cfg):
        method = cfg['auth']
        if method == 'env':
            _, _, address, variable, _ = PRESETS[cfg['provider']]
            if not variable or cfg['baseUrl'] != address:
                raise ValueError('内置凭据仅可用于官方 API 基址')
            return os.environ.get(variable, '').strip()
        if method == 'saved':
            if os.name == 'nt':
                return _protect(base64.b64decode(cfg['sealed']), decrypt=True).decode('utf8')
            return str(self._read_posix_keys().get(cfg['id'], '')).strip()
        return self.keys.get(cfg['id'], '') if method == 'session' else ''

    def public(self):
        with self.lock:
            data = self._read()
            profiles = []
            for cfg in data['profiles'].values():
                try:
                    ready = cfg['auth'] == 'none' or bool(self._key(cfg))
                except (ValueError, KeyError):
                    ready = False
                profiles.append(dict({k:v for k,v in cfg.items() if k != 'sealed'}, ready=ready))
            presets = [dict(provider=k, name=p[0], api=p[1], baseUrl=p[2], env=p[3], model=p[4])
                       for k,p in PRESETS.items()]
            return dict(active=data['active'], profiles=profiles, presets=presets, apis=APIS,
                        thinking=LEVELS, canSaveKey=True)

    def save(self, body):
        with self.lock:
            data = self._read()
            pid = body.get('id') or uuid4().hex
            old = data['profiles'].get(pid)
            if body.get('id') and not old:
                raise ValueError('配置已不存在')
            provider = body.get('provider', 'custom')
            if provider not in PRESETS:
                raise ValueError('请从供应商模板选择或选自定义')
            preset, api, base, env, default = PRESETS[provider]
            url, local = endpoint(body.get('baseUrl', base))
            api = body.get('api', api)
            if api not in APIS:
                raise ValueError('不支持的模型接口')
            if provider not in ('custom', 'local') and (url,api) != (base, PRESETS[provider][1]):
                raise ValueError('使用不同接口或网关时请选择自定义供应商')
            if provider == 'local' and not local:
                raise ValueError('本机模型请使用 localhost 或回环地址')
            name = str(body.get('name',preset)).strip()
            if not name or len(name)>48 or any(ord(c)<32 for c in name):
                raise ValueError('配置名称须为 1 至 48 个字符')
            context = _number(body.get('contextWindow', 65536), 4096, 2000000)
            cfg = dict(id=pid, provider=provider, name=name, api=api, baseUrl=url,
                       model=model_id(body.get('model', default)), thinking=body.get('thinking','off'),
                       contextWindow=context, maxTokens=_number(body.get('maxTokens',4096), 128, min(context//2,65536)))
            if cfg['thinking'] not in LEVELS:
                raise ValueError('不支持的思考级别')
            cfg['vision'] = body.get('vision', old.get('vision', False) if old else False) is True
            steering = body.get('steeringMode', old.get('steeringMode', 'all') if old else 'all')
            if steering not in ('all', 'one-at-a-time'):
                raise ValueError('补充消息模式须为 all 或 one-at-a-time')
            cfg['steeringMode'] = steering
            raw_budgets = body.get('thinkingBudgets')
            if isinstance(raw_budgets, dict):
                budgets = {}
                for k, lo, hi in (('low', 256, 8192), ('medium', 1024, 32768), ('high', 4096, 65536)):
                    if k in raw_budgets and raw_budgets[k] not in (None, ''):
                        budgets[k] = _number(raw_budgets[k], lo, hi)
                if budgets:
                    cfg['thinkingBudgets'] = budgets
            method = body.get('auth', 'keep' if old else 'env' if env else 'none' if local else 'key')
            posix_key = None
            key = None
            if method == 'keep':
                if not old or (old['provider'],old['baseUrl'],old['api']) != (provider,url,api):
                    raise ValueError('修改地址或接口后须重新指定凭据')
                cfg['auth'] = old['auth']
                if old.get('sealed'):
                    cfg['sealed'] = old['sealed']
            elif method == 'env' and env and url == base:
                cfg['auth'] = 'env'
            elif method == 'none' and local:
                cfg['auth'] = 'none'
            elif method == 'key':
                key = body.get('key')
                if not isinstance(key,str) or not re.fullmatch(r'[!-~]{1,2048}',key):
                    raise ValueError('请填写有效的 API 密钥')
                if body.get('remember') is True:
                    cfg['auth'] = 'saved'
                    if os.name == 'nt':
                        cfg['sealed'] = base64.b64encode(_protect(key.encode())).decode('ascii')
                    else:
                        posix_key = key
                else:
                    cfg['auth'] = 'session'
            else:
                raise ValueError('该地址不支持所选凭据方式')
            data['profiles'][pid] = cfg
            data['active'] = pid
            atomic_json(self.path, data)
            if method != 'keep':
                self.keys.pop(pid,None)
            if cfg['auth'] == 'session' and key:
                self.keys[pid] = key
            if os.name != 'nt' and method != 'keep':
                pkeys = self._read_posix_keys()
                if posix_key is not None:
                    pkeys[pid] = posix_key
                    self._write_posix_keys(pkeys)
                elif cfg['auth'] != 'saved' and pid in pkeys:
                    pkeys.pop(pid, None)
                    self._write_posix_keys(pkeys)
            return self.public()

    def select(self, pid, delete=False):
        with self.lock:
            data = self._read()
            if pid not in data['profiles']:
                raise ValueError('供应商配置不存在')
            if delete:
                if len(data['profiles']) == 1:
                    raise ValueError('请至少保留一个配置')
                del data['profiles'][pid]
                if data['active'] == pid:
                    data['active'] = next(iter(data['profiles']))
            else:
                data['active'] = pid
            atomic_json(self.path, data)
            if delete:
                self.keys.pop(pid,None)
                if os.name != 'nt':
                    pkeys = self._read_posix_keys()
                    if pid in pkeys:
                        pkeys.pop(pid, None)
                        self._write_posix_keys(pkeys)
            return self.public()

    def runtime(self, pid=None):
        with self.lock:
            data = self._read()
            saved = data['profiles'].get(pid or data['active'])
            if not saved:
                raise ValueError('供应商配置不存在')
            cfg = {k:v for k,v in saved.items() if k != 'sealed'}
            cfg['key'] = self._key(saved)
            if not cfg['key'] and saved['auth'] != 'none':
                raise ValueError('未配置密钥，请在本机供应商设置中填写或配置对应环境变量')
            return cfg
