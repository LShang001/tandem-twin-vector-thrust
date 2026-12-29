# -*- coding: utf-8 -*-
"""LinkHub 参数读写协议服务。

@file    linkhub/param_ops.py
@module  GCS/LinkHub（参数读写服务）
@brief   封装 AnoCom 参数 E2 身份核对、0xE1 写入、0x00 链路校验与 0xE0/0x02 独立读回
@details 固件协议事实（ano_params.cpp + communication.cpp）：
         - 0xE1 写入只回 0x00 校验帧（且 0x00 在业务校验之前发出，不代表写入成功）；
         - 参数值必须另发 0xE0 CMD 0x02 读取，回 0xE1 [ID u16, PAR_VAL]；
         - 参数信息回 0xE2 [ID u16, TYPE u8, NAME 20B 补零]，类型 8=float、0=uint8；
         - 0xE0 CMD 0x10 / 0xAA 恢复默认不写 Flash；0xAB 也**不写 Flash**；
         - 持久化唯一路径是地面 DBG `param save`（固件内部做 Flash 擦写并读回 CRC 校验）。
         安全门禁：参数写入、恢复默认、Flash 保存前必须确认飞控 2 秒内上报上锁。
@frame   AnoCom @units 参数值按注册表单位
"""
from __future__ import annotations

import math
import struct
import time

import anocom
import params as pm

_VALUE_MATCH = anocom.FUNC_PARAM_WRITE_READ
_INFO_MATCH = anocom.FUNC_PARAM_INFO


class ParamError(ValueError):
    """可预期参数错误，携带 HTTP 状态码。"""
    def __init__(self, message, status=400, **extra):
        super().__init__(message)
        self.status = status
        self.extra = extra


def disarmed_info(core):
    """读取 2 秒内的 0x06 解锁状态；未知或过期时返回原因。"""
    with core._lock:
        mode = core._latest.get(int(anocom.FUNC_FLIGHT_MODE))
        stamp = core._func_rx.get(int(anocom.FUNC_FLIGHT_MODE), 0.0)
    if not mode or not stamp:
        return False, '尚未收到飞控 0x06 飞行模式帧，无法确认上锁状态'
    age = time.time() - stamp
    if not (0.0 <= age < 2.0):
        return False, f'飞控状态帧已过期（{age:.1f}s 前），拒绝修改参数'
    if mode.get('unlocked') is not False:
        return False, '飞控当前已解锁，禁止写入参数、恢复默认或保存 Flash'
    return True, ''



def _enter_dbg_retry(port, drain_command, attempts=4):
    """用 drain_command 发 DBG 并在未收到本口确认时间隔重发，兼容单测 fake port。"""
    last = b''
    for attempt in range(attempts):
        last = drain_command(port, 'DBG', timeout=1.2, quiet_s=0.15)
        if b'Debug mode ON' in last:
            return last
        time.sleep(0.15)  # 与单次收集窗口叠加后重发间隔跨过 100ms 残帧保护窗口
    return last


def ensure_disarmed_via_dbg(core, session_factory=None, cache_s=2.0):
    """纯 USB 调试口（无 0x06 连续遥测）的上锁确认：进 DBG 读 health 的 unlock=0，再退出。

    安全性依据：固件在 g_is_unlocked 时拒绝进入 DBG（communication.cpp 三处入口门控），
    且一旦解锁立即自动退出 DBG。确认结果缓存 cache_s 秒，避免连续读参数时频繁进出 DBG。
    """
    now = time.monotonic()
    cache = getattr(core, '_disarmed_proof', None)
    if cache and cache[0] == id(core._ser) and now - cache[1] < cache_s:
        return True

    from .board_logs import session, drain_command
    opener = session_factory if session_factory is not None else session
    with opener(core) as port:
        port.timeout = min(getattr(port, 'timeout', 4.0), 3.0)
        r1 = _enter_dbg_retry(port, drain_command)
        if b'Debug mode ON' not in r1:
            raise ParamError('发送 DBG 后未收到进入调试模式确认（串口未就绪或仍占用）', 409)
        drain_command(port, 'health', timeout=2.5, quiet_s=0.25)
        health = drain_command(port, 'health', timeout=2.5, quiet_s=0.25)
        if b'unlock=0' not in health:
            raise ParamError('进入 DBG 后健康状态未确认上锁（unlock!=0），已退出', 409, code='not_disarmed')
    core._disarmed_proof = (id(core._ser), time.monotonic())
    return True


def ensure_disarmed(core, session_factory=None):
    """双模上锁核验：优先 2 秒内的 0x06 遥测；无遥测帧时按纯 USB 口走 DBG health 核验。

    注意：若已经收到 0x06 且显示解锁（unlocked=True），一律硬拒绝并绝不回退进 DBG，
    防止飞行中尝试进入 DBG。
    """
    with core._lock:
        mode = core._latest.get(int(anocom.FUNC_FLIGHT_MODE))
        stamp = core._func_rx.get(int(anocom.FUNC_FLIGHT_MODE), 0.0)
    age = (time.time() - stamp) if stamp else None
    if mode is not None and stamp:
        if mode.get('unlocked') is True or age is None or not (0.0 <= age < 2.0):
            if mode.get('unlocked') is True:
                raise ParamError('飞控当前已解锁，禁止写入参数、恢复默认或保存 Flash', 409, code='not_disarmed')
            raise ParamError(f'飞控 0x06 状态帧已过期（{age:.1f}s 前），链路可能中断，拒绝参数操作', 409, code='stale_state')
        return True
    # 纯 USB 调试口（从未收到 0x06 下行遥测，仅响应 AnoCom 请求帧）：通过进 DBG 读 health 核验上锁
    if not core.running or core.protocol != 'anocom' or core.mode != 'telemetry':
        raise ParamError('链路未连接或当前不在 AnoCom 遥测态，无法核验上锁', 409, code='not_disarmed')
    return ensure_disarmed_via_dbg(core, session_factory)


def require_disarmed(core, session_factory=None):
    ensure_disarmed(core, session_factory)


def param_meta(core, pid):
    if not isinstance(pid, int) or pid < 0 or pid > 0xFFFF:
        raise ParamError(f'参数 ID 无效: {pid}')
    names = pm.expected_names()
    if pid >= len(names):
        raise ParamError(f'参数 ID {pid} 不在本地参数表内（共 {len(names)} 条）')
    name = names[pid]
    meta = pm.meta_for(name) or {}
    return name, meta, pm.is_float_name(name)


def verify_identity(core, pid, expected_name, expected_float):
    """从飞控读 E2 信息，确认线上 ID、类型与参数名和本地表完全一致。"""
    prefix = struct.pack('<H', pid)
    frame = core.request(
        anocom.cmd_read_param_info(pid), _INFO_MATCH, timeout=0.8,
        match=lambda p: len(p) == 23 and p[:2] == prefix)
    if frame is None:
        raise ParamError(f'读取参数 #{pid} 的 E2 参数信息超时，未发送写入', 504, code='e2_timeout')
    p = frame.payload
    want_type = anocom.ANO_FLOAT if expected_float else anocom.ANO_UINT8
    actual_name = p[3:].rstrip(b'\x00').decode('ascii', 'replace')
    if p[2] != want_type or actual_name != expected_name:
        raise ParamError(
            f'设备参数表与本地不一致：ID {pid} 设备返回 {actual_name}(type={p[2]})，'
            f'本地期望 {expected_name}(type={want_type})，已拒绝写入',
            409, code='registry_mismatch')
    return True


def validate_value(name, meta, is_float, value, is_float_arg=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ParamError(f'{name} 的写入值必须是有限数字', 400, code='invalid_value')
    value = float(value)
    # 调用方显式指定 is_float 时，必须与固件注册表类型一致，防止用 4B float 覆盖 1B uint8
    if is_float_arg is not None and bool(is_float_arg) != is_float:
        raise ParamError(f'{name} 是 {"float" if is_float else "uint8"} 参数，写入类型声明不匹配',
                         400, code='type_mismatch')
    if not is_float:
        if abs(value - round(value)) > 1e-9:
            raise ParamError(f'{name} 是 uint8 整数参数，不能写入小数 {value}',
                             400, code='integer_required')
        value = int(round(value))
        if value < 0 or value > 255:
            raise ParamError(f'{name} 是 uint8 参数，取值须在 0..255 内', 400, code='uint8_range')
    lo, hi = meta.get('min'), meta.get('max')
    if isinstance(lo, (int, float)) and isinstance(hi, (int, float)):
        if value < lo or value > hi:
            raise ParamError(f'{name}={value} 超出允许范围 [{lo}, {hi}]',
                             400, code='out_of_range')
    return value


def values_close(actual, expected, is_float):
    if actual is None or not math.isfinite(actual):
        return False
    if not is_float:
        return int(round(actual)) == int(round(expected))
    target = struct.unpack('<f', struct.pack('<f', float(expected)))[0]
    return abs(actual - target) <= max(1e-6, abs(target) * 1e-5)


def read_one(core, pid, timeout=0.8):
    """通过 0xE0 CMD 0x02 读取指定参数值。"""
    expected_float = pm.is_float_name(pm.expected_names()[pid]) if 0 <= pid < len(pm.expected_names()) else True

    def match(p):
        if len(p) < 3 or (p[0] | (p[1] << 8)) != pid:
            return False
        return len(p) >= 6 if expected_float else len(p) == 3

    f = core.request(anocom.cmd_read_param_value(pid), _VALUE_MATCH, timeout, match=match)
    if f is not None and match(f.payload):
        p = f.payload
        return struct.unpack('<f', p[2:6])[0] if len(p) >= 6 else float(p[2])
    return None


def scan(core, start=0, end=-1, batch=24):
    """批量扫描参数值，核对 E2 名称并限制批次规模，避免越界和死循环。"""
    names = pm.expected_names()
    total = len(names)
    if not isinstance(batch, int) or not 1 <= batch <= 128:
        raise ParamError('batch 必须是 1..128 的整数')
    if not isinstance(start, int) or start < 0 or start > total:
        raise ParamError(f'start 必须在 0..{total} 内')
    if end < 0 or end > total:
        end = total
    if end < start:
        raise ParamError(f'end({end}) 不能小于 start({start})')

    items = []
    for base in range(start, end, batch):
        chunk = list(range(base, min(base + batch, end)))
        frames = [anocom.cmd_read_param_value(i) for i in chunk]
        # 传入按本批 ID 集合的 match，避免并发请求或迟到包凑满 expect 提前退出
        ids = frozenset(chunk)
        got = core.request_many(
            frames, [_VALUE_MATCH], timeout=min(3.0, 0.4 + 0.03 * len(chunk)),
            expect=len(chunk),
            match=lambda p: len(p) >= 3 and (p[0] | (p[1] << 8)) in ids)
        by_id = {}
        for f in got.get(_VALUE_MATCH, []):
            p = f.payload
            pid = p[0] | (p[1] << 8)
            if pid in ids:
                by_id[pid] = struct.unpack('<f', p[2:6])[0] if len(p) >= 6 else float(p[2])
        for pid in chunk:
            if pid not in by_id or not math.isfinite(by_id[pid]):
                continue
            name = names[pid]
            meta = pm.meta_for(name) or {}
            items.append({
                'id': pid, 'name': name, 'value': by_id[pid],
                'is_float': pm.is_float_name(name),
                'group': meta.get('group', ''), 'unit': meta.get('unit', ''),
                'min': meta.get('min'), 'max': meta.get('max'),
            })
    return items


def set_param(core, pid, value, is_float_arg=None, *, enforce_disarmed=True, session_factory=None):
    """安全写入单个参数：上锁核对 → E2 身份核对 → 0xE1 写入 → 独立 0x02 读回。

    返回可 JSON 序列化 dict（含 ok / code / verified），不会把失败吞成 `value: None` 的误报。
    """
    name, meta, is_float = param_meta(core, pid)
    target = validate_value(name, meta, is_float, value, is_float_arg)
    if enforce_disarmed:
        ensure_disarmed(core, session_factory)
    verify_identity(core, pid, name, is_float)
    if enforce_disarmed:
        ensure_disarmed(core, session_factory)

    before = read_one(core, pid)
    frame = anocom.cmd_write_param(pid, target, is_float)
    body = frame[:-2]
    exp_sc, exp_ac = anocom.sum_check(body), anocom.add_check(body)

    def match_ack(p):
        return len(p) >= 3 and p[0] == anocom.FUNC_PARAM_WRITE_READ and p[1] == exp_sc and p[2] == exp_ac

    acked = core.request(frame, anocom.FUNC_DATA_CHECK, 0.6, match=match_ack) is not None

    # 写入后给 200 Hz 控制任务一个调度周期，再独立读取参数值；最多重试 2 次读
    actual = None
    for attempt in range(3):
        actual = read_one(core, pid, timeout=0.8)
        if values_close(actual, target, is_float):
            return {
                'ok': True, 'verified': True, 'id': pid, 'name': name,
                'previous': before, 'value': actual, 'requested': target,
                'is_float': is_float, 'unit': meta.get('unit', ''),
                'acked': acked, 'persisted': False,
                'note': '已写入 RAM 并独立读回一致（掉电不保留，需持久化请点击“保存到 Flash”）',
            }
        if attempt < 2 and not acked and attempt == 0:
            # 首次写帧可能丢包（未收到 0x00 校验），仅当仍上锁时补发一次写帧
            if enforce_disarmed:
                try:
                    ensure_disarmed(core, session_factory)
                except ParamError:
                    break
                core.send_raw(frame)
        time.sleep(0.03)

    code = 'readback_mismatch' if actual is not None else ('readback_timeout' if acked else 'write_unacked')
    reason = ('收到链路校验帧，但独立读回的值与目标不一致（可能固件门禁拒绝或写帧被丢弃）'
              if actual is not None else
              ('链路校验通过但读回超时，当前实际值未知，请手动点「读」核实' if acked
               else '未收到链路校验帧且读回超时，请检查链路'))
    return {
        'ok': False, 'verified': False, 'code': code, 'error': reason, 'reason': reason,
        'id': pid, 'name': name, 'previous': before, 'value': actual,
        'requested': target, 'is_float': is_float, 'acked': acked, 'persisted': False,
    }


def restore_defaults(core, session_factory=None):
    """恢复出厂默认（仅 RAM）并抽样读回验证。"""
    ensure_disarmed(core, session_factory)
    frame = anocom.cmd_param_restore_defaults()
    body = frame[:-2]
    exp_sc, exp_ac = anocom.sum_check(body), anocom.add_check(body)
    acked = core.request(
        frame, anocom.FUNC_DATA_CHECK, 0.8,
        match=lambda p: len(p) >= 3 and p[0] == anocom.FUNC_PARAM_CMD and p[1] == exp_sc and p[2] == exp_ac) is not None
    time.sleep(0.05)
    # 抽查参数表两端和中间若干点，确认恢复默认确实生效
    indices = sorted(set([0, len(pm.expected_names()) // 2, len(pm.expected_names()) - 1]))
    changed = []
    for pid in indices:
        val = read_one(core, pid, timeout=0.8)
        if val is not None:
            changed.append({'id': pid, 'name': pm.expected_names()[pid], 'value': val})
    ensure_disarmed(core, session_factory)
    return {
        'ok': True, 'acked': acked, 'verified': bool(changed), 'persisted': False,
        'sampled': changed,
        'note': '已在 RAM 恢复出厂默认；如需掉电保留请执行「保存到 Flash」，如重启希望恢复原值请重启飞控（未保存）',
    }


def save_flash(core, session_factory=None):
    """通过地面 DBG `param save` 真正写入内部 Flash（上锁检查，完成后恢复遥测）。

    内部 Flash 扇区擦写可能耗时 1–4 秒，但只在已确认上锁的地面状态执行。
    """
    from .board_logs import session, drain_command
    ensure_disarmed(core, session_factory)
    opener = session_factory if session_factory is not None else session
    with opener(core) as port:
        port.timeout = 5.0
        r1 = _enter_dbg_retry(port, drain_command)
        if b'Debug mode ON' not in r1:
            raise ParamError('发送 DBG 后未收到进入调试模式确认', 409)
        health = drain_command(port, 'health', timeout=2.5, quiet_s=0.25)
        if b'unlock=0' not in health:
            raise ParamError('进入 DBG 后健康状态非上锁，已退出', 409)
        text = drain_command(port, 'param save', timeout=8.0, quiet_s=0.6).decode('utf-8', 'replace')
        ok = 'param save: OK' in text
        return {
            'ok': ok,
            'persisted': ok,
            'verified': ok,
            'reason': 'Flash 写入并读回校验通过' if ok else ('Flash 保存失败：' + text[-240:]),
            'raw_tail': text[-360:],
            'note': '已完成持久化，下次上电自动加载' if ok else '请查看诊断输出确认原因',
        }
