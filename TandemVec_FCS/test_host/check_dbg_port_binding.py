"""@file check_dbg_port_binding.py
@module 固件测试/DBG 端口绑定守卫
@brief 静态检查 communication.cpp 的 DBG 入口与退出均同步绑定串口指针并自注入验证防回归。
@frame N/A
@units 无

守护固件 DBG 控制台端口绑定不变量（防止 USB / 数传跨口假死回归）。

复现原缺陷：
1. 从 USB (Serial8) 进入 DBG 把 s_dbg_port 指向 Serial8；
2. exit 退出只清 s_dbg_mode，不把 s_dbg_port 恢复回 Serial6；
3. 之后数传 Serial6 发 DBG 只设 s_dbg_mode = true，不设 s_dbg_port = &Serial6，
   导致命令读取与 exit 都跑去 USB，而数传遥测已停，形成只能进不能出的死锁。

本测试静态检查 communication.cpp 中：
- 所有 `s_dbg_mode = true` 的赋值语句之后 4 行内必须显式设置对应的 `s_dbg_port`；
- 所有非 HIL/解锁强退的 DBG 关闭路径（exit 子命令）必须重置 `s_dbg_port = &Serial6`。
"""

from pathlib import Path
import re
import sys


def check_source(text: str):
    errors = []
    for m in re.finditer(r'(^[ \t]*)s_dbg_mode\s*=\s*true\s*;', text, re.M):
        tail = text[m.end():].splitlines()[:5]
        block = '\n'.join(tail)
        window = block.split('return;')[0]
        # 接收任意等号空白，必须确实给接收口赋值，注释或比较表达式不能抵消缺陷。
        if not re.search(r'^\s*s_dbg_port\s*=\s*&Serial[68]\s*;', window, re.M):
            line_no = text[:m.start()].count('\n') + 1
            errors.append(f'line {line_no}: s_dbg_mode = true 后未在同一分支内显式绑定 s_dbg_port')

    # 检查 exit 分支
    em = re.search(r'str(?:n)?cmp\(line,\s*"exit"(?:\s*,\s*\d+)?\)\s*==\s*0\)\s*\{(.{0,600})', text, re.S)
    if not em:
        errors.append('未找到 DBG exit 分支')
    elif 's_dbg_port = &Serial6' not in em.group(1).split('else if')[0]:
        errors.append('DBG exit 分支未将 s_dbg_port 恢复为 &Serial6')

    # 残帧自愈仲裁必须在 DBG 文本扫描之前，且在同一拍生效
    fn_start = text.find("void handleAnoCom()")
    fn_text = text[fn_start:] if fn_start >= 0 else ""
    arb_pos = fn_text.find("bfs::comm::arbitrateAnoRxStall(")
    scan_pos = fn_text.find("if (dbg_scan_decision.run_dbg_scan")
    recv_pos = fn_text.find("AnoCom.receiveData();")
    if arb_pos < 0 or scan_pos < 0 or not (arb_pos < scan_pos < recv_pos):
        errors.append("残帧自愈仲裁未在 DBG 扫描与 AnoCom.receiveData() 之前执行")

    return errors


def main():
    root = Path(__file__).resolve().parents[1]
    src = (root / 'src' / 'communication.cpp').read_text(encoding='utf-8')
    errors = check_source(src)
    # 自检：旧逻辑（去除 Serial6 入口和 exit 的绑定）必须能被本测试抓到，证明断言不是空转
    broken = src.replace('          s_dbg_port = &Serial6;   // 必须同步绑定命令收发口，避免上次 USB DBG 残留指针指向 Serial8\n', '')
    broken = broken.replace('stopLedDebug();\n        // 恢复数传口指针与空闲计时，否则下次从 Serial6 进入 DBG 仍会读写 USB 口导致假死\n        s_dbg_port = &Serial6;', 'stopLedDebug();', 1)
    broken_found = check_source(broken)
    assert len(broken_found) >= 2, f'自检未抓到故意注入的缺陷: {broken_found}'
    usb = re.sub(r'(?m)^\s*s_dbg_port\s*=\s*&Serial8\s*;', '        // s_dbg_port = &Serial8;', src, count=1)
    assert len(check_source(usb)) > len(errors), '未识别飞手专用 USB 入口缺失绑定'
    if errors:
        print('[FAIL] DBG 端口绑定守卫：')
        for e in errors:
            print('  -', e)
        return 1
    print(f'[PASS] DBG 端口绑定守卫通过（覆盖数传、USB、训练镜像和退出路径）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
