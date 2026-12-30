"""@file check_unified_monitor.py
@module 硬件在环/单镜像台架宿主验收
@brief 用真实 setup、loop 和双串口夹具对拍两种 0x86 会话及启动模式隔离。
@details 没有物理串口入口。夹具在 Arduino 写引脚边界发现 PWM、点火或启用板载记录立即失败。
@frame 存档系与 NED，显示高度向上。@units s、µs、m、度 @ref VER-014、MOD-002 §0
"""
import argparse
import csv
import math
from pathlib import Path

if __package__:
    from .check_pilot_loop import Host, crsf, channels, require
    from .pilot_bench import PilotLoop, STEP, HEADER, DETAIL
else:
    from check_pilot_loop import Host, crsf, channels, require
    from pilot_bench import PilotLoop, STEP, HEADER, DETAIL


def check(binary, plant, mode, out):
    host = Host(binary, mode=mode)
    low, high = channels(), channels(True, 1900, True)
    low[2] = 988  # 对齐现场 ELRS 低端，避免量化后恰为无效哨兵 999。
    high[7] = 1800
    try:
        for i in range(400):
            host.send(rx=crsf(low) if i % 8 == 0 else b'')
        host.command('DBG')
        other = 'pilot' if mode == 'auto' else 'auto'
        host.command('hil ' + other + ' monitor')
        require(not host.active and not host.armed, '启动模式未锁定')
        if mode == 'flight':
            for cmd in ('hil pilot monitor', 'hil on', 'hil pilot'):
                host.command(cmd)
                require(not host.active and not host.armed, '飞行模式误入仿真')
            host.command('exit')
            print('PASS flight: no injection, physical PWM path exercised')
            return
        host.command('hil ' + mode + ' monitor')
        require(host.active, '同模式 HIL 无法启动')
        loop = PilotLoop(plant, noisy=True, mode=mode, monitor=True,
                         scenario='leg' if mode == 'auto' else 'idle')
        rows, different, exact = [], False, 0
        for i in range(31000 if mode == 'auto' else 5000):
            incoming = loop.inject()
            # 自动台架同时收到真实口高档，不能污染注入通道。真遥控台架只喂真实口低档。
            reply = host.send(incoming, crsf(high if mode == 'auto' else low) if i % 8 == 0 else b'')
            for row in loop.read(reply, i * STEP):
                require(len(HEADER)+len(DETAIL) == len(row) == 102, '0x86 字段数错误')
                require(all(map(math.isfinite, row)), '非有限样本')
                require(bool(int(row[93]) & 16) == (mode == 'auto'), '遥控来源错误')
                require(not rows or abs(row[0]-rows[-1][0]-5) < .001, '控制拍时标错误')
                if i > 3000:
                    require(row[99] == 18 and int(row[93]) & 46 == 46, '板端观测缺失')
                    require(row[59] < 1300 and row[29] > 0, '混入了错误的开关')
                    # 只有静置、未起飞的窗口可用重力判断单位，离地和撞地比力不满足该假设。
                    if i < 4300 and not row[4]:
                        require(-10.5 < row[70] < -9.0, '静置比力单位错误')
                    different |= abs(row[16]-row[32]) > .001
                    exact += 1
                rows.append(row)
            if loop.complete:
                break
        require(exact > 100 and different, '必须有独立的模型真值与飞控估计')
        require(rows and not rows[-1][23] and not loop.parser.bad and not loop.gaps, 'CRC、解析或时序错误')
        if mode == 'auto':
            require(loop.complete and loop.was_armed and loop.height_peak > 2.3 and not rows[-1][4],
                    '自动侧移场景未闭环降落上锁')
            require(max(abs(r[31]) for r in rows) > .2, '未形成可观测的侧移')
        else:
            require(rows[-1][24] == 3 and rows[-1][29] > 550 and not loop.was_armed, '真遥控低档状态错误')
            require(loop.sensors.sent[2] == loop.sensors.sent[4] == 0, '真遥控被电脑注入')
        host.command('hil off')
        require(not host.armed and not host.active, '退出未上锁')
        for i in range(300):
            host.send(rx=crsf(high) if i % 8 == 0 else b'')
        require(not host.armed and not host.active, '待机误解锁')
        for i in range(400):
            host.send(rx=crsf(low) if i % 8 == 0 else b'')
        host.command('DBG')
        host.command('hil ' + mode + ' monitor')
        require(host.active, '无复位重入失败')
        again = PilotLoop(plant, noisy=False, mode=mode, monitor=True)
        for i in range(180):
            usb = again.inject() if i < 40 else b''
            reply = host.send(usb, crsf(low) if i % 8 == 0 else b'')
            list(again.read(reply, i * STEP))
        require(again.last and again.last[23] == 0 and not again.parser.bad and not host.active and not host.armed,
                '重入或停发注入保护失败')
        if out:
            out.mkdir(parents=True, exist_ok=True)
            with (out / (mode+'.csv')).open('x', encoding='utf8', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(HEADER+DETAIL)
                writer.writerows(rows)
        print('PASS', mode, loop.stats(), 'reentry and timeout OK')
    finally:
        host.close()


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('binary', type=Path)
    ap.add_argument('plant', type=Path)
    ap.add_argument('--out', type=Path, help='新建原频记录，已有文件不覆盖')
    args = ap.parse_args()
    for name in ('flight','auto','pilot'):
        check(args.binary, args.plant, name, args.out)
