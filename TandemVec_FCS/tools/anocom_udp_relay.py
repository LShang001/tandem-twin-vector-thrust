#!/usr/bin/env python3
"""AnoCom 串口 -> UDP 中转（本机匿名助手 + 局域网广播 + 命令回程）。

@file    anocom_udp_relay.py
@module  工具/数传中转（TandemVec_FCS/tools）
@brief   一个进程独占串口，把 AnoCom 字节流按完整帧转发到 UDP，并回程写串口
@details 输入：串口字节流（LR24 数传透传）、UDP 命令包；
         处理：AB 帧边界切帧（半帧留缓冲）→ 按 --agg-ms 聚合 → 单播本机 + 广播；
         回程：监听 --cmd-port，收到任意 UDP 包原样写串口（匿名助手/GCS 的命令）；
         输出：UDP 数据报 + 每秒统计行。
@theory  N/A（链路转发，不解算协议字段）
@ref     PROTOCOL-001 §1（帧格式 AB|src|dst|func|len|data|SC|AC）、
         COMM-001「当前遥测频率」、GCS-001 §2、docs/GCS-扩展指南.md（UDP 链路）
@frame   N/A
@units   帧率 Hz、字节率 B/s、聚合毫秒
@note    ★ 串口只能有一个读者：本进程开着时，匿名助手/GCS 不能再直接开 COM。
  ★ 必须按完整帧切包：一个数据报里只放整帧，接收端才不会因跨包半帧丢帧。
  ★ 发送 socket 绑定 --cmd-port，接收端学到的对端就是该端口，回程自然回到本进程。
  ★ 匿名助手侧填「本地端口 = --local-port，目标 IP/端口 = 127.0.0.1:--cmd-port」。
  ★ 上行不通时先查数传模块工作模式（必须双工）与 CH340/模块 TX-RX 接线，不是软件问题。
用法：
    py tools/anocom_udp_relay.py --port COM6
    py tools/anocom_udp_relay.py --port COM6 --local-port 19001 --broadcast-port 19002 --cmd-port 19000
"""
from __future__ import annotations

import argparse
import os
import socket
import sys
import threading
import time

# 硬超时看门狗：serial 的 timeout 管不住 open 与驱动层阻塞
threading.Thread(target=lambda: (time.sleep(3600), print('WATCHDOG 1h', flush=True), os._exit(2)),
                 daemon=True).start()

try:
    import serial
except ImportError:  # pragma: no cover
    print('缺少 pyserial：py -3.12 -m pip install pyserial', flush=True)
    raise SystemExit(2)


def split_frames(buf: bytes):
    """按 AnoCom 帧边界切完整帧。

    @brief  返回 (帧字节列表, 校验失败数, 已消费字节数)
    @note   半帧留在缓冲等下一块；校验失败按帧长跳过，不重同步到帧内。
    """
    out, bad, i, n = [], 0, 0, len(buf)
    while i + 8 <= n:
        if buf[i] != 0xAB:
            i += 1
            continue
        length = buf[i + 4] | (buf[i + 5] << 8)
        end = i + 6 + length + 2
        if end > n:
            break
        if (sum(buf[i:end - 2]) & 0xFF) == buf[end - 2]:
            out.append(bytes(buf[i:end]))
        else:
            bad += 1
        i = end
    return out, bad, i


def main() -> int:
    ap = argparse.ArgumentParser(description='AnoCom 串口 -> UDP 中转')
    ap.add_argument('--port', default='COM6', help='串口名（COM6）')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--local-port', type=int, default=19001, help='本机消费者（匿名助手/GCS）端口')
    ap.add_argument('--broadcast-port', type=int, default=19002, help='局域网广播端口')
    ap.add_argument('--cmd-port', type=int, default=19000, help='命令回程端口（同时作为发送源端口）')
    ap.add_argument('--agg-ms', type=float, default=10.0, help='聚合毫秒；0=每轮读到就发')
    ap.add_argument('--poll-ms', type=float, default=1.0, help='串口轮询间隔；0=read(512) 阻塞读')
    ap.add_argument('--no-broadcast', action='store_true', help='只要本机单播')
    ap.add_argument('--stats', type=float, default=5.0, help='统计打印间隔秒')
    ap.add_argument('--seconds', type=float, default=0.0, help='自测用：跑满即退出，0=一直跑')
    args = ap.parse_args()

    # ★ 收发分离：Windows 上只要向没人监听的端口 sendto，回程会收到 ICMP
    #   Port Unreachable，之后每次 recvfrom 都抛 WSAECONNRESET（10054），
    #   回程线程被打断且命令再也收不到；接收 socket 只收不发即可免疫。
    rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx_sock.bind(('', args.cmd_port))
    rx_sock.settimeout(0.2)

    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    # 源端口由系统分配：消费端必须显式指定回程目标 127.0.0.1:cmd_port，
    # 例如 GCS 用 udp:19001@127.0.0.1:19000，不要依赖"学习对端"。

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.rts = True
    ser.dtr = True

    stop = threading.Event()
    written = 0

    def cmd_loop():
        """@brief 回程：UDP 命令包 -> 串口"""
        nonlocal written
        while not stop.is_set():
            try:
                data, _ = rx_sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                # 端口不可达等瞬时错误不能退出线程（否则回程静默失效）
                print(f'回程接收告警: {exc}', flush=True)
                continue
            if data:
                ser.write(data)
                ser.flush()
                written += 1

    threading.Thread(target=cmd_loop, daemon=True, name='cmd-rx').start()

    buf = b''
    pending = []
    pending_bytes = 0
    last_flush = time.perf_counter()
    agg = args.agg_ms / 1000.0
    frames_total = bad_total = 0
    pkt_total = 0
    t_start = last_report = time.perf_counter()
    print(f'中转启动: {args.port}@{args.baud} -> 127.0.0.1:{args.local_port}'
          f'{" + 255.255.255.255:" + str(args.broadcast_port) if not args.no_broadcast else ""}'
          f' | 回程 {args.cmd_port} | 聚合 {args.agg_ms:.0f}ms', flush=True)

    try:
        while args.seconds <= 0 or time.perf_counter() - t_start < args.seconds:
            if args.poll_ms > 0:
                n = ser.in_waiting
                chunk = ser.read(n) if n else b''
                if not chunk:
                    time.sleep(args.poll_ms / 1000.0)
            else:
                chunk = ser.read(512)

            if chunk:
                buf += chunk
                frames, bad, consumed = split_frames(buf)
                buf = buf[consumed:]
                bad_total += bad
                for f in frames:
                    pending.append(f)
                    pending_bytes += len(f)
                frames_total += len(frames)

            now = time.perf_counter()
            fire = bool(pending) and ((agg <= 0) or (now - last_flush >= agg) or pending_bytes >= 900)
            if fire:
                payload = b''.join(pending)
                tx_sock.sendto(payload, ('127.0.0.1', args.local_port))
                if not args.no_broadcast:
                    tx_sock.sendto(payload, ('255.255.255.255', args.broadcast_port))
                pkt_total += 1
                pending.clear()
                pending_bytes = 0
                last_flush = now

            if now - last_report >= args.stats:
                dt = now - last_report
                el = now - t_start
                print(f'[{el:6.1f}s] 帧 {frames_total/el:6.1f} fps  包 {pkt_total/el:5.1f} pps  '
                      f'校验失败 {bad_total}  回程写入 {written}', flush=True)
                last_report = now
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        time.sleep(0.05)
        ser.close()
        rx_sock.close()
        tx_sock.close()
        print(f'退出: 共 {frames_total} 帧 / {pkt_total} 包 / 校验失败 {bad_total} / 回程 {written}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())