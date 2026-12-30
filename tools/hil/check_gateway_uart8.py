"""@file check_gateway_uart8.py @module 机载网关/串口验收
@brief 从真实主循环宿主桥验证 UART8 跨拍协议、台架隔离与应答。
@details 无串口接口，不向硬件下发。@frame 无 @units B @ref PROTOCOL-001
"""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'TandemVec_FCS/GCS/server'))
import anocom
from check_pilot_loop import Host, require


def check(binary, mode):
    host = Host(binary, mode=mode)
    try:
        def exchange(code, data, split=0):
            frame = anocom.encode_frame(code, data)
            raw = b''
            if split:
                raw = host.send(frame[:split])+b''.join(host.send() for _ in range(6))
            raw += host.send(frame[split:])+b''.join(host.send() for _ in range(16))
            require(not host.armed and not host.active, '查询不得解锁或注入')
            return [f for f in anocom.find_frames(raw) if f.valid]

        for split in (0, 1, 5, 10, 19):
            rows = exchange(0xf6, anocom.mission_payload(0, 0, 515, 0), split)
            replies = [anocom.mission_reply(f.payload) for f in rows if f.func == 0xf7]
            if mode == 'flight':
                require(len(replies)==1 and replies[0] and replies[0]['echo']==515, f'F7 丢失或错帧 {split}: {replies}')
            else:
                require(not replies, '台架错误响应 UART8 任务上行')
        for code, data, ack in [(0x60,b'\xff',0x60), (0xe0,b'\x01\x00\x00',0xe0)]:
            rows = exchange(code, data, 3)
            require(any(f.func==ack for f in rows)==(mode=='flight'), f'{mode} 应答错误 {code}')
        print('PASS', mode, 'UART8 F6/F7, archive, params, split frames')
    finally:
        host.close()


if __name__ == '__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('binary', type=Path)
    binary=args.parse_args().binary
    for mode in ('flight','pilot','auto'):
        check(binary, mode)
