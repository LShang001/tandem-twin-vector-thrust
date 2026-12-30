"""@file packets.py
@module LinkHub/接收缓存
@brief 逐包统计、最新原帧及短时波形。与串口缓冲、录制和控制快照隔离。
@details 写入和浅快照由 LinkCore 锁保护，字段展开、历史转换和 JSON 均在锁外。
@frame 接收时钟 @units s、Hz、B @ref PROTOCOL-001
"""
from collections import OrderedDict, deque
import math
import time
import uuid

from .packet_fields import describe


class PacketCache:
    def __init__(self):
        self.generation = uuid.uuid4().hex
        self.entries = OrderedDict()
        self.samples = deque(maxlen=8192)
        self.rx = deque(maxlen=21)
        self.total = self.bad = self.evicted = 0
        self.start = time.monotonic()

    def ano(self, raw, now):
        # 校验已在切帧处完成，包含没有注册解码器的功能码和非默认目标地址。
        code = raw[3]
        key = f'A:{raw[1]}:{raw[2]}:{code}'
        n = len(raw)-8
        if code in (0xe1, 0xe2, 0xf2) and n >= 2:
            short = (code == 0xe1 and n in (2, 5)) or (code == 0xe2 and n == 18)
            key += '/' + str(raw[6] if short else int.from_bytes(raw[6:8], 'little'))
        elif code == 0xf3 and n == 20:
            key += '/' + str(int.from_bytes(raw[7:9], 'little'))
        elif code == 0x61 and n == 22:
            key += '/' + str(raw[6])
        self.put(key, now, raw, None)

    def mav(self, msg, now):
        raw = bytes(msg.get_msgbuf())
        if len(raw) < 8 or raw[0] not in (0xfe, 0xfd):
            return
        src, comp, mid = ((raw[5], raw[6], int.from_bytes(raw[7:10], 'little')) if raw[0] == 0xfd
                          else (raw[3], raw[4], raw[5]))
        self.put(f'M{raw[0]}:{src}:{comp}:{mid}', now, raw, type(msg))

    def put(self, key, now, raw, meta):
        entry = self.entries.get(key)
        if entry is None:
            if len(self.entries) >= 512:
                self.entries.popitem(last=False)
                self.evicted += 1
            entry = self.entries[key] = [0, deque(maxlen=21), None, now]
        self.entries.move_to_end(key)
        self.total += 1
        entry[0] += 1
        # 固定 100 ms 计数桶，对高频包和同一批到达的多帧都逐帧计数。
        tick = int(now*10)
        for buckets in (entry[1], self.rx):
            if not buckets or buckets[-1][0] != tick:
                buckets.append((tick, 1))
            else:
                buckets[-1] = tick, buckets[-1][1]+1
        entry[2] = (raw, meta)
        entry[3] = now
        self.samples.append((now, key, entry[2]))

    def capture(self, watch, stale_ms=2000):
        now = time.monotonic()
        tick = int(now*10)
        # @formula 接收率 = 最近 20 个完整计数桶内的帧数 / 实际已观测秒数
        elapsed = min(2., tick/10-self.start)
        rate = sum(n for slot, n in self.rx if tick-20 <= slot < tick) / elapsed if elapsed >= .5 else 0
        rows = []
        for key, (count, buckets, sample, last) in self.entries.items():
            hits = sum(n for slot, n in buckets if tick-20 <= slot < tick)
            age = max(0, round((now-last)*1000))
            hz = round(hits/elapsed, 2) if elapsed >= .5 and age < stale_ms else 0
            rows.append((key, count, age, hz, sample))
        return dict(generation=self.generation, rate=round(rate, 1), total=self.total, bad=self.bad, evicted=self.evicted,
                    now=now, rows=rows, stale_ms=stale_ms, samples=list(self.samples) if watch else [])


def expand(snapshot, watch):
    """按实际采样时标提取所选字段，既不按 UI 轮询频率抽点，也不人为补采。"""
    packets = []
    for key, count, age, hz, sample in snapshot.pop('rows'):
        packets.append(dict(key=key, count=count, age=age, hz=hz, **describe(key, sample)))
    series = {key: {name: [] for name in names} for key, names in watch.items()}
    for stamp, key, sample in snapshot.pop('samples'):
        if key not in watch or stamp < snapshot['now']-10:
            continue
        for name, val in describe(key, sample, watch[key]).items():
            if isinstance(val, (float, int)) and math.isfinite(val) and abs(val) <= 2**53-1:
                series[key][name].append((round(stamp, 6), float(val)))
    return dict(snapshot, packets=packets, series=series)
