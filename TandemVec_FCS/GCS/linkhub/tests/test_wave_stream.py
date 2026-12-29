"""@file test_wave_stream.py
@module LinkHub/实时波形
@brief 复现多窗口订阅、迟到读者、换源及历史/增量精度问题。
@frame 采样时间 @units 秒
"""
import asyncio
import json
import time
import unittest

from websockets.sync.client import connect

from server_fixture import LinkHubServerTest
from linkhub.core import LinkCore


class WaveRing(unittest.TestCase):
    def setUp(self):
        self.link = LinkCore('fake')
        self.link.set_modules(['monitor'])

    def test_precision_filter_and_order(self):
        link = self.link
        link._record_hist({'x': 9}, 1)
        self.assertFalse(link._wave_ring)
        link.set_wave_wake(lambda: None)
        cursor = link.wave_cursor()
        for i in range(3):
            link._record_hist({'x': i, 'unused': 10, 'bad': float('nan'), 'flag': True},
                              1797000000.0 + i / 6000, func=1 + i % 2)
        delta = link.wave_delta(*cursor, channels={'x', 'flag', 'bad'})
        self.assertFalse(delta['reset'])
        self.assertEqual([g['func'] for g in delta['f']], [1, 2, 1])
        self.assertTrue(all(g['k'] == ['x'] for g in delta['f']))
        self.assertEqual([g['r'][0] for g in delta['f']], link.hist_series(['x'], since=1)['x'])
        self.assertEqual(link.wave_delta(*link.wave_cursor())['f'], [])
        link.set_wave_wake(None)
        self.assertFalse(link._wave_ring)

    def test_gaps_and_source_changes(self):
        link = self.link
        link.set_wave_wake(lambda: None)
        first = link.wave_cursor()
        for i in range(link._wave_ring.maxlen + 1):
            link._record_hist({'x': i}, i)
        gen, seq = link.wave_cursor()
        for cursor in [first, (gen, seq + 1), (gen, seq - 3)]:
            delta = link.wave_delta(*cursor, max_items=2)
            self.assertTrue(delta['reset'])
            self.assertLessEqual(len(delta['f'][0]['r']), 2)
            self.assertEqual(delta['seq'], seq)
        link.clear_hist()
        self.assertNotEqual(gen, link.wave_cursor()[0])
        link._replay = object()
        link._record_hist({'x': 700}, 900)
        link._record_hist({'x': 42}, 1.2, -1, replay_source=link._replay)
        delta = link.wave_delta(gen, seq)
        self.assertTrue(delta['reset'] and delta['replay'])
        self.assertEqual(delta['f'][0]['r'], [[1.2, 42]])


class WaveServer(LinkHubServerTest):
    def setUp(self):
        self.link = self.service.core = LinkCore('fixture')
        self.link.set_modules(['monitor'])

    def wait_for(self, condition):
        end = time.monotonic() + 3
        while not condition():
            self.assertLess(time.monotonic(), end)
            time.sleep(.01)

    @staticmethod
    def wave(ws):
        end = time.monotonic() + 3
        while time.monotonic() < end:
            msg = json.loads(ws.recv(timeout=2))
            if msg['type'] == 'wave':
                return msg
        raise AssertionError('未收到波形增量')

    def test_live_socket_subscribe_unsubscribe_and_replace(self):
        url = self.base.replace('http:', 'ws:') + '/ws'
        with connect(url) as legacy, connect(url) as ws:
            cmd = {'type': 'wave_sub', 'on': True, 'channels': ['x']}
            for i in range(2):
                ws.send(json.dumps(cmd))
                self.wait_for(lambda: self.link._wave_wake is not None)
                self.link._record_hist({'x': i, 'y': 42}, 100 + i, 3)
                self.assertEqual(self.wave(ws)['f'], [{'func': 3, 'k': ['x'], 'r': [[100+i, i]]}])
                self.assertEqual(json.loads(legacy.recv(timeout=2))['type'], 'tick')
                ws.send(json.dumps({**cmd, 'on': False}))
                self.wait_for(lambda: self.link._wave_wake is None)
            ws.send(json.dumps(cmd))
            self.wait_for(lambda: self.link._wave_wake is not None)
            new_link = self.service.core = LinkCore('new')
            new_link.set_modules(['monitor'])
            self.wait_for(lambda: new_link._wave_wake is not None)
            self.assertTrue(self.wave(ws)['reset'])
            new_link._record_hist({'x': 33}, 120)
            self.assertEqual(self.wave(ws)['f'][0]['r'], [[120, 33]])
            self.assertIsNone(self.link._wave_wake)
            for _ in range(3):
                self.assertEqual(json.loads(legacy.recv(timeout=2))['type'], 'tick')
        self.wait_for(lambda: new_link._wave_wake is None)

    def test_blocked_reader_does_not_delay_fast_reader(self):
        async def exercise():
            blocked, resume = asyncio.Event(), asyncio.Event()
            sent = asyncio.Queue()

            class Socket:
                async def send_text(self, text):
                    if self is slow:
                        blocked.set()
                        await resume.wait()
                    else:
                        sent.put_nowait(json.loads(text))

            slow = Socket()
            clients = [self.service._Client(s) for s in (slow, Socket())]
            tasks = [asyncio.create_task(c.send()) for c in clients]
            try:
                for c in clients:
                    self.service._ws_clients[c.ws] = c
                    c.subscribe({'on': True})
                self.link._record_hist({'x': 1}, 1)
                await asyncio.wait_for(blocked.wait(), .5)
                await asyncio.wait_for(sent.get(), .5)
                self.link._record_hist({'x': 2}, 2)
                latest = await asyncio.wait_for(sent.get(), .5)
                self.assertEqual(latest['f'][0]['r'], [[2, 2]])
            finally:
                resume.set()
                for c in clients:
                    self.service._ws_clients.pop(c.ws)
                self.service._bind_wave_source()
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)

        asyncio.run(exercise())
