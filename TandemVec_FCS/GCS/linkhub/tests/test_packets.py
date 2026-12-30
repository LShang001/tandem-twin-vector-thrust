"""@file test_packets.py @module LinkHub/接收缓存回归
@brief 用协议字节验证拼帧、原值、帧率、缓存边界、隔离和回放。
@frame 源协议 @units Hz、ms、B @ref PROTOCOL-001
"""
from pathlib import Path
import json
import struct
import time
import unittest
from unittest.mock import patch
from urllib.parse import urlencode

from server_fixture import LinkHubServerTest
from linkhub.core import LinkCore, anocom
from linkhub.mavlink_input import mavlink2
from linkhub.packets import PacketCache, expand
from linkhub.packet_fields import ANO, describe, mav_layout


class Wire:
    is_open = True

    def __init__(self, link, blocks):
        self.blocks = iter(blocks)
        self.link = link

    def read(self, n):
        block = next(self.blocks, b'')
        if not block:
            self.link._stop.set()
        return block

    def close(self):
        self.is_open = False


def receiver(blocks):
    link = LinkCore('fixture', poll_ms=0, agg_ms=0)
    link.set_modules(['monitor', 'record'])
    link._ser = Wire(link, blocks)
    link._flush = lambda _: time.perf_counter()
    link._read_loop()
    return link


class PacketTests(unittest.TestCase):
    def test_bad_split_foreign_unknown_and_rate(self):
        frame = anocom.encode_frame(3, struct.pack('<3hB', -1234, 60, 980, 17))
        unknown = anocom.encode_frame(0xaa, b'\x04\x05', 14)
        link = receiver([frame[:4], frame[4:]+frame[:-1]+bytes([frame[-1]^1])+unknown])
        data = link.packet_snapshot({'A:5:255:3':{'roll'}})
        self.assertEqual((data['bad'],data['total']), (1,2))
        item, other = data['packets']
        self.assertEqual(bytes.fromhex(item['hex']),frame)
        self.assertEqual(item['fields'][0],dict(name='roll',raw=-1234,value=-12.34,unit='°',offset=0,width=2,type='int16'))
        self.assertEqual(data['series'][item['key']]['roll'][0][1],-12.34)
        self.assertEqual(other['fields'][1]['name'],'byte[1]')
        self.assertEqual(other['fields'][1]['value'],5)
        cache = PacketCache()
        cache.start = 100.
        for i in range(200):
            cache.ano(frame,100+i/100)
        with patch('linkhub.packets.time.monotonic',return_value=102.):
            self.assertEqual(cache.capture({})['rows'][0][3],100)
        with patch('linkhub.packets.time.monotonic',return_value=105.):
            self.assertEqual(cache.capture({})['rows'][0][3],0)

    def test_every_ano_decoder_and_bad_length(self):
        self.assertFalse(set(anocom.DECODERS)-set(ANO))
        for code in ANO:
            for n in (0,1,2,3,4,5,6,7,9,11,12,16,18,20,23,36,55,256):
                raw = anocom.encode_frame(code, b'\xff'*n)
                desc = describe('test',(raw,None))
                self.assertEqual(sum(x['width'] for x in desc['fields']), n, code)
                json.dumps(desc, allow_nan=False)

    def test_interleaved_variables_and_bounded_cache(self):
        cache = PacketCache()
        for i in range(9000):
            cache.ano(anocom.encode_frame(0xf2,struct.pack('<Hf',i,i+0.25)), time.monotonic())
        self.assertEqual((len(cache.entries),len(cache.samples)),(512,8192))
        last = expand(cache.capture({}),{})['packets'][-1]
        self.assertTrue(last['key'].endswith('/8999'))
        self.assertEqual(last['fields'][-1]['value'],8999.25)

    def test_mavlink_common_field_widths(self):
        for cls in mavlink2.mavlink_map.values():
            width = sum(struct.calcsize('<'+fmt) for _,fmt,_,_ in mav_layout(cls))
            self.assertEqual(width, cls.unpacker.size, cls.msgname)

    def test_mavlink_native_v1_v2_and_arrays(self):
        link=LinkCore('fixture', protocol='mavlink')
        link.set_modules(['monitor'])
        sender=mavlink2.MAVLink(None,srcSystem=9,srcComponent=7)
        msg=sender.attitude_encode(120,1.25,-.75,0,0,0,0)
        for v1 in [True,False]:
            raw=msg.pack(sender,force_mavlink1=v1)
            link._ingest_mavlink(raw)
            last=link.packet_snapshot({})['packets'][-1]
            self.assertEqual(last['hex'],raw.hex(' ').upper())
            self.assertEqual(last['name'],'ATTITUDE')
            self.assertEqual(last['route'],'SYS 9 · COMP 7')
            self.assertEqual(last['fields'][1]['value'],1.25)
            self.assertEqual(last['fields'][-1]['value'],0)
        battery=sender.battery_status_encode(1,2,3,45,list(range(1100,1110)),901,10,11,35)
        link._ingest_mavlink(battery.pack(sender))
        d=link.packet_snapshot({})
        self.assertEqual((len(d['packets']),d['total']),(3,3))
        fields={f['name']:f for f in d['packets'][-1]['fields']}
        self.assertEqual(fields['voltages[9]']['value'],1109)
        self.assertEqual(fields['current_battery']['value'],901)


class PacketHTTP(LinkHubServerTest):
    def test_clear_isolated_and_replay_reset(self):
        frame=anocom.encode_frame(3,struct.pack('<3hB', 1250,40,-123,1))
        link=self.service.core=receiver([frame*3])
        self.addCleanup(link.stop)
        watch=urlencode({'watch':json.dumps([['A:5:255:3','roll']])})
        before=self.get('/api/packets?'+watch)
        self.assertEqual(len(before['series']['A:5:255:3']['roll']),3)
        self.assertEqual(self.post('/api/packets/clear',before)[0],200)
        self.assertEqual(self.post('/api/packets/clear',before)[0],409)
        self.assertEqual(self.get('/api/packets')['packets'],[])
        self.assertEqual(len(link.hist_raw('roll_deg')),3)
        self.assertEqual(link._frames_total,3)
        self.assertTrue(link.running)
        link._ser=None
        path=self.service._app_data_dir()/'packet.csv'
        path.parent.mkdir(exist_ok=True,parents=True)
        path.write_text('t_ms,sample\n0,42\n100,81\n',encoding='utf8')
        link.replay_start(str(path),1)
        d=self.get('/api/packets')
        self.assertEqual(d['source'],'replay')
        self.assertFalse(d['packets'][0]['hex'])
        link.replay_stop()
        self.assertFalse(self.get('/api/packets')['packets'])
