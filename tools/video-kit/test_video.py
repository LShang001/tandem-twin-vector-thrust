"""@file test_video.py @module 视频工具回归
@brief 用两色硬切、独立脉冲和错误镜头表检查是否真的能发现偏差。
@details 全部自造素材，不含项目数据，不写入原片目录。@frame 从零计帧 @units s、ms
"""
from pathlib import Path
from fractions import Fraction
import json
import shutil
import subprocess
import tempfile
import unittest

import numpy as np
import video


def plan():
    return {'title':'<试验>','fps':'30','frames':60,'size':[320,180],'audio':True,
            'bpm':120,'phase_s':0,
            'shots':[{'start':0,'end':30,'name':'A','source':'测试','focus':'红'},
                     {'start':30,'end':60,'name':'B','source':'测试','focus':'蓝'}],
            'cues':[{'frame':30,'kind':'cut','name':'硬切','beat':True}]}


class Schedule(unittest.TestCase):
    def test_inclusive_exclusive(self):
        self.assertEqual(video.index(plan())['check_frames'],[0,14,29,30,31,44,59])

    def test_malformed(self):
        for field,value in [('fps',0),('fps','nan'),('audio',1),('size',[True,3]),('frames',59),
                            ('shots',[]),('cues',{}),('bpm',-1),('phase_s','bad')]:
            with self.subTest(field=field),self.assertRaises(ValueError):video.index({**plan(),field:value})
        for boundary in [29,31,30.5]:
            doc=plan();doc['shots'][0]['end']=boundary
            with self.assertRaises(ValueError):video.index(doc)
        doc=plan();doc['cues']*=2
        with self.assertRaises(ValueError):video.index(doc)

    def test_fractional_fps_and_phase(self):
        doc=plan();doc.update(fps='30000/1001',phase_s='.001')
        self.assertEqual(video.index(doc)['cues'][0]['grid_ms'],0)
        self.assertEqual(video.index(doc)['seconds'],2.002)

    def test_dont_guess_silent_or_static(self):
        events=video.index(plan())['cues'];video.measure(events,Fraction(30),[0]*60,np.zeros(2000),0,100)
        for k in ['audio_delta_ms','visual_delta_frames','visual_minus_audio_ms']:
            self.assertIsNone(events[0][k])

    def test_distinguish_audio_and_video(self):
        deltas=[0]*60;deltas[32]=111
        flux=np.zeros(2000);flux[956]=3
        events=video.index(plan())['cues'];video.measure(events,Fraction(30),deltas,flux,0,100)
        self.assertEqual(events[0]['audio_delta_ms'],-40)
        self.assertEqual(events[0]['visual_delta_frames'],2)
        self.assertAlmostEqual(events[0]['visual_minus_audio_ms'],106.667)

    def test_actions_not_auto_judged(self):
        doc=plan();doc['cues'][0]['kind']='action'
        events=video.index(doc)['cues'];video.measure(events,Fraction(30),[0]*60,np.zeros(2000),0,100)
        self.assertNotIn('visual_delta_frames',events[0])


@unittest.skipUnless(shutil.which('ffmpeg'),'需要 FFmpeg')
class Rendered(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch=Path.cwd()/'tmp';scratch.mkdir(exist_ok=True)
        cls.root=Path(tempfile.mkdtemp(prefix='video-kit-check-',dir=scratch))
        cls.clip=cls.root/'带 空格.mp4'
        # 第 32 帧从红切蓝，第 1.000 秒发出短音。音画相差两帧。
        subprocess.run(['ffmpeg','-nostdin','-loglevel','error','-n','-f','lavfi','-i',
                        'color=red:s=320x180:r=30:d=2,drawbox=w=iw:h=ih:color=blue:t=fill:enable=gte(n\\,32)',
                        '-f','lavfi','-i','sine=frequency=1100:sample_rate=48000:duration=0.065,adelay=1000,apad=whole_dur=2',
                        '-c:v','libx264','-c:a','aac',str(cls.clip)],check=True)
        print('合成测试文件目录',cls.root)

    def check_run(self,name,doc,clip=None):
        spec=self.root/(name+'.json');folder=self.root/name
        video.save(spec,doc)
        rc=video.main(['check',str(clip or self.clip),'--plan',str(spec),'--out',str(folder)])
        return rc,video.load(folder/'check.json')

    def test_encoded_shift_and_report(self):
        rc,result=self.check_run('shift',plan());self.assertEqual(rc,0)
        cue=result['cues'][0]
        self.assertEqual(cue['visual_delta_frames'],2);self.assertTrue(cue['review'])
        self.assertLess(abs(cue['audio_delta_ms']),10)
        self.assertGreater(cue['visual_minus_audio_ms'],55)
        doc=(self.root/'shift/index.html').read_text(encoding='utf-8')
        self.assertIn('&lt;试验&gt;',doc);self.assertIn('frames-000.jpg',doc)

    def test_bad_size_frame_count_and_fps(self):
        doc=plan();doc.update(size=[1280,720],frames=61,fps='24');doc['shots'][1]['end']=61
        rc,result=self.check_run('wrong',doc);self.assertEqual(rc,1)
        self.assertGreaterEqual(len(result['errors']),4)

    def test_no_audio_declared_or_unexpected(self):
        src=self.root/'mute.mp4';subprocess.run(['ffmpeg','-loglevel','error','-i',str(self.clip),'-n','-an','-c:v','copy',str(src)],check=True)
        rc,report=self.check_run('missing',plan(),src);self.assertEqual(rc,1);self.assertIn('缺少计划中的音轨',report['errors'])
        doc=plan();doc.update(audio=False,cues=[])
        self.assertEqual(self.check_run('intentional',doc,src)[0],0)

    def test_analyze_sheet_and_refuse_overwrite(self):
        dest=self.root/'analysis';cmd=['analyze',str(self.clip),'--fps','30','--out',str(dest)]
        self.assertEqual(video.main(cmd),0);before=video.load(dest/'envelope.json')
        self.assertEqual(len(before['frames']),60)
        self.assertEqual(video.main(cmd),2);self.assertEqual(video.load(dest/'envelope.json'),before)
        self.assertEqual(video.main(['sheet',str(self.clip),'--start','0.8','--end','1.2','--every','.1','--out',str(self.root/'strip')]),0)
        self.assertTrue((self.root/'strip/source-000.jpg').exists())


if __name__=='__main__':unittest.main()
