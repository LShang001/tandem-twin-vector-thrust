"""@file test_rsi.py @module 工程工具/自动改进
@brief 验证实验对照、隔离、错误回退与补丁晋级。仅对临时小仓库运行。
@frame N/A @units 测试成本为无量纲
"""
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from rsi_lab import engine, policy
sys.path.pop(0)


def proposal(value):
    return dict(problem='成本高', hypothesis='减小参数',
                edits=[dict(path='sample.py', old='size=10', new=f'size={value}')])


def config():
    return dict(metric='cost',scope=['sample.py'],seeds=[1],holdout=[2],guards={'error':'min'},
                command=['{python}','measure.py','{seed}'],checks=[['{python}','check.py']],
                variants=[proposal(3),proposal(7),proposal(8)])


class Decision(unittest.TestCase):
    def test_scope_and_seeds(self):
        for path in ('../sample.py','tests/test.py','tools/rsi.py','app/release/view.js','a/../b.py'):
            with self.assertRaises(ValueError):policy.config(dict(config(),scope=[path]))
        with self.assertRaises(ValueError):policy.config(dict(config(),holdout=[1]))
        with self.assertRaises(ValueError):policy.transform({'sample.py':'size=10\nsize=10'},proposal(1))
        with self.assertRaises(ValueError):policy.config(dict(config(),checks=[]))

    def test_control(self):
        spec=policy.config(config())
        def result(cost, error=0, work='fixed'):
            return {'1':dict(metrics=dict(cost=cost,error=error),valid=True,workload=work)}
        for bad in (result(9.9),result(10),result(8,1)):
            self.assertFalse(policy.compare(spec,result(10),bad)['passed'])
        for bad in (result(float('nan')),result(5,work='less')):
            with self.assertRaises(ValueError):policy.compare(spec,result(10),bad)

    def test_adoption_and_failed_gate(self):
        tmp=TOOLS.parent/'tmp'
        tmp.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=tmp) as path:
            root=Path(path).resolve()
            (root/'tools').mkdir()
            shutil.copyfile(TOOLS/'rsi.py',root/'tools/rsi.py')
            target=root/'sample.py'
            target.write_text('size=10\n',encoding='utf8')
            (root/'measure.py').write_text('''import json,sys
from sample import size
error=int(size==3 and int(sys.argv[1])==2)
print('RSI_RESULT '+json.dumps(dict(valid=True,workload='fixed',metrics=dict(cost=size,error=error))))
''',encoding='utf8')
            (root/'check.py').write_text('from sample import size\nassert size!=6\n',encoding='utf8')
            engine.git(root,'init','--quiet')
            engine.git(root,'add','sample.py','measure.py','check.py')
            engine.git(root,'-c','user.name=fixture','-c','user.email=test@example.invalid','commit','-qm','base')
            with patch.object(engine,'ROOT',root),patch.object(engine.evidence,'ROOT',root):
                exp=engine.Experiment('拒绝回归',dict(config(),variants=[proposal(6),proposal(7)]),apply=True)
                with self.assertRaises(ValueError):exp.run()
                self.assertEqual(exp.info['status'],'fail')
                self.assertEqual(target.read_text(),'size=10\n')
                exp=engine.Experiment('减少成本',config(),apply=True)
                exp.run()
                self.assertEqual([x['decision'] for x in exp.history],['reject','keep','reject'])
                self.assertEqual(target.read_text(),'size=7\n')
                self.assertTrue(engine.evidence.check(exp.folder))
                with self.assertRaises(ValueError):engine.promote(exp.head,exp.folder/'best.patch',['sample.py'])
                (exp.folder/'best.patch').write_bytes(b'changed')
                self.assertFalse(engine.evidence.check(exp.folder))
