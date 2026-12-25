"""No hardware. Fixtures deliberately include rejected runs."""
import base64
import contextlib
import csv
import gzip
import io
import json
from pathlib import Path
import tempfile
import unittest
from field_report import receive,report


class FieldTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.rates=dict.fromkeys('rgb depth imu left right info pose'.split(),30)
        (self.root/'streams.json').write_text(json.dumps(dict(hz=self.rates,counts={})))

    def fixture(self,case,fault=''):
        self.case=case
        seconds={'vision':37,'vins':30,'plan':48,'loss':34,'soak':303}[case]
        (self.root/'complete').write_text(case)
        with (self.root/'joint.csv').open('w') as f:
            w=csv.writer(f)
            w.writerow('elapsed_s rgb_ns dt_ms hit live_ids locked_id state npu_ms arrival_to_result_ms capture_to_publish_ms z_m right_m injected'.split())
            for i in range(seconds*25):
                t=i/25
                hidden=case=='loss' and 10<=t<10.45
                seen=not (hidden or case=='loss' and t>=20 or case=='vision' and t>=31)
                hit=int(seen and not (fault=='drop' and 215<=t<215.5))
                z=2 if t>=22 else 1.5
                right=.30 if 7<=t<14 else -.30 if 14<=t<21 else 0
                w.writerow([t,10**18+i*40000000,0,hit,2 if fault=='multi' and i==12 else hit,1,
                            'OK' if hit else 'LOCK_LOST',10,20,25,z,right,int(hidden)])
        events=[]
        for i in range(seconds*4):
            t=i/4
            yaw=-.2 if 16<t<24 else .2 if 28<t<36 else 0.
            stop=case=='loss' and t>=20.5
            state='RESET_REQUIRED' if stop else 'PREDICT' if case=='loss' and t==10.25 else 'TRACK'
            p=[3,yaw*3,0]
            row={'state':state,'goal_valid':not stop,'decision':[1,1],'/ego/odometry':[0,0,0,0],
                 '/ego/depth_cloud_world':['vins_world',100],'target_world':p,'filtered_world':p,
                 'heading':[0,0,0,yaw],'/goal_pose':[1,yaw*3,0,0]}
            if not stop or fault=='leak':
                row['reference']=[1,0,0,0]
            if stop:
                row['cancel']=1
            for key,v in row.items():
                events.append(json.dumps([t,key,v]))
        (self.root/'events.jsonl').write_text('\n'.join(events))
        with contextlib.redirect_stdout(io.StringIO()):
            return report(case,self.root)

    def test_nominal(self):
        for case in ('vision','vins','plan','loss','soak'):
            with self.subTest(case=case):
                self.assertTrue(self.fixture(case))

    def test_one_bad_second(self):
        self.assertFalse(self.fixture('soak','drop'))

    def test_multi(self):
        self.assertFalse(self.fixture('vision','multi'))

    def test_no_residual_command(self):
        self.assertFalse(self.fixture('loss','leak'))

    def test_transfer(self):
        receive(self.root,[b'@FIELD joint.csv '+base64.b64encode(gzip.compress(b'test'))+b'\n'])
        self.assertEqual((self.root/'joint.csv').read_bytes(),b'test')


if __name__=='__main__':
    unittest.main()
