"""Deterministic synthetic tests; their values are never hardware calibration."""
import csv,json,sys,tempfile,unittest
from pathlib import Path
import numpy as np
import subprocess
from geometry_native import build
from geometry_common import wrap,reference_at
from geometry_bench_calibrate import calibrate
from geometry_mapping_fit import isotonic

class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.native=build('output/e-bgpo/test-native')
    def signal(self,cycles=None,amplitude=(20,20),duration=20):
        t=np.arange(0,duration,.005)
        p=t if cycles is None else cycles(t)
        p=np.column_stack([p,p+.5]) if p.ndim==1 else p
        q=np.cos(p*2*np.pi)*np.array(amplitude)
        return t,p,q
    def check_tracking(self,t,p,q,minimum=.85,mae=None):
        r=self.native.run(t,q,np.zeros_like(q));active=t>5
        for s in range(2):
            mask=active&np.isfinite(r[:,s,2]);self.assertGreater(mask.sum()/active.sum(),minimum)
            if mae is not None:self.assertLess(np.mean(abs(wrap(r[mask,s,2]-p[mask,s]))),mae)
        return r
    def test_sine(self):self.check_tracking(*self.signal(),mae=.015)
    def test_nonsine(self):
        t,p,q=self.signal();q+=3*np.cos(4*np.pi*p);self.check_tracking(t,p,q)
    def test_slow(self):self.check_tracking(*self.signal(lambda t:t*.55,duration=30),mae=.025)
    def test_slow_to_fast(self):
        t,p,q=self.signal(lambda t:np.where(t<10,.7*t,7+1.3*(t-10)));r=self.check_tracking(t,p,q)
        self.assertLess(abs(r[-1,0,15]-1/1.3),.1)
    def test_fast_to_slow(self):
        t,p,q=self.signal(lambda t:np.where(t<10,1.3*t,13+.7*(t-10)),duration=30);r=self.check_tracking(t,p,q,minimum=.75)
        self.assertLess(abs(r[-1,0,15]-1/.7),.15)
    def test_independent_cadence(self):
        t,p,q=self.signal(lambda t:np.column_stack([t*.8,t*1.2+.3]));r=self.check_tracking(t,p,q)
        self.assertGreater(r[-1,0,15]-r[-1,1,15],.3)
    def test_independent_amplitude(self):self.check_tracking(*self.signal(amplitude=(10,35)))
    def test_left_missing(self):
        t,p,q=self.signal();q[(t>8)&(t<10),0]=np.nan;r=self.native.run(t,q,q*0)
        self.assertFalse(np.isfinite(r[(t>8)&(t<10),0,2]).any());self.assertTrue(np.isfinite(r[(t>8)&(t<10),1,2]).all())
    def test_right_missing(self):
        t,p,q=self.signal();q[(t>8)&(t<10),1]=np.nan;r=self.native.run(t,q,q*0)
        self.assertFalse(np.isfinite(r[(t>8)&(t<10),1,2]).any());self.assertTrue(np.isfinite(r[(t>8)&(t<10),0,2]).all())
    def test_stop_restart(self):
        t,p,q=self.signal(lambda t:np.where(t<7,t,np.where(t<12,7,t-5)))
        r=self.native.run(t,q,q*0);self.assertFalse(np.isfinite(r[(t>10)&(t<12),:,2]).any());self.assertTrue(np.isfinite(r[t>17,:,2]).all())
    def test_low_amplitude(self):
        t,p,q=self.signal(amplitude=(1,1));r=self.native.run(t,q,q*0);self.assertFalse(np.isfinite(r[:,:,2]).any())
    def test_encoder_noise(self):
        t,p,q=self.signal();q+=np.random.default_rng(151).normal(0,.1,q.shape);self.check_tracking(t,p,q,mae=.03)
    def test_event_actual_time_not_confirmation(self):
        t,p,q=self.signal();r=self.native.run(t,q,q*0);e=r[:,0,8]==1
        self.assertLess(np.max(abs(wrap(r[e,0,9]))),.01)
        self.assertGreater(np.median(r[e,0,16]),.02)
    def test_rate_limited_correction(self):
        t,p,q=self.signal();r=self.native.run(t,q,q*0,origin=(.12,.12))
        self.assertLessEqual(np.max(abs(np.diff(r[:,:,6],axis=0))),.15*.005+1e-6)
    def test_folded_trajectory_reverse_progress(self):
        t,p,q=self.signal();q+=15*np.cos(6*np.pi*p)
        r=self.native.run(t,q,q*0)
        rejected=(r[:,:,14].astype(int)&256)!=0
        self.assertGreater(rejected.sum(),100)
        self.assertFalse(np.isfinite(r[:,:,2][rejected]).any())
    def test_missing_contralateral_does_not_penalize(self):
        t,p,q=self.signal();both=self.native.run(t,q,q*0)
        q[:,1]=np.nan;single=self.native.run(t,q,q*0)
        np.testing.assert_allclose(single[:,0,2],both[:,0,2],equal_nan=True)
        np.testing.assert_allclose(single[:,0,7],both[:,0,7])
    def test_aligned_reference_at_effective_time(self):
        t,p,q=self.signal();r=self.native.run(t,q,q*0)
        mask=np.isfinite(r[:,0,2])
        np.testing.assert_allclose(r[mask,0,18],t[mask]-.0025,atol=1e-8)
    def test_ambiguous_lut_interval_is_not_output(self):
        t,p,q=self.signal();lut=np.tile(np.linspace(0,1,17),(2,1));support=np.ones_like(lut);support[:,8]=0
        r=self.native.run(t,q,q*0,lut=lut,support=support)
        rejected=(r[:,:,14].astype(int)&16384)!=0
        self.assertGreater(rejected.sum(),100)
        self.assertFalse(np.isfinite(r[:,:,2][rejected]).any())
    def test_bench_cannot_overwrite_human_parameters(self):
        with tempfile.TemporaryDirectory() as d:
            target=Path(d)/'human.json';original='{"scope":"public_human_motion_only","value":7}'
            target.write_text(original)
            command=[sys.executable,str(Path(__file__).with_name('geometry_bench_calibrate.py')),
                     str(Path(d)/'unused.csv'),'--hardware-id','synthetic','--output',str(target)]
            result=subprocess.run(command,capture_output=True,text=True)
            self.assertNotEqual(result.returncode,0);self.assertEqual(target.read_text(),original)
    def test_isotonic(self):
        y=isotonic([0,.6,.4,1],[1,1,1,1]);np.testing.assert_allclose(y,[0,.5,.5,1])
    def test_reference_wrap_gap(self):
        r=reference_at(np.arange(4),np.array([.99,.01,np.nan,.8]),np.array([.5,1.5,2.5]))
        self.assertLess(abs(wrap(r[0])),1e-8);self.assertTrue(np.isnan(r[1:]).all())
    def test_bench_known_noise_delay_faults(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'synthetic.csv';rng=np.random.default_rng(27);t=np.arange(0,24,.01)
            static=t<4;q=np.where(static,rng.normal(0,.02,len(t)),15*np.sin(2*np.pi*(t-4)))
            motor=np.where(static,rng.normal(0,.15,len(t)),30*np.pi*np.cos(2*np.pi*(t-4-.04))+1.5)
            with path.open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['segment','side','source_timestamp_us','source_count','epoch','angle_deg','motor_velocity_deg_s','receive_timestamp_us'])
                for i,ts in enumerate(t):
                    row=['static' if static[i] else 'motion','left',round((ts+1)*1e6),i,1,q[i],motor[i],round((ts+1.002)*1e6)]
                    w.writerow(row)
                    if i==200:w.writerow(row)
            result=calibrate(path,'SYNTHETIC_TEST_NOT_HARDWARE');s=result['measured']['left']
            self.assertEqual(s['raw_diagnostics']['duplicate_source_frames'],1)
            self.assertAlmostEqual(s['angle_static_noise_deg']['robust_sigma'],.02,delta=.005)
            m=s['motion_runs'][-1];self.assertAlmostEqual(m['estimated_motor_delay_s'],.04,delta=.004)
            self.assertAlmostEqual(m['velocity_bias_deg_s'],1.5,delta=.1)
            self.assertEqual(result['measured']['right']['status'],'NO_DATA')

if __name__=='__main__':unittest.main()
