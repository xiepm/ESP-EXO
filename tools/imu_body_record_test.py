import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from imu_body_record import decode,read_log,audit,calibrate,export,apply_calibration

class BodyTests(unittest.TestCase):
    fixture=Path(__file__).resolve().parents[1]/'output/imu-batch4-20261128/fixture.log'
    def test_actual_c_wire(self):
        rr,meta,errors=read_log(self.fixture);self.assertFalse(errors);self.assertEqual(len(rr),1)
        r=rr[0];self.assertEqual(r['left']['afo_event_id'],'9007199254740993')
        self.assertIsNone(r['left']['afo_reference_phase']);self.assertEqual(r['qmi']['accel_g'],[0.,0.,1.])
        with tempfile.TemporaryDirectory() as d:
            export(self.fixture,Path(d));self.assertEqual(json.loads((Path(d)/'frames.jsonl').read_text())['wire_hex'],r['wire_hex'])
    def test_crc_and_missing_metadata(self):
        line=self.fixture.read_text().splitlines()[1]
        with self.assertRaises(ValueError):decode(line[:-1]+('1' if line[-1]!='1' else '2'))
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'bad.log';p.write_text(line+'\n');rr,_,errors=read_log(p)
            self.assertFalse(rr);self.assertTrue(errors)
    def test_gap_is_not_filled(self):
        rr,_,_=read_log(self.fixture);r=copy.deepcopy(rr[0]);r['record_id']=5;r['control_us']='1050000'
        result=audit(rr+[r]);self.assertEqual(result[0]['id_gaps'],[[1,5]])
        self.assertEqual(result[0]['frames'],2)
    def motion(self):
        template=read_log(self.fixture)[0][0];records=[];labels=[]
        # A known non-identity mounting; no reuse of fitting output to create input.
        matrix=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
        bias=np.array([.3,-.2,.4]);count=0
        for name,duration,bodygyro in [('stationary_upright',3,[0,0,0]),('forward_tilt',1,[0,20,0]),('left_turn',1,[0,0,30])]:
            start=1000000+count*10000
            for _ in range(int(duration*100)):
                r=copy.deepcopy(template);r['record_id']=count+1;r['control_us']=str(1000000+count*10000)
                r['qmi'].update(count=count+1,source_us=r['control_us'],accel_g=[0,0,1],gyro_dps=(matrix.T@bodygyro+bias).tolist())
                records.append(r);count+=1
            labels.append(dict(label=name,from_us=str(start),to_us=records[-1]['control_us']))
        return records,labels,matrix,bias
    def test_motion_mount_and_bias(self):
        rr,labels,matrix,bias=self.motion();result=calibrate(rr,labels,'fixture')
        np.testing.assert_allclose(result['board_to_body'],matrix,atol=1e-6)
        np.testing.assert_allclose(result['gyro_bias_dps'],bias,atol=1e-6)
        self.assertFalse(result['hardware_applied']);self.assertFalse(result['accel_scale_calibrated'])
    def test_wrong_turn_and_changed_epoch_rejected(self):
        rr,labels,_,_=self.motion()
        for r in rr[-100:]:r['qmi']['gyro_dps'][2]=-30
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')
        rr,labels,_,_=self.motion();rr[-1]['qmi']['epoch']+=1
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')
    def test_gaps_and_nonstationary_rejected(self):
        rr,labels,_,_=self.motion();del rr[30:60]
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')

    def test_invalid_vector_overlap_and_duplicate_rejected(self):
        rr,labels,_,_=self.motion();rr[20]['qmi']['gyro_dps'][1]=None
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')
        rr,labels,_,_=self.motion();labels[1]['from_us']=labels[0]['to_us']
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')
        rr,labels,_,_=self.motion();rr[21]['qmi']['count']=rr[20]['qmi']['count']
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')

    def test_apply_preserves_raw_and_invalid_gaps(self):
        rr,labels,_,_=self.motion();cal=calibrate(rr,labels,'fixture');rr[-1]['flags']=0
        before=copy.deepcopy(rr);derived=apply_calibration(rr,cal,'fixture')
        self.assertEqual(before,rr);self.assertIsNone(derived[-1]['body_derived']['gyro_dps'])
        np.testing.assert_allclose(derived[-2]['body_derived']['gyro_dps'],[0,0,30],atol=1e-6)
        self.assertEqual(derived[-2]['qmi'],rr[-2]['qmi'])
        with self.assertRaises(ValueError):apply_calibration(rr,cal,'other')
        cal['board_to_body'][0][0]=2
        with self.assertRaises(ValueError):apply_calibration(rr,cal,'fixture')

    def test_reboot_requires_new_metadata(self):
        lines=self.fixture.read_text().splitlines()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'reset.log';p.write_text(lines[0]+'\nESP-ROM:esp32s3\n'+lines[1]+'\n')
            rr,_,errors=read_log(p);self.assertFalse(rr);self.assertTrue(errors)
            p.write_text('BODYMETA,1,bad\n'+lines[1]+'\n')
            rr,_,errors=read_log(p);self.assertFalse(rr);self.assertEqual(len(errors),2)
        rr,labels,_,_=self.motion();rr[50]['qmi']['gyro_dps'][0]=100
        with self.assertRaises(ValueError):calibrate(rr,labels,'fixture')

if __name__=='__main__':unittest.main()
