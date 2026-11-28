"""Tests of evaluation validity, independent of a successful firmware build."""
import unittest
import numpy as np
from afo_validation import hs_reference, summarize, aggregate, C, COLS

class Scoring(unittest.TestCase):
    def test_period_frequency_not_phase_origin(self):
        t=np.arange(0,8,.005)
        for origin in (0,.37):
            h=np.column_stack(((t+origin)%1,(1.25*t+origin)%1))
            ref,_=hs_reference(t,h)
            self.assertAlmostEqual(np.nanmean(ref[:,0]),1)
            self.assertAlmostEqual(np.nanmean(ref[:,1]),1.25)
    def test_missing_labels_are_not_bridged(self):
        t=np.arange(0,8,.005);h=np.column_stack((t%1,t%1));h[450:470,0]=np.nan
        ref,_=hs_reference(t,h)
        self.assertTrue(np.isnan(ref[(t>=2)&(t<3),0]).all())
        self.assertTrue(np.isfinite(ref[(t>=2)&(t<3),1]).all())
    def test_invalid_frames_and_common_support(self):
        t=np.arange(4.);q=np.ones((4,2));r=np.zeros((4,2,len(COLS)));ref=np.ones_like(q)
        r[:,:,C['afo_hz']]=9;r[0,:,C['afo_hz']]=1
        r[:,:,C['main_hz']]=1.2;r[0,:,C['afo_valid']]=1;r[:,:,C['main_valid']]=1
        base=dict(dataset='test',subject='s',trial='t',split='test',cohort='g')
        rows=summarize(t,q,r,ref,np.ones_like(q,dtype=bool),base)
        self.assertEqual(rows[0]['afo_valid_coverage'],.25)
        self.assertEqual(rows[0]['afo_score_frames'],1)
        self.assertEqual(rows[0]['common_frames'],1)
        self.assertAlmostEqual(rows[0]['common_delta_afo_minus_main_hz'],-.2)
        # More frames in one participant must not increase its cohort weight.
        other=dict(rows[0],subject='other',afo_valid_coverage=.75,frames=400000)
        _,summary=aggregate(rows+[other])
        self.assertAlmostEqual(summary[0]['afo_valid_coverage'],.5)
    def test_no_truth_is_not_zero_error(self):
        t=np.arange(4.);q=np.ones((4,2));r=np.zeros((4,2,len(COLS)))
        rows=summarize(t,q,r,np.full_like(q,np.nan),np.ones_like(q,dtype=bool),dict(
            dataset='test',subject='s',trial='t',split='test',cohort='g'))
        self.assertIsNone(rows[0]['afo_mae_hz']);self.assertEqual(rows[0]['common_frames'],0)

if __name__=='__main__':unittest.main()
