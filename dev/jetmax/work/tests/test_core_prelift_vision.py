"""S0 gate tests. Synthetic inputs here are not physical grasp evidence."""
import json
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from jetmax_core.prelift_vision import (QWEN_FIELDS, build_mosaic, classify_metrics,
    evidence_summary, inject_noise, observe_wrist, parse_qwen, summarize_frames,
    verify_prelift)


def reply(**changes):
    result=dict(status='LIFTED_STABLE',confidence=.9,base_top_clearly_above_red_line=True,
        table_gap_visible_at_bottom=True,wrist_object_size_preserved=True,reason='visible gap')
    return json.dumps({**result,**changes})


def metric(**changes):
    base=dict(R_v=1.,R_s=1.,delta_gap_px=0.,R_z=1.,depth_valid=True,between_pads=True,
        reference={'valid':True})
    return {**base,**changes}


class GateTests(unittest.TestCase):
    def test_fast_pass_accepts_base_or_depth(self):
        m=metric(); self.assertTrue(classify_metrics(m)['accepted'])
        m_base_only=metric(R_v=.6,R_s=None,delta_gap_px=None,R_z=None,depth_valid=False)
        self.assertTrue(classify_metrics(m_base_only)['accepted'])
        m_depth_only=metric(R_v=None,R_s=None,delta_gap_px=None,R_z=.6,depth_valid=True)
        self.assertTrue(classify_metrics(m_depth_only)['accepted'])

    def test_below_threshold_fails(self):
        m=metric(R_v=.4,R_z=.4,R_s=1.,delta_gap_px=0.)
        self.assertFalse(classify_metrics(m)['accepted'])
        self.assertEqual(classify_metrics(m)['tier'],'fast_fail')

    def test_single_passing_modality_not_blocked_by_other(self):
        m=metric();m['R_z']=.1
        self.assertTrue(classify_metrics(m)['accepted'])
        self.assertEqual(classify_metrics(m)['tier'],'fast_pass')

    def test_wrist_metrics_ignored_when_base_passes(self):
        for updates in ({'delta_gap_px':6.},{'between_pads':False},{'R_s':.87}):
            m=metric();m.update(updates)
            self.assertTrue(classify_metrics(m)['accepted'])
        m=metric();m.update({'R_v':.25,'R_z':.25})
        self.assertEqual(classify_metrics(m)['tier'],'fast_fail')

    def test_nonfinite_fails(self):
        m=metric();m['R_v']=float('nan')
        self.assertFalse(classify_metrics(m)['accepted'])

    def test_depth_holes_and_low_rv_fail(self):
        m=metric();m.update(R_v=.5,depth_valid=False,R_z=None)
        self.assertEqual(classify_metrics(m)['tier'],'fast_fail')

    def test_background_only_failure_allows_valid_depth(self):
        m=metric();m.update(R_v=None,depth_geometry_valid=True,
            reference={'valid':False,'pose_valid':True,'reason':'background_inconsistent'})
        self.assertTrue(classify_metrics(m)['accepted'])
        for change in ({'depth_valid':False},{'R_z':.5}):
            degraded={**m,**change}
            self.assertFalse(classify_metrics(degraded)['accepted'])

    def test_qwen_schema(self):
        self.assertEqual(set(parse_qwen(reply())),QWEN_FIELDS)
        bad=[reply(confidence=True),reply(confidence=1.1),reply(reason=''),reply(status='YES'),
            reply(table_gap_visible_at_bottom='true'),reply()+ '\nextra', '```json\n'+reply()+'\n```',
            reply().replace('0.9','NaN'),reply().replace('"status":','"status":"UNCERTAIN","status":')]
        for text in bad:
            with self.subTest(text=text),self.assertRaises((ValueError,TypeError)):
                parse_qwen(text)

    def test_deadline_independent_of_blocking_provider(self):
        gate=dict(accepted=False,tier='gray_zone',reason='PRELIFT_UNCERTAIN',metrics={})
        release=threading.Event()
        def slow(image,timeout):
            release.wait(.4)
            return reply()
        start=time.monotonic()
        with patch('jetmax_core.prelift_vision.compare_observations',return_value=gate),patch('jetmax_core.prelift_vision.build_mosaic',return_value=np.zeros((4,4,3),np.uint8)):
            result=verify_prelift({}, {}, .015, {'qwen_timeout_s':.03,'qwen_verify_mode':'gray_zone'},qwen=slow)
        self.assertFalse(result['accepted']);self.assertEqual(result['reason'],'PRELIFT_QWEN_TIMEOUT')
        self.assertLess(time.monotonic()-start,.15)
        release.set()
        time.sleep(.01)
        self.assertFalse(result['accepted'])

    def test_cancellation_and_hold_budget(self):
        gate=dict(accepted=True,tier='fast_pass',reason='ok',metrics={})
        with patch('jetmax_core.prelift_vision.compare_observations',return_value=gate):
            self.assertEqual(verify_prelift({}, {}, .015,cancelled=lambda:True)['reason'],'PRELIFT_CANCELLED')
            self.assertEqual(verify_prelift({}, {}, .015,hold_deadline=time.monotonic()+.1)['reason'],'PRELIFT_HOLD_BUDGET_EXHAUSTED')

    def test_always_mode_cannot_override_hard_fail(self):
        gate=dict(accepted=False,tier='fast_fail',reason='slip',metrics={})
        with patch('jetmax_core.prelift_vision.compare_observations',return_value=gate):
            result=verify_prelift({}, {}, .015,{'qwen_verify_mode':'always'},qwen=lambda *_: self.fail('called on hard failure'))
        self.assertFalse(result['accepted'])

    def test_qwen_contradictory_booleans_fail(self):
        gate=dict(accepted=False,tier='gray_zone',reason='uncertain',metrics={})
        with patch('jetmax_core.prelift_vision.compare_observations',return_value=gate),patch('jetmax_core.prelift_vision.build_mosaic',return_value=np.zeros((4,4,3),np.uint8)):
            result=verify_prelift({}, {}, .015,{'qwen_verify_mode':'gray_zone'},qwen=lambda *_:reply(table_gap_visible_at_bottom=False))
        self.assertFalse(result['accepted'])

    def test_missing_qwen_rejects_gray(self):
        gate=dict(accepted=False,tier='gray_zone',reason='uncertain',metrics={})
        with patch('jetmax_core.prelift_vision.compare_observations',return_value=gate):
            self.assertEqual(verify_prelift({}, {}, .015,{'qwen_verify_mode':'gray_zone'})['reason'],'PRELIFT_QWEN_UNAVAILABLE')

    def test_noise_preserves_raw_and_is_reproducible(self):
        p={'rgb':np.full((32,32,3),100,np.uint8),'depth':np.ones((32,32))*.2}
        a=inject_noise(p,'nominal',6);b=inject_noise(p,'nominal',6)
        self.assertTrue(np.array_equal(a['rgb'],b['rgb']))
        self.assertTrue(np.all(p['rgb']==100));self.assertTrue(np.isfinite(p['depth']).all())
        self.assertTrue(np.isnan(a['depth']).any())

    def test_evidence_excludes_private_images(self):
        self.assertEqual(evidence_summary({'a':np.float64(1),'_image':np.zeros((2,2))}),{'a':1.})

    def test_missing_or_duplicate_frames_rejected(self):
        with self.assertRaisesRegex(ValueError,'PRELIFT_SAMPLE_COUNT'):
            summarize_frames([],[])


if __name__=='__main__':unittest.main()
