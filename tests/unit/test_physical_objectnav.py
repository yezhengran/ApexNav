"""Shared physical ObjectNav: no hardware, simulator or external model calls."""
import contextlib
import io
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from real_world_test_example.objectnav_review import WorldFrame, WorldTargetReviewer, target_policy, proposals
from real_world_test_example.objectnav_node import main, arguments, validate_action_receipt, localization_ready, apply_observation
from vlm.real_world_target import description_prompt
from tests.unit.test_annular_review import Backend


class ObservationBarrierTests(unittest.TestCase):
    def setUp(self):
        self.req = SimpleNamespace(observation=SimpleNamespace(episode_token=42, observation_id=6))
        self.reject = dict(episode_token=42, observation_id=6, accepted=False,
                           reason='waiting for fresh RGB-D occupancy')

    def test_only_explicit_matching_map_rejection_allows_resubmission(self):
        wait = Mock()
        send = Mock(side_effect=[SimpleNamespace(**self.reject),
                                 SimpleNamespace(**dict(self.reject, accepted=True, reason='applied'))])
        self.assertEqual(apply_observation(self.req, send, wait), 1)
        wait.assert_called_once()
        self.assertEqual(send.call_count, 2)
        self.assertTrue(all(c.args[0] is self.req for c in send.call_args_list))
        self.assertLessEqual(send.call_args.args[1], 1.)

    def test_no_retry_for_unknown_delivery_wrong_task_or_other_rejection(self):
        for change in (dict(episode_token=43), dict(observation_id=7, accepted=True),
                       dict(reason='inconsistent observation packet'), dict(reason='waiting for fresh laser occupancy')):
            send, wait = Mock(return_value=SimpleNamespace(**(self.reject | change))), Mock()
            with self.assertRaises(RuntimeError):
                apply_observation(self.req,send,wait)
            wait.assert_not_called()
            send.assert_called_once()
        for send in (Mock(side_effect=TimeoutError()), Mock(return_value=SimpleNamespace(**self.reject))):
            with self.assertRaises((TimeoutError, RuntimeError)):
                apply_observation(self.req,send)
            send.assert_called_once()

    def test_no_resubmission_past_recovery_deadline(self):
        send = Mock(return_value=SimpleNamespace(**self.reject))
        with patch('real_world_test_example.objectnav_node.time.monotonic', side_effect=[10., 10.01, 11.01]):
            with self.assertRaisesRegex(RuntimeError, 'within 1 s'):
                apply_observation(self.req, send, Mock())
        send.assert_called_once()


class PhysicalReviewTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.backend = Backend(); self.backend.compare_candidates = Mock()
        self.v = WorldTargetReviewer(target_policy('chair', 'chair'), self.backend, self.tmp.name, 42)
        self.mask = np.zeros((64, 64), bool); self.mask[24:40, 24:40] = True
        # Optical x=world -y, optical y=world -z, optical z=world x.
        self.rotation = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])

    def frame(self, step, score=.8, ids=(1,), yaw=0., labels=None):
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])@self.rotation
        f = WorldFrame(np.full((64,64,3),step%256,np.uint8), np.full((64,64),2.,np.float32),
            np.array([[32.,0.,32.],[0.,32.,32.],[0.,0.,1.]]), rotation, np.array([0.,0.,.76]),
            np.array([0.,0.,yaw]), float(step+1))
        result = self.v.observe_frame(f, [self.mask]*len(ids), [score]*len(ids), labels or [0]*len(ids), step, 2)
        self.v.associate(42,step,list(ids),['assigned']*len(ids),[1.5,-.5,2.5,.5]*len(ids))
        return result

    def begin(self, phase=3.):
        return self.v.begin([1,.7,.5,2,0,1,1.5,-.5,2.5,.5,phase])

    def test_reference_thresholds_and_description(self):
        for name, value in {'chair':.5,'couch':.6,'bed':.65,'tv':.45,'toilet':.45,'potted plant':.4}.items():
            policy = target_policy(name,name)
            self.assertEqual(policy['threshold'],value); self.assertFalse(policy['description_mode'])
            self.assertTrue(policy['distractors'])
        self.assertEqual(target_policy('沙发','couch')['threshold'],.6)
        self.assertEqual(target_policy('chair','chair')['scene_prompt'],'Seems like there is a chair ahead?')
        self.assertEqual(target_policy('couch','couch')['scene_prompt'],'Seems like there is a living room or a couch ahead?')
        policy = target_policy('桌子上的蓝色书包','backpack')
        self.assertEqual(policy['threshold'],.5); self.assertEqual(policy['review_label'],'桌子上的蓝色书包')
        self.assertTrue(policy['description_mode'])
        self.assertEqual(target_policy('红色沙发','couch','couch')['threshold'],.6)
        self.assertEqual(target_policy('backpack','backpack',threshold=.43)['threshold'],.43)
        for value in (True, float('nan'), 0, 1.1):
            with self.assertRaises(ValueError): target_policy('book','book',threshold=value)

    def test_initial_zero_observation_and_world_geometry(self):
        self.frame(0)
        self.assertEqual(self.v.last_association,0)
        row = self.v.frames[1][0]
        with np.load(row['source_file']) as packet:
            e = self.v.source_envelope(packet)
            self.assertAlmostEqual(e['low'][0],2.)
            self.assertAlmostEqual(e['high'][0],2.)
            self.assertEqual(packet['capture_stamp'],1.)
            np.testing.assert_array_equal(packet['camera_rotation'],self.rotation)
        self.assertEqual(self.begin(),(1,self.v.UNCERTAIN))

    def test_after_400_still_inspects_with_exact_top5_and_two_call_limit(self):
        for step in range(395,400): self.frame(step,1-(step-394)*.03)
        self.begin()
        self.frame(400,.1)
        self.assertEqual(self.v.inspection_readiness(),[1])
        self.assertIsNone(self.begin(4.))
        if not self.v.active.get('crop_pose_mode'):
            self.assertIsNone(self.v.finish_inspection(False,initial_unavailable=True))
        self.frame(401,.1)
        self.backend.decision='confirmed'; self.backend.score=.55
        self.assertEqual(self.v.finish_inspection(True),(1,self.v.CONFIRMED))
        self.assertEqual(len(self.backend.images),1)
        self.assertEqual(len(self.backend.joint),1)
        self.assertEqual([int(x[0,0,0]) for x in self.backend.joint[0]], [i%256 for i in range(395,400)])
        self.assertEqual(self.v.qwen_scores[1],.55)
        self.assertEqual(self.v.inspection_readiness(),[])
        with self.assertRaises(ValueError): self.begin(4.)

    def test_late_inspection_still_has_per_object_action_budget(self):
        self.frame(450); self.begin(); self.begin(4.)
        self.frame(499)
        self.assertIsNone(self.v.active)
        self.assertEqual(self.backend.joint,[])
        self.assertEqual(self.v.histories[1]['decision'],self.v.UNCERTAIN)

    def test_confirmed_rejected_do_not_reobserve(self):
        self.frame(10)
        self.backend.decision='confirmed'; self.backend.score=.49
        self.assertEqual(self.begin(),(1,self.v.CONFIRMED))
        self.assertEqual(self.v.inspection_readiness(),[])
        self.assertEqual(self.v.qwen_scores[1],.49)

    def test_description_cards_preserve_context_and_top5(self):
        self.v = WorldTargetReviewer(target_policy('桌子上的书包','backpack'), self.backend, Path(self.tmp.name)/'other',43)
        self.v.episode_token=42
        self.frame(1)
        self.begin()
        self.assertEqual(self.backend.images[0].shape,(256,256,3))
        self.assertTrue(np.any(np.all(self.backend.images[0][128:] == [255,0,255],axis=2)))

    def test_bad_timestamps_calibration_and_lineage_fail(self):
        self.frame(2)
        with self.assertRaises(ValueError): self.frame(1)
        self.v.frame.intrinsic[0,2] = -1
        with self.assertRaisesRegex(ValueError,'Principal'): self.v.frame.validate()
        path=Path(self.v.frames[1][0]['source_file'])
        with np.load(path) as packet: data={k:packet[k] for k in packet.files}
        data['candidate']=99; np.savez_compressed(path,**data)
        with self.assertRaisesRegex(RuntimeError,'lineage'): self.begin()

    def test_simulation_cutoff_unchanged(self):
        self.frame(399); self.begin()
        self.v.cfg.physical_review=False
        self.v.step=400
        self.assertEqual(self.v.inspection_readiness(),[])
        self.v.cfg.physical_review=True
        self.assertEqual(self.v.inspection_readiness(),[1])

    def test_all_candidates_and_distractors_preserve_scores_indices(self):
        detector=Mock(); segmentor=Mock()
        detector.predict.return_value=SimpleNamespace(boxes=np.array([[.2,.2,.7,.7]]*4),logits=[.41,.5,.71,.9],phrases=['chair']*4)
        segmentor.segment_bbox.return_value=self.mask
        masks,scores,labels=proposals(np.zeros((64,64,3),np.uint8),'chair',detector,segmentor,['couch'])
        self.assertEqual(len(masks),8); self.assertEqual(scores,[.41,.5,.71,.9]*2)
        self.assertEqual(labels,[0]*4+[1]*4)
        self.assertEqual(detector.predict.call_count,2)

    def test_distractor_quality_conflict_is_retained(self):
        self.frame(1,ids=(1,1),labels=[0,1])
        self.assertEqual(self.v.stop_quality(),([],[1]))

    def test_camera_facing_checked_independently_of_base(self):
        self.frame(1); self.begin(); self.begin(4.)
        self.v.frame.rotation=self.rotation@np.diag([-1.,1.,-1.])
        with self.assertRaisesRegex(RuntimeError,'camera.*facing'): self.v.finish_inspection(True)

    def test_preview_never_imports_ros_or_calls_backend(self):
        with contextlib.redirect_stdout(io.StringIO()) as stream:
            self.assertEqual(main(['--target','书包','--detector-text','backpack']),0)
        self.assertFalse(json.loads(stream.getvalue())['starts_motion'])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            arguments(['--target','book','--navigate'])

    def test_only_matching_stopped_environment_pose_receipt_is_accepted(self):
        request=dict(task_token=42,request_id=1,action=2,issued_ns=100)
        receipt=dict(task_token=42,request_id=1,action=2,stamp_ns=200,status='completed',stopped=True,pose_source='rgbd_lidar')
        self.assertEqual(validate_action_receipt(request,receipt),200)
        for key,value in [('task_token',41),('request_id',True),('action',3),('stamp_ns',100),('stopped',False),('pose_source','can'),('status','failed')]:
            with self.subTest(key=key),self.assertRaises(RuntimeError):
                validate_action_receipt(request,{**receipt,key:value})

    def test_localization_must_be_current_and_environment_based(self):
        status=dict(state='tracking',source='lidar',stamp_ns=1_000_000_000)
        self.assertTrue(localization_ready(status,1_000_000_000,1_100_000_000))
        for key,value in [('source','can'),('state','lost'),('stamp_ns',True),('stamp_ns',500_000_000),('stamp_ns',2_000_000_000)]:
            self.assertFalse(localization_ready({**status,key:value},1_000_000_000,1_100_000_000))
        visual = dict(status,source='rgbd')
        self.assertTrue(localization_ready(visual,10**9,1_400_000_000,adaptive=True))
        self.assertFalse(localization_ready(visual,10**9,1_400_000_001,adaptive=True))
        self.assertFalse(localization_ready(visual,10**9,1_300_000_000))
        self.assertFalse(localization_ready(status,10**9,1_300_000_000,adaptive=True))

    def test_context_card_prompt_disambiguates_views_and_candidates(self):
        multi=description_prompt('桌子上的书包',5,context_views=True)
        self.assertIn('5 observation cards of ONE candidate',multi)
        self.assertIn('TOP panel',multi);self.assertIn('BOTTOM panel',multi)
        compare=description_prompt('桌子上的书包',2,[1,2],context_views=True)
        self.assertIn('DIFFERENT candidate',compare)
        self.assertNotIn('the first is its crop and the second is the scene',multi)
