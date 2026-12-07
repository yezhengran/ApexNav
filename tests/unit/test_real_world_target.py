"""Real target text, protocol, perception and calibrated geometry without hardware/API."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from vlm import qwen_review as Q
from vlm.real_world_target import target_text, detector_text, description_prompt
from real_world_test_example.target_perception import (
    SearchTarget, TargetPerception, depth_metres, mask_points, quaternion_matrix, rectify_rgbd)
from real_world_test_example import target_node


def response(answer):
    return {'choices': [{'finish_reason': 'stop', 'message': {'content': json.dumps(answer)}}],
            'usage': {'prompt_tokens': 100, 'completion_tokens': 50}}


def visual(decision='confirmed', quality='adequate'):
    return dict(decision=decision, quality=quality, target_confidence=.95,
                visible_category='chair', reason='visible constraints checked')


class TestRealTargetProtocol(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.ledger = Path(self.tmp.name) / 'budget.json'
        self.ledger.write_text(json.dumps({'limit_cny': 1, 'initial_spent_cny': 0, 'calls': {}}))
        with patch.object(Q, 'read_credentials', return_value='fake-key'):
            self.client = Q.QwenReviewer(self.ledger, target_confidence=True,
                                        target_mode='description', choice_id_policy='image_order_v1')
        self.rgb = np.zeros((32, 32, 3), np.uint8)

    def test_description_and_noun_survive_payload_and_ledger(self):
        for target in ('椅子', 'red chair next to the window', '靠窗的红色椅子，带黑色扶手', 'fire extinguisher'):
            with self.subTest(target=target), patch.object(Q.requests, 'post', return_value=Mock(
                    status_code=200, json=lambda: response(visual()))) as post:
                reply = self.client.review_images([self.rgb, self.rgb], target)
            content = post.call_args.kwargs['json']['messages'][0]['content']
            self.assertIn(target, content[-1]['text'])
            self.assertIn('FULL description', content[-1]['text'])
            self.assertEqual(reply['target'], target)
            self.assertEqual(reply['image_selection'], 'candidate_crop_and_context_v1')
            self.assertEqual(reply['decision'], 'confirmed')
        self.assertNotIn('fake-key', self.ledger.read_text())

    def test_text_interpretation_uses_same_budget_without_dummy_image(self):
        with patch.object(Q.requests, 'post', return_value=Mock(status_code=200,
                json=lambda: response({'detector_text': 'red chair'}))) as post:
            spec = SearchTarget.resolve('窗边的红色椅子', self.client)
        self.assertEqual(spec.description, '窗边的红色椅子')
        self.assertEqual(spec.detector_query, 'red chair')
        content = post.call_args.kwargs['json']['messages'][0]['content']
        self.assertEqual([entry['type'] for entry in content], ['text'])
        calls = json.loads(self.ledger.read_text())['calls']
        self.assertEqual(len(calls), 1)
        self.assertEqual(next(iter(calls.values()))['request_kind'], 'target_interpretation')

    def test_resolver_rejects_invalid_schema_without_fallback(self):
        for answer in ({'detector_text': 'chair', 'extra': 1}, {'detector_text': 'chair. table'},
                       {'detector_text': ''}, {'detector_text': '椅子'}):
            with self.subTest(answer=answer), patch.object(Q.requests, 'post', return_value=Mock(
                    status_code=200, json=lambda: response(answer))):
                with self.assertRaises(RuntimeError):
                    self.client.resolve_target('椅子')

    def test_default_habitat_client_keeps_six_category_contract(self):
        with patch.object(Q, 'read_credentials', return_value='fake-key'):
            client = Q.QwenReviewer(self.ledger)
        with patch.object(Q.requests, 'post') as post:
            with self.assertRaises(ValueError):
                client(self.rgb, 'red chair')
            with self.assertRaises(ValueError):
                client.resolve_target('椅子')
        post.assert_not_called()

    def test_description_has_no_plant_override_or_category_specific_prompt(self):
        with self.assertRaises(ValueError):
            Q.QwenReviewer(self.ledger, target_confidence=True, target_mode='description',
                           plant_confirm_threshold=.6)
        self.assertNotIn('dark or black blank screen', description_prompt('tv'))
        self.assertIn('spatial relations', description_prompt('chair beside a desk'))

    def test_insufficient_evidence_remains_uncertain(self):
        with patch.object(Q.requests, 'post', return_value=Mock(status_code=200,
                json=lambda: response(visual('confirmed', 'insufficient')))):
            self.assertEqual(self.client(self.rgb, 'red mug')['decision'], 'uncertain')

    def test_validated_input_and_offline_preview_do_not_call_models(self):
        self.assertEqual(target_text('  红色\n椅子  '), '红色 椅子')
        for invalid in ('', ' ' * 20, 'x' * 513, 'chair\0', None):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                target_text(invalid)
        with patch.object(target_node, 'run') as run, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(target_node.main(['--target', '桌子旁的蓝色椅子']), 0)
        run.assert_not_called()
        self.assertFalse(json.loads(out.getvalue())['starts_motion'])
        self.assertFalse(json.loads(out.getvalue())['step_budget_fallback'])


class TestRealTargetPerception(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((60, 80, 3), dtype=np.uint8)
        self.detector, self.segmentor, self.reviewer = Mock(), Mock(), Mock()
        self.detector.predict.return_value = SimpleNamespace(
            boxes=np.array([[.25, .25, .75, .75]]), logits=[.9], phrases=['chair'])
        self.segmentor.segment_bbox.return_value = np.ones((60, 80), bool)
        self.reviewer.review_images.return_value = {'decision': 'confirmed', 'answer': visual()}
        self.pipeline = TargetPerception(SearchTarget('窗边的红色椅子', 'red chair'),
                                        self.detector, self.segmentor, self.reviewer)

    def test_partial_detector_phrase_still_checks_full_description(self):
        matches, audit = self.pipeline.detect(self.rgb)
        self.assertEqual(len(matches), 1)
        self.assertEqual(self.detector.predict.call_args.kwargs['caption'], 'red chair.')
        evidence, target = self.reviewer.review_images.call_args.args
        self.assertEqual(target, '窗边的红色椅子')
        self.assertEqual(len(evidence), 2)
        self.assertEqual(evidence[0].shape[:2], (30, 40))
        self.assertTrue(np.any(np.all(evidence[1] == [255, 0, 255], axis=2)))
        self.assertEqual(matches[0]['mask'].sum(), 1200)
        self.assertEqual(matches[0]['confidence'], .9)

    def test_high_score_uncertain_or_wrong_attribute_never_admitted(self):
        for decision in ('uncertain', 'rejected'):
            self.reviewer.review_images.return_value = {'decision': decision, 'answer': visual(decision)}
            matches, audit = self.pipeline.detect(self.rgb)
            self.assertEqual(matches, [])
            self.assertEqual(audit[0]['review']['answer']['target_confidence'], .95)
        self.segmentor.segment_bbox.assert_not_called()

    def test_backend_error_and_bad_geometry_fail_closed(self):
        self.reviewer.review_images.side_effect = RuntimeError('network unavailable')
        with self.assertRaises(RuntimeError):
            self.pipeline.detect(self.rgb)
        self.segmentor.segment_bbox.assert_not_called()
        self.detector.predict.return_value.boxes[0, 0] = float('nan')
        with self.assertRaises(ValueError):
            self.pipeline.detect(self.rgb)

    def test_explicit_detector_query_keeps_original_target(self):
        target = SearchTarget.resolve('靠窗的红色椅子', self.reviewer, 'chair')
        self.assertEqual(target.description, '靠窗的红色椅子')
        self.reviewer.resolve_target.assert_not_called()

    def test_mm_and_float_depth_are_equivalent(self):
        millimetres = np.array([[1000, 0]], np.uint16)
        metres = np.array([[1., 0.]], np.float32)
        np.testing.assert_allclose(depth_metres(millimetres, '16UC1'), depth_metres(metres, '32FC1'))
        with self.assertRaises(ValueError):
            depth_metres(millimetres, '32FC1')

    def test_camera_optical_projection_uses_calibrated_world_pose(self):
        k = [[2, 0, 0], [0, 2, 0], [0, 0, 1]]
        depth = np.array([[2., np.nan], [0., 10.]], np.float32)
        rotation = quaternion_matrix([0, 0, 0, 1])
        cloud = mask_points(depth, np.ones((2, 2), bool), k, rotation, [1, 2, 3])
        np.testing.assert_allclose(cloud, [[1, 2, 5]])
        with self.assertRaises(ValueError):
            quaternion_matrix([0, 0, 0, 0])
        with self.assertRaises(ValueError):
            mask_points(depth, np.ones((2, 2), bool), np.zeros((3, 3)), rotation, [1, 2, 3])

    def test_rectification_preserves_rgb_depth_alignment_and_invalid_border(self):
        import cv2
        depth = np.arange(60 * 80, dtype=np.float32).reshape(60, 80)
        rgb = np.repeat((depth % 256).astype(np.uint8)[..., None], 3, axis=2)
        k = np.array([[40., 0., 40.], [0., 40., 30.], [0., 0., 1.]])
        rect_rgb, rect_depth = rectify_rgbd(rgb, depth, k, [0.] * 5)
        np.testing.assert_array_equal(rect_rgb, rgb)
        np.testing.assert_array_equal(rect_depth, depth)
        d = [.4, 0., 0., 0., 0.]
        rect_rgb, rect_depth = rectify_rgbd(rgb, depth, k, d)
        self.assertEqual(rect_rgb.shape, rgb.shape)
        self.assertEqual(rect_depth.shape, depth.shape)
        self.assertEqual(rect_depth[0, 0], 0.)
        # A rectified pixel must sample the corresponding distorted depth ray.
        ray = np.array([[(50 - 40) / 40, (40 - 30) / 40, 1.]], dtype=float)
        pixel = cv2.projectPoints(ray, np.zeros(3), np.zeros(3), k, np.asarray(d))[0][0, 0]
        self.assertEqual(rect_depth[40, 50], depth[round(pixel[1]), round(pixel[0])])
        for bad in ([float('nan')] * 5, [0., 0.]):
            with self.assertRaises(ValueError):
                rectify_rgbd(rgb, depth, k, bad)


if __name__ == '__main__':
    unittest.main()
