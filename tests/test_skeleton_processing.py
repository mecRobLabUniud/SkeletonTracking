#!/usr/bin/env python3

"""
░▀█▀░█▀▀░█▀▀░▀█▀░░░█▀▀░█░█░█▀▀░█░░░█▀▀░▀█▀░█▀█░█▀█░░░█▀█░█▀▄░█▀█░█▀▀░█▀▀░█▀▀░█▀▀░▀█▀░█▀█░█▀▀
░░█░░█▀▀░▀▀█░░█░░░░▀▀█░█▀▄░█▀▀░█░░░█▀▀░░█░░█░█░█░█░░░█▀▀░█▀▄░█░█░█░░░█▀▀░▀▀█░▀▀█░░█░░█░█░█░█
░░▀░░▀▀▀░▀▀▀░░▀░░░░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░░▀░░▀▀▀░▀░▀░░░▀░░░▀░▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀▀▀

test_skeleton_processing.py - Unit tests for the shared skeleton post-processing
used by both the merged and the raw skeleton streams: the 21-point reshape, the
One Euro smoother, the bone-length stabilizer, the rigid aligner and fusion.
"""

import unittest

import numpy as np

from scripts.utils.skeleton_processing import (
    ALIGNMENT_JOINTS,
    BONE_EDGES,
    DISPLAY_BONES,
    NUM_DISPLAY_JOINTS,
    NUM_RAW_JOINTS,
    BoneLengthStabilizer,
    KalmanFusion,
    OneEuroFilter,
    RigidAligner,
    SkeletonSmoother,
    fuse_skeletons,
    reshape_skeleton,
)


class ReshapeTests(unittest.TestCase):
    def test_maps_mediapipe_landmarks_to_the_compact_layout(self):
        skeleton = np.zeros((NUM_RAW_JOINTS, 3))
        skeleton[:, 0] = np.arange(NUM_RAW_JOINTS, dtype=float)

        out = reshape_skeleton(skeleton)

        self.assertEqual(out.shape, (NUM_DISPLAY_JOINTS, 3))
        self.assertAlmostEqual(out[0, 0], 7.5)          # head = mean(7, 8)
        np.testing.assert_allclose(out[1:7, 0], np.arange(11, 17))  # arms
        self.assertAlmostEqual(out[7, 0], 18.0)         # left hand = mean(17, 19)
        self.assertAlmostEqual(out[8, 0], 19.0)         # right hand = mean(18, 20)
        self.assertAlmostEqual(out[9, 0], 11.5)         # upper torso = mean(11, 12)
        self.assertAlmostEqual(out[10, 0], 23.5)        # lower torso = mean(23, 24)
        np.testing.assert_allclose(out[11:21, 0], np.arange(23, 33))

    def test_short_or_invalid_skeleton_becomes_all_nan(self):
        out = reshape_skeleton(np.zeros((5, 3)))
        self.assertEqual(out.shape, (NUM_DISPLAY_JOINTS, 3))
        self.assertTrue(np.isnan(out).all())

    def test_display_topology_is_valid_and_connected(self):
        self.assertEqual(len(DISPLAY_BONES), 20)
        for a, b in DISPLAY_BONES:
            self.assertLess(a, NUM_DISPLAY_JOINTS)
            self.assertLess(b, NUM_DISPLAY_JOINTS)
            self.assertNotEqual(a, b)
        self.assertEqual(len(set(DISPLAY_BONES)), len(DISPLAY_BONES))


class OneEuroTests(unittest.TestCase):
    def test_smooths_high_frequency_noise(self):
        rng = np.random.RandomState(0)
        t = np.arange(200) / 60.0
        noisy = rng.randn(len(t)) * 0.02

        f = OneEuroFilter(min_cutoff=0.5, beta=0.2)
        filtered = np.array([f(t[i], noisy[i]) for i in range(len(t))])

        self.assertLess(np.std(filtered[30:]), np.std(noisy[30:]))

    def test_smoother_holds_a_short_dropout_then_drops_the_joint(self):
        smoother = SkeletonSmoother(hold_time=0.2, reset_time=0.5)
        pose = np.zeros((NUM_RAW_JOINTS, 3))
        pose[0] = [1.0, 2.0, 3.0]

        out = smoother.update(pose, timestamp=0.0)
        np.testing.assert_allclose(out[0], pose[0])

        missing = np.full((NUM_RAW_JOINTS, 3), np.nan)
        held = smoother.update(missing, timestamp=0.1)
        np.testing.assert_allclose(held[0], pose[0])

        dropped = smoother.update(missing, timestamp=1.0)
        self.assertTrue(np.isnan(dropped[0]).all())


class BoneLengthTests(unittest.TestCase):
    def test_stabilizer_restores_learned_bone_lengths(self):
        edges = [(11, 13), (12, 14), (23, 25), (24, 26)]
        rng = np.random.RandomState(1)
        base = rng.rand(NUM_RAW_JOINTS, 3)
        targets = {}
        for a, b, length in zip([e[0] for e in edges], [e[1] for e in edges],
                                [0.31, 0.29, 0.42, 0.40]):
            base[b] = base[a] + np.array([0.0, 0.0, length])
            targets[(a, b)] = length

        stabilizer = BoneLengthStabilizer(
            NUM_RAW_JOINTS, edges=edges, iterations=20)
        for _ in range(20):
            stabilizer.observe(base)

        noisy = base.copy()
        for a, b in edges:
            noisy[b] += rng.randn(3) * 0.05

        fixed = stabilizer.stabilize(noisy)
        for (a, b), target in targets.items():
            length = np.linalg.norm(fixed[a] - fixed[b])
            self.assertAlmostEqual(length, target, places=6)

    def test_all_edges_reference_real_raw_joints(self):
        for a, b in BONE_EDGES:
            self.assertLess(a, NUM_RAW_JOINTS)
            self.assertLess(b, NUM_RAW_JOINTS)


class RigidAlignerTests(unittest.TestCase):
    def test_recovers_a_known_rigid_transform(self):
        rng = np.random.RandomState(2)
        reference = rng.rand(NUM_RAW_JOINTS, 3) * 0.6

        angle = np.deg2rad(8.0)
        rotation = np.array([
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        translation = np.array([0.08, -0.04, 0.02])
        camera = (reference - translation) @ rotation

        aligner = RigidAligner(2, window=50, warmup=1, update_every=1,
                               blend=1.0)
        for _ in range(4):
            aligner.update([reference, camera])

        ref_out, cam_out = aligner.apply([reference, camera])
        residual = np.linalg.norm(ref_out - cam_out, axis=1)
        self.assertLess(np.max(residual), 1e-6)

    def test_alignment_joints_are_valid(self):
        for joint in ALIGNMENT_JOINTS:
            self.assertLess(joint, NUM_RAW_JOINTS)


class FusionTests(unittest.TestCase):
    def test_fuses_two_cameras_by_confidence(self):
        a = np.zeros((NUM_RAW_JOINTS, 3))
        b = np.zeros((NUM_RAW_JOINTS, 3))
        b[0] = [0.1, 0.0, 0.0]
        confidence = [np.ones(NUM_RAW_JOINTS) * 3.0,
                      np.ones(NUM_RAW_JOINTS) * 1.0]

        fused, fused_conf = fuse_skeletons([a, b], confidence)

        # Confidence is squared, so 3:1 confidence gives a 9:1 weight ratio.
        self.assertAlmostEqual(fused[0, 0], 0.01, places=6)
        self.assertGreater(fused_conf[0], 0.0)

    def test_rejects_a_single_far_outlier(self):
        a = np.zeros((NUM_RAW_JOINTS, 3))
        b = np.zeros((NUM_RAW_JOINTS, 3))
        b[0] = [0.01, 0.0, 0.0]
        outlier = np.zeros((NUM_RAW_JOINTS, 3))
        outlier[0] = [5.0, 0.0, 0.0]

        fused, _ = fuse_skeletons([a, b, outlier])

        self.assertLess(abs(fused[0, 0]), 0.02)

    def test_handles_missing_cameras(self):
        a = np.zeros((NUM_RAW_JOINTS, 3))
        fused, _ = fuse_skeletons([None, a, None])
        self.assertEqual(fused.shape, (NUM_RAW_JOINTS, 3))
        np.testing.assert_allclose(fused, a)

        empty, _ = fuse_skeletons([None, None])
        self.assertEqual(empty.shape, (0, 3))


class KalmanFusionTests(unittest.TestCase):
    def test_tracks_a_point_far_from_the_origin(self):
        rng = np.random.RandomState(3)
        fusion = KalmanFusion(num_joints=1)

        estimates = []
        truths = []
        for i in range(60):
            t = i / 60.0
            truth = np.array([1.5 + 0.2 * np.sin(t), 2.0, -0.7 + 0.05 * t])
            truths.append(truth)
            a = truth + rng.randn(3) * 0.02
            b = truth + rng.randn(3) * 0.02
            fused, confidence = fusion(
                [a[None, :], b[None, :]],
                [np.ones(1), np.ones(1)],
                timestamp=t,
            )
            self.assertEqual(fused.shape, (1, 3))
            self.assertGreater(confidence[0], 0.0)
            estimates.append(fused[0])

        estimates = np.asarray(estimates)
        truths = np.asarray(truths)
        self.assertTrue(np.isfinite(estimates).all())
        self.assertLess(np.mean(np.linalg.norm(estimates - truths, axis=1)), 0.1)

    def test_reacquires_a_joint_after_a_long_dropout(self):
        fusion = KalmanFusion(num_joints=1)
        point = np.array([[1.5, 2.0, -0.7]])

        fused, _ = fusion([point], [np.ones(1)], timestamp=0.0)
        np.testing.assert_allclose(fused, point, atol=0.2)

        missing = np.full((1, 3), np.nan)
        for _ in range(60):
            fused, _ = fusion([missing, missing],
                              [np.ones(1), np.ones(1)], timestamp=1.0)
            self.assertTrue(np.isnan(fused).all())

        fused, _ = fusion([point], [np.ones(1)], timestamp=2.0)
        np.testing.assert_allclose(fused, point, atol=1e-6)

    def test_ignores_low_confidence_and_missing_cameras(self):
        fusion = KalmanFusion(num_joints=1)
        point = np.array([[0.5, 0.1, 0.2]])

        fused, _ = fusion([None, point],
                          [None, np.array([0.1])], timestamp=0.0)
        self.assertTrue(np.isnan(fused).all())

        fused, _ = fusion([None, point],
                          [None, np.ones(1)], timestamp=0.1)
        np.testing.assert_allclose(fused, point, atol=0.2)


if __name__ == "__main__":
    unittest.main()
