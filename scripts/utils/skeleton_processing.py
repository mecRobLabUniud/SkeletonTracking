#!/usr/bin/env python3

"""
░█▀▀░█░█░█▀▀░█░░░█▀▀░▀█▀░█▀█░█▀█░░░░░█▀█░█▀▄░█▀█░█▀▀░█▀▀░█▀▀░█▀▀░█░█░█▀█░█▀█
░▀▀█░█▀▄░█▀▀░█░░░█▀▀░░█░░█░█░█░█░░░░░█▀▀░█▀▄░█░█░█░░░█▀▀░▀▀█░▀▀█░█▀█░█░█░█░█
░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░░▀░░▀▀▀░▀░▀░░░░░▀░░░▀░▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀▀▀░▀░▀

skeleton_processing.py - Post-processing of the camera skeletons: One Euro
temporal smoothing, confidence-weighted multi-camera fusion, bone-length
stabilisation and online rigid registration of every camera to a reference.
"""

import math
import time
from collections import deque

import numpy as np

try:  # imported from scripts/ (normal entry points)
    from utils.kalman_filter import KalmanFilter6D
except ImportError:  # imported as scripts.utils.skeleton_processing (tests)
    from .kalman_filter import KalmanFilter6D


# ── Parameters ───────────────────────────────────────────────────────────────
NUM_RAW_JOINTS = 33        # MediaPipe pose landmarks
NUM_DISPLAY_JOINTS = 21    # compact layout rendered by the web interface

# MediaPipe landmark 33 -> compact 21-point layout used by the browser.  This
# must stay in sync with MP_SKELETON in scripts/flask_utils/js/capsules.js.
DISPLAY_BONES = [
    (0, 1),                                  # top head -> bottom head
    (2, 4), (4, 6), (6, 8),                  # left arm
    (3, 5), (5, 7), (7, 9),                  # right arm
    (10, 11),                                 # upper torso -> lower torso
    (12, 14), (14, 16), (16, 18), (18, 20),  # left leg
    (13, 15), (15, 17), (17, 19), (19, 21),  # right leg
]

# Rigid bones of the MediaPipe skeleton used by the length constraints.  Face
# landmarks are deliberately excluded: they are tiny, noisy and not needed to
# stabilise the visible body.
BONE_EDGES = [
    (9, 10), 
    (11, 12),
    (11, 13), (13, 15),
    (12, 14), (14, 16),
    (15, 17), (15, 19),
    (16, 18), (16, 20),
    (11, 23), (12, 24),
    (23, 24),
    (23, 25), (25, 27),
    (24, 26), (26, 28),
    (27, 29), (29, 31), (27, 31),
    (28, 30), (30, 32), (28, 32),
]

# Joints that are fit well by both cameras and give a stable registration
# (nose, shoulders, elbows, hips, knees and ankles).
ALIGNMENT_JOINTS = [0, 11, 12, 13, 14, 23, 24, 25, 26, 27, 28]


# ─────────────────────────────────────────────────────────────────────────────
# Convert a 33-landmark MediaPipe skeleton into the compact 21-point layout
# ─────────────────────────────────────────────────────────────────────────────
def _mean_valid(points):
    points = [p for p in points if np.isfinite(p[0])]
    if not points:
        return np.full(3, np.nan)
    return np.mean(points, axis=0)


# ─────────────────────────────────────────────────────────────────────────────
# Reshape a 33-joint skeleton
# ─────────────────────────────────────────────────────────────────────────────
def reshape_skeleton(skeleton):
    """Return the 21-point display skeleton derived from 33 landmarks.

    The order matches the browser renderer and the layout published by
    data_merging.py (head, shoulders, elbows, wrists, hands, torsos, hips,
    knees, ankles, heels, feet).
    """
    skeleton = np.asarray(skeleton, dtype=float)
    if len(skeleton) < NUM_RAW_JOINTS:
        return np.full((NUM_DISPLAY_JOINTS, 3), np.nan, dtype=float)
    out = []

    # ── Head, arms and hands ────────────────────────────────────────────────
    out.append(_mean_valid(skeleton[7:9])
            + 0.3*(_mean_valid(skeleton[7:9]) - _mean_valid(skeleton[9:13])))          # top head
    out.append(_mean_valid(skeleton[7:9])
            - 0.5*(_mean_valid(skeleton[7:9]) - _mean_valid(skeleton[9:13]))) # bottom head
    out.extend(skeleton[11:17])                     # shoulders/arms/wrists
    out.append(_mean_valid([skeleton[17], skeleton[19]]))  # left hand
    out.append(_mean_valid([skeleton[18], skeleton[20]]))  # right hand

    # ── Torsos and legs ─────────────────────────────────────────────────────
    out.append(_mean_valid(skeleton[11:13]) 
            - 0.1*(_mean_valid(skeleton[11:13]) - _mean_valid(skeleton[23:25])))    # upper torso
    out.append(_mean_valid(skeleton[23:25]))        # lower torso
    out.extend(skeleton[23:33])                     # hips -> feet
    

    return np.asarray(out, dtype=float)


# ─────────────────────────────────────────────────────────────────────────────
# One Euro filter for a single scalar signal
# ─────────────────────────────────────────────────────────────────────────────
class OneEuroFilter:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize the filter state
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, min_cutoff=0.5, beta=0.2, d_cutoff=1.0):
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = None

    # ─────────────────────────────────────────────────────────────────────────
    # Low-pass smoothing factor for a time step and cutoff frequency
    # ─────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _alpha(t_e, cutoff):
        r = 2.0 * math.pi * cutoff * t_e
        return r / (r + 1.0)

    # ─────────────────────────────────────────────────────────────────────────
    # Filter the next sample taken at time t
    # ─────────────────────────────────────────────────────────────────────────
    def __call__(self, t, x):
        if self.x_prev is None or self.t_prev is None:
            self.x_prev = float(x)
            self.t_prev = float(t)
            return self.x_prev

        t_e = t - self.t_prev
        if t_e <= 0.0:
            return self.x_prev

        # Smoothed velocity estimate, used to adapt the cutoff.
        a_d = self._alpha(t_e, self.d_cutoff)
        dx = (x - self.x_prev) / t_e
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev

        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(t_e, cutoff)
        x_hat = a * float(x) + (1.0 - a) * self.x_prev

        self.x_prev = x_hat
        self.dx_prev = dx_hat
        self.t_prev = float(t)
        return x_hat

    # ─────────────────────────────────────────────────────────────────────────
    # Restart the filter from a new sample after a long dropout
    # ─────────────────────────────────────────────────────────────────────────
    def reset(self, t, x):
        self.x_prev = float(x)
        self.dx_prev = 0.0
        self.t_prev = float(t)


# ─────────────────────────────────────────────────────────────────────────────
# Smoother for a whole 33-joint skeleton, holding the last valid pose briefly
# through short occlusions
# ─────────────────────────────────────────────────────────────────────────────
class SkeletonSmoother:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize one filter per joint coordinate
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, num_joints=NUM_RAW_JOINTS, min_cutoff=0.5, beta=0.2,
                 hold_time=0.3, reset_time=0.5):
        self.num_joints = int(num_joints)
        self.hold_time = float(hold_time)
        self.reset_time = float(reset_time)
        self.filters = [
            [OneEuroFilter(min_cutoff, beta) for _ in range(3)]
            for _ in range(self.num_joints)
        ]
        self.last_valid = np.full((self.num_joints, 3), np.nan, dtype=float)
        self.last_time = np.full(self.num_joints, -np.inf, dtype=float)

    # ─────────────────────────────────────────────────────────────────────────
    # Smooth one frame of joints; invalid joints hold their last valid value
    # ─────────────────────────────────────────────────────────────────────────
    def update(self, skeleton, confidence=None, timestamp=None):
        t = time.monotonic() if timestamp is None else float(timestamp)
        skeleton = np.asarray(skeleton, dtype=float)
        out = np.full_like(skeleton, np.nan, dtype=float)

        for j in range(min(self.num_joints, len(skeleton))):
            valid = np.isfinite(skeleton[j]).all()
            if confidence is not None and confidence[j] < 0.5:
                valid = False

            if not valid:
                # Hold the last pose for a short time, then drop the joint.
                if t - self.last_time[j] <= self.hold_time:
                    out[j] = self.last_valid[j]
                continue

            fx, fy, fz = self.filters[j]
            if t - self.last_time[j] > self.reset_time:
                fx.reset(t, skeleton[j, 0])
                fy.reset(t, skeleton[j, 1])
                fz.reset(t, skeleton[j, 2])

            out[j, 0] = fx(t, skeleton[j, 0])
            out[j, 1] = fy(t, skeleton[j, 1])
            out[j, 2] = fz(t, skeleton[j, 2])
            self.last_valid[j] = out[j]
            self.last_time[j] = t

        return out


# ─────────────────────────────────────────────────────────────────────────────
# Robust estimate of the constant bone lengths of the observed person
# ─────────────────────────────────────────────────────────────────────────────
class BoneLengthModel:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize one rolling sample window per bone
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, edges=BONE_EDGES, max_samples=600, min_samples=8,
                 update_every=5):
        self.edges = list(edges)
        self.max_samples = int(max_samples)
        self.min_samples = int(min_samples)
        self.update_every = int(update_every)
        self.samples = [deque(maxlen=max_samples) for _ in self.edges]
        self.lengths = np.full(len(self.edges), np.nan)
        self._calls = 0

    # ─────────────────────────────────────────────────────────────────────────
    # Feed one skeleton frame and periodically refresh the median lengths
    # ─────────────────────────────────────────────────────────────────────────
    def observe(self, skeleton, confidence=None):
        skeleton = np.asarray(skeleton, dtype=float)
        if not self.edges:
            return
        required = max(max(a, b) for a, b in self.edges) + 1
        if len(skeleton) < required:
            return

        for i, (a, b) in enumerate(self.edges):
            if not np.isfinite(skeleton[a]).all() or not np.isfinite(skeleton[b]).all():
                continue
            if confidence is not None and (confidence[a] < 0.5 or confidence[b] < 0.5):
                continue
            length = float(np.linalg.norm(skeleton[a] - skeleton[b]))
            if 0.005 <= length <= 1.5:
                self.samples[i].append(length)

        self._calls += 1
        if self._calls % self.update_every == 0:
            self._refresh()

    # ─────────────────────────────────────────────────────────────────────────
    # Recompute the robust (median) length of every observed bone
    # ─────────────────────────────────────────────────────────────────────────
    def _refresh(self):
        for i, samples in enumerate(self.samples):
            if len(samples) >= self.min_samples:
                self.lengths[i] = float(np.median(samples))

    # ─────────────────────────────────────────────────────────────────────────
    # Lengths for the bones that have enough observations, or NaN
    # ─────────────────────────────────────────────────────────────────────────
    def known_lengths(self):
        return self.lengths

    # ─────────────────────────────────────────────────────────────────────────
    # Reset the model (used when the person or the session changes)
    # ─────────────────────────────────────────────────────────────────────────
    def reset(self):
        for samples in self.samples:
            samples.clear()
        self.lengths[:] = np.nan
        self._calls = 0


# ─────────────────────────────────────────────────────────────────────────────
# Position-based distance constraints that keep every bone at its measured
# length.  This removes the depth-induced stretching and shrinking of the
# limbs, which is the main source of visual jitter.
# ─────────────────────────────────────────────────────────────────────────────
class BoneLengthStabilizer:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize the length model and the number of solver iterations
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, num_joints=NUM_RAW_JOINTS, edges=BONE_EDGES,
                 iterations=12):
        self.num_joints = int(num_joints)
        self.edges = [(a, b) for a, b in edges
                      if a < self.num_joints and b < self.num_joints]
        self.model = BoneLengthModel(self.edges)
        self.iterations = int(iterations)

    # ─────────────────────────────────────────────────────────────────────────
    # Learn the observed bone lengths from a raw or fused skeleton
    # ─────────────────────────────────────────────────────────────────────────
    def observe(self, skeleton, confidence=None):
        self.model.observe(skeleton, confidence)

    # ─────────────────────────────────────────────────────────────────────────
    # Project the skeleton onto the learned bone-length constraints
    # ─────────────────────────────────────────────────────────────────────────
    def stabilize(self, skeleton, confidence=None):
        skeleton = np.asarray(skeleton, dtype=float)
        P = skeleton.copy()
        if len(P) < self.num_joints:
            return P

        valid = np.isfinite(P).all(axis=1)
        if confidence is not None:
            valid &= np.asarray(confidence) >= 0.5
        if valid.sum() < 2:
            return P

        lengths = self.model.known_lengths()
        center_before = P[valid].mean(axis=0)

        # ── Iterative symmetric distance projection ─────────────────────────
        for _ in range(self.iterations):
            for i, (a, b) in enumerate(self.edges):
                target = lengths[i]
                if not np.isfinite(target) or not valid[a] or not valid[b]:
                    continue
                delta = P[b] - P[a]
                norm = float(np.linalg.norm(delta))
                if norm < 1e-6:
                    continue
                correction = 0.5 * (norm - target) / norm * delta
                P[a] += correction
                P[b] -= correction

        # ── Keep the root position where the cameras measured it ────────────
        center_after = P[valid].mean(axis=0)
        P[valid] += center_before - center_after
        P[~valid] = np.nan
        return P


# ─────────────────────────────────────────────────────────────────────────────
# Online rigid registration of every camera skeleton to the reference camera
# ─────────────────────────────────────────────────────────────────────────────
class RigidAligner:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize the transform buffers and safety thresholds
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, num_cameras, reference=0, window=300, warmup=90,
                 update_every=15, blend=0.35, max_rotation_deg=45.0,
                 max_translation=1.0, joints=None):
        self.num_cameras = int(num_cameras)
        self.reference = int(reference)
        self.warmup = int(warmup)
        self.update_every = int(update_every)
        self.blend = float(blend)
        self.max_rotation = math.radians(max_rotation_deg)
        self.max_translation = float(max_translation)
        self.joints = ALIGNMENT_JOINTS if joints is None else list(joints)

        self.buffers = [deque(maxlen=int(window)) for _ in range(self.num_cameras)]
        self.transforms = [np.eye(4) for _ in range(self.num_cameras)]
        self.estimates = [None for _ in range(self.num_cameras)]
        self.frames = 0

    # ─────────────────────────────────────────────────────────────────────────
    # Collect correspondences and refresh the transform of every camera
    # ─────────────────────────────────────────────────────────────────────────
    def update(self, skeletons, confidences=None):
        self.frames += 1
        if skeletons[self.reference] is None:
            return

        ref = np.asarray(skeletons[self.reference], dtype=float)
        for n in range(self.num_cameras):
            if n == self.reference or skeletons[n] is None:
                continue
            cam = np.asarray(skeletons[n], dtype=float)
            if cam.shape != ref.shape:
                continue

            # ── Pick the well-tracked stable joints ─────────────────────────
            idx = [j for j in self.joints if j < len(ref)]
            mask = np.isfinite(ref[idx]).all(axis=1) & np.isfinite(cam[idx]).all(axis=1)
            if confidences is not None:
                if confidences[self.reference] is not None:
                    mask &= np.asarray(confidences[self.reference])[idx] >= 0.5
                if confidences[n] is not None:
                    mask &= np.asarray(confidences[n])[idx] >= 0.5
            if mask.sum() < 4:
                # ── Fall back to every joint that both cameras can see ──────
                idx = list(range(min(len(ref), len(cam))))
                mask = np.isfinite(ref[idx]).all(axis=1) & np.isfinite(cam[idx]).all(axis=1)
            if mask.sum() < 4:
                continue

            src = cam[idx][mask]
            dst = ref[idx][mask]
            weights = np.ones(len(src), dtype=float)
            if confidences is not None:
                w_ref = np.asarray(confidences[self.reference])[idx][mask] if confidences[self.reference] is not None else np.ones(len(src))
                w_cam = np.asarray(confidences[n])[idx][mask] if confidences[n] is not None else np.ones(len(src))
                weights = np.clip(w_ref * w_cam, 1e-3, None)

            self.buffers[n].append((src, dst, weights))

        if self.frames < self.warmup:
            return
        if self.frames % self.update_every != 0:
            return

        for n in range(self.num_cameras):
            if n == self.reference or len(self.buffers[n]) < 4:
                continue
            self._estimate(n)

    # ─────────────────────────────────────────────────────────────────────────
    # Fit the rigid transform R, t with weighted Kabsch, robustly reweighted
    # ─────────────────────────────────────────────────────────────────────────
    def _estimate(self, n):
        src = np.concatenate([b[0] for b in self.buffers[n]], axis=0)
        dst = np.concatenate([b[1] for b in self.buffers[n]], axis=0)
        weights = np.concatenate([b[2] for b in self.buffers[n]], axis=0)
        if len(src) < 4:
            return

        R, t = self._weighted_kabsch(src, dst, weights)

        # ── Robust refinement: down-weight points that do not fit ───────────
        for _ in range(2):
            residual = np.linalg.norm((src @ R.T + t) - dst, axis=1)
            scale = np.median(residual) + 1e-6
            robust = weights / (1.0 + (residual / (3.0 * scale)) ** 2)
            R, t = self._weighted_kabsch(src, dst, robust)

        # ── Reject implausible jumps and blend with the previous estimate ───
        angle = math.acos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
        if angle > self.max_rotation or np.linalg.norm(t) > self.max_translation:
            return

        previous = self.transforms[n]
        R_blend = (1.0 - self.blend) * previous[:3, :3] + self.blend * R
        t_blend = (1.0 - self.blend) * previous[:3, 3] + self.blend * t
        self.transforms[n][:3, :3] = self._orthonormalize(R_blend)
        self.transforms[n][:3, 3] = t_blend
        self.estimates[n] = self.transforms[n].copy()

    # ─────────────────────────────────────────────────────────────────────────
    # Weighted Kabsch: find R, t with dst ~= R @ src + t
    # ─────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _weighted_kabsch(src, dst, weights):
        w = np.asarray(weights, dtype=float)
        total = w.sum()
        if total <= 0.0:
            w = np.ones(len(src), dtype=float)
            total = float(len(src))
        w = w / total

        src_mean = (src * w[:, None]).sum(axis=0)
        dst_mean = (dst * w[:, None]).sum(axis=0)
        X = src - src_mean
        Y = dst - dst_mean
        covariance = (Y * w[:, None]).T @ X

        u, singular, vt = np.linalg.svd(covariance)
        if singular[0] <= 1e-12 or singular[1] <= 1e-12:
            return np.eye(3), dst_mean - src_mean

        d = np.sign(np.linalg.det(u @ vt))
        D = np.diag([1.0, 1.0, d])
        R = u @ D @ vt
        t = dst_mean - R @ src_mean
        return R, t

    # ─────────────────────────────────────────────────────────────────────────
    # Project a matrix back onto the rotation group
    # ─────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _orthonormalize(matrix):
        u, _, vt = np.linalg.svd(matrix)
        return u @ vt

    # ─────────────────────────────────────────────────────────────────────────
    # Apply the current transforms to a list of skeletons
    # ─────────────────────────────────────────────────────────────────────────
    def apply(self, skeletons):
        out = []
        for n, skeleton in enumerate(skeletons):
            if skeleton is None:
                out.append(None)
                continue
            if n == self.reference:
                out.append(np.asarray(skeleton, dtype=float))
                continue

            T = self.transforms[n]
            points = np.asarray(skeleton, dtype=float)
            result = np.full_like(points, np.nan, dtype=float)
            valid = np.isfinite(points).all(axis=1)
            result[valid] = points[valid] @ T[:3, :3].T + T[:3, 3]
            out.append(result)
        return out

    # ─────────────────────────────────────────────────────────────────────────
    # Return the transforms in a JSON-friendly form (for diagnostics)
    # ─────────────────────────────────────────────────────────────────────────
    def as_dict(self):
        return {str(n): self.transforms[n].tolist()
                for n in range(self.num_cameras)}


# ─────────────────────────────────────────────────────────────────────────────
# Confidence-weighted fusion of the aligned camera skeletons
# ─────────────────────────────────────────────────────────────────────────────
def fuse_skeletons(skeletons, confidences=None, conf_threshold=0.5,
                   outlier_distance=0.35):
    """Return (fused skeleton, fused confidence).

    Every joint is estimated from the cameras that see it.  With three or more
    observations a robust median rejects markers whose reconstruction is far
    away from the others; with two cameras both observations are fused by a
    confidence-weighted average.
    """
    if not skeletons:
        return np.zeros((0, 3), dtype=float), np.zeros(0, dtype=float)

    available = [s for s in skeletons if s is not None]
    if not available:
        return np.zeros((0, 3), dtype=float), np.zeros(0, dtype=float)

    num_joints = max(len(s) for s in available)
    fused = np.full((num_joints, 3), np.nan, dtype=float)
    fused_conf = np.zeros(num_joints, dtype=float)

    for j in range(num_joints):
        points = []
        weights = []
        for n, skeleton in enumerate(skeletons):
            if skeleton is None or j >= len(skeleton):
                continue
            point = skeleton[j]
            conf = 1.0
            if confidences is not None and confidences[n] is not None:
                conf = float(confidences[n][j])
            if not np.isfinite(point).all() or conf < conf_threshold:
                continue
            points.append(np.asarray(point, dtype=float))
            weights.append(max(conf, 1e-3) ** 2)

        if not points:
            continue

        points = np.asarray(points)
        weights = np.asarray(weights)
        if len(points) >= 3:
            center = np.median(points, axis=0)
            distance = np.linalg.norm(points - center, axis=1)
            keep = distance <= outlier_distance
            if keep.any():
                points = points[keep]
                weights = weights[keep]

        fused[j] = np.average(points, axis=0, weights=weights)
        fused_conf[j] = float(np.max(weights) ** 0.5)

    return fused, fused_conf


# ─────────────────────────────────────────────────────────────────────────────
# Stateful Kalman alternative to fuse_skeletons
# ─────────────────────────────────────────────────────────────────────────────
class KalmanFusion:
    """Fuse the aligned camera skeletons with one KalmanFilter6D per joint.

    This is the stateful counterpart of :func:`fuse_skeletons`.  The filters
    keep a constant-velocity position/velocity estimate for every marker, so
    the result is temporally smooth and less sensitive to single-frame depth
    noise.  Missing joints are reported as NaN and the filters are re-seeded
    when a joint reappears after a long dropout.

    Usage (inside the 60 Hz loop)::

        fusion = KalmanFusion(skel_len)
        fused, confidence = fusion.fuse(skeletons, confidences)
    """

    # ─────────────────────────────────────────────────────────────────────────
    # Initialize one filter per joint and the dropout tracking state
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, num_joints=NUM_RAW_JOINTS, conf_threshold=0.5,
                 reset_time=0.5, **filter_kwargs):
        self.conf_threshold = float(conf_threshold)
        self.reset_time = float(reset_time)
        self.filter_kwargs = dict(filter_kwargs)

        self.filters = []
        self.last_valid_time = []
        self.initialized = []
        self._ensure_joints(int(num_joints))

    # ─────────────────────────────────────────────────────────────────────────
    # Grow the per-joint filter list when a longer skeleton arrives
    # ─────────────────────────────────────────────────────────────────────────
    def _ensure_joints(self, count):
        while len(self.filters) < count:
            self.filters.append(KalmanFilter6D(**self.filter_kwargs))
            self.last_valid_time.append(-np.inf)
            self.initialized.append(False)

    # ─────────────────────────────────────────────────────────────────────────
    # Re-seed a filter from a measured position (median/mean of this frame)
    # ─────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _seed(filter_, position):
        filter_.s_k = np.zeros(6)
        filter_.s_k[:3] = position
        # A small initial covariance keeps the first innovation inside the
        # Mahalanobis gate while still trusting the measurement.
        filter_.p_k = np.eye(6) * 0.1
        filter_.last_position = np.asarray(position, dtype=float).copy()
        filter_.last_time = time.perf_counter()

    # ─────────────────────────────────────────────────────────────────────────
    # Return (fused skeleton, fused confidence) for one frame
    # ─────────────────────────────────────────────────────────────────────────
    def fuse(self, skeletons, confidences=None, timestamp=None):
        if not skeletons:
            return np.zeros((0, 3), dtype=float), np.zeros(0, dtype=float)

        available = [s for s in skeletons if s is not None]
        if not available:
            return np.zeros((0, 3), dtype=float), np.zeros(0, dtype=float)

        num_joints = max(len(s) for s in available)
        self._ensure_joints(num_joints)
        t = time.monotonic() if timestamp is None else float(timestamp)

        fused = np.full((num_joints, 3), np.nan, dtype=float)
        fused_conf = np.zeros(num_joints, dtype=float)

        for j in range(num_joints):
            points = []
            confs = []
            for n, skeleton in enumerate(skeletons):
                if skeleton is None or j >= len(skeleton):
                    continue
                point = np.asarray(skeleton[j], dtype=float)
                conf = 1.0
                if confidences is not None and confidences[n] is not None:
                    if j < len(confidences[n]):
                        conf = float(confidences[n][j])
                if not np.isfinite(point).all():
                    continue
                if not np.isfinite(conf) or conf < self.conf_threshold:
                    continue
                points.append(point)
                confs.append(min(max(conf, 0.0), 1.0))

            if not points:
                # Keep the filter state; skipping predict() avoids the
                # constant-velocity model drifting away during occlusions.
                continue

            points = np.asarray(points)
            confs = np.asarray(confs)
            weights = np.maximum(confs, 1e-3) ** 2
            if weights.sum() > 0.0:
                average = np.average(points, axis=0, weights=weights)
            else:
                average = points.mean(axis=0)

            filter_ = self.filters[j]
            stale = t - self.last_valid_time[j] > self.reset_time
            if not self.initialized[j] or stale:
                self._seed(filter_, average)
                self.initialized[j] = True

            estimate = filter_.step(points, confs)
            if not np.isfinite(estimate).all():
                # Every observation was rejected by the innovation gate:
                # recover from the current frame instead of losing the joint.
                self._seed(filter_, average)
                estimate = average

            fused[j] = estimate
            fused_conf[j] = float(np.max(confs))
            self.last_valid_time[j] = t

        return fused, fused_conf

    # ─────────────────────────────────────────────────────────────────────────
    # Allow the instance to be used wherever fuse_skeletons(...) is expected
    # ─────────────────────────────────────────────────────────────────────────
    def __call__(self, skeletons, confidences=None, timestamp=None):
        return self.fuse(skeletons, confidences, timestamp)

    # ─────────────────────────────────────────────────────────────────────────
    # Forget all motion history (e.g. when the tracked person changes)
    # ─────────────────────────────────────────────────────────────────────────
    def reset(self):
        self.filters = [KalmanFilter6D(**self.filter_kwargs)
                        for _ in self.filters]
        self.last_valid_time = [-np.inf for _ in self.filters]
        self.initialized = [False for _ in self.filters]
