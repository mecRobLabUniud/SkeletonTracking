#!/usr/bin/env python3

"""
░█░█░█▀█░█░░░█▄█░█▀█░█▀█░░░░░█▀▀░▀█▀░█░░░▀█▀░█▀▀░█▀▄
░█▀▄░█▀█░█░░░█░█░█▀█░█░█░░░░░█▀▀░░█░░█░░░░█░░█▀▀░█▀▄
░▀░▀░▀░▀░▀▀▀░▀░▀░▀░▀░▀░▀░▀▀▀░▀░░░▀▀▀░▀▀▀░░▀░░▀▀▀░▀░▀

kalman_filter.py - Constant-velocity 6D Kalman filter fusing the multi-camera measurements of each marker.
"""

import time

import numpy as np


# ─────────────────────────────────────────────────────────────────────────────
# 6-D Kalman filter that fuses the measurements from multiple cameras into a
# single position and velocity estimate
# ─────────────────────────────────────────────────────────────────────────────
class KalmanFilter6D:
    # ─────────────────────────────────────────────────────────────────────────
    # Initialize the filter matrices and thresholds
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, max_position_jump=0.5, max_human_speed=2.0,
                 min_step_dt=1.0 / 60.0):
        self.conf_thresh = 0.5
        self.maha_thresh = 9.0
        # Reject implausible marker observations before fusing them. The
        # Kalman F matrix uses dt=50 as a model gain, not a physical time
        # interval, so elapsed time is measured with perf_counter().
        self.max_position_jump = max_position_jump
        self.max_human_speed = max_human_speed
        self.min_step_dt = min_step_dt
        self.last_position = None
        self.last_time = None
        self.n   = 6
        self.dt = 50.0
        self.s_k = np.zeros(self.n)
        self.p_k = np.eye(self.n) * 0.1
        self.Q = np.diag([1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3])
        self.H_k = np.array([[1, 0, 0, 0, 0, 0],
                            [0, 1, 0, 0, 0, 0],
                            [0, 0, 1, 0, 0, 0]])
        self.F_k = np.array([[1, 0, 0, self.dt, 0,  0 ],
                            [0, 1, 0, 0,  self.dt, 0 ],
                            [0, 0, 1, 0,  0,  self.dt],
                            [0, 0, 0, 1,  0,  0 ],
                            [0, 0, 0, 0,  1,  0 ],
                            [0, 0, 0, 0,  0,  1 ]])

    # ─────────────────────────────────────────────────────────────────────────
    # Advance the state with the constant-velocity motion model
    # ─────────────────────────────────────────────────────────────────────────
    def predict(self):
        self.s_k = self.F_k.dot(self.s_k)
        self.p_k = self.F_k.dot(self.p_k).dot(self.F_k.T) + self.Q

    # ─────────────────────────────────────────────────────────────────────────
    # Correct the state with a single measurement
    # ─────────────────────────────────────────────────────────────────────────
    def update(self, z_k):
        if z_k is None:
            return 1
        
        y_k = z_k - self.H_k.dot(self.s_k)
        S = self.H_k.dot(self.p_k).dot(self.H_k.T) + self.R
        d = self.mahalanobis_distance(y_k, S)
        if d > self.maha_thresh:
            return 1
        K  = self.p_k.dot(self.H_k.T).dot(np.linalg.inv(S))

        self.s_k = self.s_k + K.dot(y_k)
        self.p_k = (np.eye(self.n) - K.dot(self.H_k)).dot(self.p_k)
        return 0

    # ─────────────────────────────────────────────────────────────────────────
    # Compute the squared Mahalanobis distance of an innovation
    # ─────────────────────────────────────────────────────────────────────────
    def mahalanobis_distance(self, y_k, S):
        invS = np.linalg.inv(S)
        d = y_k.dot(invS).dot(y_k)
        return d

    # ─────────────────────────────────────────────────────────────────────────
    # Reject observations that imply a teleport or an inhuman speed
    # ─────────────────────────────────────────────────────────────────────────
    def _is_physically_valid(self, z_k, now, reference_position, reference_time):
        position = np.asarray(z_k[:3], dtype=float)
        if not np.isfinite(position).all():
            return False
        if reference_position is None or reference_time is None:
            return True

        displacement = float(np.linalg.norm(position - reference_position))
        if displacement > self.max_position_jump:
            return False

        # A floor prevents a division blow-up when two updates arrive almost
        # simultaneously; nominal marker data is streamed at 60 Hz.
        elapsed = max(now - reference_time, self.min_step_dt)
        return (displacement / elapsed) <= self.max_human_speed

    # ─────────────────────────────────────────────────────────────────────────
    # Fuse all valid measurements for this marker, returning the estimate
    # ─────────────────────────────────────────────────────────────────────────
    def step(self, measurement, confidence):
        now = time.perf_counter()
        # Keep one reference for every camera in this frame. All cameras are
        # validated against the same previous-frame state, so the fusion of all
        # skeletons happens in a single phase: no camera's update becomes the
        # reference for the next camera.
        reference_position = self.last_position
        reference_time = self.last_time

        self.predict()
        updated = False
        for meas, conf in zip(measurement, confidence):
            z_k = meas
            if conf < self.conf_thresh:
                continue
            if np.isnan(z_k).any():
                continue

            # # Reject outliers: teleports or inhuman speeds vs. previous frame.
            # if not self._is_physically_valid(z_k, now,
            #                                  reference_position,
            #                                  reference_time):
            #     continue

            self.R = (1.1-conf)**2 * np.eye(int(self.n/2))
            res = self.update(z_k)
            if res:
                continue
            updated = True

        self.last_position = self.s_k[:3].copy()
        self.last_time = now

        return self.s_k[:3].copy() if updated else np.array([np.nan, np.nan, np.nan])

    # ─────────────────────────────────────────────────────────────────────────
    # Weighted average of all valid measurements based on confidence, without
    # running the Kalman predict/update cycle. Returns NaN when no measurement
    # passes the confidence / validity filters.
    # ─────────────────────────────────────────────────────────────────────────
    def new_step(self, measurement, confidence):
        valid_meas = []
        valid_conf = []
        for meas, conf in zip(measurement, confidence):
            if conf < self.conf_thresh:
                continue
            meas = np.asarray(meas, dtype=float)
            if np.isnan(meas).any() or not np.isfinite(meas).all():
                continue
            valid_meas.append(meas)
            valid_conf.append(conf)

        if not valid_meas:
            return np.array([np.nan, np.nan, np.nan])

        weights = np.asarray(valid_conf, dtype=float)
        stacked = np.stack(valid_meas)
        return np.average(stacked, axis=0, weights=weights).copy()
