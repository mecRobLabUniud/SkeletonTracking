#!/usr/bin/env python3

"""
░█▀█░█▀█░█▀▀░█▀▀░░░░░▀█▀░█▀█░█▀▀░█▀▀░█▀▄░█▀▀░█▀█░█▀▀░█▀▀░░░░░█▄█░█▀▀░█▀▄░▀█▀░█▀█░█▀█░▀█▀░█▀█░█▀▀
░█▀▀░█░█░▀▀█░█▀▀░░░░░░█░░█░█░█▀▀░█▀▀░█▀▄░█▀▀░█░█░█░░░█▀▀░░░░░█░█░█▀▀░█░█░░█░░█▀█░█▀▀░░█░░█▀▀░█▀▀
░▀░░░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀░░░▀▀▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀▀▀░▀▀░░▀▀▀░▀░▀░▀░░░▀▀▀░▀░░░▀▀▀

pose_inference_mediapipe.py - MediaPipe Tasks PoseLandmarker wrapper running the pose inference on the camera frames.
"""

import cv2
import numpy as np
import threading
import time
import mediapipe as mp
import os
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from mediapipe import solutions

current_dir = os.path.dirname(os.path.abspath(__file__))

# MediaPipe/TFLite GPU delegates from separate landmarker instances contend
# heavily when several cameras call detect_for_video() at the same time.
# Serialising the GPU call keeps every camera well below the 16 ms budget
# (a single 3-camera round takes ~10 ms instead of ~19 ms).
_INFERENCE_LOCK = threading.Lock()


# ─────────────────────────────────────────────────────────────────────────────
# MediaPipe pose landmarker wrapper for inference and annotation
# ─────────────────────────────────────────────────────────────────────────────
class MediapipeTracker():
    # ─────────────────────────────────────────────────────────────────────────
    # Load the pose landmarker model with its options
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self): 
        self.start_time = time.perf_counter()
        self._last_timestamp_ms = -1
        self._connections = solutions.pose.POSE_CONNECTIONS
        self._landmark_styles = solutions.drawing_styles.get_default_pose_landmarks_style()
        self._connection_style = solutions.drawing_utils.DrawingSpec()
        self.base_options = python.BaseOptions(
            model_asset_path=f'{current_dir}/../models/pose_landmarker_full.task',
            delegate=python.BaseOptions.Delegate.GPU,
        )
        self.options = vision.PoseLandmarkerOptions(
            base_options=self.base_options,
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=0.5,
            min_tracking_confidence=0.5,
        )
        self.landmarker = vision.PoseLandmarker.create_from_options(self.options)


    # ─────────────────────────────────────────────────────────────────────────
    # Draw the detected landmarks and connections over the image
    # ─────────────────────────────────────────────────────────────────────────
    def draw_landmarks_on_image(self, rgb_image, detection_result):
        pose_landmarks_list = detection_result.pose_landmarks
        annotated_image = np.copy(rgb_image)

        if not pose_landmarks_list:
            return cv2.cvtColor(annotated_image, cv2.COLOR_RGB2BGR)

        h, w = annotated_image.shape[:2]
        connection_style = self._connection_style
        landmark_styles = self._landmark_styles
        connections = self._connections

        # Draw directly with OpenCV instead of rebuilding protobuf objects and
        # going through mediapipe's generic drawing_utils every frame.
        for pose_landmarks in pose_landmarks_list:
            coords = {}
            for idx, landmark in enumerate(pose_landmarks):
                x = landmark.x
                y = landmark.y
                if x < 0.0 or x > 1.0 or y < 0.0 or y > 1.0:
                    continue
                px = int(x * w)
                py = int(y * h)
                if px >= w:
                    px = w - 1
                if py >= h:
                    py = h - 1
                coords[idx] = (px, py)

            for start_idx, end_idx in connections:
                start = coords.get(start_idx)
                end = coords.get(end_idx)
                if start is not None and end is not None:
                    cv2.line(annotated_image, start, end,
                             connection_style.color, connection_style.thickness)

            for idx, point in coords.items():
                spec = landmark_styles[idx]
                border_radius = max(spec.circle_radius + 1,
                                    int(spec.circle_radius * 1.2))
                cv2.circle(annotated_image, point, border_radius,
                           (224, 224, 224), spec.thickness)
                cv2.circle(annotated_image, point, spec.circle_radius,
                           spec.color, spec.thickness)

        return cv2.cvtColor(annotated_image, cv2.COLOR_RGB2BGR)


    # ─────────────────────────────────────────────────────────────────────────
    # Run pose inference on a RGB image and return the detection result
    # ─────────────────────────────────────────────────────────────────────────
    def inference_pose_landmarker(self, rgb_image):
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)

        timestamp_ms = int((time.perf_counter() - self.start_time) * 1000)
        if timestamp_ms <= self._last_timestamp_ms:
            timestamp_ms = self._last_timestamp_ms + 1
        self._last_timestamp_ms = timestamp_ms

        with _INFERENCE_LOCK:
            result = self.landmarker.detect_for_video(mp_image, timestamp_ms)

        return result