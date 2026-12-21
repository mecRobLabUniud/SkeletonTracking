#!/usr/bin/env python3

"""
░█▀▀░█░█░█▀▀░█░░░█▀▀░▀█▀░█▀█░█▀█░░░░░▀█▀░█▀▄░█▀█░█▀▀░█░█░█▀▀░█▀▄
░▀▀█░█▀▄░█▀▀░█░░░█▀▀░░█░░█░█░█░█░░░░░░█░░█▀▄░█▀█░█░░░█▀▄░█▀▀░█▀▄
░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░░▀░░▀▀▀░▀░▀░▀▀▀░░▀░░▀░▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀░▀

skeleton_tracker.py - Real-time pose capture from an Intel RealSense: MediaPipe inference, depth projection and 3D smoothing.
"""

import cv2
import math
import numpy as np
import pyrealsense2 as rs
import threading
import logging
from utils.filters import Keypoints3DSmoother
from mediapipe_utils.pose_inference_mediapipe import MediapipeTracker

logging.getLogger('ultralytics').setLevel(logging.ERROR)
logging.getLogger('tensorrt').setLevel(logging.ERROR)


# ── Parameters ───────────────────────────────────────────────────────────────
conf_thr = 0.5
running = True


# ─────────────────────────────────────────────────────────────────────────────
# Real-time skeleton tracker running the camera and pose-inference threads
# ─────────────────────────────────────────────────────────────────────────────
class SkeletonTracker:
    # ─────────────────────────────────────────────────────────────────────────
    # Set up the camera pipeline, the pose tracker and the worker threads
    # ─────────────────────────────────────────────────────────────────────────
    def __init__(self, device, w_camera: int=848, h_camera: int=480, camera_rate: int=60, depth: bool=True):
        self.device = device
        self.color = None
        self.depth = None
        self.frame = None
        self.camera_thread = None
        self.model_thread = None
        self.started = []
        self.xyz = None
        self.conf_thr = conf_thr
        self.conf = None
        self.smoother = Keypoints3DSmoother(num_kpts=17, min_cutoff=0.01, beta=10.0)

        self.mutex = threading.Lock()
        self.cond = threading.Condition(self.mutex)
        self._stop_event = threading.Event()
        self._frame_seq = 0
        self.W = 0
        self.H = 0
        self.intr = None
        self.pipe = self.setup_camera_streaming(self.device, w_camera, h_camera, camera_rate, depth)
        self.mp = MediapipeTracker()
        self.camera_thread = threading.Thread(target=self.camera_streaming, args=(), daemon=True)
        

    # ── Destructor ───────────────────────────────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Shut down the tracker threads when the object is garbage collected
    # ─────────────────────────────────────────────────────────────────────────
    def __del__(self):
        try:
            self.shutdown()
        except:
            pass


    # ─── RealSense pipeline initialization ───────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Create and start the RealSense pipeline for the given device
    # ─────────────────────────────────────────────────────────────────────────
    def setup_camera_streaming(self, serial, w_camera, h_camera, camera_rate, depth):
        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(serial)
        if depth:
            cfg.enable_stream(rs.stream.depth, w_camera, h_camera, rs.format.z16, camera_rate)
        cfg.enable_stream(rs.stream.color, w_camera, h_camera, rs.format.bgr8, camera_rate)
        profile = pipe.start(cfg)
        depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        self.depth_intrinsics = depth_profile.get_intrinsics()
        self.color_intrinsics = color_profile.get_intrinsics()
        self.depth_to_color = depth_profile.get_extrinsics_to(color_profile)
        self.color_to_depth = color_profile.get_extrinsics_to(depth_profile)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.intr = self.color_intrinsicsy
        return pipe


    # ─── Start threads ───────────────────────────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Start the camera thread and the requested pose-inference thread
    # ─────────────────────────────────────────────────────────────────────────
    def start(self, model):
        if not "camera" in self.started:
            self.started.append("camera")
            self.camera_thread.start()

        if model in self.started:
            return
        self.started.append(model)
        self.model_thread = threading.Thread(target=self.skeleton_tracking, args=(model,), daemon=True)
        self.model_thread.start()
        return self
    

    # ─── RGB and depth streaming from the RealSense D435 ─────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Wait for frames and publish the latest raw color and depth frames
    # ─────────────────────────────────────────────────────────────────────────
    def camera_streaming(self):
        last_frame_number = -1
        while not self._stop_event.is_set() and self.started:
            try:
                fs = self.pipe.wait_for_frames(100)
            except RuntimeError:
                # Timeout or a transient frame drop: re-check the stop flag.
                continue
            if self._stop_event.is_set():
                break

            # Keep the raw depth map and map the handful of pose pixels to it
            # only when needed. rs.align would hold the Python GIL for several
            # milliseconds per camera per frame and starve the other cameras.
            depth = fs.get_depth_frame()
            color = fs.get_color_frame()

            if not depth or not color:
                continue

            frame_number = color.get_frame_number()
            if frame_number == last_frame_number:
                continue
            last_frame_number = frame_number

            W, H = color.get_width(), color.get_height()
            with self.cond:
                self.W = W
                self.H = H
                self.color = color
                self.depth = depth
                self._frame_seq += 1
                self.cond.notify_all()


    # ─── Skeleton tracking prediction ───────────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Project the pose landmarks to 3D and filter them with the smoother
    # ─────────────────────────────────────────────────────────────────────────
    def skeleton_tracking(self, model):
        last_seq = 0
        while not self._stop_event.is_set() and (model in self.started):
            # ── Wait for a frame we have not processed yet ──────────────────
            with self.cond:
                if (self.color is None or self.depth is None
                        or self._frame_seq == last_seq):
                    self.cond.wait(0.05)
                    continue
                color = self.color
                depth = self.depth
                W = self.W
                H = self.H
                last_seq = self._frame_seq

            color_img = np.asanyarray(color.get_data())
            rgb_img = cv2.cvtColor(color_img, cv2.COLOR_BGR2RGB)
            results = self.mp.inference_pose_landmarker(rgb_img)

            if results.pose_landmarks:
                person = results.pose_landmarks[0]
                depth_data = depth.get_data()
                depth_map = np.asanyarray(depth_data)
                depth_scale = self.depth_scale
                depth_intr = self.depth_intrinsics
                color_intr = self.color_intrinsics
                color_to_depth = self.color_to_depth
                depth_to_color = self.depth_to_color
                xyz = np.full((len(person), 3), np.nan, dtype=np.float32)
                conf = np.zeros((len(person)), dtype=np.float32)
                margin = 15
                max_dist = 5.0
                for k, landmark in enumerate(person):
                    u = landmark.x * W
                    v = landmark.y * H
                    if u < margin or u > (W - margin) or v < margin or v > (H - margin):
                        continue

                    # ── Map the color pixel onto the unaligned depth image ───
                    du, dv = rs.rs2_project_color_pixel_to_depth_pixel(
                        depth_data, depth_scale, 0.05, max_dist,
                        depth_intr, color_intr, color_to_depth, depth_to_color,
                        [float(u), float(v)])
                    if du < 0.0 or dv < 0.0 or du >= W or dv >= H:
                        continue

                    # ── Depth reading ────────────────────────────────────────
                    z = self._robust_depth_median(
                        depth_map, depth_scale, du, dv, R=6, max_dist=max_dist)

                    if not math.isfinite(z):
                        continue
                    X, Y, Z = rs.rs2_deproject_pixel_to_point(color_intr, [u, v], z)

                    xyz[k, 0] = X
                    xyz[k, 1] = Y
                    xyz[k, 2] = Z
                    conf[k] = landmark.visibility

                smoothed = self.smoother.update(xyz, conf, self.conf_thr)
                with self.cond:
                    self.xyz = smoothed
                    self.conf = conf

            # ── Annotate after the coordinates are published to cut the
            #    coordinate latency by the drawing time ──────────────────────
            annotated = self.mp.draw_landmarks_on_image(rgb_img, results)
            with self.cond:
                self.frame = annotated


    # ─── Robust depth reading around a pixel ─────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Vectorised median valid depth around a pixel from a raw depth map
    # ─────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _robust_depth_median(depth_map, depth_scale, u, v, R=6, max_dist=5.0):
        h, w = depth_map.shape[:2]
        uu, vv = int(round(u)), int(round(v))
        y0 = max(0, vv - R)
        y1 = min(h, vv + R + 1)
        x0 = max(0, uu - R)
        x1 = min(w, uu + R + 1)
        if y0 >= y1 or x0 >= x1:
            return float("nan")

        z = depth_map[y0:y1, x0:x1] * depth_scale
        z = z[(z > 0.05) & (z <= max_dist)]
        if z.size == 0:
            return float("nan")
        # Same (upper) median as sorted(zs)[len(zs) // 2], without sorting.
        mid = z.size // 2
        return float(np.partition(z, mid)[mid])


    # ─── Robust depth reading around a pixel ─────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Return the median valid depth around a pixel, filtering noise
    # ─────────────────────────────────────────────────────────────────────────
    def robust_depth_median(self, depth_frame, u, v, R=6, max_dist=5.0):
        depth_map = np.asanyarray(depth_frame.get_data())
        return self._robust_depth_median(
            depth_map, depth_frame.get_units(), u, v, R=R, max_dist=max_dist)


    # ── Get methods ──────────────────────────────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Grab the next color frame from the camera
    # ─────────────────────────────────────────────────────────────────────────
    def get_color_frame(self):
        color = None
        while color is None:
            fs = self.pipe.wait_for_frames()
            color = fs.get_color_frame()

        color = np.asanyarray(color.get_data()) 
        return color
    
    # ─────────────────────────────────────────────────────────────────────────
    # Return the serial number of the connected device
    # ─────────────────────────────────────────────────────────────────────────
    def get_serial_number(self):
        return self.device

    # ─────────────────────────────────────────────────────────────────────────
    # Return the color camera intrinsic matrix and distortion coefficients
    # ─────────────────────────────────────────────────────────────────────────
    def get_intrinsics(self):
        color_stream = self.pipe.get_active_profile().get_stream(rs.stream.color)
        intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
        mtx = np.array([
            [intrinsics.fx, 0,             intrinsics.ppx],
            [0,              intrinsics.fy, intrinsics.ppy],
            [0,              0,             1]
        ], dtype=np.float64)
        dist = np.array(intrinsics.coeffs, dtype=np.float64) 
        return mtx, dist


    # ── Read methods ─────────────────────────────────────────────────────────
    # ─────────────────────────────────────────────────────────────────────────
    # Return the latest annotated frame, or None before the first update
    # ─────────────────────────────────────────────────────────────────────────
    def read_frame(self):
        # The producer replaces self.frame with a new array every update and
        # never mutates an already published one, so returning the reference
        # is safe and avoids a multi-megabyte copy at 60 Hz.
        with self.mutex:
            return self.frame
    
    # ─────────────────────────────────────────────────────────────────────────
    # Return the latest 3D keypoints and confidences, or None if unavailable
    # ─────────────────────────────────────────────────────────────────────────
    def read_coords(self):
        with self.mutex:
            xyz = self.xyz
            conf = self.conf
        return xyz, conf

    # ─────────────────────────────────────────────────────────────────────────
    # Stop and join the camera and pose-inference threads
    # ─────────────────────────────────────────────────────────────────────────
    def shutdown(self):
        self.started = []
        self._stop_event.set()
        with self.cond:
            self.cond.notify_all()
        if self.camera_thread is not None and self.camera_thread.is_alive():
            self.camera_thread.join(timeout=1.0)
        if self.model_thread is not None and self.model_thread.is_alive():
            self.model_thread.join(timeout=1.0)
        try:
            self.pipe.stop()
        except Exception:
            pass