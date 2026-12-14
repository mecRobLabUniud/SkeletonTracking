#!/usr/bin/env python3

"""
░█▀▀░█▀█░█▄█░█▀▀░█▀▄░█▀█░░░░░█▀▀░▀█▀░█▀▄░█▀▀░█▀█░█▄█
░█░░░█▀█░█░█░█▀▀░█▀▄░█▀█░░░░░▀▀█░░█░░█▀▄░█▀▀░█▀█░█░█
░▀▀▀░▀░▀░▀░▀░▀▀▀░▀░▀░▀░▀░▀▀▀░▀▀▀░░▀░░▀░▀░▀▀▀░▀░▀░▀░▀

camera_stream.py - Streaming client: tracks the skeleton on every RealSense, applies the calibration and publishes the frames and skeletons to the other processes.
"""

import signal
import os
import numpy as np
import logging
import pyrealsense2 as rs
from utils.skeleton_tracker import SkeletonTracker
from utils.data_transmitter import DataTransmitter
from utils.decorators import set_rate

import time

logging.getLogger('ultralytics').setLevel(logging.ERROR)
logging.getLogger('tensorrt').setLevel(logging.ERROR)


# ── Parameters ───────────────────────────────────────────────────────────────
running = True
script_dir = os.path.dirname(os.path.abspath(__file__))


# ─────────────────────────────────────────────────────────────────────────────
# Load a 4x4 rotation matrix from a text file
# ─────────────────────────────────────────────────────────────────────────────
def load_rotation_matrix(path_txt):
    T = np.loadtxt(path_txt, dtype=np.float64)
    assert T.shape == (4, 4)
    return T


# ─────────────────────────────────────────────────────────────────────────────
# Apply a homogeneous transform to an array of 3D points
# ─────────────────────────────────────────────────────────────────────────────
def transform_points(T, pts_skeleton):
    pts_h = np.concatenate([pts_skeleton, np.ones((pts_skeleton.shape[0], 1))], axis=1)
    return (T @ pts_h.T).T[:, :3]


# ─────────────────────────────────────────────────────────────────────────────
# Read one frame per camera and stream the transformed skeleton and frames
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def tracking(dtss, trackers, rotation_matrices):    
    for n, (dts, tracker, rotation_matrix) in enumerate(zip(dtss, trackers, rotation_matrices)):
        t0 = time.time()
        frame = tracker.read_frame()

        t1 = time.time()
        print(f"Camera {n}: Frame read in {t1-t0:.3f} seconds")
        skeleton, confidence = tracker.read_coords()  

        t2 = time.time() 
        print(f"Camera {n}: Coords read in {t2-t1:.3f} seconds")

        # ── Write frame into shared memory ──────────────────────────────────
        if not frame is None:
            dts.send_frames(frame)

            t3 = time.time() 
            print(f"Camera {n}: Sends frames in {t3-t2:.3f} seconds")
        
        # ── Write skeleton data into the socket ─────────────────────────────
        if not skeleton is None and not confidence is None:
            skeleton = transform_points(rotation_matrix, skeleton.astype(np.float64)).astype(np.float32)
            confidence = confidence.astype(np.float32)

            dts.send_data(skeleton, confidence)

            if not frame is None:
                t4 = time.time() 
                print(f"Camera {n}: Sends data in {t4-t3:.3f} seconds")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: set up the transmitters and trackers and run the tracking loop
# ─────────────────────────────────────────────────────────────────────────────
def main():
    ctx = rs.context()
    devices = ctx.devices
    dtss = []
    trackers = []
    rotation_matrices = []
    for n, device in enumerate(devices):
        # ── Sender initialization ───────────────────────────────────────────
        dts = DataTransmitter("sender", n, "SINGLE_CAMERA")
        dtss.append(dts)

        # ── Create trackers ─────────────────────────────────────────────────
        tracker = SkeletonTracker(device.get_info(rs.camera_info.serial_number))
        tracker.start("pose")
        trackers.append(tracker)

        serial = tracker.get_serial_number()
        rotation_matrix = load_rotation_matrix(os.path.join(script_dir, f"../data/calibration/pose_{serial}.txt"))
        rotation_matrices.append(rotation_matrix)

        print(f"Device {n} initialized: {device.get_info(rs.camera_info.name)} (SN: {device.get_info(rs.camera_info.serial_number)})")
    print("Streaming started")

    # ── Clear shutdown logic ────────────────────────────────────────────────
    def signal_handler(sig, frame):
        global running
        running = False
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ── Main loop ───────────────────────────────────────────────────────────
    while running:
        tracking(dtss, trackers, rotation_matrices)

    for (dts, tracker) in zip(dtss, trackers):
        dts.shutdown()
        tracker.shutdown()
    

if __name__ == "__main__":
    main()
