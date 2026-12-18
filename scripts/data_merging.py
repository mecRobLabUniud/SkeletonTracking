#!/usr/bin/env python3

"""
░█▀▄░█▀█░▀█▀░█▀█░░░░░█▄█░█▀▀░█▀▄░█▀▀░▀█▀░█▀█░█▀▀
░█░█░█▀█░░█░░█▀█░░░░░█░█░█▀▀░█▀▄░█░█░░█░░█░█░█░█
░▀▀░░▀░▀░░▀░░▀░▀░▀▀▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀░▀░▀▀▀

data_merging.py - Fuses the per-camera skeletons into one merged skeleton, aligning the cameras, filtering every marker and keeping the bone lengths constant.
"""

import os
import sys
import numpy as np
from utils.data_transmitter import DataTransmitter
import math
from utils.decorators import set_rate
from utils.skeleton_processing import (
    BoneLengthStabilizer,
    KalmanFusion,
    RigidAligner,
    SkeletonSmoother,
    fuse_skeletons,
    reshape_skeleton,
)


# ── Parameters ───────────────────────────────────────────────────────────────
running = True
n_devices = 0
skel_len = 0
aligner = None
smoother = None
stabilizer = None
fusion_method = "robust"
kalman_fusion = None
cnt = 0

# ─────────────────────────────────────────────────────────────────────────────
# Compatibility alias: the compact skeleton layout moved to the processing
# module so the raw stream and the merged stream share the same topology.
# ─────────────────────────────────────────────────────────────────────────────
def reshape_structure(skeleton):
    return reshape_skeleton(skeleton)


# ─────────────────────────────────────────────────────────────────────────────
# Receive one frame per camera, align the cameras to a common frame, fuse the
# markers, smooth them temporally and keep the bone lengths constant
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(30)
def merging(dtrs, dts):
    skeletons = []
    confidences = []
    for dtr in dtrs:
        data = dtr.receive_data()
        if not data or data[0] is None or len(data) < 2:
            skeletons.append(None)
            confidences.append(None)
        else:
            skeletons.append(np.asarray(data[0], dtype=float))
            confidences.append(np.asarray(data[1], dtype=float))

    # ── Register every camera in the reference camera's frame ───────────────
    aligner.update(skeletons, confidences)
    skeletons = aligner.apply(skeletons)

    # ── Fuse the per-camera measurements ─────────────────────────────────────
    if fusion_method == "kalman":
        fused, fused_confidence = kalman_fusion.fuse(
            skeletons, confidences, timestamp=None)
    elif fusion_method == "robust":
        fused, fused_confidence = fuse_skeletons(skeletons, confidences)

    # ── Temporal smoothing and rigid bone-length projection ─────────────────
    stabilizer.observe(fused, fused_confidence)
    smoothed = smoother.update(fused, fused_confidence)
    stabilized = stabilizer.stabilize(smoothed, fused_confidence)

    # ── Express the skeleton in the robot base frame ────────────────────────
    # stabilized = stabilized - np.asarray(robot_base_offset, dtype=float)

    reshaped_skeleton = reshape_skeleton(stabilized)
    merged_confidence = np.ones(len(reshaped_skeleton)).astype(np.float32)

    # global cnt
    # reshaped_skeleton = np.full_like(reshaped_skeleton, np.nan, dtype=np.float32)
    # reshaped_skeleton[1] = [0.6, 0.6+math.cos(cnt)*0.2, 0.3]
    # reshaped_skeleton[3] = [0.6, 0.6+math.cos(cnt)*0.2, 0.4]
    # # reshaped_skeleton[1] = [0.6, 0.55, 0.3]
    # # reshaped_skeleton[3] = [0.6, 0.55, 0.4]
    # cnt += 0.02

    dts.send_data(reshaped_skeleton, merged_confidence)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: parse the camera count, set up the transmitters and run the
# merging loop
# ─────────────────────────────────────────────────────────────────────────────
def main():
    global n_devices, skel_len, aligner, smoother, stabilizer
    global fusion_method, kalman_fusion
    arg1 = sys.argv[1] if len(sys.argv) > 1 else None
    if arg1 is None:
        raise ValueError("No argument provided. Enter the number of cameras")   
    else:
        try:
            n_devices = int(arg1)
        except:
            raise ValueError(f"Wrong argument: {arg1}")
        
    dtrs = [DataTransmitter("receiver", n, "SINGLE_CAMERA") for n in range(n_devices)]
    dts = DataTransmitter("sender", 10, "MERGED")
    print("Merging started correctly\n")

    skeleton, _ = dtrs[0].receive_data()
    while skeleton is None or len(skeleton) == 0:
        skeleton, _ = dtrs[0].receive_data()
    skel_len = len(skeleton)
    aligner = RigidAligner(n_devices)
    smoother = SkeletonSmoother(skel_len)
    stabilizer = BoneLengthStabilizer(skel_len)

    # ── Fusion backend: robust median/weighted mean (default) or the legacy
    # ── KalmanFilter6D alternative. Select with SKELETON_FUSION=kalman.
    fusion_method = os.environ.get("SKELETON_FUSION", "robust").strip().lower()
    if fusion_method not in ("robust", "kalman"):
        print(f"Unknown SKELETON_FUSION='{fusion_method}', using 'robust'")
        fusion_method = "robust"
    kalman_fusion = KalmanFusion(skel_len) if fusion_method == "kalman" else None
    print(f"Skeleton fusion method: {fusion_method}\n", flush=True)

    # ── Main loop ────────────────────────────────────────────────────────────
    while running:
        merging(dtrs, dts)

    for dtr in dtrs:
        dtr.shutdown()
    dts.shutdown()
        

if __name__ == "__main__":
    main()
