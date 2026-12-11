#!/usr/bin/env python3

"""
░█▀▄░█▀█░▀█▀░█▀█░░░░░█▄█░█▀▀░█▀▄░█▀▀░▀█▀░█▀█░█▀▀
░█░█░█▀█░░█░░█▀█░░░░░█░█░█▀▀░█▀▄░█░█░░█░░█░█░█░█
░▀▀░░▀░▀░░▀░░▀░▀░▀▀▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀░▀░▀▀▀

stream_raw_skeletons.py - Receives the calibrated skeleton of every camera
(SINGLE_CAMERA topics published by camera_stream.py), aligns the cameras to a
common frame, smooths and stabilises each skeleton and republishes them on
their own RAW_SKELETON topic in the same 21-point layout used by the merged
skeleton, so the web interface can show both cameras side by side.
"""

import sys
import signal
import numpy as np
from utils.data_transmitter import DataTransmitter
from utils.decorators import set_rate
from utils.skeleton_processing import (
    BoneLengthStabilizer,
    RigidAligner,
    SkeletonSmoother,
    reshape_skeleton,
)


# ── Parameters ───────────────────────────────────────────────────────────────
running = True


# ─────────────────────────────────────────────────────────────────────────────
# Receive one frame from every camera, align, smooth and publish each skeleton
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def forward_frame(dtrs, dts_outs, aligner, smoothers, stabilizer):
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

    # ── Align every camera in the reference camera's frame ──────────────────
    aligner.update(skeletons, confidences)
    skeletons = aligner.apply(skeletons)

    for n, (skeleton, confidence) in enumerate(zip(skeletons, confidences)):
        if skeleton is None or not np.isfinite(skeleton).any():
            out = np.full((21, 3), np.nan)
            out_confidence = np.zeros(21)
        else:
            smoothed = smoothers[n].update(skeleton, confidence)
            stabilized = stabilizer.stabilize(smoothed, confidence)
            stabilizer.model.observe(smoothed, confidence)
            out = reshape_skeleton(stabilized)
            out_confidence = np.ones(len(out))
        dts_outs[n].send_data(out, out_confidence)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: one receiver + one sender per camera
# ─────────────────────────────────────────────────────────────────────────────
def main():
    global running
    arg1 = sys.argv[1] if len(sys.argv) > 1 else None
    if arg1 is None:
        raise ValueError("No argument provided. Enter the number of cameras")
    try:
        n_devices = int(arg1)
    except Exception:
        raise ValueError(f"Wrong argument: {arg1}")

    dtrs = [DataTransmitter("receiver", n, "SINGLE_CAMERA") for n in range(n_devices)]
    dts_outs = [DataTransmitter("sender", n, "RAW_SKELETON", port=7000) for n in range(n_devices)]

    aligner = RigidAligner(n_devices)
    smoothers = [SkeletonSmoother() for _ in range(n_devices)]
    stabilizer = BoneLengthStabilizer()

    print("Raw skeleton streamer started correctly\n")

    # ─────────────────────────────────────────────────────────────────────────
    # Stop the streaming loop on a termination signal
    # ─────────────────────────────────────────────────────────────────────────
    def signal_handler(sig, frame):
        global running
        running = False
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ── Main loop ────────────────────────────────────────────────────────────
    while running:
        forward_frame(dtrs, dts_outs, aligner, smoothers, stabilizer)

    for dtr in dtrs:
        dtr.shutdown()
    for dts in dts_outs:
        dts.shutdown()


if __name__ == "__main__":
    main()
