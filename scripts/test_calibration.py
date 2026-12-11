#!/usr/bin/env python3

"""
░█▀▄░█▀█░▀█▀░█▀█░░░░░█▄█░█▀▀░█▀▄░█▀▀░▀█▀░█▀█░█▀▀
░█░█░█▀█░░█░░█▀█░░░░░█░█░█▀▀░█▀▄░█░█░░█░░█░█░█░█
░▀▀░░▀░▀░░▀░░▀▀▀░▀▀▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀░▀░▀▀▀

test_calibration.py - Spawn a 3-axis reference frame over the main reference
system (marker 34 frame) acquired during calibration and publish it on the
MERGED topic so the web_interface can display it.

Each calibrated camera pose (camera->marker, saved as
scripts/data/calibration/pose_<serial>.txt) is expressed in the marker frame;
an X/Y/Z axis triad is spawned at every camera origin, oriented by the
calibrated rotation. If no calibration files are found, a single identity
reference frame is spawned at the origin.
"""

import glob
import os
import signal
import sys
import numpy as np
from utils.data_transmitter import DataTransmitter
from utils.decorators import set_rate


# ── Parameters ───────────────────────────────────────────────────────────────
running = True
AXIS_LENGTH = 0.25  # meters, length of each axis of the spawned frame
CALIBRATION_GLOB = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "data", "calibration", "pose_*.txt",
)


# ─────────────────────────────────────────────────────────────────────────────
# Load the calibration reference system(s)
# ─────────────────────────────────────────────────────────────────────────────
def load_reference_poses():
    """Return the list of 4x4 camera->marker transforms saved by calibration."""
    poses = []
    for path in sorted(glob.glob(CALIBRATION_GLOB)):
        try:
            T = np.loadtxt(path, dtype=np.float64)
            if T.shape == (4, 4):
                poses.append(T)
        except Exception as e:
            print(f"[test_calibration] could not load {path}: {e}")
    if not poses:
        print("[test_calibration] no calibration files found; "
              "spawning identity reference frame at the origin.")
        poses.append(np.eye(4, dtype=np.float64))
    return poses


# ─────────────────────────────────────────────────────────────────────────────
# Build the reference frame(s): one 3-axis triad per calibrated pose,
# expressed in the main (marker-34) reference system.
# ─────────────────────────────────────────────────────────────────────────────
def build_reference_frame(poses):
    """Return (frame, confidence, axes).

    frame        : (N, 3) NaN array — no real skeleton is streamed in test mode.
    confidence   : ones per point.
    axes         : list of gizmos; each gizmo is
                   [origin, x_tip, y_tip, z_tip] with each point a [x, y, z]
                   list, expressed in the main reference frame.
    """
    axes = []
    for T in poses:
        origin = T[:3, 3]
        rotation = T[:3, :3]
        tips = [origin + AXIS_LENGTH * rotation[:, i] for i in range(3)]
        axes.append([origin.tolist()] + [tip.tolist() for tip in tips])

    axes = np.asarray(axes, dtype=np.float32)
    frame = np.full((len(axes) * 4, 3), np.nan, dtype=np.float32)
    confidence = np.ones(frame.shape[0], dtype=np.float32)
    return frame, confidence, axes


# ─────────────────────────────────────────────────────────────────────────────
# Publish the reference frame on the MERGED topic
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def spawn_reference_frame(dts, frame, confidence, axes):
    dts.send_data(frame, confidence, axes)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: parse the camera count, load the calibration reference system(s)
# and run the publishing loop
# ─────────────────────────────────────────────────────────────────────────────
def main():
    arg1 = sys.argv[1] if len(sys.argv) > 1 else None
    if arg1 is None:
        raise ValueError("No argument provided. Enter the number of cameras")
    try:
        int(arg1)
    except Exception:
        raise ValueError(f"Wrong argument: {arg1}")

    poses = load_reference_poses()
    frame, confidence, axes = build_reference_frame(poses)
    print(f"Spawning {len(axes)} reference frame(s) over the calibration reference system\n")

    dts = DataTransmitter("sender", 10, "MERGED")
    print("Calibration test started correctly\n")

    # ─────────────────────────────────────────────────────────────────────────
    # Stop the publishing loop on a termination signal
    # ─────────────────────────────────────────────────────────────────────────
    def signal_handler(sig, frame_):
        global running
        running = False
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ── Main loop ────────────────────────────────────────────────────────────
    while running:
        spawn_reference_frame(dts, frame, confidence, axes)

    dts.shutdown()


if __name__ == "__main__":
    main()
