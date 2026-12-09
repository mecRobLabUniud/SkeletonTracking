#!/usr/bin/env python3

"""
░█▀▄░█▀█░▀█▀░█▀█░░░░░█▄█░█▀▀░█▀▄░█▀▀░▀█▀░█▀█░█▀▀
░█░█░█▀█░░█░░█▀█░░░░░█░█░█▀▀░█▀▄░█░█░░█░░█░█░█░█
░▀▀░░▀░▀░░▀░░▀▀▀░▀▀▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀░▀░▀▀▀

stream_raw_skeletons.py - Receives raw skeletons from each camera
(SINGLE_CAMERA topics published by camera_stream.py) and republishes each
one on its own RAW_SKELETON topic so web_interface can display them
separately, without going through the merging step.
"""

import sys
import signal
import numpy as np
from utils.data_transmitter import DataTransmitter
from utils.decorators import set_rate


# ── Parameters ───────────────────────────────────────────────────────────────
running = True


# ─────────────────────────────────────────────────────────────────────────────
# Forward one camera's skeleton to its own output topic
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def forward_camera(dtr, dts_out):
    data = dtr.receive_data()
    if not data or len(data) < 2:
        return
    skeleton, confidence = data[0], data[1]
    if skeleton is None or confidence is None:
        return
    sk_arr = np.asarray(skeleton, dtype=np.float32)
    conf_arr = np.asarray(confidence, dtype=np.float32)
    dts_out.send_data(sk_arr, conf_arr)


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

    # Receivers: raw skeletons coming from camera_stream.py
    dtrs = [DataTransmitter("receiver", n, "SINGLE_CAMERA") for n in range(n_devices)]
    # Senders: one per camera, each on its own RAW_SKELETON topic.
    # Use base port 7000 to avoid clashing with camera_stream.py's 6000+n.
    dts_outs = [DataTransmitter("sender", n, "RAW_SKELETON", port=7000) for n in range(n_devices)]

    print("Raw skeleton streamer started correctly\n")

    def signal_handler(sig, frame):
        global running
        running = False
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ── Main loop ────────────────────────────────────────────────────────────
    while running:
        for n in range(n_devices):
            forward_camera(dtrs[n], dts_outs[n])

    for dtr in dtrs:
        dtr.shutdown()
    for dts in dts_outs:
        dts.shutdown()


if __name__ == "__main__":
    main()
