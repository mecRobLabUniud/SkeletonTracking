#!/usr/bin/env python3

"""
░█▀▄░█▀█░▀█▀░█▀█░░░░░█▀▄░█▀▀░█▀▀░█▀█░█▀▄░█▀▄░▀█▀░█▀█░█▀▀
░█░█░█▀█░░█░░█▀█░░░░░█▀▄░█▀▀░█░░░█░█░█▀▄░█░█░░█░░█░█░█░█
░▀▀░░▀░▀░░▀░░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀▀░░▀▀▀░▀░▀░▀▀▀

data_recording.py - Records the skeleton stream and the camera video on disk so that they can be replayed during tests.
"""

import sys
import time
import numpy as np
import cv2
import os
import json
import signal
from utils.data_transmitter import DataTransmitter
from utils.video_recorder import VideoRecorder
from utils.decorators import set_rate


# ── Parameters ───────────────────────────────────────────────────────────────
running = True

stream_cnt = 0
n_devices = 0
reset = False
rec_timer = 120.0  # seconds
script_dir = os.path.dirname(os.path.abspath(__file__))
data_dir = os.path.join(script_dir, "..", "data")
os.makedirs(data_dir, exist_ok=True)
t0 = time.time()


# ─────────────────────────────────────────────────────────────────────────────
# Append the newest skeleton message and video frame of every camera to disk.
# The sampler runs on a fixed 60 Hz clock: if a camera has not produced a new
# sample yet (3 cameras are slower than 2), its last one is repeated so the
# recording keeps a true 60 Hz timeline. Polling instead of blocking keeps all
# cameras on the same row.
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def record_sample(dtrs, skeleton_data_writers, color_writers, last_packed):
    for n, (dtr, skeleton_data_writer, color_writer) in enumerate(
            zip(dtrs, skeleton_data_writers, color_writers)):
        if dtr.socket.poll(0):
            last_packed[n] = dtr.receive_packed_msg()

        skeleton_data_writer.write(f"{time.time()-t0}; {last_packed[n]}\n")

        raw_frame = dtr.receive_raw_frames()
        color_writer.write(raw_frame, copy=False)


# ─────────────────────────────────────────────────────────────────────────────
# Record every camera at 60 Hz until the recording is stopped
# ─────────────────────────────────────────────────────────────────────────────
def record_data(dtrs, skeleton_data_writers, color_writers):
    last_packed = [None] * len(dtrs)

    t_timer = time.time()
    while time.time() - t_timer < 4.0:
        pass
    print("Recording started")

    # ── Wait for the first pose of every camera, but keep checking `running`
    # ── so Ctrl+C can still stop the recorder and finalize the video files
    while running and any(packed is None for packed in last_packed):
        for n, dtr in enumerate(dtrs):
            if last_packed[n] is None and dtr.socket.poll(50):
                last_packed[n] = dtr.receive_packed_msg()
    # Keep the skeleton files open and buffered instead of reopening them on
    # every 60 Hz sample.
    skeleton_files = [open(path, "w", buffering=1 << 20)
                      for path in skeleton_data_writers]

    t_timer = time.time()
    try:
        while running and time.time() - t_timer < rec_timer:
            record_sample(dtrs, skeleton_files, color_writers, last_packed)
        print("Recording completed")
    finally:
        for file in skeleton_files:
            file.flush()
            file.close()


# ─────────────────────────────────────────────────────────────────────────────
# Replay recorded skeleton messages and video frames to the sockets
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def stream_data(dtss, skeleton_data_readers, color_readers):
    global stream_cnt, reset
    for dts, skeleton_data_reader, color_reader in zip(dtss, skeleton_data_readers, color_readers):
        skeleton_data_packed = skeleton_data_reader.readline()
        if not skeleton_data_packed:
            reset = True
            return
        skeleton_data_packed = skeleton_data_packed.rstrip("\n")
        _, _, skeleton_packed, confidence_packed = skeleton_data_packed.split("; ", 3)
        skeleton = np.array(json.loads(skeleton_packed))
        confidence = np.array(json.loads(confidence_packed))
        dts.send_data(skeleton, confidence)

        ret, frame = color_reader.read()
        if ret:
            dts.send_frames(frame)
    stream_cnt += 1


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: parse the arguments and run the recording or streaming mode
# ─────────────────────────────────────────────────────────────────────────────
def main():
    global n_devices, stream_cnt, reset
    
    arg1 = sys.argv[1] if len(sys.argv) > 1 else None
    arg2 = sys.argv[2] if len(sys.argv) > 2 else None
    arg3 = sys.argv[3] if len(sys.argv) > 3 else None

    # ── Clear shutdown logic ────────────────────────────────────────────────
    def signal_handler(sig, frame):
        global running
        running = False
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ── Detect the next free test index ─────────────────────────────────────
    try:
        skeleton_data_dir = os.path.join(data_dir, "skeleton_data")
        media_dir = os.path.join(data_dir, "media")
        n_test_skeleton_data = max([int(directory[4:]) for directory in list(os.walk(skeleton_data_dir))[0][1]]) if not list(os.walk(skeleton_data_dir))[0][1] == [] else 0
        n_test_media = max([int(directory[4:]) for directory in list(os.walk(media_dir))[0][1]]) if not list(os.walk(media_dir))[0][1] == [] else 0
        n_test = max(n_test_skeleton_data, n_test_media)
    except:
        skeleton_data_dir = os.path.join(data_dir, "skeleton_data")
        n_test = max([int(directory[4:]) for directory in list(os.walk(skeleton_data_dir))[0][1]]) if not list(os.walk(skeleton_data_dir))[0][1] == [] else 0

    if arg1 is None:
        raise ValueError("No argument provided. Enter the number of cameras")   
    else:
        try:
            n_devices = int(arg1)  
        except:
            raise ValueError(f"Wrong argument: {arg1}")

    if arg2 is None:
        raise ValueError("No argument provided. Use --record or --stream.")

    if arg2 in ["--record", "-r"]:
        skeleton_data_test_dir = os.path.join(skeleton_data_dir, f"test{n_test+1}")
        media_test_dir = os.path.join(media_dir, f"test{n_test+1}")
        os.makedirs(skeleton_data_test_dir, exist_ok=True)  
        os.makedirs(media_test_dir, exist_ok=True)  

        dtrs = [DataTransmitter("receiver", n, "SINGLE_CAMERA") for n in range(n_devices)]
        skeleton_data_writers = [os.path.join(skeleton_data_test_dir, f"skeleton_{n}.txt") for n in range(int(n_devices))]
        color_writers = [VideoRecorder(os.path.join(media_test_dir, f"color_{n}.avi"), "XVID", 60, (848, 480), is_color=True) for n in range(n_devices)]
        print("Recording mode enabled. Press Ctrl+C to stop.")
        record_data(dtrs, skeleton_data_writers, color_writers)

        for dtr, color_writer in zip(dtrs, color_writers):
            dtr.shutdown()
            color_writer.release()

    elif arg2 in ["--stream", "-s"]:
        if arg3 is None:
            raise ValueError("No argument provided. Enter the number of test to stream")   
        else:
            try:
                n_test = int(arg3)  
            except:
                raise ValueError(f"Wrong argument: {arg3}")

        skeleton_data_test_dir = os.path.join(skeleton_data_dir, f"test{n_test}")
        media_test_dir = os.path.join(media_dir, f"test{n_test}")

        dtss = [DataTransmitter("sender", n, "SINGLE_CAMERA") for n in range(n_devices)]
        skeleton_data_readers = [open(os.path.join(skeleton_data_test_dir, f"skeleton_{n}.txt"), "r")
                                 for n in range(int(n_devices))]
        color_paths = [os.path.join(media_test_dir, f"color_{n}.avi") for n in range(n_devices)]
        color_readers = [cv2.VideoCapture(path) for path in color_paths]
        print("Streaming mode enabled. Press Ctrl+C to stop.")
        try:
            while running:
                stream_data(dtss, skeleton_data_readers, color_readers)
                if reset:
                    reset = False
                    for reader in skeleton_data_readers:
                        reader.seek(0)
                    for capture in color_readers:
                        capture.release()
                    color_readers = [cv2.VideoCapture(path) for path in color_paths]
                    stream_cnt = 0
        finally:
            for dts in dtss:
                dts.shutdown()
            for reader in skeleton_data_readers:
                reader.close()
            for capture in color_readers:
                capture.release()

    else:
        raise ValueError(f"Unknown argument: {arg2}")


if __name__ == "__main__":
    main()
