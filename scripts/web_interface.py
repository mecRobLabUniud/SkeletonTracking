#!/usr/bin/env python3

"""
░█░█░█▀▀░█▀▄░░░░░▀█▀░█▀█░▀█▀░█▀▀░█▀▄░█▀▀░█▀█░█▀▀░█▀▀
░█▄█░█▀▀░█▀▄░░░░░░█░░█░█░░█░░█▀▀░█▀▄░█▀▀░█▀█░█░░░█▀▀
░▀░▀░▀▀▀░▀▀░░▀▀▀░▀▀▀░▀░▀░░▀░░▀▀▀░▀░▀░▀░░░▀░▀░▀▀▀░▀▀▀

web_interface.py - Flask/SocketIO dashboard that live-plots the merged skeleton, the robot state and the camera frames.
"""

import socket
import webbrowser
import threading
import time
import os
import signal
import numpy as np
import sys
from flask import Flask, render_template
from flask_socketio import SocketIO
from utils.data_transmitter import DataTransmitter
from utils.decorators import set_rate


# ── Parameters ───────────────────────────────────────────────────────────────
WEB_PORT = int(os.environ.get("WEB_PORT", 5000))

app = Flask(__name__, 
            template_folder='flask_utils', 
            static_folder='flask_utils', 
            static_url_path='')
socketio = SocketIO(app, cors_allowed_origins="*", ping_interval=5,
                    ping_timeout=5)
dtrs = None
dtrs_raw = None
use_robot = False
raw_mode = False          # True when running --stream-raw: no merged skeleton expected
calibration_poses = None   # dict serial -> 4x4 list, loaded from data/calibration/


# ─────────────────────────────────────────────────────────────────────────────
# Load saved calibration poses (camera->marker transforms)
# ─────────────────────────────────────────────────────────────────────────────
def load_calibration_poses():
    """Return {serial: 4x4 matrix (list of lists)} from data/calibration/."""
    import glob
    script_dir = os.path.dirname(os.path.abspath(__file__))
    cal_dir = os.path.join(script_dir, "data", "calibration")
    poses = {}
    for path in sorted(glob.glob(os.path.join(cal_dir, "pose_*.txt"))):
        serial = os.path.basename(path).replace("pose_", "").replace(".txt", "")
        try:
            T = np.loadtxt(path, dtype=np.float64)
            if T.shape == (4, 4):
                poses[serial] = T.tolist()
        except Exception as e:
            print(f"[web] could not load calibration {path}: {e}")
    print(f"[web] Loaded {len(poses)} calibration pose(s)")
    return poses


# ─────────────────────────────────────────────────────────────────────────────
# Receive the current RULA score and emit it to the browser
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def send_rula_score():
    try:
        score = dtrs[n_devices+1].receive_rula_score()
        socketio.emit("update_rula", score)
        
    except Exception as e:
        print(f"RULA thread error: {e}")

# ─────────────────────────────────────────────────────────────────────────────
# Run the RULA emission loop continuously
# ─────────────────────────────────────────────────────────────────────────────
def rula_thread():
    while True:
        if not raw_mode:
            send_rula_score()
        else:
            time.sleep(1)


# ─────────────────────────────────────────────────────────────────────────────
# Receive the merged skeleton, transform it for plotting and emit it
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def send_data():
    try:
        # ── Merged skeleton (only when data_merging.py is running) ──────────
        x = y = z = []
        raw_skeletons = []
        axes = None
        if not raw_mode:
            # Conflate sockets keep only the newest message, so receive_data()
            # is called once and all arrays (skeleton + optional reference axes)
            # are decoded from that same message.
            received = dtrs[n_devices].receive_data()
            merged_skeleton = received[0]
            axes = received[2] if len(received) > 2 else None

            x = [pnt[0] if not np.isnan(pnt[0]) else None for pnt in merged_skeleton]
            y = [pnt[1] if not np.isnan(pnt[1]) else None for pnt in merged_skeleton]
            z = [pnt[2] if not np.isnan(pnt[2]) else None for pnt in merged_skeleton]
        else:
            # ── Receive each camera's raw skeleton separately ───────────────────
            for n in range(n_devices):
                try:
                    raw = dtrs_raw[n].receive_data()
                except Exception as e:
                    print(f"Raw skeleton {n} receive error: {e}", flush=True)
                    raw_skeletons.append(None)
                    continue
                try:
                    if not isinstance(raw, list) or len(raw) < 1:
                        print(f"Raw skeleton {n}: unexpected data type {type(raw)}")
                        raw_skeletons.append(None)
                        continue
                    if raw[0] is None:
                        raw_skeletons.append(None)
                        continue
                    sk = []
                    for pnt in raw[0]:
                        if pnt is None or len(pnt) < 3:
                            sk.append([None, None, None])
                        else:
                            sk.append([
                                float(pnt[i]) if np.isfinite(pnt[i]) else None
                                for i in range(3)
                            ])
                    conf = raw[1] if len(raw) > 1 and raw[1] is not None else [1.0] * len(sk)
                    raw_skeletons.append({"x": [p[0] for p in sk], "y": [p[1] for p in sk], "z": [p[2] for p in sk], "confidence": conf})
                except Exception as e:
                    print(f"Raw skeleton {n} parse error: {e}")
                    raw_skeletons.append(None)

        if use_robot:
            # Read one complete message per topic. Conflate sockets keep only
            # the newest sample, so calling receive_data() again for every field
            # mixed values from different control steps.
            robot_data = dtrs[n_devices+2].receive_data()
            robot_p = robot_data[0]
            caps_radius = robot_data[1]
            robot_q = robot_data[2]

            x_robot = [pnt[0] if not np.isnan(pnt[0]) else None for pnt in robot_p]
            y_robot = [pnt[1] if not np.isnan(pnt[1]) else None for pnt in robot_p]
            z_robot = [pnt[2] if not np.isnan(pnt[2]) else None for pnt in robot_p]
            q_robot = [q if not np.isnan(q) else None for q in robot_q]
            radius = [radius if not np.isnan(radius) else None for radius in caps_radius]

            traj_data = dtrs[n_devices+3].receive_data()
            p_real = traj_data[0]
            p_r = traj_data[1]
            status = str(traj_data[2])

            msg = {"x": x, "y": y, "z": z, "axes": axes, "calibration": calibration_poses, "raw_skeletons": raw_skeletons,
             "x_robot": x_robot, "y_robot": y_robot, "z_robot": z_robot,
             "q_robot": q_robot, "radius": radius, "p_real": p_real, "p_r": p_r,
            "status": status}

            print(msg)
        else:
            msg = {"x": x, "y": y, "z": z, "axes": axes, "calibration": calibration_poses, "raw_skeletons": raw_skeletons}

        socketio.emit("update_plot", msg)
        
    except Exception as e:
        print(f"Skeleton thread error: {e}")

# ─────────────────────────────────────────────────────────────────────────────
# Run the skeleton emission loop continuously
# ─────────────────────────────────────────────────────────────────────────────
def skeleton_thread():
    while True:
        send_data()


# ─────────────────────────────────────────────────────────────────────────────
# Receive the camera frames and emit each of them to its own stream
# ─────────────────────────────────────────────────────────────────────────────
@set_rate(60)
def send_frames():
    try:
        frames = [dtr.receive_frames() for dtr in dtrs[0:n_devices]]
        for n, frame in enumerate(frames):
            socketio.emit(f"update_stream{n+1}", {"frame": frame})
    except Exception as e:
        print(f"Image thread error: {e}")

# ─────────────────────────────────────────────────────────────────────────────
# Run the frame emission loop continuously
# ─────────────────────────────────────────────────────────────────────────────
def frame_thread():
    while True:
        send_frames()
        

# ─────────────────────────────────────────────────────────────────────────────
# Serve the main web page
# ─────────────────────────────────────────────────────────────────────────────
@app.route("/")
def index():
    return render_template("index.html")


# ─────────────────────────────────────────────────────────────────────────────
# Find a free web port
# ─────────────────────────────────────────────────────────────────────────────
def find_free_port(preferred, tries=50):
    """First port >= preferred that can be bound on all interfaces.
    Tests with 0.0.0.0, exactly like the server, so a listener on
    127.0.0.1:<port> (e.g. VS Code forwarding) is detected too."""
    for port in range(preferred, preferred + tries):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("0.0.0.0", port))
                return port
            except OSError:
                continue
    raise RuntimeError(f"No free port in {preferred}-{preferred + tries - 1}")


# ─────────────────────────────────────────────────────────────────────────────
# Notify the browser(s) before the server stops.  The frontend closes the tab
# (or shows a "session ended" fallback when the browser blocks window.close).
# ─────────────────────────────────────────────────────────────────────────────
_shutdown_started = False
_shutdown_lock = threading.Lock()


# ─────────────────────────────────────────────────────────────────────────────
# Notify the browser and stop the server
# ─────────────────────────────────────────────────────────────────────────────
def _request_shutdown(reason="stop"):
    global _shutdown_started
    with _shutdown_lock:
        if _shutdown_started:
            return
        _shutdown_started = True

    print(f"[web] shutting down ({reason})", flush=True)
    try:
        socketio.emit("server_shutdown", {"reason": reason})
    except Exception as exc:
        print(f"[web] could not notify browser: {exc}", flush=True)

    # Give the event a moment to reach the clients before the socket closes.
    # (The server itself is stopped by SystemExit in the signal handler below:
    # Werkzeug >= 2.1 no longer exposes werkzeug.server.shutdown, which is what
    # SocketIO.stop() relies on in threading mode.)
    time.sleep(0.3)


# ─────────────────────────────────────────────────────────────────────────────
# Handle a termination signal
# ─────────────────────────────────────────────────────────────────────────────
def _handle_signal(signum, frame):
    # Emit from a helper thread (safe for socket code), wait for the event to
    # flush, then leave the blocking serve_forever() loop in the main thread.
    notifier = threading.Thread(target=_request_shutdown, args=("stop",),
                                daemon=True)
    notifier.start()
    notifier.join(timeout=1.0)
    raise SystemExit(0)


# ─────────────────────────────────────────────────────────────────────────────
# Open the web interface
# ─────────────────────────────────────────────────────────────────────────────
def _open_browser(url):
    if not _shutdown_started:
        webbrowser.open_new(url)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point: parse the arguments, set up the transmitters and start the
# worker threads and the web server
# ─────────────────────────────────────────────────────────────────────────────
def main():
    global dtrs, dtrs_raw, n_devices, use_robot, raw_mode, calibration_poses
    arg1 = sys.argv[1] if len(sys.argv) > 1 else None
    arg2 = sys.argv[2] if len(sys.argv) > 2 else None
    arg3 = sys.argv[3] if len(sys.argv) > 3 else None
    if arg1 is None:
        raise ValueError("No argument provided. Enter the number of cameras")   
    else:
        try:
            n_devices = int(arg1)  
        except:
            raise ValueError(f"Wrong argument: {arg1}")
        try:
            if arg2 == "--robot":
                use_robot = True
            elif arg2 == "--raw":
                raw_mode = True
        except:
            raise ValueError(f"Wrong argument: {arg2}")
        try:
            if arg3 == "--robot":
                use_robot = True
        except:
            raise ValueError(f"Wrong argument: {arg3}")

    dtrs = [DataTransmitter("receiver", n, "SINGLE_CAMERA") for n in range(n_devices)]
    if not raw_mode:
        dtrs.append(DataTransmitter("receiver", 10, "MERGED"))
        dtrs.append(DataTransmitter("receiver", 11, "RULA"))
    if use_robot: 
        dtrs.append(DataTransmitter("receiver", 12, "ROBOT"))
        dtrs.append(DataTransmitter("receiver", 14, "TRAJDATA"))

    calibration_poses = load_calibration_poses()

    # Receivers for each camera's raw skeleton (from stream_raw_skeletons.py)
    # Use base port 7000 to match the senders in stream_raw_skeletons.py
    dtrs_raw = [DataTransmitter("receiver", n, "RAW_SKELETON", port=7000) for n in range(n_devices)]

    threading.Thread(target=skeleton_thread, daemon=True).start()      
    threading.Thread(target=frame_thread, daemon=True).start()
    threading.Thread(target=rula_thread, daemon=True).start()    
    
    port = find_free_port(WEB_PORT)
    if port != WEB_PORT:
        print(f"[web] Port {WEB_PORT} is busy on the host, using {port} instead")
    print(f"[web] Interface available at http://localhost:{port}/")

    # ── Close the browser page cleanly when this process is stopped ─────────
    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    # Open the browser shortly after the server starts (it may silently
    # do nothing inside a container, hence the printed URL above).  Daemon
    # so a stop during startup is not delayed by a pending timer.
    browser_timer = threading.Timer(
        1.5, lambda: _open_browser(f"http://localhost:{port}/"))
    browser_timer.daemon = True
    browser_timer.start()

    try:
        try:
            # flask-socketio >= 5.5 refuses to serve with Werkzeug unless the
            # caller explicitly opts in (stdin is not a TTY when launched by run.sh)
            socketio.run(app, host="0.0.0.0", port=port, debug=False,
                         allow_unsafe_werkzeug=True)
        except TypeError:
            # Older flask-socketio versions do not accept the flag
            socketio.run(app, host="0.0.0.0", port=port, debug=False)
    finally:
        # Also covers an unexpected server exit (not just SIGINT/SIGTERM).
        _request_shutdown("server stopped")
    

if __name__ == "__main__":
    main()
