#!/usr/bin/env python3

"""
░█▀▀░█▀█░█░░░▀█▀░█▀▄░█▀▄░█▀█░▀█▀░▀█▀░█▀█░█▀█
░█░░░█▀█░█░░░░█░░█▀▄░█▀▄░█▀█░░█░░░█░░█░█░█░█
░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀░░▀░▀░▀░▀░░▀░░▀▀▀░▀▀▀░▀░▀

calibration.py - ChArUco plus ArUco marker 34 calibration for one or more
RealSense color cameras.

Two-phase, board-centric calibration that is robust to distant (3-4 m) and
oblique camera views:

  Phase 1 - reference frame (one camera only): show the ChArUco board AND
  marker 34 together to ANY one camera.  This locks the board->marker
  transform, i.e. it shifts the reference system origin to marker 34.

  Phase 2 - every camera: show ONLY the board to each camera.  Each camera
  estimates camera->board and the saved transform is composed as:

      camera->marker = (board->marker) @ (board->camera)^{-1}

  so every camera ends up expressed in the marker-34 frame written to
  data/calibration/pose_<serial>.txt.  Only one camera ever needs to see
  marker 34; all cameras must see the board.

Multiple consecutive detections are averaged before saving so a single noisy
frame cannot spoil the calibration.
"""

import os

import cv2
import cv2.aruco as aruco
import numpy as np
import pyrealsense2 as rs
from scipy.spatial.transform import Rotation


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "..", "data")
CALIBRATION_DIR = os.path.join(DATA_DIR, "calibration")
ARUCO_DIR = os.path.join(DATA_DIR, "ArUco")
BOARD_IMAGE_PATH = os.path.join(ARUCO_DIR, "charuco_board.png")
BOARD_PDF_PATH = os.path.join(ARUCO_DIR, "charuco_board.pdf")
MARKER_IMAGE_PATH = os.path.join(ARUCO_DIR, "marker_34.png")
MARKER_PDF_PATH = os.path.join(ARUCO_DIR, "marker_34.pdf")

BOARD_SQUARES_X = 7
BOARD_SQUARES_Y = 5
BOARD_SQUARE_LENGTH_M = 0.054
BOARD_MARKER_LENGTH_M = 0.041
BOARD_DICTIONARY_ID = aruco.DICT_5X5_100
BOARD_PRINT_SIZE_MM = (378, 270)
BOARD_PRINT_DPI = 300
MARKER_ID = 34
MARKER_DICTIONARY_ID = aruco.DICT_6X6_250
MARKER_LENGTH_M = 0.143
MARKER_PANEL_HEIGHT_M = 0.2
MARKER_OFFSETS = np.asarray([0.218, 0.0, -0.02], dtype=float)
MARKER_ROTATIONS = np.asarray([0.0, 90.0, -90.0], dtype=float)
MIN_CHARUCO_CORNERS = 6

# Rolling window of recent detections averaged before saving.
MAX_SAMPLES = 30


# ─────────────────────────────────────────────────────────────────────────────
# Create the ChArUco board
# ─────────────────────────────────────────────────────────────────────────────
def create_charuco_board():
    """Create the ChArUco board used both for printing and pose estimation."""
    dictionary = aruco.getPredefinedDictionary(BOARD_DICTIONARY_ID)
    board = aruco.CharucoBoard(
        (BOARD_SQUARES_X, BOARD_SQUARES_Y),
        BOARD_SQUARE_LENGTH_M,
        BOARD_MARKER_LENGTH_M,
        dictionary,
    )
    return dictionary, board


# ─────────────────────────────────────────────────────────────────────────────
# Create the ArUco detector
# ─────────────────────────────────────────────────────────────────────────────
def create_aruco_detector(dictionary):
    """Configure detection for board/marker at the expected 3-4 m range.

    Low minMarkerPerimeterRate and adaptive thresholding keep small, distant
    and foreshortened markers detectable; sub-pixel refinement sharpens the
    corners for pose estimation.
    """
    parameters = aruco.DetectorParameters()
    parameters.minMarkerPerimeterRate = 0.005
    parameters.maxMarkerPerimeterRate = 4.0
    parameters.adaptiveThreshWinSizeMin = 3
    parameters.adaptiveThreshWinSizeMax = 23
    parameters.adaptiveThreshWinSizeStep = 10
    parameters.adaptiveThreshConstant = 7
    parameters.minMarkerDistanceRate = 0.05
    parameters.minCornerDistanceRate = 0.05
    parameters.minDistanceToBorder = 3
    parameters.markerBorderBits = 1
    parameters.polygonalApproxAccuracyRate = 0.05
    parameters.minOtsuStdDev = 5.0
    parameters.perspectiveRemovePixelPerCell = 4
    parameters.perspectiveRemoveIgnoredMarginPerCell = 0.13
    parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    parameters.cornerRefinementWinSize = 5
    return aruco.ArucoDetector(dictionary, parameters)


# ─────────────────────────────────────────────────────────────────────────────
# Convert millimetres to pixels
# ─────────────────────────────────────────────────────────────────────────────
def mm_to_pixels(size_mm, dpi=BOARD_PRINT_DPI):
    """Convert a physical length in millimetres to pixels at the given DPI."""
    return int(round(size_mm / 25.4 * dpi))


# ─────────────────────────────────────────────────────────────────────────────
# Render the ChArUco board image
# ─────────────────────────────────────────────────────────────────────────────
def charuco_board_image(dpi=BOARD_PRINT_DPI):
    """Render the ChArUco board at its exact print size."""
    _, board = create_charuco_board()
    width_px, height_px = (
        mm_to_pixels(size_mm, dpi) for size_mm in BOARD_PRINT_SIZE_MM
    )
    return board.generateImage((width_px, height_px), marginSize=0, borderBits=1)


# ─────────────────────────────────────────────────────────────────────────────
# Render the marker 34 image
# ─────────────────────────────────────────────────────────────────────────────
def marker34_image(dpi=BOARD_PRINT_DPI):
    """Render marker 34 at its exact size, with a white quiet zone.

    The generated marker side matches ``MARKER_LENGTH_M`` (the length that
    ``estimatePoseSingleMarkers`` expects).  The surrounding white border is
    the quiet zone needed for reliable printing/detection; it is not part of
    the marker length.
    """
    dictionary = aruco.getPredefinedDictionary(MARKER_DICTIONARY_ID)
    side_px = mm_to_pixels(MARKER_LENGTH_M * 1000.0, dpi)
    marker = aruco.generateImageMarker(
        dictionary, MARKER_ID, side_px, borderBits=1
    )

    # One marker cell of white on every side (the usual recommended margin).
    cell_px = max(1, int(round(side_px / (dictionary.markerSize + 2))))
    canvas = np.full(
        (side_px + 2 * cell_px, side_px + 2 * cell_px), 255, dtype=np.uint8
    )
    canvas[cell_px:cell_px + side_px, cell_px:cell_px + side_px] = marker
    return canvas


# ─────────────────────────────────────────────────────────────────────────────
# Write a PNG image
# ─────────────────────────────────────────────────────────────────────────────
def _write_png(image, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if not cv2.imwrite(path, image):
        raise OSError(f"Could not write image to {path}")
    return path


# ─────────────────────────────────────────────────────────────────────────────
# Write a PDF image
# ─────────────────────────────────────────────────────────────────────────────
def _write_pdf(image, path, dpi=BOARD_PRINT_DPI):
    """Write a lossless PDF whose page size equals the image at ``dpi``."""
    from PIL import Image  # imported lazily: only needed to print the boards

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    Image.fromarray(image).save(path, "PDF", resolution=float(dpi))
    return path


# ─────────────────────────────────────────────────────────────────────────────
# Save the ChArUco board PNG
# ─────────────────────────────────────────────────────────────────────────────
def save_board_image(path=BOARD_IMAGE_PATH, dpi=BOARD_PRINT_DPI):
    """Write a 1:1 PNG of the calibration board."""
    return _write_png(charuco_board_image(dpi), path)


# ─────────────────────────────────────────────────────────────────────────────
# Save the ChArUco board PDF
# ─────────────────────────────────────────────────────────────────────────────
def save_board_pdf(path=BOARD_PDF_PATH, dpi=BOARD_PRINT_DPI):
    """Write a 1:1 PDF of the calibration board (print at 100%)."""
    return _write_pdf(charuco_board_image(dpi), path, dpi)


# ─────────────────────────────────────────────────────────────────────────────
# Save the marker 34 PNG
# ─────────────────────────────────────────────────────────────────────────────
def save_marker_image(path=MARKER_IMAGE_PATH, dpi=BOARD_PRINT_DPI):
    """Write a 1:1 PNG of marker 34 with its white quiet zone."""
    return _write_png(marker34_image(dpi), path)


# ─────────────────────────────────────────────────────────────────────────────
# Save the marker 34 PDF
# ─────────────────────────────────────────────────────────────────────────────
def save_marker_pdf(path=MARKER_PDF_PATH, dpi=BOARD_PRINT_DPI):
    """Write a 1:1 PDF of marker 34 (print at 100%)."""
    return _write_pdf(marker34_image(dpi), path, dpi)


# ─────────────────────────────────────────────────────────────────────────────
# Convert a pose to a transform
# ─────────────────────────────────────────────────────────────────────────────
def pose_to_transform(rvec, tvec):
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = cv2.Rodrigues(rvec)[0]
    transform[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return transform


# ─────────────────────────────────────────────────────────────────────────────
# Express a camera pose in the marker frame
# ─────────────────────────────────────────────────────────────────────────────
def camera_to_marker_transform(board_rvec, board_tvec, marker_rvec, marker_tvec):
    """Express the camera pose in marker 34's frame using the board as an anchor.

    Kept for backwards compatibility (used by the test suite).  Given a single
    camera observing both targets, returns the camera->marker transform.
    """
    camera_from_board = pose_to_transform(board_rvec, board_tvec)
    camera_from_marker = pose_to_transform(marker_rvec, marker_tvec)
    board_from_marker = np.linalg.inv(camera_from_board) @ camera_from_marker
    marker_from_board = np.linalg.inv(board_from_marker)
    board_from_camera = np.linalg.inv(camera_from_board)
    return marker_from_board @ board_from_camera


# ─────────────────────────────────────────────────────────────────────────────
# Compute the board-to-marker transform
# ─────────────────────────────────────────────────────────────────────────────
def marker_from_board_transform(board_pose, marker_pose):
    """board->marker (marker frame origin) from a camera seeing both targets.

    This is the shared reference: once known, every camera can be expressed in
    the marker-34 frame using only its board observation.
    """
    board_rvec, board_tvec = board_pose
    marker_rvec, marker_tvec = marker_pose
    camera_from_board = pose_to_transform(board_rvec, board_tvec)
    camera_from_marker = pose_to_transform(marker_rvec, marker_tvec)
    board_from_marker = np.linalg.inv(camera_from_board) @ camera_from_marker
    marker_from_board = np.linalg.inv(board_from_marker)
    return marker_from_board


# ─────────────────────────────────────────────────────────────────────────────
# Estimate the marker 34 pose
# ─────────────────────────────────────────────────────────────────────────────
def estimate_marker34_pose(gray, detector, camera_matrix, distortion):
    """Return marker 34's pose and corners when it appears in the frame."""
    marker_corners, marker_ids, _ = detector.detectMarkers(gray)
    if marker_ids is None:
        return None, []

    matching_indices = np.flatnonzero(marker_ids.reshape(-1) == MARKER_ID)
    if matching_indices.size == 0:
        return None, []

    corners = [marker_corners[int(matching_indices[0])]]
    rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
        corners, MARKER_LENGTH_M, camera_matrix, distortion
    )
    return (rvecs[0], tvecs[0]), corners


# ─────────────────────────────────────────────────────────────────────────────
# Estimate the ChArUco board pose
# ─────────────────────────────────────────────────────────────────────────────
def estimate_charuco_pose(gray, detector, board, camera_matrix, distortion):
    """Return the detected board pose and corners, or None if detection is weak."""
    marker_corners, marker_ids, _ = detector.detectMarkers(gray)
    if marker_ids is None or len(marker_ids) == 0:
        return None, marker_corners, None, None

    corner_count, charuco_corners, charuco_ids = aruco.interpolateCornersCharuco(
        marker_corners, marker_ids, gray, board
    )
    if (
        charuco_corners is None
        or charuco_ids is None
        or corner_count < MIN_CHARUCO_CORNERS
    ):
        return None, marker_corners, charuco_corners, charuco_ids

    valid, rvec, tvec = aruco.estimatePoseCharucoBoard(
        charuco_corners,
        charuco_ids,
        board,
        camera_matrix,
        distortion,
        None,
        None,
    )
    if not valid:
        return None, marker_corners, charuco_corners, charuco_ids
    return (rvec, tvec), marker_corners, charuco_corners, charuco_ids


# ─────────────────────────────────────────────────────────────────────────────
# Write a transform to a file
# ─────────────────────────────────────────────────────────────────────────────
def write_rotation_matrix_to_file(path, matrix):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savetxt(path, matrix, delimiter="\t")


# ─────────────────────────────────────────────────────────────────────────────
# Average rigid transforms
# ─────────────────────────────────────────────────────────────────────────────
def average_transforms(samples):
    """Average several 4x4 rigid transforms.

    Translations are averaged component-wise; rotations are averaged with the
    SVD method (orthonormalized mean rotation matrix) so the result stays a
    valid rotation even when individual samples are noisy.
    """
    samples = [np.asarray(s, dtype=np.float64) for s in samples if s is not None]
    if not samples:
        raise ValueError("no transforms to average")

    translation = np.mean([s[:3, 3] for s in samples], axis=0)

    rot_sum = np.zeros((3, 3), dtype=np.float64)
    for s in samples:
        rot_sum += s[:3, :3]
    u, _, vt = np.linalg.svd(rot_sum)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u[:, -1] *= -1
        rotation = u @ vt

    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


# ─────────────────────────────────────────────────────────────────────────────
# Convert intrinsics to OpenCV matrices
# ─────────────────────────────────────────────────────────────────────────────
def to_cv_camera(intrinsics, distortion=None):
    """Return (K, D) as NumPy arrays that OpenCV accepts."""
    if hasattr(intrinsics, "fx"):        # pyrealsense2.intrinsics
        K = [[intrinsics.fx, 0, intrinsics.ppx],
             [0, intrinsics.fy, intrinsics.ppy],
             [0, 0, 1]]
        if distortion is None:
            distortion = intrinsics.coeffs
    elif hasattr(intrinsics, "K"):       # ROS sensor_msgs/CameraInfo
        K = intrinsics.K
        if distortion is None:
            distortion = intrinsics.D
    elif isinstance(intrinsics, dict):   # adjust keys to match your file
        K = intrinsics.get("camera_matrix", intrinsics.get("K"))
        if K is None:
            K = [[intrinsics["fx"], 0, intrinsics["cx"]],
                 [0, intrinsics["fy"], intrinsics["cy"]],
                 [0, 0, 1]]
        elif isinstance(K, dict):        # ROS calibration YAML
            K = K["data"]
    else:
        K = intrinsics

    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D = np.zeros(5) if distortion is None else np.asarray(distortion, dtype=np.float64).ravel()
    return K, D


# ─────────────────────────────────────────────────────────────────────────────
# Lock the shared reference frame
# ─────────────────────────────────────────────────────────────────────────────
def reference_session(serial, board_detector, marker34_detector, board):
    """Phase 1: lock the board->marker reference from any one camera.

    The user shows board + marker 34 to this camera.  When both are detected
    they can press Y to lock the shared reference frame (origin at marker 34),
    or N to try another camera.  Returns marker_from_board (4x4) or None.
    """
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, 1920, 1080, rs.format.bgr8, 30)

    window_name = f"Reference frame - {serial}"
    pipeline_started = False
    samples = []  # recent (camera_from_board, camera_from_marker) pairs
    try:
        profile = pipeline.start(config)
        pipeline_started = True
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intrinsics = color_profile.get_intrinsics()
        camera_matrix = np.array(
            [
                [intrinsics.fx, 0.0, intrinsics.ppx],
                [0.0, intrinsics.fy, intrinsics.ppy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        distortion = np.asarray(intrinsics.coeffs, dtype=np.float64)

        print(
            f"Camera {serial} (reference): show the ChArUco board AND marker 34 "
            "together, then press Y to lock the reference frame at marker 34, "
            "or N to try another camera."
        )
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            board_pose, _, charuco_corners, charuco_ids = estimate_charuco_pose(
                gray, board_detector, board, camera_matrix, distortion
            )
            marker_pose, marker_corners = estimate_marker34_pose(
                gray, marker34_detector, camera_matrix, distortion
            )

            if marker_corners:
                aruco.drawDetectedMarkers(frame, marker_corners)
            if charuco_corners is not None and charuco_ids is not None:
                aruco.drawDetectedCornersCharuco(frame, charuco_corners, charuco_ids)

            both = board_pose is not None and marker_pose is not None
            if both:
                samples.append((board_pose, marker_pose))
                if len(samples) > MAX_SAMPLES:
                    samples.pop(0)
                status = f"Board + marker 34 detected - {len(samples)} samples - Y lock | N next camera"
                color = (0, 200, 0)
            else:
                status = "Show board + marker 34 together"
                color = (0, 0, 255)    

            try:
                # ── Build the 4x4 camera pose matrix ─────────────────────
                axis = np.float32([[-0.01, -0.01, 0], [-0.01, 0.01, 0], [0.01, -0.01, 0], [0.01, 0.01, 0]]).reshape(-1, 3)
                R_mat, _ = cv2.Rodrigues(marker_pose[0])
                rotation_matrix = np.eye(4, dtype=np.float32)
                rotation_matrix[:3, :3] = R_mat
                rotation_matrix[:3, 3] = marker_pose[1].flatten()
                rotation_matrix = np.linalg.inv(rotation_matrix)

                K, D = to_cv_camera(intrinsics, distortion)
                imgpts, _ = cv2.projectPoints(axis, marker_pose[0], marker_pose[1], K, D)

                cv2.drawFrameAxes(frame, K, D, marker_pose[0], marker_pose[1], length=0.1)
                relativePoint = (int(imgpts[0][0][0]), int(imgpts[0][0][1]))
                cv2.circle(frame, relativePoint, 2, (255, 255, 0))
            except:
                pass

            cv2.putText(frame, status, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            cv2.imshow(window_name, frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("y"), ord("Y")) and samples:

                while True:
                    cv2.imshow(window_name, frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("y"), ord("Y")):
                        # Average the shared board->marker reference over captured samples.
                        print(f"samples = {len(samples)}")
                        m_from_b_list = [
                            marker_from_board_transform(bp, mp) for bp, mp in samples
                        ]
                        print(f"m_from_b_list = {m_from_b_list}")
                        marker_from_board = average_transforms(m_from_b_list)
                        print("Reference frame locked at marker 34.")
                        return marker_from_board
                    if key in (ord("n"), ord("N")):
                        break
            if key in (ord("q"), ord("Q")):
                print(f"Skipped camera {serial} for reference.")
                return None
    finally:
        if pipeline_started:
            pipeline.stop()
        cv2.destroyAllWindows()


# ─────────────────────────────────────────────────────────────────────────────
# Find a camera that can set the reference
# ─────────────────────────────────────────────────────────────────────────────
def establish_reference(board_detector, marker34_detector, board, devices):
    """Phase 1: find one camera that sees board + marker 34 and lock the reference.

    Tries each camera in turn until the user locks the reference frame.
    Returns marker_from_board (4x4) or None if no camera could set it.
    """
    for device in devices:
        serial = device.get_info(rs.camera_info.serial_number)
        marker_from_board = reference_session(
            serial, board_detector, marker34_detector, board
        )
        if marker_from_board is not None:
            return marker_from_board
    return None


# ─────────────────────────────────────────────────────────────────────────────
# Apply the final marker rotation
# ─────────────────────────────────────────────────────────────────────────────
def apply_final_rotation(M):
    R = Rotation.from_euler("xyz", MARKER_ROTATIONS, degrees=True).as_matrix()

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = MARKER_OFFSETS
    T[2, 3] += MARKER_PANEL_HEIGHT_M
    
    return T @ M

# ─────────────────────────────────────────────────────────────────────────────
# Calibrate one camera
# ─────────────────────────────────────────────────────────────────────────────
def calibrate_camera(serial, board_detector, marker34_detector, board, marker_from_board):
    """Phase 2: calibrate one camera against the ChArUco board only.

    marker_from_board (board->marker, 4x4) is the shared reference set in
    phase 1.  The camera estimates camera->board from several averaged frames
    and the saved transform is camera->marker = marker_from_board @
    (camera->board)^{-1}, written to data/calibration/pose_<serial>.txt.
    """
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, 1920, 1080, rs.format.bgr8, 30)

    window_name = f"Board calibration - {serial}"
    pipeline_started = False
    samples = []  # recent camera->board 4x4 transforms
    try:
        profile = pipeline.start(config)
        pipeline_started = True
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intrinsics = color_profile.get_intrinsics()
        camera_matrix = np.array(
            [
                [intrinsics.fx, 0.0, intrinsics.ppx],
                [0.0, intrinsics.fy, intrinsics.ppy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        distortion = np.asarray(intrinsics.coeffs, dtype=np.float64)

        print(
            f"Camera {serial}: show ONLY the ChArUco board to the camera; "
            "press Y to save its camera->marker transform, N to skip."
        )
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            board_pose, _, charuco_corners, charuco_ids = estimate_charuco_pose(
                gray, board_detector, board, camera_matrix, distortion
            )
            # Marker 34 is optional here; detecting it is only for the reference.
            marker_corners, marker_ids, _ = marker34_detector.detectMarkers(gray)

            if marker_corners is not None:
                aruco.drawDetectedMarkers(frame, marker_corners)
            if charuco_corners is not None and charuco_ids is not None:
                aruco.drawDetectedCornersCharuco(frame, charuco_corners, charuco_ids)

            if board_pose is not None:
                samples.append(pose_to_transform(*board_pose))  # camera->board
                if len(samples) > MAX_SAMPLES:
                    samples.pop(0)

            corner_count = (
                len(charuco_ids) if charuco_ids is not None else 0
            )
            ready = len(samples) > 0
            if ready:
                status = f"Board detected ({corner_count} corners) - {len(samples)} samples - Y save | N skip"
                color = (0, 200, 0)
            else:
                status = "Show the ChArUco board to the camera"
                color = (0, 0, 255)

            cv2.putText(frame, status, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            cv2.imshow(window_name, frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("y"), ord("Y")) and ready:
                avg_camera_from_board = average_transforms(samples)
                # Build camera->marker = marker_from_board @ board->camera.
                board_from_camera = np.linalg.inv(avg_camera_from_board)
                temp_matrix = marker_from_board @ board_from_camera
                matrix = apply_final_rotation(temp_matrix)
                save_path = os.path.join(CALIBRATION_DIR, f"pose_{serial}.txt")
                write_rotation_matrix_to_file(save_path, matrix)
                print(f"Saved camera-to-marker-34 transform: {save_path}")
                return True
            if key in (ord("n"), ord("N"), ord("q"), ord("Q")):
                print(f"Skipped camera {serial}.")
                return False
    finally:
        if pipeline_started:
            pipeline.stop()
        cv2.destroyAllWindows()


# ─────────────────────────────────────────────────────────────────────────────
# Run the calibration
# ─────────────────────────────────────────────────────────────────────────────
def main():
    board_path = save_board_pdf()
    marker_path = save_marker_pdf()
    print(f"Printable ChArUco board: {board_path} (print at 100% scale)")
    print(f"Printable marker {MARKER_ID}: {marker_path} (print at 100% scale)")
    print()
    print("Two-phase calibration:")
    print("  1) Reference frame: show board + marker 34 to ANY one camera and press Y")
    print("     to lock the reference system at marker 34.")
    print("  2) Every camera: show ONLY the board and press Y to save its transform.")
    print("Only one camera needs marker 34; all cameras must see the board.")
    print()

    context = rs.context()
    devices = context.devices
    if len(devices) == 0:
        print("No RealSense cameras found.")
        return

    charuco_dictionary, board = create_charuco_board()
    board_detector = create_aruco_detector(charuco_dictionary)
    marker34_dictionary = aruco.getPredefinedDictionary(MARKER_DICTIONARY_ID)
    marker34_detector = create_aruco_detector(marker34_dictionary)

    # Phase 1: establish the shared board->marker reference from one camera.
    marker_from_board = establish_reference(
        board_detector, marker34_detector, board, devices
    )
    if marker_from_board is None:
        print(
            "ERROR: no camera observed board + marker 34 together, so the "
            "reference frame could not be set. Calibration aborted."
        )
        return

    # Phase 2: calibrate every camera against the board.
    calibrated = 0
    for device in devices:
        serial = device.get_info(rs.camera_info.serial_number)
        if calibrate_camera(
            serial, board_detector, marker34_detector, board, marker_from_board
        ):
            calibrated += 1

    print(f"Calibration complete: {calibrated}/{len(devices)} camera(s) saved in marker 34 frame.")


if __name__ == "__main__":
    main()
