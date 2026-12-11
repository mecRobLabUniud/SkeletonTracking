"""
░▀█▀░█▀▀░█▀▀░▀█▀░░░█▀▀░█▀█░█░░░▀█▀░█▀▄░█▀▄░█▀█░▀█▀░▀█▀░█▀█░█▀█
░░█░░█▀▀░▀▀█░░█░░░░█░░░█▀█░█░░░░█░░█▀▄░█▀▄░█▀█░░█░░░█░░█░█░█░█
░░▀░░▀▀▀░▀▀▀░░▀░░░░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀░░▀░▀░▀░▀░░▀░░▀▀▀░▀▀▀░▀░▀

test_calibration.py - Unit tests for the ChArUco board, ArUco marker 34 and the
saved calibration transforms.
"""

import os
import sys
import tempfile
import types
import unittest

import numpy as np

# The math and vision tests do not need attached camera hardware.
sys.modules["pyrealsense2"] = types.ModuleType("pyrealsense2")

from scripts.calibration import (
    BOARD_MARKER_LENGTH_M,
    BOARD_SQUARE_LENGTH_M,
    MARKER_LENGTH_M,
    camera_to_marker_transform,
    create_aruco_detector,
    create_charuco_board,
    estimate_charuco_pose,
    estimate_marker34_pose,
    marker34_image,
    mm_to_pixels,
    save_board_pdf,
    save_marker_pdf,
)


class MarkerReferenceTests(unittest.TestCase):
    def test_reexpresses_camera_pose_in_marker_34_frame(self):
        board_rvec = np.zeros((3, 1))
        board_tvec = np.array([[0.0], [0.0], [2.0]])
        marker_rvec = np.array([[0.0], [0.0], [np.pi / 2]])
        marker_tvec = np.array([[1.0], [2.0], [3.0]])

        transform = camera_to_marker_transform(
            board_rvec, board_tvec, marker_rvec, marker_tvec
        )

        np.testing.assert_allclose(transform[:3, 3], [-2.0, 1.0, -3.0], atol=1e-6)
        np.testing.assert_allclose(
            transform[:3, :3],
            [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            atol=1e-6,
        )
        np.testing.assert_allclose(transform[3], [0.0, 0.0, 0.0, 1.0])


class CharucoPoseTests(unittest.TestCase):
    def test_recovers_pose_from_a_generated_charuco_board(self):
        import cv2.aruco as aruco

        dictionary, board = create_charuco_board()
        gray = board.generateImage((1400, 1000), marginSize=20, borderBits=1)
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        camera_matrix = np.array(
            [[5000.0, 0.0, 700.0], [0.0, 5000.0, 500.0], [0.0, 0.0, 1.0]]
        )

        pose, marker_corners, charuco_corners, charuco_ids = estimate_charuco_pose(
            gray, detector, board, camera_matrix, np.zeros(5)
        )

        assert pose is not None
        assert charuco_ids is not None
        assert charuco_corners is not None
        self.assertEqual(len(marker_corners), 17)
        self.assertEqual(len(charuco_ids), 24)
        self.assertEqual(len(charuco_corners), 24)


class Marker34DetectionTests(unittest.TestCase):
    def setUp(self):
        import cv2.aruco as aruco

        self.aruco = aruco
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        self.detector = aruco.ArucoDetector(
            self.dictionary, aruco.DetectorParameters()
        )
        self.camera_matrix = np.array(
            [[1000.0, 0.0, 300.0], [0.0, 1000.0, 300.0], [0.0, 0.0, 1.0]]
        )

    def detect_marker(self, marker_id):
        marker = self.aruco.generateImageMarker(self.dictionary, marker_id, 400)
        gray = np.full((600, 600), 255, dtype=np.uint8)
        gray[100:500, 100:500] = marker
        return estimate_marker34_pose(
            gray, self.detector, self.camera_matrix, np.zeros(5)
        )

    def test_estimates_pose_for_marker_34(self):
        pose, corners = self.detect_marker(34)

        self.assertIsNotNone(pose)
        self.assertEqual(len(corners), 1)

    def test_ignores_other_marker_ids(self):
        pose, corners = self.detect_marker(33)

        self.assertIsNone(pose)
        self.assertEqual(corners, [])


class LongRangeDetectionTests(unittest.TestCase):
    def test_board_markers_have_the_expected_print_size(self):
        self.assertGreaterEqual(BOARD_SQUARE_LENGTH_M, 0.05)
        self.assertGreaterEqual(BOARD_MARKER_LENGTH_M, 0.04)

    def test_detector_finds_32_pixel_marker_in_full_hd_frame(self):
        import cv2.aruco as aruco

        dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        detector = create_aruco_detector(dictionary)
        marker = aruco.generateImageMarker(dictionary, 34, 32)
        gray = np.full((1080, 1920), 255, dtype=np.uint8)
        gray[524:556, 944:976] = marker
        camera_matrix = np.array(
            [[1000.0, 0.0, 960.0], [0.0, 1000.0, 540.0], [0.0, 0.0, 1.0]]
        )

        pose, corners = estimate_marker34_pose(
            gray, detector, camera_matrix, np.zeros(5)
        )

        self.assertIsNotNone(pose)
        self.assertEqual(len(corners), 1)


class PrintableTargetTests(unittest.TestCase):
    def test_marker_34_has_its_physical_size(self):
        image = marker34_image()
        import cv2.aruco as aruco

        dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        side_px = mm_to_pixels(MARKER_LENGTH_M * 1000.0)
        cell_px = round(side_px / (dictionary.markerSize + 2))
        self.assertEqual(image.shape, (side_px + 2 * cell_px,) * 2)
        self.assertEqual(image.min(), 0)
        self.assertEqual(image.max(), 255)

    def test_marker_34_image_is_detectable(self):
        import cv2.aruco as aruco

        dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        _, ids, _ = detector.detectMarkers(marker34_image())
        self.assertIsNotNone(ids)
        self.assertIn(34, ids.reshape(-1).tolist())

    def test_board_and_marker_pdfs_are_written(self):
        with tempfile.TemporaryDirectory() as tmp:
            board_path = os.path.join(tmp, "charuco_board.pdf")
            marker_path = os.path.join(tmp, "marker_34.pdf")
            self.assertEqual(save_board_pdf(board_path), board_path)
            self.assertEqual(save_marker_pdf(marker_path), marker_path)

            for path in (board_path, marker_path):
                with open(path, "rb") as handle:
                    data = handle.read()
                self.assertTrue(data.startswith(b"%PDF-"))
                self.assertGreater(len(data), 1000)


if __name__ == "__main__":
    unittest.main()
