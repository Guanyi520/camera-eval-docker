#!/usr/bin/env python3

import csv
import glob
import math
import os
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

try:
    from pupil_apriltags import Detector as PupilAprilTagDetector
except ImportError:
    PupilAprilTagDetector = None


APRILTAG_FAMILIES = {
    'tag16h5': 'DICT_APRILTAG_16h5',
    'tag25h9': 'DICT_APRILTAG_25h9',
    'tag36h10': 'DICT_APRILTAG_36h10',
    'tag36h11': 'DICT_APRILTAG_36h11',
}


def as_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


class AprilGridOfflineCalibrationNode(Node):
    def __init__(self):
        super().__init__('aprilgrid_offline_calibration_node')

        self._declare_parameters()
        self._read_parameters()

        self.active_detection_backend = self._select_detection_backend()
        self.dictionary = None
        self.detector_params = None
        self.pupil_detector = None
        if self.active_detection_backend in ('auto', 'pupil_apriltags'):
            self.pupil_detector = self._create_pupil_detector()
        if self.active_detection_backend in ('auto', 'opencv'):
            self.dictionary = self._create_dictionary(self.tag_family)
            self.detector_params = self._create_detector_params()
        self.board_layout = self._build_board_layout()

        self.object_samples = []
        self.image_samples = []
        self.accepted_images = []
        self.image_reports = []
        self.image_size = None
        self.calibration_result = None

    def _declare_parameters(self):
        self.declare_parameter('image_dir', '~/ros2_ws/calibration_images')
        self.declare_parameter('image_glob', '*.jpg;*.jpeg;*.png;*.bmp')
        self.declare_parameter('image_files', '')

        self.declare_parameter('tag_family', 'tag36h11')
        self.declare_parameter('rows', 6)
        self.declare_parameter('cols', 6)
        self.declare_parameter('tag_size', 0.088)
        self.declare_parameter('tag_spacing', 0.3)
        self.declare_parameter('start_id', 0)
        self.declare_parameter('id_order', 'row_major')
        self.declare_parameter('id_origin', 'bottom_left')
        self.declare_parameter('tag_corner_rotation', 2)
        self.declare_parameter('origin', 'center')

        self.declare_parameter('min_detected_tags', 10)
        self.declare_parameter('min_calibration_samples', 3)
        self.declare_parameter('try_inverted_image', True)
        self.declare_parameter('detection_backend', 'opencv')
        self.declare_parameter('pupil_quad_decimate', 1.0)
        self.declare_parameter('pupil_quad_sigma', 0.0)
        self.declare_parameter('pupil_refine_edges', True)
        self.declare_parameter('pupil_decode_sharpening', 0.25)
        self.declare_parameter('pupil_nthreads', 2)

        self.declare_parameter(
            'save_dir',
            '~/ros2_ws/results/aprilgrid_calibration'
        )
        self.declare_parameter('output_prefix', 'aprilgrid_offline_camera')
        self.declare_parameter('save_annotated_images', True)
        self.declare_parameter('annotated_dir', '')

    def _read_parameters(self):
        self.image_dir = os.path.expanduser(
            str(self.get_parameter('image_dir').value)
        )
        self.image_glob = str(self.get_parameter('image_glob').value)
        self.image_files = str(self.get_parameter('image_files').value)

        self.tag_family = str(self.get_parameter('tag_family').value)
        self.rows = int(self.get_parameter('rows').value)
        self.cols = int(self.get_parameter('cols').value)
        self.tag_size = float(self.get_parameter('tag_size').value)
        self.tag_spacing = float(self.get_parameter('tag_spacing').value)
        self.start_id = int(self.get_parameter('start_id').value)
        self.id_order = str(self.get_parameter('id_order').value)
        self.id_origin = str(self.get_parameter('id_origin').value)
        self.tag_corner_rotation = int(
            self.get_parameter('tag_corner_rotation').value
        )
        self.origin = str(self.get_parameter('origin').value)

        self.min_detected_tags = max(
            1,
            int(self.get_parameter('min_detected_tags').value)
        )
        self.min_calibration_samples = max(
            1,
            int(self.get_parameter('min_calibration_samples').value)
        )
        self.try_inverted_image = as_bool(
            self.get_parameter('try_inverted_image').value
        )
        self.detection_backend = str(
            self.get_parameter('detection_backend').value
        )
        self.pupil_quad_decimate = max(
            0.0,
            float(self.get_parameter('pupil_quad_decimate').value)
        )
        self.pupil_quad_sigma = max(
            0.0,
            float(self.get_parameter('pupil_quad_sigma').value)
        )
        self.pupil_refine_edges = as_bool(
            self.get_parameter('pupil_refine_edges').value
        )
        self.pupil_decode_sharpening = max(
            0.0,
            float(self.get_parameter('pupil_decode_sharpening').value)
        )
        self.pupil_nthreads = max(
            1,
            int(self.get_parameter('pupil_nthreads').value)
        )

        self.save_dir = os.path.expanduser(
            str(self.get_parameter('save_dir').value)
        )
        self.output_prefix = str(self.get_parameter('output_prefix').value)
        self.save_annotated_images = as_bool(
            self.get_parameter('save_annotated_images').value
        )
        self.annotated_dir = str(self.get_parameter('annotated_dir').value)
        if self.annotated_dir:
            self.annotated_dir = os.path.expanduser(self.annotated_dir)

        if self.rows <= 0 or self.cols <= 0:
            raise ValueError('rows and cols must be positive.')
        if self.tag_size <= 0.0:
            raise ValueError('tag_size must be positive.')
        if self.tag_spacing < 0.0:
            raise ValueError('tag_spacing must be non-negative.')
        if self.id_order not in ('row_major', 'column_major'):
            raise ValueError('id_order must be row_major or column_major.')
        if self.id_origin not in ('top_left', 'bottom_left'):
            raise ValueError('id_origin must be top_left or bottom_left.')
        if self.tag_corner_rotation not in (0, 1, 2, 3):
            raise ValueError('tag_corner_rotation must be 0, 1, 2, or 3.')
        if self.origin not in ('center', 'top_left'):
            raise ValueError('origin must be center or top_left.')
        if self.detection_backend not in ('auto', 'opencv', 'pupil_apriltags'):
            raise ValueError(
                'detection_backend must be auto, opencv, or pupil_apriltags.'
            )

    def run(self):
        image_paths = self._resolve_image_paths()
        if not image_paths:
            self.get_logger().error(
                f'No images found. image_dir={self.image_dir}, '
                f'image_glob={self.image_glob}, image_files={self.image_files}'
            )
            return False

        timestamp = time.strftime('%Y%m%d_%H%M%S')
        os.makedirs(self.save_dir, exist_ok=True)
        if not self.annotated_dir:
            self.annotated_dir = os.path.join(
                self.save_dir,
                f'offline_debug_{timestamp}'
            )
        if self.save_annotated_images:
            os.makedirs(self.annotated_dir, exist_ok=True)

        self.get_logger().info(
            f'Offline AprilGrid calibration started with {len(image_paths)} images.'
        )
        self.get_logger().info(
            f'Board: {self.rows}x{self.cols}, family={self.tag_family}, '
            f'id_origin={self.id_origin}, id_order={self.id_order}, '
            f'tag_corner_rotation={self.tag_corner_rotation}'
        )
        self.get_logger().info(
            f'detection_backend={self.active_detection_backend} '
            f'(requested={self.detection_backend})'
        )

        for index, image_path in enumerate(image_paths, start=1):
            self._process_image(index, len(image_paths), image_path)

        report_path = self._save_image_report(timestamp)
        self.get_logger().info(f'Image report saved to: {report_path}')

        valid_count = len(self.object_samples)
        if valid_count < self.min_calibration_samples:
            self.get_logger().error(
                f'Not enough valid images for calibration: '
                f'{valid_count}/{self.min_calibration_samples}.'
            )
            self.get_logger().error(
                'Check annotated images and lower min_detected_tags only for '
                'quick testing.'
            )
            return False

        return self._run_calibration(timestamp)

    def _resolve_image_paths(self):
        if self.image_files.strip():
            raw_paths = self._split_patterns(self.image_files)
            return [
                os.path.abspath(os.path.expanduser(path))
                for path in raw_paths
                if path
            ]

        paths = []
        for pattern in self._split_patterns(self.image_glob):
            full_pattern = os.path.join(self.image_dir, pattern)
            paths.extend(glob.glob(full_pattern))
        return sorted(set(os.path.abspath(path) for path in paths))

    def _split_patterns(self, text):
        parts = []
        for chunk in str(text).replace(',', ';').split(';'):
            value = chunk.strip()
            if value:
                parts.append(value)
        return parts

    def _select_detection_backend(self):
        if self.detection_backend == 'opencv':
            return 'opencv'
        if self.detection_backend == 'pupil_apriltags':
            if PupilAprilTagDetector is None:
                raise RuntimeError(
                    'detection_backend=pupil_apriltags requested, but the '
                    'pupil_apriltags Python package is not installed.'
                )
            return 'pupil_apriltags'
        if PupilAprilTagDetector is not None:
            return 'auto'
        self.get_logger().warn(
            'pupil_apriltags is not installed; falling back to OpenCV AprilTag '
            'detection. Install it with: python3 -m pip install --user '
            'pupil-apriltags'
        )
        return 'opencv'

    def _create_pupil_detector(self):
        return PupilAprilTagDetector(
            families=self.tag_family,
            nthreads=self.pupil_nthreads,
            quad_decimate=self.pupil_quad_decimate,
            quad_sigma=self.pupil_quad_sigma,
            refine_edges=1 if self.pupil_refine_edges else 0,
            decode_sharpening=self.pupil_decode_sharpening,
            debug=0
        )

    def _create_dictionary(self, tag_family):
        family_key = tag_family.lower()
        if family_key not in APRILTAG_FAMILIES:
            supported = ', '.join(sorted(APRILTAG_FAMILIES.keys()))
            raise ValueError(
                f'Unsupported tag_family "{tag_family}". '
                f'Supported values: {supported}'
            )

        cv2_name = APRILTAG_FAMILIES[family_key]
        if not hasattr(cv2.aruco, cv2_name):
            raise RuntimeError(
                f'This OpenCV build does not provide cv2.aruco.{cv2_name}'
            )

        dictionary_id = getattr(cv2.aruco, cv2_name)
        if hasattr(cv2.aruco, 'getPredefinedDictionary'):
            return cv2.aruco.getPredefinedDictionary(dictionary_id)
        return cv2.aruco.Dictionary_get(dictionary_id)

    def _create_detector_params(self):
        params = cv2.aruco.DetectorParameters_create()
        if hasattr(cv2.aruco, 'CORNER_REFINE_SUBPIX'):
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if hasattr(params, 'detectInvertedMarker'):
            params.detectInvertedMarker = True
        if hasattr(params, 'adaptiveThreshWinSizeMax'):
            params.adaptiveThreshWinSizeMax = 53
        if hasattr(params, 'adaptiveThreshWinSizeStep'):
            params.adaptiveThreshWinSizeStep = 8
        if hasattr(params, 'minMarkerPerimeterRate'):
            params.minMarkerPerimeterRate = 0.01
        if hasattr(params, 'aprilTagQuadDecimate'):
            params.aprilTagQuadDecimate = 0.0
        if hasattr(params, 'aprilTagMinWhiteBlackDiff'):
            params.aprilTagMinWhiteBlackDiff = 3
        return params

    def _build_board_layout(self):
        gap = self.tag_size * self.tag_spacing
        pitch = self.tag_size + gap
        grid_width = self.cols * self.tag_size + (self.cols - 1) * gap
        grid_height = self.rows * self.tag_size + (self.rows - 1) * gap

        offset_x = -0.5 * grid_width if self.origin == 'center' else 0.0
        offset_y = -0.5 * grid_height if self.origin == 'center' else 0.0

        layout = {}
        for row in range(self.rows):
            for col in range(self.cols):
                tag_id = self._tag_id_for(row, col)
                x0 = offset_x + col * pitch
                y0 = offset_y + row * pitch
                tag_corners = np.array([
                    [x0, y0, 0.0],
                    [x0 + self.tag_size, y0, 0.0],
                    [x0 + self.tag_size, y0 + self.tag_size, 0.0],
                    [x0, y0 + self.tag_size, 0.0],
                ], dtype=np.float32)
                if self.tag_corner_rotation:
                    tag_corners = np.roll(
                        tag_corners,
                        -self.tag_corner_rotation,
                        axis=0
                    )
                layout[tag_id] = tag_corners
        return layout

    def _tag_id_for(self, row, col):
        id_row = row
        if self.id_origin == 'bottom_left':
            id_row = self.rows - 1 - row

        if self.id_order == 'row_major':
            return self.start_id + id_row * self.cols + col
        return self.start_id + col * self.rows + id_row

    def _process_image(self, index, total, image_path):
        image = cv2.imread(image_path, cv2.IMREAD_COLOR)
        if image is None:
            self._append_report(
                image_path,
                'read_failed',
                'Could not read image.',
                0,
                0,
                [],
                0,
                'none'
            )
            self.get_logger().warn(f'[{index}/{total}] read failed: {image_path}')
            return

        height, width = image.shape[:2]
        current_size = (width, height)
        if self.image_size is None:
            self.image_size = current_size
        elif self.image_size != current_size:
            self._append_report(
                image_path,
                'size_mismatch',
                f'Image size {current_size} != first image size {self.image_size}.',
                0,
                0,
                [],
                0,
                'none'
            )
            self.get_logger().warn(
                f'[{index}/{total}] size mismatch, skipped: {image_path}'
            )
            return

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected, detection_mode = self._detect_markers(gray)
        candidate = self._make_candidate(corners, ids)
        rejected_count = 0 if rejected is None else len(rejected)

        status = 'accepted' if candidate['valid'] else 'rejected'
        self._append_report(
            image_path,
            status,
            candidate['message'],
            len(candidate['detected_ids']),
            len(candidate['known_ids']),
            candidate['unknown_ids'],
            rejected_count,
            detection_mode
        )

        if candidate['valid']:
            self.object_samples.append(
                candidate['object_points'].reshape(-1, 1, 3).astype(np.float32)
            )
            self.image_samples.append(
                candidate['image_points'].reshape(-1, 1, 2).astype(np.float32)
            )
            self.accepted_images.append(image_path)

        if self.save_annotated_images:
            self._save_annotated_image(
                image,
                image_path,
                corners,
                ids,
                candidate,
                rejected_count,
                detection_mode,
                status
            )

        self.get_logger().info(
            f'[{index}/{total}] {status}: known={len(candidate["known_ids"])}, '
            f'detected={len(candidate["detected_ids"])}, '
            f'rejected_candidates={rejected_count}, file={image_path}'
        )

    def _detect_markers(self, gray_u8):
        if self.active_detection_backend == 'pupil_apriltags':
            return self._detect_markers_pupil(gray_u8)
        if self.active_detection_backend == 'auto':
            corners, ids, rejected, mode = self._detect_markers_pupil(gray_u8)
            if ids is not None and len(ids) > 0:
                return corners, ids, rejected, f'pupil_{mode}'
            corners, ids, rejected, mode = self._detect_markers_opencv(gray_u8)
            return corners, ids, rejected, f'opencv_{mode}'
        return self._detect_markers_opencv(gray_u8)

    def _detect_markers_opencv(self, gray_u8):
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray_u8,
            self.dictionary,
            parameters=self.detector_params
        )
        normal_count = 0 if ids is None else len(ids)

        if normal_count > 0 or not self.try_inverted_image:
            return corners, ids, rejected, 'normal'

        inverted = cv2.bitwise_not(gray_u8)
        inv_corners, inv_ids, inv_rejected = cv2.aruco.detectMarkers(
            inverted,
            self.dictionary,
            parameters=self.detector_params
        )
        inverted_count = 0 if inv_ids is None else len(inv_ids)

        if inverted_count > normal_count:
            return inv_corners, inv_ids, inv_rejected, 'inverted'
        return corners, ids, rejected, 'normal'

    def _detect_markers_pupil(self, gray_u8):
        detections = self.pupil_detector.detect(
            gray_u8,
            estimate_tag_pose=False
        )
        normal_count = len(detections)

        if normal_count > 0 or not self.try_inverted_image:
            corners, ids = self._pupil_detections_to_markers(detections)
            return corners, ids, [], 'normal'

        inverted = cv2.bitwise_not(gray_u8)
        inv_detections = self.pupil_detector.detect(
            inverted,
            estimate_tag_pose=False
        )
        if len(inv_detections) > normal_count:
            corners, ids = self._pupil_detections_to_markers(inv_detections)
            return corners, ids, [], 'inverted'

        corners, ids = self._pupil_detections_to_markers(detections)
        return corners, ids, [], 'normal'

    def _pupil_detections_to_markers(self, detections):
        if not detections:
            return [], None

        corners = []
        ids = []
        for detection in detections:
            corners.append(
                np.asarray(detection.corners, dtype=np.float32).reshape(1, 4, 2)
            )
            ids.append([int(detection.tag_id)])
        return corners, np.asarray(ids, dtype=np.int32)

    def _make_candidate(self, corners, ids):
        if ids is None or len(corners) == 0:
            return {
                'valid': False,
                'detected_ids': [],
                'known_ids': [],
                'unknown_ids': [],
                'object_points': None,
                'image_points': None,
                'message': 'No AprilTags detected.',
            }

        detected_ids = [int(tag_id) for tag_id in ids.reshape(-1)]
        known_pairs = []
        unknown_ids = []

        for tag_id, tag_corners in zip(detected_ids, corners):
            if tag_id not in self.board_layout:
                unknown_ids.append(tag_id)
                continue
            known_pairs.append((
                tag_id,
                self.board_layout[tag_id],
                tag_corners.reshape(4, 2).astype(np.float32)
            ))

        known_pairs.sort(key=lambda item: item[0])
        known_ids = [item[0] for item in known_pairs]

        if not known_pairs:
            return {
                'valid': False,
                'detected_ids': detected_ids,
                'known_ids': [],
                'unknown_ids': unknown_ids,
                'object_points': None,
                'image_points': None,
                'message': (
                    'Detected tags, but none match the configured board IDs. '
                    'Check start_id, id_order, and id_origin.'
                ),
            }

        object_points = np.vstack([item[1] for item in known_pairs])
        image_points = np.vstack([item[2] for item in known_pairs])
        valid = len(known_pairs) >= self.min_detected_tags

        if valid:
            message = 'Valid calibration image.'
        else:
            message = (
                f'Need at least {self.min_detected_tags} known tags; '
                f'got {len(known_pairs)}.'
            )

        return {
            'valid': valid,
            'detected_ids': detected_ids,
            'known_ids': known_ids,
            'unknown_ids': unknown_ids,
            'object_points': object_points,
            'image_points': image_points,
            'message': message,
        }

    def _append_report(
        self,
        image_path,
        status,
        message,
        detected_count,
        known_count,
        unknown_ids,
        rejected_count,
        detection_mode
    ):
        self.image_reports.append({
            'image_path': image_path,
            'status': status,
            'message': message,
            'detected_count': int(detected_count),
            'known_count': int(known_count),
            'unknown_ids': ' '.join(str(tag_id) for tag_id in unknown_ids),
            'rejected_candidates': int(rejected_count),
            'detection_backend': self.active_detection_backend,
            'detection_mode': detection_mode,
        })

    def _save_annotated_image(
        self,
        image,
        image_path,
        corners,
        ids,
        candidate,
        rejected_count,
        detection_mode,
        status
    ):
        annotated = image.copy()
        if ids is not None and len(corners) > 0:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            self._draw_tag_ids(annotated, corners, ids)

        lines = [
            f'{status}: {os.path.basename(image_path)}',
            (
                f'known={len(candidate["known_ids"])} '
                f'detected={len(candidate["detected_ids"])} '
                f'rejected={rejected_count} mode={detection_mode}'
            ),
            candidate['message'],
        ]
        self._draw_text_block(annotated, lines)

        stem, ext = os.path.splitext(os.path.basename(image_path))
        if not ext:
            ext = '.jpg'
        output_path = os.path.join(self.annotated_dir, f'{stem}_tags{ext}')
        cv2.imwrite(output_path, annotated)

    def _draw_tag_ids(self, image, corners, ids):
        for tag_corners, tag_id in zip(corners, ids.reshape(-1)):
            pts = tag_corners.reshape(4, 2)
            center = np.mean(pts, axis=0).astype(int)
            cv2.putText(
                image,
                str(int(tag_id)),
                (int(center[0]) + 6, int(center[1]) - 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
                cv2.LINE_AA
            )

    def _draw_text_block(self, image, lines):
        x = 12
        y = 30
        for index, line in enumerate(lines[:5]):
            color = (0, 255, 0) if index == 0 else (0, 255, 255)
            if 'rejected' in line or 'Need' in line or 'No AprilTags' in line:
                color = (0, 180, 255)
            cv2.putText(
                image,
                line[:120],
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                2,
                cv2.LINE_AA
            )
            y += 28

    def _save_image_report(self, timestamp):
        path = os.path.join(self.save_dir, f'offline_image_report_{timestamp}.csv')
        fieldnames = [
            'image_path',
            'status',
            'message',
            'detected_count',
            'known_count',
            'unknown_ids',
            'rejected_candidates',
            'detection_backend',
            'detection_mode',
        ]
        with open(path, 'w', newline='', encoding='utf-8') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            writer.writeheader()
            for row in self.image_reports:
                writer.writerow(row)
        return path

    def _run_calibration(self, timestamp):
        try:
            rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
                self.object_samples,
                self.image_samples,
                self.image_size,
                None,
                None
            )
        except cv2.error as exc:
            self.get_logger().error(f'OpenCV calibration failed: {exc}')
            return False

        per_view_errors = self._compute_per_view_errors(
            camera_matrix,
            dist_coeffs,
            rvecs,
            tvecs
        )
        fov = self._compute_fov(camera_matrix)
        self.calibration_result = {
            'rms': float(rms),
            'camera_matrix': camera_matrix,
            'dist_coeffs': dist_coeffs.reshape(-1),
            'per_view_errors': per_view_errors,
            'fov': fov,
        }
        result_path = self._save_calibration_result(timestamp)

        self.get_logger().info(
            f'Calibration finished. RMS reprojection error: {rms:.4f} px'
        )
        self.get_logger().info(
            f'FOV: horizontal={fov["horizontal_deg"]:.3f} deg, '
            f'vertical={fov["vertical_deg"]:.3f} deg'
        )
        self.get_logger().info(f'Saved calibration to: {result_path}')
        return True

    def _compute_fov(self, camera_matrix):
        width, height = self.image_size
        fx = float(camera_matrix[0, 0])
        fy = float(camera_matrix[1, 1])

        horizontal_rad = 2.0 * math.atan(float(width) / (2.0 * fx))
        vertical_rad = 2.0 * math.atan(float(height) / (2.0 * fy))
        diagonal_rad = 2.0 * math.atan(
            math.hypot(float(width), float(height))
            / (2.0 * math.sqrt(fx * fy))
        )

        return {
            'horizontal_deg': math.degrees(horizontal_rad),
            'vertical_deg': math.degrees(vertical_rad),
            'diagonal_deg': math.degrees(diagonal_rad),
            'fx_px': fx,
            'fy_px': fy,
            'image_width_px': int(width),
            'image_height_px': int(height),
        }

    def _compute_per_view_errors(self, camera_matrix, dist_coeffs, rvecs, tvecs):
        errors = []
        for object_points, image_points, rvec, tvec in zip(
            self.object_samples,
            self.image_samples,
            rvecs,
            tvecs
        ):
            projected, _ = cv2.projectPoints(
                object_points,
                rvec,
                tvec,
                camera_matrix,
                dist_coeffs
            )
            error = cv2.norm(image_points, projected, cv2.NORM_L2)
            error /= math.sqrt(len(projected))
            errors.append(float(error))
        return errors

    def _save_calibration_result(self, timestamp):
        path = os.path.join(self.save_dir, f'{self.output_prefix}_{timestamp}.yaml')

        camera_matrix = self.calibration_result['camera_matrix']
        dist_coeffs = self.calibration_result['dist_coeffs']
        projection = np.array([
            camera_matrix[0, 0], 0.0, camera_matrix[0, 2], 0.0,
            0.0, camera_matrix[1, 1], camera_matrix[1, 2], 0.0,
            0.0, 0.0, 1.0, 0.0,
        ], dtype=np.float64)

        width, height = self.image_size
        with open(path, 'w', encoding='utf-8') as yaml_file:
            yaml_file.write('image_width: {}\n'.format(width))
            yaml_file.write('image_height: {}\n'.format(height))
            yaml_file.write('camera_name: aprilgrid_offline_calibrated_camera\n')
            yaml_file.write('distortion_model: plumb_bob\n')
            yaml_file.write('camera_matrix:\n')
            yaml_file.write('  rows: 3\n')
            yaml_file.write('  cols: 3\n')
            yaml_file.write(
                '  data: {}\n'.format(self._format_list(camera_matrix.reshape(-1)))
            )
            yaml_file.write('distortion_coefficients:\n')
            yaml_file.write('  rows: 1\n')
            yaml_file.write('  cols: {}\n'.format(len(dist_coeffs)))
            yaml_file.write('  data: {}\n'.format(self._format_list(dist_coeffs)))
            yaml_file.write('rectification_matrix:\n')
            yaml_file.write('  rows: 3\n')
            yaml_file.write('  cols: 3\n')
            yaml_file.write(
                '  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n'
            )
            yaml_file.write('projection_matrix:\n')
            yaml_file.write('  rows: 3\n')
            yaml_file.write('  cols: 4\n')
            yaml_file.write('  data: {}\n'.format(self._format_list(projection)))
            yaml_file.write('calibration_report:\n')
            yaml_file.write(
                '  rms_reprojection_error: {:.12g}\n'.format(
                    self.calibration_result['rms']
                )
            )
            yaml_file.write('  sample_count: {}\n'.format(len(self.object_samples)))
            yaml_file.write(
                '  per_view_errors: {}\n'.format(
                    self._format_list(self.calibration_result['per_view_errors'])
                )
            )
            yaml_file.write('  accepted_images:\n')
            for image_path in self.accepted_images:
                yaml_file.write('    - {}\n'.format(image_path))
            fov = self.calibration_result['fov']
            yaml_file.write('field_of_view:\n')
            yaml_file.write(
                '  horizontal_deg: {:.12g}\n'.format(fov['horizontal_deg'])
            )
            yaml_file.write('  vertical_deg: {:.12g}\n'.format(fov['vertical_deg']))
            yaml_file.write('  diagonal_deg: {:.12g}\n'.format(fov['diagonal_deg']))
            yaml_file.write('  fx_px: {:.12g}\n'.format(fov['fx_px']))
            yaml_file.write('  fy_px: {:.12g}\n'.format(fov['fy_px']))
            yaml_file.write('  image_width_px: {}\n'.format(fov['image_width_px']))
            yaml_file.write('  image_height_px: {}\n'.format(fov['image_height_px']))
            yaml_file.write('aprilgrid:\n')
            yaml_file.write('  tag_family: {}\n'.format(self.tag_family))
            yaml_file.write(
                '  detection_backend: {}\n'.format(
                    self.active_detection_backend
                )
            )
            yaml_file.write('  rows: {}\n'.format(self.rows))
            yaml_file.write('  cols: {}\n'.format(self.cols))
            yaml_file.write('  tag_size: {:.12g}\n'.format(self.tag_size))
            yaml_file.write('  tag_spacing: {:.12g}\n'.format(self.tag_spacing))
            yaml_file.write('  start_id: {}\n'.format(self.start_id))
            yaml_file.write('  id_order: {}\n'.format(self.id_order))
            yaml_file.write('  id_origin: {}\n'.format(self.id_origin))
            yaml_file.write(
                '  tag_corner_rotation: {}\n'.format(self.tag_corner_rotation)
            )
            yaml_file.write('  origin: {}\n'.format(self.origin))
            yaml_file.write('offline_calibration:\n')
            yaml_file.write('  image_dir: {}\n'.format(self.image_dir))
            yaml_file.write('  image_glob: {}\n'.format(self.image_glob))
            yaml_file.write('  min_detected_tags: {}\n'.format(
                self.min_detected_tags
            ))
            yaml_file.write('  annotated_dir: {}\n'.format(self.annotated_dir))
        return path

    def _format_list(self, values):
        return '[' + ', '.join('{:.12g}'.format(float(v)) for v in values) + ']'


def main(args=None):
    rclpy.init(args=args)
    node = AprilGridOfflineCalibrationNode()
    try:
        success = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == '__main__':
    main()
