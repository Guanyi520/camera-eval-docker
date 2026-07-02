#!/usr/bin/env python3

import math
import os
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, String

from camera_eval_pkg.image_utils import (
    cv_image_to_display_bgr,
    cv_image_to_gray,
    gray_to_display_u8,
)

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


class AprilGridCalibrationNode(Node):
    def __init__(self):
        super().__init__('aprilgrid_calibration_node')

        self._declare_parameters()
        self._read_parameters()

        self.bridge = CvBridge()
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
        self.sample_infos = []
        self.image_size = None
        self.last_frame_time = None
        self.last_sample_time = None
        self.last_sample_signature = None
        self.last_candidate = None
        self.frame_count = 0
        self.calibrated = False
        self.calibration_result = None
        self.window_failed = False

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )
        self.debug_pub = self.create_publisher(
            Image,
            self.debug_image_topic,
            10
        )
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.camera_info_pub = self.create_publisher(
            CameraInfo,
            self.camera_info_topic,
            10
        )
        self.horizontal_fov_pub = self.create_publisher(
            Float32,
            self.horizontal_fov_topic,
            10
        )
        self.vertical_fov_pub = self.create_publisher(
            Float32,
            self.vertical_fov_topic,
            10
        )
        self.status_timer = self.create_timer(2.0, self.status_timer_callback)

        self.get_logger().info('AprilGrid calibration node started.')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(
            f'Board: {self.rows}x{self.cols}, family={self.tag_family}, '
            f'tag_size={self.tag_size:.6f}m, tag_spacing={self.tag_spacing:.3f}, '
            f'start_id={self.start_id}, id_order={self.id_order}, '
            f'id_origin={self.id_origin}, '
            f'tag_corner_rotation={self.tag_corner_rotation}'
        )
        self.get_logger().info(
            f'Capture target: {self.sample_count} samples, '
            f'min_detected_tags={self.min_detected_tags}, '
            f'auto_capture={self.auto_capture}'
        )
        self.get_logger().info(
            f'try_inverted_image={self.try_inverted_image}'
        )
        self.get_logger().info(
            f'detection_backend={self.active_detection_backend} '
            f'(requested={self.detection_backend})'
        )

    def _declare_parameters(self):
        self.declare_parameter('image_topic', '/image_raw')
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

        self.declare_parameter('sample_count', 60)
        self.declare_parameter('min_calibration_samples', 15)
        self.declare_parameter('min_detected_tags', 8)
        self.declare_parameter('auto_capture', True)
        self.declare_parameter('min_sample_interval_sec', 0.6)
        self.declare_parameter('min_motion_px', 45.0)
        self.declare_parameter('min_area_change_ratio', 0.10)
        self.declare_parameter('try_inverted_image', True)
        self.declare_parameter('detection_backend', 'opencv')
        self.declare_parameter('pupil_quad_decimate', 1.0)
        self.declare_parameter('pupil_quad_sigma', 0.0)
        self.declare_parameter('pupil_refine_edges', True)
        self.declare_parameter('pupil_decode_sharpening', 0.25)
        self.declare_parameter('pupil_nthreads', 2)

        self.declare_parameter(
            'debug_image_topic',
            '/aprilgrid_calibration/debug_image'
        )
        self.declare_parameter(
            'status_topic',
            '/aprilgrid_calibration/status'
        )
        self.declare_parameter(
            'camera_info_topic',
            '/aprilgrid_calibration/camera_info'
        )
        self.declare_parameter(
            'horizontal_fov_topic',
            '/aprilgrid_calibration/horizontal_fov_deg'
        )
        self.declare_parameter(
            'vertical_fov_topic',
            '/aprilgrid_calibration/vertical_fov_deg'
        )
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'AprilGrid calibration')
        self.declare_parameter(
            'save_dir',
            '~/ros2_ws/results/aprilgrid_calibration'
        )

    def _read_parameters(self):
        self.image_topic = self.get_parameter('image_topic').value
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

        self.sample_count = max(1, int(self.get_parameter('sample_count').value))
        self.min_calibration_samples = max(
            3,
            int(self.get_parameter('min_calibration_samples').value)
        )
        self.min_detected_tags = max(
            1,
            int(self.get_parameter('min_detected_tags').value)
        )
        self.auto_capture = as_bool(self.get_parameter('auto_capture').value)
        self.min_sample_interval_sec = max(
            0.0,
            float(self.get_parameter('min_sample_interval_sec').value)
        )
        self.min_motion_px = max(
            0.0,
            float(self.get_parameter('min_motion_px').value)
        )
        self.min_area_change_ratio = max(
            0.0,
            float(self.get_parameter('min_area_change_ratio').value)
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

        self.debug_image_topic = self.get_parameter('debug_image_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.horizontal_fov_topic = self.get_parameter(
            'horizontal_fov_topic'
        ).value
        self.vertical_fov_topic = self.get_parameter(
            'vertical_fov_topic'
        ).value
        self.show_window = as_bool(self.get_parameter('show_window').value)
        self.window_name = self.get_parameter('window_name').value
        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').value)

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

    def image_callback(self, msg):
        self.frame_count += 1
        self.last_frame_time = self.get_clock().now()

        try:
            cv_image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )
            gray = cv_image_to_gray(cv_image, msg.encoding)
            gray_u8 = gray_to_display_u8(gray)
            debug_image = cv_image_to_display_bgr(cv_image, msg.encoding, gray)
        except Exception as exc:
            self.get_logger().error(f'Image conversion failed: {exc}')
            return

        height, width = gray_u8.shape[:2]
        current_size = (width, height)
        if self.image_size is None:
            self.image_size = current_size
        elif self.image_size != current_size:
            self.get_logger().warn(
                f'Image size changed from {self.image_size} to {current_size}; '
                'skipping this frame.'
            )
            return

        try:
            corners, ids, rejected, detection_mode = self._detect_markers(gray_u8)
        except Exception as exc:
            self.get_logger().error(f'AprilTag detection failed: {exc}')
            return

        candidate = self._make_candidate(corners, ids)
        candidate['detection_mode'] = detection_mode
        candidate['rejected_count'] = 0 if rejected is None else len(rejected)
        self.last_candidate = candidate

        auto_added = False
        if self.auto_capture and not self.calibrated:
            auto_added = self._try_add_sample(candidate, source='auto')

        self._draw_debug_image(
            debug_image,
            corners,
            ids,
            rejected,
            candidate,
            auto_added
        )
        self._publish_debug_image(debug_image, msg.header)
        self._publish_status(candidate)
        self._publish_camera_info()
        self._handle_window(debug_image, candidate)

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
                'signature': None,
                'message': 'No AprilTags detected.',
            }

        detected_ids = [int(tag_id) for tag_id in ids.reshape(-1)]
        known_pairs = []
        unknown_ids = []

        for tag_id, tag_corners in zip(detected_ids, corners):
            if tag_id not in self.board_layout:
                unknown_ids.append(tag_id)
                continue

            image_corners = tag_corners.reshape(4, 2).astype(np.float32)
            object_corners = self.board_layout[tag_id]
            known_pairs.append((tag_id, object_corners, image_corners))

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
                'signature': None,
                'message': (
                    'Detected tags, but none match the configured board IDs. '
                    'Check start_id and id_order.'
                ),
            }

        object_points = np.vstack([item[1] for item in known_pairs])
        image_points = np.vstack([item[2] for item in known_pairs])
        signature = self._make_sample_signature(image_points, len(known_pairs))
        valid = len(known_pairs) >= self.min_detected_tags

        if valid:
            message = 'Valid calibration frame.'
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
            'signature': signature,
            'message': message,
        }

    def _make_sample_signature(self, image_points, tag_count):
        min_xy = np.min(image_points, axis=0)
        max_xy = np.max(image_points, axis=0)
        center = np.mean(image_points, axis=0)
        width = max(1.0, float(max_xy[0] - min_xy[0]))
        height = max(1.0, float(max_xy[1] - min_xy[1]))
        area = width * height
        return {
            'center_x': float(center[0]),
            'center_y': float(center[1]),
            'area': float(area),
            'tag_count': int(tag_count),
        }

    def _try_add_sample(self, candidate, source='auto', force=False):
        if self.calibrated:
            return False
        if not candidate['valid']:
            return False
        if len(self.object_samples) >= self.sample_count:
            return False

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if source == 'auto' and not force:
            if self.last_sample_time is not None:
                dt = now_sec - self.last_sample_time
                if dt < self.min_sample_interval_sec:
                    return False
            if not self._is_different_view(candidate['signature']):
                return False

        object_points = candidate['object_points'].reshape(-1, 1, 3)
        image_points = candidate['image_points'].reshape(-1, 1, 2)
        self.object_samples.append(object_points.astype(np.float32))
        self.image_samples.append(image_points.astype(np.float32))
        self.sample_infos.append({
            'known_tag_count': len(candidate['known_ids']),
            'point_count': int(len(candidate['known_ids']) * 4),
            'source': source,
        })
        self.last_sample_time = now_sec
        self.last_sample_signature = candidate['signature']

        self.get_logger().info(
            f'Captured sample {len(self.object_samples)}/{self.sample_count} '
            f'from {source}: {len(candidate["known_ids"])} tags, '
            f'{len(candidate["known_ids"]) * 4} corners.'
        )

        if len(self.object_samples) >= self.sample_count:
            self._run_calibration()

        return True

    def _is_different_view(self, signature):
        if self.last_sample_signature is None:
            return True

        dx = signature['center_x'] - self.last_sample_signature['center_x']
        dy = signature['center_y'] - self.last_sample_signature['center_y']
        motion_px = math.hypot(dx, dy)

        previous_area = max(1.0, self.last_sample_signature['area'])
        area_change = abs(signature['area'] - previous_area) / previous_area

        return (
            motion_px >= self.min_motion_px
            or area_change >= self.min_area_change_ratio
        )

    def _run_calibration(self):
        if self.calibrated:
            return
        if len(self.object_samples) < self.min_calibration_samples:
            self.get_logger().warn(
                f'Need at least {self.min_calibration_samples} samples before '
                f'calibration; got {len(self.object_samples)}.'
            )
            return
        if self.image_size is None:
            self.get_logger().warn('No image size available for calibration.')
            return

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
            return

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
            'rvecs': rvecs,
            'tvecs': tvecs,
            'per_view_errors': per_view_errors,
            'fov': fov,
            'path': '',
        }
        self.calibration_result['path'] = self._save_calibration_result()
        self.calibrated = True

        self.get_logger().info(
            f'Calibration finished. RMS reprojection error: {rms:.4f} px'
        )
        self.get_logger().info(
            f'FOV: horizontal={fov["horizontal_deg"]:.3f} deg, '
            f'vertical={fov["vertical_deg"]:.3f} deg'
        )
        self.get_logger().info(
            f'Saved calibration to: {self.calibration_result["path"]}'
        )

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

    def _save_calibration_result(self):
        os.makedirs(self.save_dir, exist_ok=True)
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.save_dir, f'aprilgrid_camera_{timestamp}.yaml')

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
            yaml_file.write('camera_name: aprilgrid_calibrated_camera\n')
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
            yaml_file.write(
                '  data: {}\n'.format(self._format_list(dist_coeffs))
            )
            yaml_file.write('rectification_matrix:\n')
            yaml_file.write('  rows: 3\n')
            yaml_file.write('  cols: 3\n')
            yaml_file.write('  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n')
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
            fov = self.calibration_result['fov']
            yaml_file.write('field_of_view:\n')
            yaml_file.write(
                '  horizontal_deg: {:.12g}\n'.format(fov['horizontal_deg'])
            )
            yaml_file.write(
                '  vertical_deg: {:.12g}\n'.format(fov['vertical_deg'])
            )
            yaml_file.write(
                '  diagonal_deg: {:.12g}\n'.format(fov['diagonal_deg'])
            )
            yaml_file.write('  fx_px: {:.12g}\n'.format(fov['fx_px']))
            yaml_file.write('  fy_px: {:.12g}\n'.format(fov['fy_px']))
            yaml_file.write(
                '  image_width_px: {}\n'.format(fov['image_width_px'])
            )
            yaml_file.write(
                '  image_height_px: {}\n'.format(fov['image_height_px'])
            )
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
                '  tag_corner_rotation: {}\n'.format(
                    self.tag_corner_rotation
                )
            )
            yaml_file.write('  origin: {}\n'.format(self.origin))
        return path

    def _format_list(self, values):
        return '[' + ', '.join('{:.12g}'.format(float(v)) for v in values) + ']'

    def _draw_debug_image(
        self,
        image,
        corners,
        ids,
        rejected,
        candidate,
        auto_added
    ):
        if ids is not None and len(corners) > 0:
            cv2.aruco.drawDetectedMarkers(image, corners, ids)
            self._draw_tag_ids(image, corners, ids)

        if rejected is not None and len(rejected) > 0:
            pass

        lines = [
            'AprilGrid calibration',
            (
                f'samples: {len(self.object_samples)}/{self.sample_count} | '
                f'known tags: {len(candidate["known_ids"])} | '
                f'detected ids: {len(candidate["detected_ids"])}'
            ),
            (
                f'detect mode: {candidate.get("detection_mode", "normal")} | '
                f'backend: {self.active_detection_backend} | '
                f'rejected candidates: {candidate.get("rejected_count", 0)}'
            ),
            (
                f'board ids: {self.id_origin}, '
                f'{self.id_order}, start_id={self.start_id}, '
                f'corner_rot={self.tag_corner_rotation}'
            ),
            candidate['message'],
        ]

        if candidate['unknown_ids']:
            unknown = candidate['unknown_ids'][:10]
            lines.append(f'unknown ids for this board config: {unknown}')

        if auto_added:
            lines.append('captured current frame')

        if self.calibrated and self.calibration_result:
            fov = self.calibration_result['fov']
            lines.append(
                'CALIBRATED | RMS {:.4f}px'.format(
                    self.calibration_result['rms']
                )
            )
            lines.append(
                'FOV H {:.2f} deg | V {:.2f} deg'.format(
                    fov['horizontal_deg'],
                    fov['vertical_deg']
                )
            )
            lines.append(self.calibration_result['path'])
        else:
            mode = 'auto' if self.auto_capture else 'manual'
            lines.append(
                f'mode: {mode} | Space: capture | c: calibrate | r: reset | q: quit'
            )

        self._draw_text_block(image, lines)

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
        for index, line in enumerate(lines[:8]):
            color = (0, 255, 0) if index == 0 else (0, 255, 255)
            if 'CALIBRATED' in line:
                color = (0, 255, 0)
            if 'Need' in line or 'unknown' in line or 'Detected tags' in line:
                color = (0, 180, 255)
            cv2.putText(
                image,
                line[:110],
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                color,
                2,
                cv2.LINE_AA
            )
            y += 24

    def _handle_window(self, image, candidate):
        if not self.show_window or self.window_failed:
            return

        try:
            cv2.imshow(self.window_name, image)
            key = cv2.waitKey(1) & 0xFF
        except Exception as exc:
            self.window_failed = True
            self.get_logger().warn(
                f'OpenCV window failed: {exc}. '
                f'Use rqt_image_view on {self.debug_image_topic} instead.'
            )
            return

        if key in (27, ord('q')):
            self.get_logger().info('Close requested from OpenCV window.')
            rclpy.shutdown()
        elif key == ord(' '):
            self._try_add_sample(candidate, source='manual', force=True)
        elif key == ord('c'):
            self._run_calibration()
        elif key == ord('r'):
            self._reset_samples()

    def _reset_samples(self):
        self.object_samples.clear()
        self.image_samples.clear()
        self.sample_infos.clear()
        self.last_sample_time = None
        self.last_sample_signature = None
        self.calibrated = False
        self.calibration_result = None
        self.get_logger().info('Calibration samples reset.')

    def status_timer_callback(self):
        publisher_count = self.count_publishers(self.image_topic)
        if self.frame_count == 0:
            text = (
                f'Waiting for images on {self.image_topic}; '
                f'publishers={publisher_count}'
            )
            self.get_logger().warn(text)
            self._publish_waiting_image(text)
            self._publish_status(None, text)
            return

        if self.last_frame_time is None:
            return

        now = self.get_clock().now()
        age = (now - self.last_frame_time).nanoseconds / 1e9
        if age > 2.0:
            text = (
                f'No new image for {age:.1f}s on {self.image_topic}; '
                f'publishers={publisher_count}'
            )
            self.get_logger().warn(text)
            self._publish_waiting_image(text)
            self._publish_status(None, text)

    def _publish_waiting_image(self, text):
        image = np.zeros((480, 960, 3), dtype=np.uint8)
        lines = [
            'AprilGrid calibration',
            text,
            'The node is not receiving image frames.',
            'Check image_topic or start the camera node.',
        ]
        self._draw_text_block(image, lines)
        self._publish_debug_image(image)
        if self.show_window and not self.window_failed:
            self._handle_window(image, self.last_candidate or {
                'valid': False,
                'known_ids': [],
                'detected_ids': [],
                'unknown_ids': [],
                'message': text,
            })

    def _publish_debug_image(self, image, header=None):
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        if header is not None:
            msg.header = header
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.debug_pub.publish(msg)

    def _publish_status(self, candidate=None, message=None):
        if candidate is not None:
            message = candidate['message']
            detected = len(candidate['detected_ids'])
            known = len(candidate['known_ids'])
            unknown = len(candidate['unknown_ids'])
        else:
            detected = 0
            known = 0
            unknown = 0
            message = message or ''

        status = String()
        status.data = (
            f'samples={len(self.object_samples)}/{self.sample_count}; '
            f'detected_tags={detected}; known_tags={known}; '
            f'unknown_tags={unknown}; calibrated={self.calibrated}; '
            f'{self._format_fov_status()}'
            f'message="{message}"'
        )
        self.status_pub.publish(status)

    def _format_fov_status(self):
        if not self.calibrated or self.calibration_result is None:
            return ''

        fov = self.calibration_result['fov']
        return (
            f'horizontal_fov_deg={fov["horizontal_deg"]:.6f}; '
            f'vertical_fov_deg={fov["vertical_deg"]:.6f}; '
        )

    def _publish_camera_info(self):
        if not self.calibrated or self.calibration_result is None:
            return
        if self.image_size is None:
            return

        camera_matrix = self.calibration_result['camera_matrix']
        dist_coeffs = self.calibration_result['dist_coeffs']
        width, height = self.image_size

        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.width = int(width)
        msg.height = int(height)
        msg.distortion_model = 'plumb_bob'
        msg.d = [float(value) for value in dist_coeffs]
        msg.k = [float(value) for value in camera_matrix.reshape(-1)]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [
            float(camera_matrix[0, 0]), 0.0, float(camera_matrix[0, 2]), 0.0,
            0.0, float(camera_matrix[1, 1]), float(camera_matrix[1, 2]), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        self.camera_info_pub.publish(msg)
        self._publish_fov()

    def _publish_fov(self):
        if not self.calibrated or self.calibration_result is None:
            return

        fov = self.calibration_result['fov']

        horizontal_msg = Float32()
        horizontal_msg.data = float(fov['horizontal_deg'])
        self.horizontal_fov_pub.publish(horizontal_msg)

        vertical_msg = Float32()
        vertical_msg.data = float(fov['vertical_deg'])
        self.vertical_fov_pub.publish(vertical_msg)

    def destroy_node(self):
        if self.show_window and not self.window_failed:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    try:
        node = AprilGridCalibrationNode()
    except Exception as exc:
        temp_node = Node('aprilgrid_calibration_node_init_error')
        temp_node.get_logger().error(str(exc))
        temp_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    if rclpy.ok():
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
