#!/usr/bin/env python3
import argparse
import csv
import json
import mimetypes
import os
import re
import shlex
import signal
import subprocess
import threading
import time
from collections import deque
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote, urlparse

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, Int32, String


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[2]
BEIJING_TZ = timezone(timedelta(hours=8), 'Asia/Shanghai')

DEFAULT_IMAGE_TOPIC = '/image_raw'
DEFAULT_VIDEO_DEVICE = '/dev/video0'
DEFAULT_SAMPLE_COUNT = 5
DEFAULT_APRILGRID_SAMPLE_COUNT = 10
DEFAULT_APRILGRID_MIN_TAGS = 6
DEFAULT_SHARPNESS_SAMPLE_COUNT = 30
DEFAULT_MTF50_SAMPLE_COUNT = 30
DEFAULT_SNR_SAMPLE_COUNT = 30
DEFAULT_IR_FILL_SAMPLE_COUNT = 30
DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT = 30
DEFAULT_DYNAMIC_RANGE_SAT_THRESHOLD = 245
DEFAULT_DYNAMIC_RANGE_DARK_THRESHOLD = 30
RESPONSE_TOPIC_PREFIX = '/camera_eval_web/response_time'
DELAY_TOPIC = f'{RESPONSE_TOPIC_PREFIX}/delay_ms'
AVERAGE_TOPIC = f'{RESPONSE_TOPIC_PREFIX}/average_delay_ms'
VALID_SAMPLES_TOPIC = f'{RESPONSE_TOPIC_PREFIX}/valid_samples'
OVERLAY_TOPIC = f'{RESPONSE_TOPIC_PREFIX}/overlay_image'
APRILGRID_TOPIC_PREFIX = '/camera_eval_web/aprilgrid'
APRILGRID_DEBUG_TOPIC = f'{APRILGRID_TOPIC_PREFIX}/debug_image'
APRILGRID_STATUS_TOPIC = f'{APRILGRID_TOPIC_PREFIX}/status'
APRILGRID_CAMERA_INFO_TOPIC = f'{APRILGRID_TOPIC_PREFIX}/camera_info'
APRILGRID_HORIZONTAL_FOV_TOPIC = f'{APRILGRID_TOPIC_PREFIX}/horizontal_fov_deg'
APRILGRID_VERTICAL_FOV_TOPIC = f'{APRILGRID_TOPIC_PREFIX}/vertical_fov_deg'
SHARPNESS_TOPIC_PREFIX = '/camera_eval_web/sharpness'
SHARPNESS_RESULT_TOPIC = f'{SHARPNESS_TOPIC_PREFIX}/laplacian_variance'
SHARPNESS_OVERLAY_TOPIC = f'{SHARPNESS_TOPIC_PREFIX}/overlay_image'
MTF50_TOPIC_PREFIX = '/camera_eval_web/mtf50'
MTF50_RESULT_TOPIC = f'{MTF50_TOPIC_PREFIX}/value'
MTF50_OVERLAY_TOPIC = f'{MTF50_TOPIC_PREFIX}/overlay_image'
SNR_TOPIC_PREFIX = '/camera_eval_web/snr'
IR_FILL_TOPIC_PREFIX = '/camera_eval_web/ir_fill'
IR_FILL_BRIGHTNESS_TOPIC = f'{IR_FILL_TOPIC_PREFIX}/brightness_mean'
IR_FILL_UNIFORMITY_TOPIC = f'{IR_FILL_TOPIC_PREFIX}/effective_uniformity'
CSV_ROOTS = (
    (WORKSPACE / 'results' / 'response_time').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'response_time').resolve(strict=False),
)
APRILGRID_ROOTS = (
    (WORKSPACE / 'results' / 'aprilgrid_calibration').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'aprilgrid_calibration').resolve(strict=False),
)
SHARPNESS_ROOTS = (
    (WORKSPACE / 'results' / 'sharpness').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'sharpness').resolve(strict=False),
)
MTF50_ROOTS = (
    (WORKSPACE / 'results' / 'mtf50').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'mtf50').resolve(strict=False),
)
SNR_ROOTS = (
    (WORKSPACE / 'results' / 'snr').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'snr').resolve(strict=False),
)
IR_FILL_ROOTS = (
    (WORKSPACE / 'results' / 'ir_fill').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'ir_fill').resolve(strict=False),
)
DYNAMIC_RANGE_ROOTS = (
    (WORKSPACE / 'results' / 'dynamic_range').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results' / 'dynamic_range').resolve(strict=False),
)
RESULTSNEW_ROOT = (WORKSPACE / 'resultsnew').resolve(strict=False)
TEST_IMAGE_ROOT = (WORKSPACE / 'images').resolve(strict=False)
TEST_IMAGE_SEARCH_ROOTS = (
    (WORKSPACE / 'results').resolve(strict=False),
    (Path.home() / 'ros2_ws' / 'results').resolve(strict=False),
)
TEST_IMAGE_SUFFIXES = {'.bmp', '.jpeg', '.jpg', '.png'}
TEST_IMAGE_FRAME_KINDS = {
    'aprilgrid_calibration': ('aprilgrid', 'camera'),
    'response_time': ('overlay', 'camera'),
    'sharpness': ('sharpness', 'camera'),
    'mtf50': ('mtf50', 'camera'),
    'snr': ('camera',),
    'ir_fill': ('camera',),
    'dynamic_range': ('dynamic_range', 'camera'),
}
RESULTSNEW_METRICS = {
    'aprilgrid_calibration': ('aprilgrid_calibration', 'AprilGrid 标定'),
    'response_time': ('response_time', '响应时间评估'),
    'sharpness': ('sharpness', '清晰度测试'),
    'mtf50': ('mtf50', 'MTF50 测试'),
    'snr': ('snr', '信噪比测试'),
    'ir_fill': ('ir_fill', '红外补光测试'),
    'dynamic_range': ('dynamic_range', '动态范围测试'),
}
RESULTSNEW_ALIASES = {
    'aprilgrid': 'aprilgrid_calibration',
    'april': 'aprilgrid_calibration',
    'calibration': 'aprilgrid_calibration',
    'cal': 'aprilgrid_calibration',
    'response': 'response_time',
    'rt': 'response_time',
    'mtf50': 'mtf50',
    'mtf': 'mtf50',
    'ir': 'ir_fill',
    'irfill': 'ir_fill',
    'dynamic': 'dynamic_range',
    'dr': 'dynamic_range',
}
USB_CAM_PIXEL_FORMATS = {
    'mjpg': 'mjpeg2rgb',
    'mjpeg': 'mjpeg2rgb',
    'yuyv': 'yuyv2rgb',
    'yuy2': 'yuyv2rgb',
    'uyvy': 'uyvy2rgb',
    'rgb3': 'rgb8',
    'rgb24': 'rgb8',
    'grey': 'mono8',
    'gray': 'mono8',
    'y800': 'mono8',
    'y16': 'mono16',
}

SAMPLE_RE = re.compile(
    r'Sample\s+(\d+)\s*/\s*(\d+)\s*:\s*delay=([-+]?\d+(?:\.\d+)?)\s*ms',
    re.I,
)
RESULT_RE = re.compile(
    r'Response time result:\s*count=(\d+),\s*avg=([-+]?\d+(?:\.\d+)?)\s*ms,'
    r'\s*std=([-+]?\d+(?:\.\d+)?)\s*ms,\s*min=([-+]?\d+(?:\.\d+)?)\s*ms,'
    r'\s*max=([-+]?\d+(?:\.\d+)?)\s*ms',
    re.I,
)
CSV_RE = re.compile(r'CSV saved to:\s*(.+)$', re.I)
APRILGRID_SAMPLE_RE = re.compile(
    r'Captured sample\s+(\d+)\s*/\s*(\d+).*?:\s*(\d+)\s+tags,\s*(\d+)\s+corners',
    re.I,
)
APRILGRID_RMS_RE = re.compile(
    r'Calibration finished\.\s*RMS reprojection error:\s*([-+]?\d+(?:\.\d+)?)\s*px',
    re.I,
)
APRILGRID_FOV_RE = re.compile(
    r'FOV:\s*horizontal=([-+]?\d+(?:\.\d+)?)\s*deg,\s*vertical=([-+]?\d+(?:\.\d+)?)\s*deg',
    re.I,
)
APRILGRID_PATH_RE = re.compile(r'Saved calibration to:\s*(.+)$', re.I)
SHARPNESS_SAMPLE_RE = re.compile(r'Collected frame\s+(\d+)\s*/\s*(\d+)', re.I)
SHARPNESS_FRAMES_RE = re.compile(r'Frames used:\s*(\d+)', re.I)
SHARPNESS_ROI_RE = re.compile(
    r'ROI:\s*x=(\d+),\s*y=(\d+),\s*w=(\d+),\s*h=(\d+),\s*mode=([A-Za-z0-9_]+)',
    re.I,
)
SHARPNESS_VALUE_RE = re.compile(
    r'Laplacian variance:\s*([-+]?\d+(?:\.\d+)?)',
    re.I,
)
MTF50_RESULT_RE = re.compile(
    r'MTF50 capture result:\s*mean=([-+]?\d+(?:\.\d+)?)\s*cyc/pix,\s*'
    r'std=([-+]?\d+(?:\.\d+)?),\s*'
    r'valid_samples=(\d+)\s*/\s*(\d+)',
    re.I,
)
MTF50_INVALID_RE = re.compile(
    r'MTF50 capture finished but no valid result\.\s*'
    r'valid_samples=(\d+)\s*/\s*(\d+)',
    re.I,
)
MTF50_ROI_RE = re.compile(
    r'ROI\s+(?:locked|confirmed):\s*mode=([A-Za-z0-9_]+),\s*'
    r'x=(\d+),\s*y=(\d+),\s*w=(\d+),\s*h=(\d+)',
    re.I,
)
SHARPNESS_STATS_RE = re.compile(
    r'Frame score mean/std/min/max:\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SHARPNESS_AVG_ROI_RE = re.compile(
    r'Avg ROI Laplacian variance:\s*([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SHARPNESS_CSV_RE = re.compile(
    r'(?:CSV saved to|CSV log saved to|CSV result file):\s*(.+)$',
    re.I,
)
SNR_SAMPLE_RE = re.compile(r'Collected frame\s+(\d+)\s*/\s*(\d+)', re.I)
SNR_FRAMES_RE = re.compile(r'Frames used:\s*(\d+)', re.I)
SNR_ROI_RE = re.compile(
    r'ROI:\s*x=(\d+),\s*y=(\d+),\s*w=(\d+),\s*h=(\d+),\s*mode=([A-Za-z0-9_]+)',
    re.I,
)
SNR_SIGNAL_RE = re.compile(r'Signal mean gray:\s*([-+]?\d+(?:\.\d+)?)', re.I)
SNR_NOISE_RE = re.compile(r'Noise mean std:\s*([-+]?\d+(?:\.\d+)?)', re.I)
SNR_FRAME_MEAN_RE = re.compile(
    r'Frame ROI mean avg/std:\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SNR_FRAME_NOISE_RE = re.compile(
    r'Frame noise std avg/std:\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SNR_FRAME_SNR_RE = re.compile(
    r'Frame SNR avg/std:\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SNR_FRAME_SNR_DB_RE = re.compile(
    r'Frame SNR\(dB\) avg/std:\s*'
    r'([-+]?\d+(?:\.\d+)?)\s*/\s*'
    r'([-+]?\d+(?:\.\d+)?)',
    re.I,
)
SNR_LINEAR_RE = re.compile(r'\bSNR:\s*([-+]?\d+(?:\.\d+)?)', re.I)
SNR_DB_RE = re.compile(r'SNR\(dB\):\s*([-+]?\d+(?:\.\d+)?)\s*dB', re.I)
SNR_METHOD_RE = re.compile(r'SNR method:\s*(.+)$', re.I)
SNR_CSV_RE = re.compile(r'(?:CSV saved to|CSV result file):\s*(.+)$', re.I)
IR_FILL_SAMPLE_RE = re.compile(r'Collected frame\s+(\d+)\s*/\s*(\d+)', re.I)
IR_FILL_FRAMES_RE = re.compile(r'Frames used:\s*(\d+)', re.I)
IR_FILL_ROI_RE = re.compile(
    r'ROI:\s*x=(\d+),\s*y=(\d+),\s*w=(\d+),\s*h=(\d+),\s*mode=([A-Za-z0-9_]+)',
    re.I,
)
IR_FILL_BRIGHTNESS_RE = re.compile(
    r'Brightness mean:\s*([-+]?\d+(?:\.\d+)?)',
    re.I,
)
IR_FILL_UNIFORMITY_RE = re.compile(
    r'Effective uniformity:\s*([-+]?\d+(?:\.\d+)?),\s*'
    r'valid area ratio:\s*([-+]?\d+(?:\.\d+)?)',
    re.I,
)
IR_FILL_LOW_HIGH_RE = re.compile(
    r'Uniformity low/high:\s*([-+]?\d+(?:\.\d+)?),\s*'
    r'low gray:\s*([-+]?\d+(?:\.\d+)?),\s*'
    r'high gray:\s*([-+]?\d+(?:\.\d+)?)',
    re.I,
)
IR_FILL_CSV_RE = re.compile(r'(?:CSV saved to|CSV result file):\s*(.+)$', re.I)
ROS_TOPIC_RE = re.compile(r'^/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z0-9_]+)*$')
FORMAT_RE = re.compile(r"\[\d+\]: '([^']+)'.*\(([^,]+)", re.I)
SIZE_RE = re.compile(r'Size:\s+Discrete\s+(\d+)x(\d+)', re.I)
FPS_RE = re.compile(r'\(([-+]?\d+(?:\.\d+)?)\s+fps\)', re.I)
CTRL_RE = re.compile(r'^\s*([A-Za-z0-9_]+)\s+0x[0-9a-fA-F]+\s+\(([^)]+)\)\s*:\s*(.*)$')
ERROR_MARKERS = (
    'Failed to',
    'Traceback',
    'Exception',
    'No time-code ROI selected',
    'Only ',
)


class ResponseTimeWebBridge(Node):
    def __init__(self):
        super().__init__('camera_eval_web_bridge')
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.image_topic = DEFAULT_IMAGE_TOPIC
        self.camera_sub = None
        self.overlay_sub = None
        self.latest_camera_jpeg = None
        self.latest_overlay_jpeg = None
        self.latest_aprilgrid_jpeg = None
        self.latest_sharpness_jpeg = None
        self.latest_mtf50_jpeg = None
        self.latest_dynamic_range_jpeg = None
        self.latest_camera_info = None
        self.latest_overlay_info = None
        self.latest_aprilgrid_info = None
        self.latest_sharpness_info = None
        self.latest_mtf50_info = None
        self.latest_dynamic_range_info = None
        self.test_image_frames = {}
        self.frame_times = deque(maxlen=40)
        self.metrics = {
            'latest_delay_ms': None,
            'valid_samples': 0,
            'average_delay_ms': None,
        }
        self.samples = []
        self.sample_by_index = {}
        self.result = None
        self.status_text = '未开始'
        self.error_message = ''
        self.running = False
        self.started_sec = None
        self.finished_sec = None
        self.target_samples = DEFAULT_SAMPLE_COUNT
        self.config = {}
        self.processes = {}
        self.log_tail = deque(maxlen=120)
        self.last_command = []
        self.csv_path = ''
        self.csv_mtime = 0.0
        self.csv_rows_loaded = 0
        self.stop_requested = False
        self.auto_stop_scheduled = False
        self.aprilgrid_status_text = '未开始'
        self.aprilgrid_error_message = ''
        self.aprilgrid_running = False
        self.aprilgrid_started_sec = None
        self.aprilgrid_finished_sec = None
        self.aprilgrid_target_samples = DEFAULT_APRILGRID_SAMPLE_COUNT
        self.aprilgrid_progress_count = 0
        self.aprilgrid_detected_tags = 0
        self.aprilgrid_known_tags = 0
        self.aprilgrid_unknown_tags = 0
        self.aprilgrid_message = ''
        self.aprilgrid_calibrated = False
        self.aprilgrid_result = None
        self.aprilgrid_result_path = ''
        self.aprilgrid_config = {}
        self.aprilgrid_last_command = []
        self.aprilgrid_stop_requested = False
        self.sharpness_status_text = '未开始'
        self.sharpness_error_message = ''
        self.sharpness_running = False
        self.sharpness_started_sec = None
        self.sharpness_finished_sec = None
        self.sharpness_target_samples = DEFAULT_SHARPNESS_SAMPLE_COUNT
        self.sharpness_progress_count = 0
        self.sharpness_result = None
        self.sharpness_result_path = ''
        self.sharpness_config = {}
        self.sharpness_last_command = []
        self.sharpness_stop_requested = False
        self.sharpness_auto_stop_scheduled = False
        self.mtf50_status_text = '未开始'
        self.mtf50_error_message = ''
        self.mtf50_running = False
        self.mtf50_started_sec = None
        self.mtf50_finished_sec = None
        self.mtf50_target_samples = DEFAULT_MTF50_SAMPLE_COUNT
        self.mtf50_progress_count = 0
        self.mtf50_result = None
        self.mtf50_result_path = ''
        self.mtf50_config = {}
        self.mtf50_last_command = []
        self.mtf50_stop_requested = False
        self.mtf50_auto_stop_scheduled = False
        self.snr_status_text = '未开始'
        self.snr_error_message = ''
        self.snr_running = False
        self.snr_started_sec = None
        self.snr_finished_sec = None
        self.snr_target_samples = DEFAULT_SNR_SAMPLE_COUNT
        self.snr_progress_count = 0
        self.snr_result = None
        self.snr_result_path = ''
        self.snr_config = {}
        self.snr_last_command = []
        self.snr_stop_requested = False
        self.snr_auto_stop_scheduled = False
        self.ir_fill_status_text = '未开始'
        self.ir_fill_error_message = ''
        self.ir_fill_running = False
        self.ir_fill_started_sec = None
        self.ir_fill_finished_sec = None
        self.ir_fill_target_samples = DEFAULT_IR_FILL_SAMPLE_COUNT
        self.ir_fill_progress_count = 0
        self.ir_fill_result = None
        self.ir_fill_result_path = ''
        self.ir_fill_config = {}
        self.ir_fill_last_command = []
        self.ir_fill_stop_requested = False
        self.ir_fill_auto_stop_scheduled = False
        self.dynamic_range_status_text = '未开始'
        self.dynamic_range_error_message = ''
        self.dynamic_range_running = False
        self.dynamic_range_started_sec = None
        self.dynamic_range_finished_sec = None
        self.dynamic_range_target_samples = DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT
        self.dynamic_range_progress_count = 0
        self.dynamic_range_samples = []
        self.dynamic_range_result = None
        self.dynamic_range_result_path = ''
        self.dynamic_range_config = {}
        self.dynamic_range_last_command = []
        self.dynamic_range_stop_requested = False
        self.dynamic_range_run_id = 0

        self.create_subscription(
            Float32,
            DELAY_TOPIC,
            self.delay_callback,
            10,
        )
        self.create_subscription(
            Int32,
            VALID_SAMPLES_TOPIC,
            self.valid_samples_callback,
            10,
        )
        self.create_subscription(
            Float32,
            AVERAGE_TOPIC,
            self.average_callback,
            10,
        )
        self.overlay_sub = self.create_subscription(
            Image,
            OVERLAY_TOPIC,
            self.overlay_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            APRILGRID_DEBUG_TOPIC,
            self.aprilgrid_debug_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            String,
            APRILGRID_STATUS_TOPIC,
            self.aprilgrid_status_callback,
            10,
        )
        self.create_subscription(
            CameraInfo,
            APRILGRID_CAMERA_INFO_TOPIC,
            self.aprilgrid_camera_info_callback,
            10,
        )
        self.create_subscription(
            Float32,
            APRILGRID_HORIZONTAL_FOV_TOPIC,
            self.aprilgrid_horizontal_fov_callback,
            10,
        )
        self.create_subscription(
            Float32,
            APRILGRID_VERTICAL_FOV_TOPIC,
            self.aprilgrid_vertical_fov_callback,
            10,
        )
        self.create_subscription(
            Float32,
            SHARPNESS_RESULT_TOPIC,
            self.sharpness_result_callback,
            10,
        )
        self.create_subscription(
            Image,
            SHARPNESS_OVERLAY_TOPIC,
            self.sharpness_overlay_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Float32,
            MTF50_RESULT_TOPIC,
            self.mtf50_result_callback,
            10,
        )
        self.create_subscription(
            Image,
            MTF50_OVERLAY_TOPIC,
            self.mtf50_overlay_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Float32,
            IR_FILL_BRIGHTNESS_TOPIC,
            self.ir_fill_brightness_callback,
            10,
        )
        self.create_subscription(
            Float32,
            IR_FILL_UNIFORMITY_TOPIC,
            self.ir_fill_uniformity_callback,
            10,
        )
        self.set_image_topic(DEFAULT_IMAGE_TOPIC)
        self.create_timer(0.5, self.refresh_from_csv)

    def set_image_topic(self, topic):
        topic = normalize_topic(topic)
        with self.lock:
            if topic == self.image_topic and self.camera_sub is not None:
                self.reset_camera_cache_locked()
                return
            old_sub = self.camera_sub
            self.camera_sub = None
            self.image_topic = topic
            self.reset_camera_cache_locked()

        if old_sub is not None:
            self.destroy_subscription(old_sub)

        sub = self.create_subscription(
            Image,
            topic,
            self.camera_callback,
            qos_profile_sensor_data,
        )
        with self.lock:
            self.camera_sub = sub
        self.append_log(f'Web bridge subscribing camera topic: {topic}')

    def reset_camera_cache_locked(self):
        self.latest_camera_jpeg = None
        self.latest_camera_info = None
        self.frame_times.clear()

    def reset_test_image_frames_locked(self, metric):
        for kind in TEST_IMAGE_FRAME_KINDS.get(metric, ()):
            self.test_image_frames.pop((metric, kind), None)

    def remember_test_image_frame_locked(self, metric, kind, jpeg):
        if not jpeg:
            return
        entry = self.test_image_frames.setdefault((metric, kind), {})
        entry.setdefault('first', jpeg)
        entry['last'] = jpeg

    def camera_callback(self, msg):
        try:
            frame = self.image_msg_to_bgr(msg)
            jpeg, info = self.bgr_frame_to_jpeg(frame, msg)
        except Exception as exc:
            self.append_log(f'image conversion failed: {exc}')
            self.fail_dynamic_range(f'图像读取失败：{format_user_exception(exc)}')
            return

        now = time.time()
        with self.lock:
            self.latest_camera_jpeg = jpeg
            self.latest_camera_info = info
            self.frame_times.append(now)
            if self.running:
                self.remember_test_image_frame_locked(
                    'response_time',
                    'camera',
                    jpeg,
                )
            if self.aprilgrid_running:
                self.remember_test_image_frame_locked(
                    'aprilgrid_calibration',
                    'camera',
                    jpeg,
                )
            if self.sharpness_running:
                self.remember_test_image_frame_locked(
                    'sharpness',
                    'camera',
                    jpeg,
                )
            if self.mtf50_running:
                self.remember_test_image_frame_locked('mtf50', 'camera', jpeg)
            if self.snr_running:
                self.remember_test_image_frame_locked('snr', 'camera', jpeg)
            if self.ir_fill_running:
                self.remember_test_image_frame_locked('ir_fill', 'camera', jpeg)
            if self.dynamic_range_running:
                self.remember_test_image_frame_locked(
                    'dynamic_range',
                    'camera',
                    jpeg,
                )
        self.collect_dynamic_range_frame(frame, info)

    def overlay_callback(self, msg):
        jpeg, info = self.msg_to_jpeg(msg)
        if jpeg is None:
            return
        with self.lock:
            self.latest_overlay_jpeg = jpeg
            self.latest_overlay_info = info
            if self.running:
                self.remember_test_image_frame_locked(
                    'response_time',
                    'overlay',
                    jpeg,
                )

    def aprilgrid_debug_callback(self, msg):
        jpeg, info = self.msg_to_jpeg(msg)
        if jpeg is None:
            return
        with self.lock:
            self.latest_aprilgrid_jpeg = jpeg
            self.latest_aprilgrid_info = info
            if self.aprilgrid_running:
                self.remember_test_image_frame_locked(
                    'aprilgrid_calibration',
                    'aprilgrid',
                    jpeg,
                )

    def sharpness_overlay_callback(self, msg):
        jpeg, info = self.msg_to_jpeg(msg)
        if jpeg is None:
            return
        with self.lock:
            self.latest_sharpness_jpeg = jpeg
            self.latest_sharpness_info = info
            if self.sharpness_running:
                self.remember_test_image_frame_locked(
                    'sharpness',
                    'sharpness',
                    jpeg,
                )

    def sharpness_result_callback(self, msg):
        with self.lock:
            sharpness_value = float(msg.data)
            self.update_sharpness_result_locked(
                sharpness=sharpness_value,
                laplacian_variance=sharpness_value,
            )
            self.sharpness_status_text = '已完成'
            self.sharpness_running = False
            self.sharpness_progress_count = max(
                self.sharpness_progress_count,
                self.sharpness_target_samples,
            )
            self.sharpness_finished_sec = self.sharpness_finished_sec or time.time()
        self.schedule_sharpness_auto_stop()

    def mtf50_overlay_callback(self, msg):
        jpeg, info = self.msg_to_jpeg(msg)
        if jpeg is None:
            return
        with self.lock:
            self.latest_mtf50_jpeg = jpeg
            self.latest_mtf50_info = info
            if self.mtf50_running:
                self.remember_test_image_frame_locked('mtf50', 'mtf50', jpeg)

    def mtf50_result_callback(self, msg):
        with self.lock:
            mtf50 = float(msg.data)
            self.update_mtf50_result_locked(
                mtf50=mtf50,
                mtf50_cycles_per_pixel=mtf50,
                result_source='frame_mean_slanted_edge',
            )
            self.mtf50_status_text = '已完成'
            self.mtf50_running = False
            self.mtf50_progress_count = max(
                self.mtf50_progress_count,
                self.mtf50_target_samples,
            )
            self.mtf50_finished_sec = self.mtf50_finished_sec or time.time()
        self.schedule_mtf50_auto_stop()

    def ir_fill_brightness_callback(self, msg):
        should_auto_stop = False
        with self.lock:
            self.update_ir_fill_result_locked(brightness_mean=float(msg.data))
            should_auto_stop = self.complete_ir_fill_if_ready_locked()
        if should_auto_stop:
            self.schedule_ir_fill_auto_stop()

    def ir_fill_uniformity_callback(self, msg):
        should_auto_stop = False
        with self.lock:
            self.update_ir_fill_result_locked(effective_uniformity=float(msg.data))
            should_auto_stop = self.complete_ir_fill_if_ready_locked()
        if should_auto_stop:
            self.schedule_ir_fill_auto_stop()

    def aprilgrid_status_callback(self, msg):
        parsed = parse_aprilgrid_status(msg.data)
        with self.lock:
            self.aprilgrid_message = parsed.get('message') or self.aprilgrid_message
            self.aprilgrid_detected_tags = int(parsed.get('detected_tags') or 0)
            self.aprilgrid_known_tags = int(parsed.get('known_tags') or 0)
            self.aprilgrid_unknown_tags = int(parsed.get('unknown_tags') or 0)
            if parsed.get('sample_count'):
                self.aprilgrid_target_samples = int(parsed['sample_count'])
            if parsed.get('progress_count') is not None:
                self.aprilgrid_progress_count = max(
                    self.aprilgrid_progress_count,
                    int(parsed['progress_count']),
                )
            if parsed.get('horizontal_fov_deg') is not None:
                self.update_aprilgrid_result_locked(
                    horizontal_fov_deg=float(parsed['horizontal_fov_deg'])
                )
            if parsed.get('vertical_fov_deg') is not None:
                self.update_aprilgrid_result_locked(
                    vertical_fov_deg=float(parsed['vertical_fov_deg'])
                )
            if parsed.get('calibrated') is not None:
                self.aprilgrid_calibrated = bool(parsed['calibrated'])
                if self.aprilgrid_calibrated:
                    self.aprilgrid_status_text = '已完成'
                    self.aprilgrid_running = False
                    self.aprilgrid_finished_sec = self.aprilgrid_finished_sec or time.time()

    def aprilgrid_camera_info_callback(self, msg):
        matrix = [
            [float(msg.k[0]), float(msg.k[1]), float(msg.k[2])],
            [float(msg.k[3]), float(msg.k[4]), float(msg.k[5])],
            [float(msg.k[6]), float(msg.k[7]), float(msg.k[8])],
        ]
        dist_coeffs = [float(value) for value in msg.d]
        with self.lock:
            self.update_aprilgrid_result_locked(
                camera_matrix=matrix,
                distortion_coefficients=dist_coeffs,
                image_width_px=int(msg.width),
                image_height_px=int(msg.height),
            )

    def aprilgrid_horizontal_fov_callback(self, msg):
        with self.lock:
            self.update_aprilgrid_result_locked(horizontal_fov_deg=float(msg.data))

    def aprilgrid_vertical_fov_callback(self, msg):
        with self.lock:
            self.update_aprilgrid_result_locked(vertical_fov_deg=float(msg.data))

    def update_aprilgrid_result_locked(self, **updates):
        result = dict(self.aprilgrid_result or {})
        result.update(updates)
        self.aprilgrid_result = result

    def update_sharpness_result_locked(self, **updates):
        result = dict(self.sharpness_result or {})
        result.update(updates)
        self.sharpness_result = result

    def update_mtf50_result_locked(self, **updates):
        result = dict(self.mtf50_result or {})
        result.update(updates)
        self.mtf50_result = result

    def update_snr_result_locked(self, **updates):
        result = dict(self.snr_result or {})
        result.update(updates)
        self.snr_result = result

    def update_ir_fill_result_locked(self, **updates):
        result = dict(self.ir_fill_result or {})
        result.update(updates)
        self.ir_fill_result = result

    def complete_ir_fill_if_ready_locked(self):
        result = self.ir_fill_result or {}
        has_brightness = result.get('brightness_mean') is not None
        has_uniformity = result.get('effective_uniformity') is not None
        if not (has_brightness and has_uniformity):
            return False
        self.ir_fill_status_text = '已完成'
        self.ir_fill_running = False
        self.ir_fill_progress_count = max(
            self.ir_fill_progress_count,
            self.ir_fill_target_samples,
        )
        self.ir_fill_finished_sec = self.ir_fill_finished_sec or time.time()
        return True

    def fail_dynamic_range(self, message):
        with self.lock:
            if not self.dynamic_range_running:
                return
            self.dynamic_range_running = False
            self.dynamic_range_status_text = '发生错误'
            self.dynamic_range_error_message = message
            self.dynamic_range_finished_sec = time.time()

    def collect_dynamic_range_frame(self, frame, info):
        with self.lock:
            if (
                not self.dynamic_range_running
                or self.dynamic_range_stop_requested
            ):
                return
            config = dict(self.dynamic_range_config or {})
            run_id = int(self.dynamic_range_run_id)
            frame_index = int(self.dynamic_range_progress_count or 0) + 1
            target = int(
                self.dynamic_range_target_samples
                or DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT
            )

        try:
            sample = self.compute_dynamic_range_sample(
                frame,
                info,
                config,
                frame_index,
            )
        except Exception as exc:
            self.fail_dynamic_range(
                f'动态范围测试失败：{format_user_exception(exc)}'
            )
            return

        should_save = False
        with self.lock:
            if (
                not self.dynamic_range_running
                or self.dynamic_range_stop_requested
                or run_id != self.dynamic_range_run_id
            ):
                return
            self.dynamic_range_samples.append(sample)
            self.dynamic_range_progress_count = len(self.dynamic_range_samples)
            self.dynamic_range_result = self.build_dynamic_range_result_locked()
            result = dict(self.dynamic_range_result or {})
            progress = int(self.dynamic_range_progress_count or 0)
            if progress >= target:
                self.dynamic_range_running = False
                self.dynamic_range_status_text = '测试完成'
                self.dynamic_range_finished_sec = time.time()
                should_save = True
            status_text = self.dynamic_range_status_text

        self.update_dynamic_range_overlay(frame, info, sample, result, status_text)
        if should_save:
            self.save_dynamic_range_csv()

    def compute_dynamic_range_sample(self, frame, info, config, frame_index):
        if frame is None or frame.size == 0:
            raise ValueError('图像为空，无法计算动态范围指标')

        color_frame = None
        if frame.ndim == 2:
            gray = self.to_u8(frame)
        elif frame.ndim == 3 and frame.shape[2] >= 3:
            color_frame = self.to_u8(frame[:, :, :3])
            gray = cv2.cvtColor(color_frame, cv2.COLOR_BGR2GRAY)
        else:
            raise ValueError(f'不支持的图像格式: {frame.shape}')

        if gray.size == 0:
            raise ValueError('图像为空，无法计算动态范围指标')

        h, w = gray.shape[:2]
        roi_mode = str(config.get('roi_mode') or 'full')
        if roi_mode == 'full':
            x, y, rw, rh = 0, 0, w, h
        else:
            x = int(config.get('roi_x') or 0)
            y = int(config.get('roi_y') or 0)
            rw = int(config.get('roi_w') or 1)
            rh = int(config.get('roi_h') or 1)
            x, y, rw, rh = clamp_roi_to_image(x, y, rw, rh, w, h)
            roi_mode = 'manual'

        roi = gray[y:y + rh, x:x + rw]
        total = int(roi.size)
        if total <= 0:
            raise ValueError('ROI 无效，请重新调整 roi_x、roi_y、roi_w、roi_h')

        sat_threshold = config_int(
            config,
            'sat_threshold',
            DEFAULT_DYNAMIC_RANGE_SAT_THRESHOLD,
        )
        dark_threshold = config_int(
            config,
            'dark_threshold',
            DEFAULT_DYNAMIC_RANGE_DARK_THRESHOLD,
        )
        if color_frame is not None:
            roi_channels = color_frame[y:y + rh, x:x + rw]
            sat_mask = np.any(roi_channels >= sat_threshold, axis=2)
            dark_mask = roi <= dark_threshold
            max_channel = int(np.max(roi_channels))
            min_channel = int(np.min(roi_channels))
            saturation_basis = 'any_channel'
            dark_basis = 'gray_luminance'
        else:
            sat_mask = roi >= sat_threshold
            dark_mask = roi <= dark_threshold
            max_channel = int(np.max(roi))
            min_channel = int(np.min(roi))
            saturation_basis = 'gray'
            dark_basis = 'gray_luminance'

        sat_count = int(np.count_nonzero(sat_mask))
        dark_count = int(np.count_nonzero(dark_mask))
        texture = float(cv2.Laplacian(roi, cv2.CV_64F).var())
        max_gray = int(np.max(roi))
        min_gray = int(np.min(roi))
        now = time.time()
        return {
            'frame_index': int(frame_index),
            'time_sec': float(now),
            'stamp_sec': float((info or {}).get('stamp_sec') or 0.0),
            'scene': str(config.get('scene') or '场景1'),
            'roi_mode': roi_mode,
            'roi_x': int(x),
            'roi_y': int(y),
            'roi_w': int(rw),
            'roi_h': int(rh),
            'sat_threshold': sat_threshold,
            'dark_threshold': dark_threshold,
            'pixel_count': total,
            'sat_pixel_count': sat_count,
            'dark_pixel_count': dark_count,
            'p_sat': 100.0 * sat_count / total,
            'p_dark': 100.0 * dark_count / total,
            'texture': texture,
            'mean_gray': float(np.mean(roi)),
            'std_gray': float(np.std(roi)),
            'min_gray': min_gray,
            'max_gray': max_gray,
            'min_channel': min_channel,
            'max_channel': max_channel,
            'gray_p95': float(np.percentile(roi, 95)),
            'gray_p99': float(np.percentile(roi, 99)),
            'saturation_basis': saturation_basis,
            'dark_basis': dark_basis,
        }

    def build_dynamic_range_result_locked(self):
        samples = list(self.dynamic_range_samples)
        if not samples:
            return None

        config = dict(self.dynamic_range_config or {})
        last = samples[-1]

        def mean_value(key):
            return float(np.mean([float(item[key]) for item in samples]))

        def min_value(key):
            return int(min(float(item[key]) for item in samples))

        def max_value(key):
            return int(max(float(item[key]) for item in samples))

        return {
            'scene': str(config.get('scene') or last.get('scene') or '场景1'),
            'roi_mode': last.get('roi_mode') or config.get('roi_mode') or 'full',
            'roi_x': int(last.get('roi_x') or 0),
            'roi_y': int(last.get('roi_y') or 0),
            'roi_w': int(last.get('roi_w') or 0),
            'roi_h': int(last.get('roi_h') or 0),
            'frames_used': int(len(samples)),
            'sat_threshold': config_int(
                config,
                'sat_threshold',
                DEFAULT_DYNAMIC_RANGE_SAT_THRESHOLD,
            ),
            'dark_threshold': config_int(
                config,
                'dark_threshold',
                DEFAULT_DYNAMIC_RANGE_DARK_THRESHOLD,
            ),
            'p_sat': mean_value('p_sat'),
            'p_dark': mean_value('p_dark'),
            'texture': mean_value('texture'),
            'mean_gray': mean_value('mean_gray'),
            'std_gray': mean_value('std_gray'),
            'min_gray': min_value('min_gray'),
            'max_gray': max_value('max_gray'),
            'min_channel': min_value('min_channel'),
            'max_channel': max_value('max_channel'),
            'gray_p95': mean_value('gray_p95'),
            'gray_p99': mean_value('gray_p99'),
            'saturation_basis': last.get('saturation_basis') or 'gray',
            'dark_basis': last.get('dark_basis') or 'gray_luminance',
        }

    def update_dynamic_range_overlay(self, frame, info, sample, result, status_text):
        overlay = frame.copy()
        if sample:
            x = int(sample['roi_x'])
            y = int(sample['roi_y'])
            rw = int(sample['roi_w'])
            rh = int(sample['roi_h'])
        else:
            h, w = overlay.shape[:2]
            config = dict(self.dynamic_range_config or {})
            if config.get('roi_mode') == 'full':
                x, y, rw, rh = 0, 0, w, h
            else:
                x, y, rw, rh = clamp_roi_to_image(
                    int(config.get('roi_x') or 0),
                    int(config.get('roi_y') or 0),
                    int(config.get('roi_w') or 1),
                    int(config.get('roi_h') or 1),
                    w,
                    h,
                )

        x2 = min(overlay.shape[1], x + rw)
        y2 = min(overlay.shape[0], y + rh)
        cv2.rectangle(overlay, (x, y), (x2 - 1, y2 - 1), (25, 209, 190), 2)

        progress = int(self.dynamic_range_progress_count or 0)
        target = int(
            self.dynamic_range_target_samples
            or DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT
        )
        scene = result.get('scene') or sample.get('scene') if sample else '场景1'
        lines = [
            'Dynamic Range',
            f'{status_text}  {progress}/{target}  {scene}',
            'P_sat={:.2f}%  P_dark={:.2f}%'.format(
                float(result.get('p_sat') or 0.0),
                float(result.get('p_dark') or 0.0),
            ),
            'Texture={:.2f}  ROI x={} y={} w={} h={}'.format(
                float(result.get('texture') or 0.0),
                x,
                y,
                rw,
                rh,
            ),
            'MinGray={}  MinCh={}  MaxGray={}  MaxCh={}'.format(
                result.get('min_gray') if result.get('min_gray') is not None else '--',
                result.get('min_channel') if result.get('min_channel') is not None else '--',
                result.get('max_gray') if result.get('max_gray') is not None else '--',
                result.get('max_channel') if result.get('max_channel') is not None else '--',
            ),
        ]
        self.draw_overlay_lines(overlay, lines)

        ok, encoded = cv2.imencode(
            '.jpg',
            overlay,
            [int(cv2.IMWRITE_JPEG_QUALITY), 84],
        )
        if not ok:
            return
        overlay_info = dict(info or {})
        overlay_info['received_sec'] = time.time()
        with self.lock:
            jpeg = encoded.tobytes()
            self.latest_dynamic_range_jpeg = jpeg
            self.latest_dynamic_range_info = overlay_info
            if self.dynamic_range_running:
                self.remember_test_image_frame_locked(
                    'dynamic_range',
                    'dynamic_range',
                    jpeg,
                )

    def draw_overlay_lines(self, image, lines):
        x = 12
        y = 28
        for index, line in enumerate(lines):
            color = (25, 209, 190) if index == 0 else (255, 255, 255)
            cv2.putText(
                image,
                line[:110],
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 0, 0),
                4,
                cv2.LINE_AA,
            )
            cv2.putText(
                image,
                line[:110],
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                color,
                2,
                cv2.LINE_AA,
            )
            y += 26

    def save_dynamic_range_csv(self):
        with self.lock:
            if not self.dynamic_range_samples:
                return ''
            if self.dynamic_range_result_path:
                return self.dynamic_range_result_path
            samples = [dict(item) for item in self.dynamic_range_samples]
            result = dict(self.dynamic_range_result or {})

        csv_dir = WORKSPACE / 'results' / 'dynamic_range'
        csv_dir.mkdir(parents=True, exist_ok=True)
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        path = csv_dir / f'dynamic_range_web_{timestamp}.csv'
        fieldnames = [
            'frame_index',
            'time_sec',
            'stamp_sec',
            'scene',
            'roi_mode',
            'roi_x',
            'roi_y',
            'roi_w',
            'roi_h',
            'sat_threshold',
            'dark_threshold',
            'pixel_count',
            'sat_pixel_count',
            'dark_pixel_count',
            'p_sat',
            'p_dark',
            'texture',
            'mean_gray',
            'std_gray',
            'min_gray',
            'max_gray',
            'min_channel',
            'max_channel',
            'gray_p95',
            'gray_p99',
            'saturation_basis',
            'dark_basis',
        ]
        with path.open('w', newline='', encoding='utf-8') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            writer.writeheader()
            for sample in samples:
                writer.writerow({key: sample.get(key) for key in fieldnames})
            writer.writerow({})
            writer.writerow({
                'frame_index': '平均值',
                'scene': result.get('scene'),
                'roi_mode': result.get('roi_mode'),
                'roi_x': result.get('roi_x'),
                'roi_y': result.get('roi_y'),
                'roi_w': result.get('roi_w'),
                'roi_h': result.get('roi_h'),
                'sat_threshold': result.get('sat_threshold'),
                'dark_threshold': result.get('dark_threshold'),
                'pixel_count': result.get('frames_used'),
                'p_sat': result.get('p_sat'),
                'p_dark': result.get('p_dark'),
                'texture': result.get('texture'),
                'mean_gray': result.get('mean_gray'),
                'std_gray': result.get('std_gray'),
                'min_gray': result.get('min_gray'),
                'max_gray': result.get('max_gray'),
                'min_channel': result.get('min_channel'),
                'max_channel': result.get('max_channel'),
                'gray_p95': result.get('gray_p95'),
                'gray_p99': result.get('gray_p99'),
                'saturation_basis': result.get('saturation_basis'),
                'dark_basis': result.get('dark_basis'),
            })

        with self.lock:
            self.dynamic_range_result_path = str(path)
            if self.dynamic_range_result:
                self.dynamic_range_result['path'] = str(path)
        return str(path)

    def msg_to_jpeg(self, msg):
        try:
            return self.bgr_frame_to_jpeg(self.image_msg_to_bgr(msg), msg)
        except Exception as exc:
            self.append_log(f'image conversion failed: {exc}')
            return None, None

    def bgr_frame_to_jpeg(self, frame, msg):
        ok, encoded = cv2.imencode(
            '.jpg',
            frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), 84],
        )
        if not ok:
            raise ValueError('JPEG encode failed')
        info = {
            'width': int(msg.width),
            'height': int(msg.height),
            'encoding': str(msg.encoding),
            'stamp_sec': float(
                msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            ),
            'received_sec': time.time(),
        }
        return encoded.tobytes(), info

    def image_msg_to_bgr(self, msg):
        try:
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            cv_image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough',
            )

        encoding = str(msg.encoding).lower()
        if cv_image.ndim == 2:
            return cv2.cvtColor(self.to_u8(cv_image), cv2.COLOR_GRAY2BGR)
        if cv_image.ndim != 3:
            raise ValueError(f'unsupported image shape: {cv_image.shape}')

        channels = cv_image.shape[2]
        if channels == 1:
            return cv2.cvtColor(self.to_u8(cv_image[:, :, 0]), cv2.COLOR_GRAY2BGR)
        if channels == 2:
            bgr = self.yuv422_to_bgr(cv_image, encoding)
            if bgr is not None:
                return bgr
            gray = cv_image[:, :, 1] if 'uyvy' in encoding else cv_image[:, :, 0]
            return cv2.cvtColor(self.to_u8(gray), cv2.COLOR_GRAY2BGR)
        if encoding == 'rgb8':
            return cv2.cvtColor(cv_image, cv2.COLOR_RGB2BGR)
        if encoding == 'rgba8':
            return cv2.cvtColor(cv_image, cv2.COLOR_RGBA2BGR)
        if encoding == 'bgra8':
            return cv2.cvtColor(cv_image, cv2.COLOR_BGRA2BGR)
        return self.to_u8(cv_image[:, :, :3]).copy()

    def yuv422_to_bgr(self, cv_image, encoding):
        if cv_image.dtype != np.uint8:
            return None
        normalized = (
            encoding.lower()
            .replace('-', '')
            .replace('_', '')
            .replace(' ', '')
        )
        if 'uyvy' in normalized or 'y422' in normalized:
            code = cv2.COLOR_YUV2BGR_UYVY
        elif 'yvyu' in normalized:
            code = cv2.COLOR_YUV2BGR_YVYU
        elif (
            'yuyv' in normalized
            or 'yuy2' in normalized
            or 'yuv422' in normalized
        ):
            code = cv2.COLOR_YUV2BGR_YUY2
        else:
            return None
        try:
            return cv2.cvtColor(np.ascontiguousarray(cv_image), code)
        except cv2.error:
            return None

    def to_u8(self, image):
        if image.dtype == np.uint8:
            return image
        image_f = image.astype(np.float32)
        if image_f.size and np.nanmax(image_f) > 255.0:
            image_f *= 255.0 / 65535.0
        return np.clip(image_f, 0, 255).astype(np.uint8)

    def delay_callback(self, msg):
        with self.lock:
            self.metrics['latest_delay_ms'] = float(msg.data)

    def valid_samples_callback(self, msg):
        with self.lock:
            self.metrics['valid_samples'] = int(msg.data)

    def average_callback(self, msg):
        with self.lock:
            self.metrics['average_delay_ms'] = float(msg.data)
            if self.result is None:
                self.result = self.build_result_from_mean(float(msg.data))
            self.running = False
            self.status_text = '已完成'
            self.finished_sec = time.time()
        self.schedule_eval_auto_stop()

    def start_test(self, config):
        sample_count = clamp_int(config.get('sample_count'), 1, 10000, DEFAULT_SAMPLE_COUNT)
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window'))
        filter_outliers = bool(config.get('filter_outliers', True))
        max_valid_delay_ms = clamp_float(
            config.get('max_valid_delay_ms'),
            1.0,
            100000.0,
            1000.0,
        )
        roi = sanitize_roi(config)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到响应时间测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到响应时间测试'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到响应时间测试'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到响应时间测试'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            self.mark_mtf50_switched_locked('已切换到响应时间测试')
            self.mark_dynamic_range_switched_locked('已切换到响应时间测试')
            self.metrics = {
                'latest_delay_ms': None,
                'valid_samples': 0,
                'average_delay_ms': None,
            }
            self.samples = []
            self.sample_by_index = {}
            self.result = None
            self.status_text = '正在采集'
            self.error_message = ''
            self.running = True
            self.started_sec = time.time()
            self.finished_sec = None
            self.target_samples = sample_count
            self.config = {
                'sample_count': sample_count,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                'filter_outliers': filter_outliers,
                'max_valid_delay_ms': max_valid_delay_ms,
                **roi,
            }
            self.csv_path = ''
            self.csv_mtime = 0.0
            self.csv_rows_loaded = 0
            self.stop_requested = False
            self.auto_stop_scheduled = False
            self.latest_overlay_jpeg = None
            self.latest_overlay_info = None
            self.reset_test_image_frames_locked('response_time')

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        eval_cmd = self.build_eval_cmd(sample_count, image_topic, show_window, roi)
        self.spawn(eval_cmd, 'eval')

        with self.lock:
            self.last_command = [cmd for cmd in (camera_cmd, eval_cmd) if cmd]
        return self.status()

    def stop_test(self):
        self.stop_requested = True
        self.stop_process('eval')
        with self.lock:
            self.running = False
            if self.status_text != '已完成':
                self.status_text = '未开始'
                self.error_message = '测试已停止'
            self.finished_sec = self.finished_sec or time.time()
        return self.status()

    def stop_all(self):
        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.stop_process('camera')
        with self.lock:
            self.running = False
            self.aprilgrid_running = False
            self.sharpness_running = False
            self.mtf50_running = False
            self.snr_running = False
            self.ir_fill_running = False
            self.dynamic_range_running = False
            self.status_text = '未开始'
            self.aprilgrid_status_text = '未开始'
            self.sharpness_status_text = '未开始'
            self.mtf50_status_text = '未开始'
            self.snr_status_text = '未开始'
            self.ir_fill_status_text = '未开始'
            self.dynamic_range_status_text = '未开始'
            self.error_message = '已停止全部进程'
            self.aprilgrid_error_message = '已停止全部进程'
            self.sharpness_error_message = '已停止全部进程'
            self.mtf50_error_message = '已停止全部进程'
            self.snr_error_message = '已停止全部进程'
            self.ir_fill_error_message = '已停止全部进程'
            self.dynamic_range_error_message = '已停止全部进程'
            self.finished_sec = time.time()
            self.aprilgrid_finished_sec = self.aprilgrid_finished_sec or time.time()
            self.sharpness_finished_sec = self.sharpness_finished_sec or time.time()
            self.mtf50_finished_sec = self.mtf50_finished_sec or time.time()
            self.snr_finished_sec = self.snr_finished_sec or time.time()
            self.ir_fill_finished_sec = self.ir_fill_finished_sec or time.time()
            self.dynamic_range_finished_sec = (
                self.dynamic_range_finished_sec or time.time()
            )
        return self.status()

    def start_aprilgrid(self, config):
        sample_count = clamp_int(
            config.get('sample_count'),
            3,
            10000,
            DEFAULT_APRILGRID_SAMPLE_COUNT,
        )
        min_detected_tags = clamp_int(
            config.get('min_detected_tags'),
            1,
            10000,
            DEFAULT_APRILGRID_MIN_TAGS,
        )
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window'))
        aprilgrid = sanitize_aprilgrid_config(config, sample_count, min_detected_tags)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到 AprilGrid 标定'
                self.finished_sec = self.finished_sec or time.time()
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到 AprilGrid 标定'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到 AprilGrid 标定'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到 AprilGrid 标定'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            self.mark_mtf50_switched_locked('已切换到 AprilGrid 标定')
            self.mark_dynamic_range_switched_locked('已切换到 AprilGrid 标定')
            self.aprilgrid_status_text = '正在采集'
            self.aprilgrid_error_message = ''
            self.aprilgrid_running = True
            self.aprilgrid_started_sec = time.time()
            self.aprilgrid_finished_sec = None
            self.aprilgrid_target_samples = sample_count
            self.aprilgrid_progress_count = 0
            self.aprilgrid_detected_tags = 0
            self.aprilgrid_known_tags = 0
            self.aprilgrid_unknown_tags = 0
            self.aprilgrid_message = ''
            self.aprilgrid_calibrated = False
            self.aprilgrid_result = None
            self.aprilgrid_result_path = ''
            self.aprilgrid_stop_requested = False
            self.latest_aprilgrid_jpeg = None
            self.latest_aprilgrid_info = None
            self.reset_test_image_frames_locked('aprilgrid_calibration')
            self.aprilgrid_config = {
                'sample_count': sample_count,
                'min_detected_tags': min_detected_tags,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                **aprilgrid,
            }

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        aprilgrid_cmd = self.build_aprilgrid_cmd(
            sample_count,
            min_detected_tags,
            image_topic,
            show_window,
            aprilgrid,
        )
        self.spawn(aprilgrid_cmd, 'aprilgrid')
        with self.lock:
            self.aprilgrid_last_command = [
                cmd for cmd in (camera_cmd, aprilgrid_cmd) if cmd
            ]
        return self.aprilgrid_status()

    def stop_aprilgrid(self):
        self.aprilgrid_stop_requested = True
        self.stop_process('aprilgrid')
        with self.lock:
            self.aprilgrid_running = False
            if self.aprilgrid_status_text != '已完成':
                self.aprilgrid_status_text = '未开始'
                self.aprilgrid_error_message = '标定已停止'
            self.aprilgrid_finished_sec = self.aprilgrid_finished_sec or time.time()
        return self.aprilgrid_status()

    def start_sharpness(self, config):
        sample_count = clamp_int(
            config.get('sample_count'),
            1,
            10000,
            DEFAULT_SHARPNESS_SAMPLE_COUNT,
        )
        test_distance = sanitize_distance_label(config.get('test_distance'))
        ambient_lux = sanitize_lux_value(config.get('ambient_lux'))
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window', False))
        roi = sanitize_roi(config)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到清晰度测试'
                self.finished_sec = self.finished_sec or time.time()
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到清晰度测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.mtf50_running:
                self.mtf50_running = False
                if self.mtf50_status_text != '已完成':
                    self.mtf50_status_text = '未开始'
                    self.mtf50_error_message = '已切换到清晰度测试'
                self.mtf50_finished_sec = (
                    self.mtf50_finished_sec or time.time()
                )
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到清晰度测试'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到清晰度测试'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            self.mark_dynamic_range_switched_locked('已切换到清晰度测试')

            self.sharpness_status_text = '正在采集'
            self.sharpness_error_message = ''
            self.sharpness_running = True
            self.sharpness_started_sec = time.time()
            self.sharpness_finished_sec = None
            self.sharpness_target_samples = sample_count
            self.sharpness_progress_count = 0
            self.sharpness_result = None
            self.sharpness_result_path = ''
            self.sharpness_stop_requested = False
            self.sharpness_auto_stop_scheduled = False
            self.latest_sharpness_jpeg = None
            self.latest_sharpness_info = None
            self.reset_test_image_frames_locked('sharpness')
            self.sharpness_config = {
                'sample_count': sample_count,
                'test_distance': test_distance,
                'ambient_lux': ambient_lux,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                **roi,
            }

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        sharpness_cmd = self.build_sharpness_cmd(
            sample_count,
            image_topic,
            show_window,
            roi,
        )
        self.spawn(sharpness_cmd, 'sharpness')
        with self.lock:
            self.sharpness_last_command = [
                cmd for cmd in (camera_cmd, sharpness_cmd) if cmd
            ]
        return self.sharpness_status()

    def stop_sharpness(self):
        self.sharpness_stop_requested = True
        self.stop_process('sharpness')
        with self.lock:
            self.sharpness_running = False
            if self.sharpness_status_text != '已完成':
                self.sharpness_status_text = '已停止'
                self.sharpness_error_message = '清晰度测试已停止'
            self.sharpness_finished_sec = self.sharpness_finished_sec or time.time()
        return self.sharpness_status()

    def start_mtf50(self, config):
        sample_count = clamp_int(
            config.get('sample_count'),
            1,
            10000,
            DEFAULT_MTF50_SAMPLE_COUNT,
        )
        test_distance = sanitize_distance_label(config.get('test_distance'))
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window', False))
        roi = sanitize_roi(config)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到 MTF50 测试'
                self.finished_sec = self.finished_sec or time.time()
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到 MTF50 测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到 MTF50 测试'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到 MTF50 测试'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到 MTF50 测试'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            self.mark_dynamic_range_switched_locked('已切换到 MTF50 测试')

            self.mtf50_status_text = '正在采集'
            self.mtf50_error_message = ''
            self.mtf50_running = True
            self.mtf50_started_sec = time.time()
            self.mtf50_finished_sec = None
            self.mtf50_target_samples = sample_count
            self.mtf50_progress_count = 0
            self.mtf50_result = None
            self.mtf50_result_path = ''
            self.mtf50_stop_requested = False
            self.mtf50_auto_stop_scheduled = False
            self.latest_mtf50_jpeg = None
            self.latest_mtf50_info = None
            self.reset_test_image_frames_locked('mtf50')
            self.mtf50_config = {
                'sample_count': sample_count,
                'test_distance': test_distance,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                **roi,
            }

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        mtf50_cmd = self.build_mtf50_cmd(
            sample_count,
            image_topic,
            show_window,
            roi,
        )
        self.spawn(mtf50_cmd, 'mtf50')
        with self.lock:
            self.mtf50_last_command = [
                cmd for cmd in (camera_cmd, mtf50_cmd) if cmd
            ]
        return self.mtf50_status()

    def stop_mtf50(self):
        self.mtf50_stop_requested = True
        self.stop_process('mtf50')
        with self.lock:
            self.mtf50_running = False
            if self.mtf50_status_text != '已完成':
                self.mtf50_status_text = '已停止'
                self.mtf50_error_message = 'MTF50 测试已停止'
            self.mtf50_finished_sec = self.mtf50_finished_sec or time.time()
        return self.mtf50_status()

    def start_snr(self, config):
        sample_count = clamp_int(
            config.get('sample_count'),
            2,
            10000,
            DEFAULT_SNR_SAMPLE_COUNT,
        )
        test_distance = sanitize_distance_label(config.get('test_distance'))
        ambient_lux = sanitize_lux_value(config.get('ambient_lux'))
        roi_mode = sanitize_roi_mode(config.get('roi_mode'))
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window', False))
        roi = sanitize_roi(config)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到信噪比测试'
                self.finished_sec = self.finished_sec or time.time()
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到信噪比测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到信噪比测试'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到信噪比测试'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            self.mark_mtf50_switched_locked('已切换到信噪比测试')
            self.mark_dynamic_range_switched_locked('已切换到信噪比测试')

            self.snr_status_text = '采集中'
            self.snr_error_message = ''
            self.snr_running = True
            self.snr_started_sec = time.time()
            self.snr_finished_sec = None
            self.snr_target_samples = sample_count
            self.snr_progress_count = 0
            self.snr_result = None
            self.snr_result_path = ''
            self.snr_stop_requested = False
            self.snr_auto_stop_scheduled = False
            self.reset_test_image_frames_locked('snr')
            self.snr_config = {
                'sample_count': sample_count,
                'test_distance': test_distance,
                'ambient_lux': ambient_lux,
                'roi_mode': roi_mode,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                **roi,
            }

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        snr_cmd = self.build_snr_cmd(sample_count, image_topic, show_window, roi)
        self.spawn(snr_cmd, 'snr')
        with self.lock:
            self.snr_last_command = [
                cmd for cmd in (camera_cmd, snr_cmd) if cmd
            ]
        return self.snr_status()

    def stop_snr(self):
        self.snr_stop_requested = True
        self.stop_process('snr')
        with self.lock:
            self.snr_running = False
            if self.snr_status_text != '已完成':
                self.snr_status_text = '已停止'
                self.snr_error_message = '信噪比测试已停止'
            self.snr_finished_sec = self.snr_finished_sec or time.time()
        return self.snr_status()

    def start_ir_fill(self, config):
        sample_count = clamp_int(
            config.get('sample_count'),
            2,
            10000,
            DEFAULT_IR_FILL_SAMPLE_COUNT,
        )
        test_distance = sanitize_distance_label(config.get('test_distance'))
        ambient_lux = sanitize_lux_value(config.get('ambient_lux'))
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))
        show_window = bool(config.get('show_window', False))
        roi = sanitize_roi(config)

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到红外补光测试'
                self.finished_sec = self.finished_sec or time.time()
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到红外补光测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到红外补光测试'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到红外补光测试'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            self.mark_mtf50_switched_locked('已切换到红外补光测试')
            self.mark_dynamic_range_switched_locked('已切换到红外补光测试')

            self.ir_fill_status_text = '采集中'
            self.ir_fill_error_message = ''
            self.ir_fill_running = True
            self.ir_fill_started_sec = time.time()
            self.ir_fill_finished_sec = None
            self.ir_fill_target_samples = sample_count
            self.ir_fill_progress_count = 0
            self.ir_fill_result = None
            self.ir_fill_result_path = ''
            self.ir_fill_stop_requested = False
            self.ir_fill_auto_stop_scheduled = False
            self.reset_test_image_frames_locked('ir_fill')
            self.ir_fill_config = {
                'sample_count': sample_count,
                'test_distance': test_distance,
                'ambient_lux': ambient_lux,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
                'show_window': show_window,
                **roi,
            }

        if start_camera:
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.stop_process('camera')
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        ir_fill_cmd = self.build_ir_fill_cmd(
            sample_count,
            image_topic,
            show_window,
            roi,
        )
        self.spawn(ir_fill_cmd, 'ir_fill')
        with self.lock:
            self.ir_fill_last_command = [
                cmd for cmd in (camera_cmd, ir_fill_cmd) if cmd
            ]
        return self.ir_fill_status()

    def stop_ir_fill(self):
        self.ir_fill_stop_requested = True
        self.stop_process('ir_fill')
        with self.lock:
            stop_camera = bool((self.ir_fill_config or {}).get('start_camera'))
        if stop_camera:
            self.stop_process('camera')
        with self.lock:
            self.ir_fill_running = False
            if self.ir_fill_status_text != '已完成':
                self.ir_fill_status_text = '已停止'
                self.ir_fill_error_message = '红外补光测试已停止'
            self.ir_fill_finished_sec = self.ir_fill_finished_sec or time.time()
        return self.ir_fill_status()

    def mark_dynamic_range_switched_locked(self, message):
        if not self.dynamic_range_running:
            return
        self.dynamic_range_running = False
        if self.dynamic_range_status_text != '测试完成':
            self.dynamic_range_status_text = '未开始'
            self.dynamic_range_error_message = message
        self.dynamic_range_finished_sec = (
            self.dynamic_range_finished_sec or time.time()
        )

    def mark_mtf50_switched_locked(self, message):
        if not self.mtf50_running:
            return
        self.mtf50_running = False
        if self.mtf50_status_text != '已完成':
            self.mtf50_status_text = '未开始'
            self.mtf50_error_message = message
        self.mtf50_finished_sec = self.mtf50_finished_sec or time.time()

    def start_dynamic_range(self, config):
        dynamic_config = sanitize_dynamic_range_config(config)
        image_topic = normalize_topic(config.get('image_topic') or DEFAULT_IMAGE_TOPIC)
        validate_ros_topic(image_topic, 'image_topic')
        video_device = str(config.get('video_device') or DEFAULT_VIDEO_DEVICE).strip()
        pixel_format = normalize_usb_cam_pixel_format(config.get('pixel_format') or 'yuyv2rgb')
        framerate = clamp_float(config.get('framerate'), 1.0, 120.0, 30.0)
        image_width = clamp_int(config.get('image_width'), 1, 10000, 640)
        image_height = clamp_int(config.get('image_height'), 1, 10000, 480)
        auto_exposure = bool(config.get('auto_exposure', True))
        exposure_time_absolute = clamp_int(
            config.get('exposure_time_absolute'),
            1,
            1000000,
            166,
        )
        start_camera = bool(config.get('start_camera'))

        if start_camera and not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if start_camera and not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        self.stop_requested = True
        self.aprilgrid_stop_requested = True
        self.sharpness_stop_requested = True
        self.mtf50_stop_requested = True
        self.snr_stop_requested = True
        self.ir_fill_stop_requested = True
        self.dynamic_range_stop_requested = True
        self.stop_process('eval')
        self.stop_process('aprilgrid')
        self.stop_process('sharpness')
        self.stop_process('mtf50')
        self.stop_process('snr')
        self.stop_process('ir_fill')
        self.set_image_topic(image_topic)

        with self.lock:
            if self.running:
                self.running = False
                if self.status_text != '已完成':
                    self.status_text = '未开始'
                    self.error_message = '已切换到动态范围测试'
                self.finished_sec = self.finished_sec or time.time()
            if self.aprilgrid_running:
                self.aprilgrid_running = False
                if self.aprilgrid_status_text != '已完成':
                    self.aprilgrid_status_text = '未开始'
                    self.aprilgrid_error_message = '已切换到动态范围测试'
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            if self.sharpness_running:
                self.sharpness_running = False
                if self.sharpness_status_text != '已完成':
                    self.sharpness_status_text = '未开始'
                    self.sharpness_error_message = '已切换到动态范围测试'
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            if self.snr_running:
                self.snr_running = False
                if self.snr_status_text != '已完成':
                    self.snr_status_text = '未开始'
                    self.snr_error_message = '已切换到动态范围测试'
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            if self.ir_fill_running:
                self.ir_fill_running = False
                if self.ir_fill_status_text != '已完成':
                    self.ir_fill_status_text = '未开始'
                    self.ir_fill_error_message = '已切换到动态范围测试'
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )
            self.mark_mtf50_switched_locked('已切换到动态范围测试')

            self.dynamic_range_status_text = '采集中'
            self.dynamic_range_error_message = ''
            self.dynamic_range_running = True
            self.dynamic_range_run_id += 1
            self.dynamic_range_started_sec = time.time()
            self.dynamic_range_finished_sec = None
            self.dynamic_range_target_samples = dynamic_config['sample_count']
            self.dynamic_range_progress_count = 0
            self.dynamic_range_samples = []
            self.dynamic_range_result = None
            self.dynamic_range_result_path = ''
            self.dynamic_range_stop_requested = False
            self.latest_dynamic_range_jpeg = None
            self.latest_dynamic_range_info = None
            self.reset_test_image_frames_locked('dynamic_range')
            self.dynamic_range_config = {
                **dynamic_config,
                'image_topic': image_topic,
                'start_camera': start_camera,
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
                'auto_exposure': auto_exposure,
                'exposure_time_absolute': exposure_time_absolute,
            }

        if start_camera:
            self.stop_process('camera')
            time.sleep(0.5)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
            camera_cmd = self.build_camera_cmd(
                image_topic,
                video_device,
                pixel_format,
                framerate,
                image_width,
                image_height,
            )
            self.spawn(camera_cmd, 'camera')
            time.sleep(0.4)
            self.apply_camera_controls(
                video_device,
                auto_exposure,
                exposure_time_absolute,
            )
        else:
            self.stop_process('camera')
            camera_cmd = None

        with self.lock:
            self.dynamic_range_last_command = [
                cmd for cmd in (camera_cmd,) if cmd
            ]
        return self.dynamic_range_status()

    def stop_dynamic_range(self):
        self.dynamic_range_stop_requested = True
        with self.lock:
            stop_camera = bool((self.dynamic_range_config or {}).get('start_camera'))
            self.dynamic_range_running = False
            if self.dynamic_range_status_text != '测试完成':
                self.dynamic_range_status_text = '已停止'
                self.dynamic_range_error_message = '动态范围测试已停止'
            self.dynamic_range_finished_sec = (
                self.dynamic_range_finished_sec or time.time()
            )
            if self.dynamic_range_samples and self.dynamic_range_result is None:
                self.dynamic_range_result = self.build_dynamic_range_result_locked()
            should_save = bool(
                self.dynamic_range_samples and not self.dynamic_range_result_path
            )
        if stop_camera:
            self.stop_process('camera')
        if should_save:
            self.save_dynamic_range_csv()
        return self.dynamic_range_status()

    def build_camera_cmd(
        self,
        image_topic,
        video_device,
        pixel_format,
        framerate,
        image_width,
        image_height,
    ):
        return [
            'ros2',
            'run',
            'usb_cam',
            'usb_cam_node_exe',
            '--ros-args',
            '-p',
            f'video_device:={video_device}',
            '-p',
            f'pixel_format:={pixel_format}',
            '-p',
            f'framerate:={framerate}',
            '-p',
            f'image_width:={image_width}',
            '-p',
            f'image_height:={image_height}',
            '-r',
            f'image_raw:={image_topic}',
        ]

    def build_sharpness_cmd(self, sample_count, image_topic, show_window, roi):
        csv_dir = WORKSPACE / 'results' / 'sharpness'
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'sharpness_eval_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-r',
            f'/sharpness/laplacian_variance:={SHARPNESS_RESULT_TOPIC}',
            '-r',
            f'/sharpness/overlay_image:={SHARPNESS_OVERLAY_TOPIC}',
            '-p',
            f'sample_count:={sample_count}',
            '-p',
            'use_manual_roi:=true',
            '-p',
            f'roi_x:={roi["roi_x"]}',
            '-p',
            f'roi_y:={roi["roi_y"]}',
            '-p',
            f'roi_w:={roi["roi_w"]}',
            '-p',
            f'roi_h:={roi["roi_h"]}',
            '-p',
            'confirm_roi:=false',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'save_csv:=true',
            '-p',
            f'csv_dir:={csv_dir}',
        ]

    def build_mtf50_cmd(self, sample_count, image_topic, show_window, roi):
        csv_dir = WORKSPACE / 'results' / 'mtf50'
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'mtf50_eval_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-r',
            f'/mtf50/value:={MTF50_RESULT_TOPIC}',
            '-r',
            f'/mtf50/overlay_image:={MTF50_OVERLAY_TOPIC}',
            '-p',
            f'capture_count:={sample_count}',
            '-p',
            f'roi_x:={roi["roi_x"]}',
            '-p',
            f'roi_y:={roi["roi_y"]}',
            '-p',
            f'roi_w:={roi["roi_w"]}',
            '-p',
            f'roi_h:={roi["roi_h"]}',
            '-p',
            'auto_roi:=false',
            '-p',
            'confirm_roi:=false',
            '-p',
            'capture_after_confirm:=true',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'interactive_roi:=false',
            '-p',
            'save_csv:=true',
            '-p',
            f'csv_dir:={csv_dir}',
        ]

    def build_snr_cmd(self, sample_count, image_topic, show_window, roi):
        csv_dir = WORKSPACE / 'results' / 'snr'
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'snr_eval_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-p',
            f'sample_count:={sample_count}',
            '-p',
            'use_manual_roi:=true',
            '-p',
            f'roi_x:={roi["roi_x"]}',
            '-p',
            f'roi_y:={roi["roi_y"]}',
            '-p',
            f'roi_w:={roi["roi_w"]}',
            '-p',
            f'roi_h:={roi["roi_h"]}',
            '-p',
            'confirm_roi:=false',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'repeat:=false',
            '-p',
            'save_csv:=true',
            '-p',
            f'csv_dir:={csv_dir}',
        ]

    def build_ir_fill_cmd(self, sample_count, image_topic, show_window, roi):
        csv_dir = WORKSPACE / 'results' / 'ir_fill'
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'ir_fill_eval_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-r',
            f'/ir_fill/brightness_mean:={IR_FILL_BRIGHTNESS_TOPIC}',
            '-r',
            f'/ir_fill/effective_uniformity:={IR_FILL_UNIFORMITY_TOPIC}',
            '-p',
            f'sample_count:={sample_count}',
            '-p',
            'use_manual_roi:=true',
            '-p',
            f'roi_x:={roi["roi_x"]}',
            '-p',
            f'roi_y:={roi["roi_y"]}',
            '-p',
            f'roi_w:={roi["roi_w"]}',
            '-p',
            f'roi_h:={roi["roi_h"]}',
            '-p',
            'confirm_roi:=false',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'repeat:=false',
            '-p',
            'save_csv:=true',
            '-p',
            f'csv_dir:={csv_dir}',
        ]

    def apply_camera_controls(
        self,
        video_device,
        auto_exposure,
        exposure_time_absolute,
    ):
        if not os.path.exists(video_device):
            return

        try:
            controls = list_camera_controls(video_device)
        except Exception as exc:
            self.append_log(f'camera controls unavailable: {exc}')
            return

        commands = []
        if 'auto_exposure' in controls:
            auto_mode = 3 if auto_exposure else 1
            commands.append([
                'v4l2-ctl',
                '-d',
                video_device,
                '-c',
                f'auto_exposure={auto_mode}',
            ])
        else:
            self.append_log('camera control skipped: auto_exposure unsupported')

        if not auto_exposure:
            if 'exposure_time_absolute' in controls:
                commands.append([
                    'v4l2-ctl',
                    '-d',
                    video_device,
                    '-c',
                    f'exposure_time_absolute={int(exposure_time_absolute)}',
                ])
            else:
                self.append_log(
                    'camera control skipped: exposure_time_absolute unsupported'
                )

        for cmd in commands:
            try:
                result = subprocess.run(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    timeout=2.0,
                    check=False,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.append_log(f'camera control failed: {exc}')
                return
            if result.returncode != 0:
                output = (result.stdout or '').strip()
                self.append_log(
                    f'camera control failed ({result.returncode}): '
                    f'{self.format_cmd(cmd)} {output}'
                )

    def camera_options(self, video_device):
        video_device = str(video_device or DEFAULT_VIDEO_DEVICE).strip()
        if not video_device.startswith('/dev/video'):
            raise ValueError('video_device 必须类似 /dev/video0')
        if not os.path.exists(video_device):
            raise ValueError(f'视频设备不存在: {video_device}')

        formats = list_camera_formats(video_device)
        controls = list_camera_controls(video_device)
        exposure = build_exposure_options(controls)
        return {
            'ok': True,
            'video_device': video_device,
            'formats': formats,
            'exposure': exposure,
        }

    def build_eval_cmd(self, sample_count, image_topic, show_window, roi):
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'response_time_eval_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-r',
            f'/response_time/delay_ms:={DELAY_TOPIC}',
            '-r',
            f'/response_time/average_delay_ms:={AVERAGE_TOPIC}',
            '-r',
            f'/response_time/valid_samples:={VALID_SAMPLES_TOPIC}',
            '-r',
            f'/response_time/overlay_image:={OVERLAY_TOPIC}',
            '-p',
            f'sample_count:={sample_count}',
            '-p',
            f'min_valid_samples:={sample_count}',
            '-p',
            'use_manual_roi:=true',
            '-p',
            f'roi_x:={roi["roi_x"]}',
            '-p',
            f'roi_y:={roi["roi_y"]}',
            '-p',
            f'roi_w:={roi["roi_w"]}',
            '-p',
            f'roi_h:={roi["roi_h"]}',
            '-p',
            'confirm_roi:=false',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'publish_overlay:=true',
        ]

    def build_aprilgrid_cmd(
        self,
        sample_count,
        min_detected_tags,
        image_topic,
        show_window,
        aprilgrid,
    ):
        return [
            'ros2',
            'run',
            'camera_eval_pkg',
            'aprilgrid_calibration_node',
            '--ros-args',
            '-p',
            f'image_topic:={image_topic}',
            '-p',
            f'sample_count:={sample_count}',
            '-p',
            f'min_calibration_samples:={sample_count}',
            '-p',
            f'min_detected_tags:={min_detected_tags}',
            '-p',
            f'tag_family:={aprilgrid["tag_family"]}',
            '-p',
            f'rows:={aprilgrid["rows"]}',
            '-p',
            f'cols:={aprilgrid["cols"]}',
            '-p',
            f'tag_size:={aprilgrid["tag_size"]}',
            '-p',
            f'tag_spacing:={aprilgrid["tag_spacing"]}',
            '-p',
            f'start_id:={aprilgrid["start_id"]}',
            '-p',
            f'id_order:={aprilgrid["id_order"]}',
            '-p',
            f'id_origin:={aprilgrid["id_origin"]}',
            '-p',
            f'tag_corner_rotation:={aprilgrid["tag_corner_rotation"]}',
            '-p',
            f'origin:={aprilgrid["origin"]}',
            '-p',
            f'auto_capture:={"true" if aprilgrid["auto_capture"] else "false"}',
            '-p',
            f'min_sample_interval_sec:={aprilgrid["min_sample_interval_sec"]}',
            '-p',
            f'min_motion_px:={aprilgrid["min_motion_px"]}',
            '-p',
            f'min_area_change_ratio:={aprilgrid["min_area_change_ratio"]}',
            '-p',
            f'try_inverted_image:={"true" if aprilgrid["try_inverted_image"] else "false"}',
            '-p',
            f'detection_backend:={aprilgrid["detection_backend"]}',
            '-p',
            f'debug_image_topic:={APRILGRID_DEBUG_TOPIC}',
            '-p',
            f'status_topic:={APRILGRID_STATUS_TOPIC}',
            '-p',
            f'camera_info_topic:={APRILGRID_CAMERA_INFO_TOPIC}',
            '-p',
            f'horizontal_fov_topic:={APRILGRID_HORIZONTAL_FOV_TOPIC}',
            '-p',
            f'vertical_fov_topic:={APRILGRID_VERTICAL_FOV_TOPIC}',
            '-p',
            f'show_window:={"true" if show_window else "false"}',
            '-p',
            'save_dir:=~/ros2_ws/results/aprilgrid_calibration',
        ]

    def spawn(self, cmd, name):
        self.append_log(f'start {name}: {self.format_cmd(cmd)}')
        proc = subprocess.Popen(
            self.wrap_ros_cmd(cmd),
            cwd=str(WORKSPACE),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            preexec_fn=os.setsid,
        )
        with self.lock:
            self.processes[name] = proc
        threading.Thread(
            target=self.drain_process_output,
            args=(proc, name),
            daemon=True,
        ).start()
        return proc

    def wrap_ros_cmd(self, cmd):
        setup_parts = [
            'source /opt/ros/humble/setup.bash 2>/dev/null || true',
            'source install/setup.bash 2>/dev/null || true',
            self.format_cmd(cmd),
        ]
        return ['bash', '-lc', ' && '.join(setup_parts)]

    def drain_process_output(self, proc, name):
        assert proc.stdout is not None
        for line in proc.stdout:
            line = line.rstrip()
            if not line:
                continue
            with self.lock:
                if self.processes.get(name) is not proc:
                    continue
                if name == 'eval' and self.stop_requested:
                    continue
                if name == 'aprilgrid' and self.aprilgrid_stop_requested:
                    continue
                if name == 'sharpness' and self.sharpness_stop_requested:
                    continue
                if name == 'mtf50' and self.mtf50_stop_requested:
                    continue
                if name == 'snr' and self.snr_stop_requested:
                    continue
                if name == 'ir_fill' and self.ir_fill_stop_requested:
                    continue
                self.append_log(f'[{name}] {line}')
                if name == 'eval':
                    self.parse_eval_log(line)
                elif name == 'aprilgrid':
                    self.parse_aprilgrid_log(line)
                elif name == 'sharpness':
                    self.parse_sharpness_log(line)
                elif name == 'mtf50':
                    self.parse_mtf50_log(line)
                elif name == 'snr':
                    self.parse_snr_log(line)
                elif name == 'ir_fill':
                    self.parse_ir_fill_log(line)

        return_code = proc.wait()
        with self.lock:
            if self.processes.get(name) is not proc:
                return
            self.append_log(f'{name} exited with code {return_code}')
            if name == 'eval':
                self.processes.pop('eval', None)
                was_running = self.running
                self.running = False
                if self.result is None and not self.stop_requested:
                    if was_running and return_code == 0 and len(self.samples) >= self.target_samples:
                        delays = [float(item['delay_ms']) for item in self.samples]
                        self.result = self.build_result_from_delays(delays)
                        self.status_text = '已完成'
                    elif self.status_text != '已完成':
                        self.status_text = '发生错误'
                        self.error_message = (
                            self.error_message
                            or f'响应时间节点已退出，返回码 {return_code}'
                        )
                self.finished_sec = self.finished_sec or time.time()
            elif name == 'aprilgrid':
                self.processes.pop('aprilgrid', None)
                was_running = self.aprilgrid_running
                self.aprilgrid_running = False
                if (
                    not self.aprilgrid_calibrated
                    and not self.aprilgrid_result
                    and was_running
                    and not self.aprilgrid_stop_requested
                ):
                    self.aprilgrid_status_text = '发生错误'
                    self.aprilgrid_error_message = (
                        self.aprilgrid_error_message
                        or f'AprilGrid 标定节点已退出，返回码 {return_code}'
                    )
                self.aprilgrid_finished_sec = (
                    self.aprilgrid_finished_sec or time.time()
                )
            elif name == 'sharpness':
                self.processes.pop('sharpness', None)
                was_running = self.sharpness_running
                self.sharpness_running = False
                has_sharpness = (
                    self.sharpness_result is not None
                    and self.sharpness_result.get('sharpness') is not None
                )
                if (
                    not has_sharpness
                    and was_running
                    and not self.sharpness_stop_requested
                ):
                    self.sharpness_status_text = '发生错误'
                    self.sharpness_error_message = (
                        self.sharpness_error_message
                        or f'清晰度测试程序已退出，返回码 {return_code}'
                    )
                self.sharpness_finished_sec = (
                    self.sharpness_finished_sec or time.time()
                )
            elif name == 'mtf50':
                self.processes.pop('mtf50', None)
                was_running = self.mtf50_running
                self.mtf50_running = False
                result = self.mtf50_result or {}
                has_mtf50 = result.get('mtf50') is not None
                if (
                    not has_mtf50
                    and was_running
                    and not self.mtf50_stop_requested
                ):
                    self.mtf50_status_text = '发生错误'
                    self.mtf50_error_message = (
                        self.mtf50_error_message
                        or f'MTF50 测试程序已退出，返回码 {return_code}'
                    )
                self.mtf50_finished_sec = (
                    self.mtf50_finished_sec or time.time()
                )
            elif name == 'snr':
                self.processes.pop('snr', None)
                was_running = self.snr_running
                self.snr_running = False
                result = self.snr_result or {}
                has_result = result.get('snr_db') is not None
                if (
                    not has_result
                    and was_running
                    and not self.snr_stop_requested
                ):
                    self.snr_status_text = '发生错误'
                    self.snr_error_message = (
                        self.snr_error_message
                        or f'信噪比测试程序已退出，返回码 {return_code}'
                    )
                self.snr_finished_sec = self.snr_finished_sec or time.time()
            elif name == 'ir_fill':
                self.processes.pop('ir_fill', None)
                was_running = self.ir_fill_running
                self.ir_fill_running = False
                result = self.ir_fill_result or {}
                has_result = (
                    result.get('brightness_mean') is not None
                    and result.get('effective_uniformity') is not None
                )
                if (
                    not has_result
                    and was_running
                    and not self.ir_fill_stop_requested
                ):
                    self.ir_fill_status_text = '发生错误'
                    self.ir_fill_error_message = (
                        self.ir_fill_error_message
                        or f'红外补光测试程序已退出，返回码 {return_code}'
                    )
                self.ir_fill_finished_sec = (
                    self.ir_fill_finished_sec or time.time()
                )

    def parse_eval_log(self, line):
        csv_match = CSV_RE.search(line)
        if csv_match:
            csv_path = os.path.expanduser(csv_match.group(1).strip())
            if not is_allowed_csv_path(csv_path):
                self.append_log(f'ignored CSV outside results dir: {csv_path}')
                return
            with self.lock:
                self.csv_path = csv_path
            return

        sample_match = SAMPLE_RE.search(line)
        if sample_match:
            index = int(sample_match.group(1))
            target = int(sample_match.group(2))
            delay_ms = float(sample_match.group(3))
            self.upsert_sample({
                'sample_index': index,
                'target_samples': target,
                'delay_ms': delay_ms,
                'received_time_sec': time.time(),
                'source': 'log',
            })
            return

        result_match = RESULT_RE.search(line)
        if result_match:
            result = {
                'count': int(result_match.group(1)),
                'mean_response_time_ms': float(result_match.group(2)),
                'std_ms': float(result_match.group(3)),
                'min_ms': float(result_match.group(4)),
                'max_ms': float(result_match.group(5)),
            }
            with self.lock:
                self.result = result
                self.metrics['average_delay_ms'] = result['mean_response_time_ms']
                self.status_text = '已完成'
                self.running = False
                self.finished_sec = time.time()
            self.schedule_eval_auto_stop()
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if self.status_text != '已完成':
                    self.error_message = line

    def parse_aprilgrid_log(self, line):
        sample_match = APRILGRID_SAMPLE_RE.search(line)
        if sample_match:
            with self.lock:
                self.aprilgrid_progress_count = max(
                    self.aprilgrid_progress_count,
                    int(sample_match.group(1)),
                )
                self.aprilgrid_target_samples = int(sample_match.group(2))
                self.aprilgrid_known_tags = int(sample_match.group(3))
            return

        rms_match = APRILGRID_RMS_RE.search(line)
        if rms_match:
            with self.lock:
                self.update_aprilgrid_result_locked(
                    rms_reprojection_error_px=float(rms_match.group(1))
                )
                self.aprilgrid_status_text = '已完成'
                self.aprilgrid_calibrated = True
                self.aprilgrid_running = False
                self.aprilgrid_finished_sec = time.time()
            return

        fov_match = APRILGRID_FOV_RE.search(line)
        if fov_match:
            with self.lock:
                self.update_aprilgrid_result_locked(
                    horizontal_fov_deg=float(fov_match.group(1)),
                    vertical_fov_deg=float(fov_match.group(2)),
                )
            return

        path_match = APRILGRID_PATH_RE.search(line)
        if path_match:
            path = os.path.expanduser(path_match.group(1).strip())
            if not is_allowed_aprilgrid_path(path):
                self.append_log(f'ignored AprilGrid YAML outside results dir: {path}')
                return
            result = read_aprilgrid_result_yaml(path)
            with self.lock:
                self.aprilgrid_result_path = path
                if result:
                    self.update_aprilgrid_result_locked(**result)
                self.aprilgrid_status_text = '已完成'
                self.aprilgrid_calibrated = True
                self.aprilgrid_running = False
                self.aprilgrid_finished_sec = time.time()
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if (
                    self.aprilgrid_status_text != '已完成'
                    and not self.aprilgrid_stop_requested
                ):
                    self.aprilgrid_error_message = line

    def parse_sharpness_log(self, line):
        csv_match = SHARPNESS_CSV_RE.search(line)
        if csv_match:
            path = os.path.expanduser(csv_match.group(1).strip())
            if not is_allowed_sharpness_path(path):
                self.append_log(f'ignored sharpness CSV outside results dir: {path}')
                return
            with self.lock:
                self.sharpness_result_path = path
            return

        sample_match = SHARPNESS_SAMPLE_RE.search(line)
        if sample_match:
            with self.lock:
                self.sharpness_progress_count = max(
                    self.sharpness_progress_count,
                    int(sample_match.group(1)),
                )
                self.sharpness_target_samples = int(sample_match.group(2))
            return

        frames_match = SHARPNESS_FRAMES_RE.search(line)
        if frames_match:
            with self.lock:
                self.update_sharpness_result_locked(
                    frames_used=int(frames_match.group(1))
                )
            return

        roi_match = SHARPNESS_ROI_RE.search(line)
        if roi_match:
            roi = {
                'roi_x': int(roi_match.group(1)),
                'roi_y': int(roi_match.group(2)),
                'roi_w': int(roi_match.group(3)),
                'roi_h': int(roi_match.group(4)),
                'roi_mode': roi_match.group(5),
            }
            with self.lock:
                self.update_sharpness_result_locked(**roi)
            return

        value_match = SHARPNESS_VALUE_RE.search(line)
        if value_match:
            sharpness_value = float(value_match.group(1))
            with self.lock:
                self.update_sharpness_result_locked(
                    sharpness=sharpness_value,
                    laplacian_variance=sharpness_value,
                )
                self.sharpness_status_text = '已完成'
                self.sharpness_running = False
                self.sharpness_progress_count = max(
                    self.sharpness_progress_count,
                    self.sharpness_target_samples,
                )
                self.sharpness_finished_sec = time.time()
            self.schedule_sharpness_auto_stop()
            return

        stats_match = SHARPNESS_STATS_RE.search(line)
        if stats_match:
            with self.lock:
                self.update_sharpness_result_locked(
                    frame_score_mean=float(stats_match.group(1)),
                    frame_score_std=float(stats_match.group(2)),
                    frame_score_min=float(stats_match.group(3)),
                    frame_score_max=float(stats_match.group(4)),
                )
            return

        avg_roi_match = SHARPNESS_AVG_ROI_RE.search(line)
        if avg_roi_match:
            with self.lock:
                self.update_sharpness_result_locked(
                    avg_roi_laplacian_variance=float(avg_roi_match.group(1))
                )
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if (
                    self.sharpness_status_text != '已完成'
                    and not self.sharpness_stop_requested
                ):
                    self.sharpness_error_message = line

    def parse_mtf50_log(self, line):
        csv_match = SHARPNESS_CSV_RE.search(line)
        if csv_match:
            path = os.path.expanduser(csv_match.group(1).strip())
            if not is_allowed_mtf50_path(path):
                self.append_log(f'ignored MTF50 CSV outside results dir: {path}')
                return
            with self.lock:
                self.mtf50_result_path = path
            return

        sample_match = SHARPNESS_SAMPLE_RE.search(line)
        if sample_match:
            with self.lock:
                self.mtf50_progress_count = max(
                    self.mtf50_progress_count,
                    int(sample_match.group(1)),
                )
                self.mtf50_target_samples = int(sample_match.group(2))
            return

        roi_match = MTF50_ROI_RE.search(line)
        if roi_match:
            roi = {
                'roi_mode': roi_match.group(1),
                'roi_x': int(roi_match.group(2)),
                'roi_y': int(roi_match.group(3)),
                'roi_w': int(roi_match.group(4)),
                'roi_h': int(roi_match.group(5)),
            }
            with self.lock:
                self.update_mtf50_result_locked(**roi)
            return

        result_match = MTF50_RESULT_RE.search(line)
        if result_match:
            mtf50_value = float(result_match.group(1))
            mtf50_std = float(result_match.group(2))
            valid_samples = int(result_match.group(3))
            capture_count = int(result_match.group(4))
            with self.lock:
                self.update_mtf50_result_locked(
                    mtf50=mtf50_value,
                    mtf50_cycles_per_pixel=mtf50_value,
                    mtf50_frame_std=mtf50_std,
                    valid_samples=valid_samples,
                    frames_used=valid_samples,
                    capture_count=capture_count,
                    result_source='frame_mean_slanted_edge',
                )
                self.mtf50_status_text = '已完成'
                self.mtf50_running = False
                self.mtf50_progress_count = max(
                    self.mtf50_progress_count,
                    capture_count,
                )
                self.mtf50_target_samples = capture_count
                self.mtf50_finished_sec = time.time()
            self.schedule_mtf50_auto_stop()
            return

        invalid_match = MTF50_INVALID_RE.search(line)
        if invalid_match:
            valid_samples = int(invalid_match.group(1))
            capture_count = int(invalid_match.group(2))
            with self.lock:
                self.update_mtf50_result_locked(
                    valid_samples=valid_samples,
                    frames_used=valid_samples,
                    capture_count=capture_count,
                    result_source='invalid',
                )
                self.mtf50_status_text = '发生错误'
                self.mtf50_error_message = (
                    'MTF50 无有效结果，请检查 ROI 是否只包含一条高对比斜边'
                )
                self.mtf50_running = False
                self.mtf50_progress_count = max(
                    self.mtf50_progress_count,
                    capture_count,
                )
                self.mtf50_target_samples = capture_count
                self.mtf50_finished_sec = time.time()
            self.schedule_mtf50_auto_stop()
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if (
                    self.mtf50_status_text != '已完成'
                    and not self.mtf50_stop_requested
                ):
                    self.mtf50_error_message = line

    def parse_snr_log(self, line):
        csv_match = SNR_CSV_RE.search(line)
        if csv_match:
            path = os.path.expanduser(csv_match.group(1).strip())
            if not is_allowed_snr_path(path):
                self.append_log(f'ignored SNR CSV outside results dir: {path}')
                return
            with self.lock:
                self.snr_result_path = path
            return

        sample_match = SNR_SAMPLE_RE.search(line)
        if sample_match:
            with self.lock:
                self.snr_progress_count = max(
                    self.snr_progress_count,
                    int(sample_match.group(1)),
                )
                self.snr_target_samples = int(sample_match.group(2))
            return

        frames_match = SNR_FRAMES_RE.search(line)
        if frames_match:
            with self.lock:
                self.update_snr_result_locked(
                    frames_used=int(frames_match.group(1))
                )
            return

        roi_match = SNR_ROI_RE.search(line)
        if roi_match:
            with self.lock:
                configured_mode = (self.snr_config or {}).get('roi_mode')
                node_roi_mode = roi_match.group(5)
                roi = {
                    'roi_x': int(roi_match.group(1)),
                    'roi_y': int(roi_match.group(2)),
                    'roi_w': int(roi_match.group(3)),
                    'roi_h': int(roi_match.group(4)),
                    'roi_mode': configured_mode or node_roi_mode,
                    'node_roi_mode': node_roi_mode,
                }
                self.update_snr_result_locked(**roi)
            return

        signal_match = SNR_SIGNAL_RE.search(line)
        if signal_match:
            with self.lock:
                self.update_snr_result_locked(
                    signal_mean=float(signal_match.group(1))
                )
            return

        noise_match = SNR_NOISE_RE.search(line)
        if noise_match:
            with self.lock:
                self.update_snr_result_locked(
                    noise_mean=float(noise_match.group(1))
                )
            return

        frame_mean_match = SNR_FRAME_MEAN_RE.search(line)
        if frame_mean_match:
            with self.lock:
                self.update_snr_result_locked(
                    frame_roi_mean_avg=float(frame_mean_match.group(1)),
                    frame_roi_mean_std=float(frame_mean_match.group(2)),
                )
            return

        frame_noise_match = SNR_FRAME_NOISE_RE.search(line)
        if frame_noise_match:
            with self.lock:
                self.update_snr_result_locked(
                    noise_mean=float(frame_noise_match.group(1)),
                    frame_noise_mean_std=float(frame_noise_match.group(2)),
                )
            return

        frame_snr_match = SNR_FRAME_SNR_RE.search(line)
        if frame_snr_match:
            with self.lock:
                self.update_snr_result_locked(
                    snr=float(frame_snr_match.group(1)),
                    frame_snr_std=float(frame_snr_match.group(2)),
                )
            return

        frame_snr_db_match = SNR_FRAME_SNR_DB_RE.search(line)
        if frame_snr_db_match:
            with self.lock:
                self.update_snr_result_locked(
                    frame_snr_db_mean=float(frame_snr_db_match.group(1)),
                    frame_snr_db_std=float(frame_snr_db_match.group(2)),
                )
            return

        db_match = SNR_DB_RE.search(line)
        if db_match:
            with self.lock:
                self.update_snr_result_locked(snr_db=float(db_match.group(1)))
                self.snr_status_text = '已完成'
                self.snr_running = False
                self.snr_progress_count = max(
                    self.snr_progress_count,
                    self.snr_target_samples,
                )
                self.snr_finished_sec = time.time()
            self.schedule_snr_auto_stop()
            return

        method_match = SNR_METHOD_RE.search(line)
        if method_match:
            with self.lock:
                self.update_snr_result_locked(
                    result_source=method_match.group(1).strip()
                )
            return

        linear_match = SNR_LINEAR_RE.search(line)
        if linear_match:
            with self.lock:
                self.update_snr_result_locked(snr=float(linear_match.group(1)))
            return

        if 'SNR evaluation failed' in line:
            with self.lock:
                if self.snr_status_text != '已完成' and not self.snr_stop_requested:
                    self.snr_status_text = '发生错误'
                    self.snr_error_message = line
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if (
                    self.snr_status_text != '已完成'
                    and not self.snr_stop_requested
                ):
                    self.snr_error_message = line

    def parse_ir_fill_log(self, line):
        csv_match = IR_FILL_CSV_RE.search(line)
        if csv_match:
            path = os.path.expanduser(csv_match.group(1).strip())
            if not is_allowed_ir_fill_path(path):
                self.append_log(f'ignored IR fill CSV outside results dir: {path}')
                return
            with self.lock:
                self.ir_fill_result_path = path
            return

        sample_match = IR_FILL_SAMPLE_RE.search(line)
        if sample_match:
            with self.lock:
                self.ir_fill_progress_count = max(
                    self.ir_fill_progress_count,
                    int(sample_match.group(1)),
                )
                self.ir_fill_target_samples = int(sample_match.group(2))
            return

        frames_match = IR_FILL_FRAMES_RE.search(line)
        if frames_match:
            with self.lock:
                self.update_ir_fill_result_locked(
                    frames_used=int(frames_match.group(1))
                )
            return

        roi_match = IR_FILL_ROI_RE.search(line)
        if roi_match:
            roi = {
                'roi_x': int(roi_match.group(1)),
                'roi_y': int(roi_match.group(2)),
                'roi_w': int(roi_match.group(3)),
                'roi_h': int(roi_match.group(4)),
                'roi_mode': roi_match.group(5),
            }
            with self.lock:
                self.update_ir_fill_result_locked(**roi)
            return

        brightness_match = IR_FILL_BRIGHTNESS_RE.search(line)
        if brightness_match:
            should_auto_stop = False
            with self.lock:
                self.update_ir_fill_result_locked(
                    brightness_mean=float(brightness_match.group(1))
                )
                should_auto_stop = self.complete_ir_fill_if_ready_locked()
            if should_auto_stop:
                self.schedule_ir_fill_auto_stop()
            return

        uniformity_match = IR_FILL_UNIFORMITY_RE.search(line)
        if uniformity_match:
            should_auto_stop = False
            with self.lock:
                self.update_ir_fill_result_locked(
                    effective_uniformity=float(uniformity_match.group(1)),
                    valid_area_ratio=float(uniformity_match.group(2)),
                )
                should_auto_stop = self.complete_ir_fill_if_ready_locked()
            if should_auto_stop:
                self.schedule_ir_fill_auto_stop()
            return

        low_high_match = IR_FILL_LOW_HIGH_RE.search(line)
        if low_high_match:
            with self.lock:
                self.update_ir_fill_result_locked(
                    uniformity_low_high=float(low_high_match.group(1)),
                    uniformity_low_gray=float(low_high_match.group(2)),
                    uniformity_high_gray=float(low_high_match.group(3)),
                )
            return

        if any(marker in line for marker in ERROR_MARKERS):
            with self.lock:
                if (
                    self.ir_fill_status_text != '已完成'
                    and not self.ir_fill_stop_requested
                ):
                    self.ir_fill_error_message = line

    def refresh_from_csv(self):
        with self.lock:
            path = self.csv_path
        if not path:
            return
        try:
            stat = os.stat(path)
        except OSError:
            return
        if stat.st_mtime <= self.csv_mtime and self.csv_rows_loaded == len(self.samples):
            return

        try:
            with open(path, newline='') as csv_file:
                rows = list(csv.DictReader(csv_file))
        except (OSError, csv.Error) as exc:
            self.append_log(f'CSV read failed: {exc}')
            return

        for row in rows:
            try:
                self.upsert_sample({
                    'sample_index': int(row['sample_index']),
                    'wall_time_sec': float(row['wall_time_sec']),
                    'real_time_ms': float(row['real_time_ms']),
                    'camera_time_ms': float(row['camera_time_ms']),
                    'delay_ms': float(row['delay_ms']),
                    'decoded_counter': int(row['decoded_counter']),
                    'confidence': float(row['confidence']),
                    'frame_id': int(row['frame_id']),
                    'roi_x': int(row['roi_x']),
                    'roi_y': int(row['roi_y']),
                    'roi_w': int(row['roi_w']),
                    'roi_h': int(row['roi_h']),
                    'roi_source': row.get('roi_source', ''),
                    'source': 'csv',
                })
            except (KeyError, TypeError, ValueError):
                continue

        with self.lock:
            self.csv_mtime = stat.st_mtime
            self.csv_rows_loaded = len(rows)
            needs_full_result = (
                self.result is None
                or self.result.get('std_ms') is None
                or int(self.result.get('count') or 0) < self.target_samples
            )
            if needs_full_result and len(self.samples) >= self.target_samples:
                delays = [float(item['delay_ms']) for item in self.samples]
                self.result = self.build_result_from_delays(delays)
                self.metrics['average_delay_ms'] = self.result['mean_response_time_ms']
                self.status_text = '已完成'
                self.running = False
                self.finished_sec = self.finished_sec or time.time()
                should_auto_stop = True
            else:
                should_auto_stop = False
        if should_auto_stop:
            self.schedule_eval_auto_stop()

    def upsert_sample(self, sample):
        index = int(sample['sample_index'])
        with self.lock:
            existing = self.sample_by_index.get(index, {})
            merged = {**existing, **sample}
            merged['sample_index'] = index
            merged['delay_ms'] = float(merged['delay_ms'])
            self.sample_by_index[index] = merged
            self.samples = [
                self.sample_by_index[key]
                for key in sorted(self.sample_by_index)
            ]
            self.metrics['valid_samples'] = max(
                int(self.metrics.get('valid_samples') or 0),
                len(self.samples),
            )
            self.metrics['latest_delay_ms'] = merged['delay_ms']
            delays = [float(item['delay_ms']) for item in self.samples]
            if delays:
                self.metrics['average_delay_ms'] = float(sum(delays) / len(delays))

    def build_result_from_delays(self, delays):
        values = [float(value) for value in delays]
        if not values:
            return None
        array = np.array(values, dtype=np.float32)
        return {
            'count': int(array.size),
            'mean_response_time_ms': float(np.mean(array)),
            'std_ms': float(np.std(array)),
            'min_ms': float(np.min(array)),
            'max_ms': float(np.max(array)),
        }

    def build_result_from_mean(self, mean_ms):
        delays = [float(item['delay_ms']) for item in self.samples]
        result = self.build_result_from_delays(delays)
        if result is None:
            result = {
                'count': int(self.metrics.get('valid_samples') or 0),
                'mean_response_time_ms': float(mean_ms),
                'std_ms': None,
                'min_ms': None,
                'max_ms': None,
            }
        else:
            result['mean_response_time_ms'] = float(mean_ms)
        return result

    def filtered_sample_data_locked(self):
        config = dict(self.config or {})
        filter_outliers = bool(config.get('filter_outliers', True))
        max_valid_delay_ms = float(config.get('max_valid_delay_ms') or 1000.0)
        annotated_samples = []
        included_delays = []

        for sample in self.samples:
            item = dict(sample)
            delay_ms = float(item.get('delay_ms') or 0.0)
            included = True
            reason = ''
            if filter_outliers and delay_ms > max_valid_delay_ms:
                included = False
                reason = f'>{max_valid_delay_ms:.1f} ms'

            item['included_in_mean'] = included
            item['exclude_reason'] = reason
            annotated_samples.append(item)
            if included:
                included_delays.append(delay_ms)

        filtered_result = self.build_result_from_delays(included_delays)
        return annotated_samples, filtered_result, {
            'enabled': filter_outliers,
            'max_valid_delay_ms': max_valid_delay_ms,
            'included_count': len(included_delays),
            'excluded_count': len(annotated_samples) - len(included_delays),
            'has_samples': bool(annotated_samples),
        }

    def schedule_eval_auto_stop(self):
        with self.lock:
            if self.auto_stop_scheduled:
                return
            proc = self.processes.get('eval')
            if proc is None:
                return
            self.auto_stop_scheduled = True
        threading.Thread(
            target=self.delayed_stop_eval,
            args=(proc,),
            daemon=True,
        ).start()

    def delayed_stop_eval(self, proc):
        time.sleep(0.8)
        self.stop_process('eval', expected_proc=proc)

    def schedule_sharpness_auto_stop(self):
        with self.lock:
            if self.sharpness_auto_stop_scheduled:
                return
            proc = self.processes.get('sharpness')
            if proc is None:
                return
            self.sharpness_auto_stop_scheduled = True
        threading.Thread(
            target=self.delayed_stop_sharpness,
            args=(proc,),
            daemon=True,
        ).start()

    def delayed_stop_sharpness(self, proc):
        time.sleep(0.8)
        self.stop_process('sharpness', expected_proc=proc)

    def schedule_mtf50_auto_stop(self):
        with self.lock:
            if self.mtf50_auto_stop_scheduled:
                return
            proc = self.processes.get('mtf50')
            if proc is None:
                return
            self.mtf50_auto_stop_scheduled = True
        threading.Thread(
            target=self.delayed_stop_mtf50,
            args=(proc,),
            daemon=True,
        ).start()

    def delayed_stop_mtf50(self, proc):
        time.sleep(0.8)
        self.stop_process('mtf50', expected_proc=proc)

    def schedule_snr_auto_stop(self):
        with self.lock:
            if self.snr_auto_stop_scheduled:
                return
            proc = self.processes.get('snr')
            if proc is None:
                return
            self.snr_auto_stop_scheduled = True
        threading.Thread(
            target=self.delayed_stop_snr,
            args=(proc,),
            daemon=True,
        ).start()

    def delayed_stop_snr(self, proc):
        time.sleep(0.8)
        self.stop_process('snr', expected_proc=proc)

    def schedule_ir_fill_auto_stop(self):
        with self.lock:
            if self.ir_fill_auto_stop_scheduled:
                return
            proc = self.processes.get('ir_fill')
            if proc is None:
                return
            self.ir_fill_auto_stop_scheduled = True
        threading.Thread(
            target=self.delayed_stop_ir_fill,
            args=(proc,),
            daemon=True,
        ).start()

    def delayed_stop_ir_fill(self, proc):
        time.sleep(0.8)
        self.stop_process('ir_fill', expected_proc=proc)

    def status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = max(
                len(self.samples),
                int(self.metrics.get('valid_samples') or 0),
            )
            latest_delay = self.metrics.get('latest_delay_ms')
            samples, filtered_result, outlier_filter = self.filtered_sample_data_locked()
            filter_removed_all = (
                outlier_filter.get('enabled')
                and outlier_filter.get('has_samples')
                and outlier_filter.get('included_count') == 0
            )
            current_mean = (
                filtered_result.get('mean_response_time_ms')
                if filtered_result
                else None if filter_removed_all else self.metrics.get('average_delay_ms')
            )
            result = dict(self.result) if self.result else None
            raw_mean = result.get('mean_response_time_ms') if result else None
            status_text = self.status_text
            if self.running:
                status_text = '正在采集'
            elif result is not None:
                status_text = '已完成'
            elif self.error_message and status_text != '未开始':
                status_text = '发生错误'
            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.running),
                'error_message': self.error_message,
                'sample_count': int(self.target_samples),
                'progress_count': int(progress),
                'progress_ratio': (
                    float(progress) / float(self.target_samples)
                    if self.target_samples
                    else 0.0
                ),
                'latest_delay_ms': latest_delay,
                'current_mean_response_time_ms': current_mean,
                'mean_response_time_ms': (
                    filtered_result.get('mean_response_time_ms')
                    if filtered_result
                    else None if filter_removed_all else raw_mean
                ),
                'raw_mean_response_time_ms': raw_mean,
                'result': result,
                'filtered_result': filtered_result,
                'outlier_filter': outlier_filter,
                'samples': samples,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'overlay': dict(self.latest_overlay_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.started_sec,
                'finished_sec': self.finished_sec,
                'config': dict(self.config),
                'csv_path': self.csv_path,
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'eval')
                },
                'last_command': [self.format_cmd(cmd) for cmd in self.last_command],
                'response_topics': {
                    'delay_ms': DELAY_TOPIC,
                    'average_delay_ms': AVERAGE_TOPIC,
                    'valid_samples': VALID_SAMPLES_TOPIC,
                    'overlay_image': OVERLAY_TOPIC,
                },
                'logs': list(self.log_tail),
            }

    def aprilgrid_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.aprilgrid_progress_count or 0)
            target = int(self.aprilgrid_target_samples or DEFAULT_APRILGRID_SAMPLE_COUNT)
            result = dict(self.aprilgrid_result or {})
            if self.aprilgrid_result_path:
                result['path'] = self.aprilgrid_result_path

            status_text = self.aprilgrid_status_text
            if self.aprilgrid_running:
                status_text = '正在采集'
            elif self.aprilgrid_calibrated or result:
                status_text = '已完成'
            elif self.aprilgrid_error_message and status_text != '未开始':
                status_text = '发生错误'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.aprilgrid_running),
                'error_message': self.aprilgrid_error_message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'detected_tags': int(self.aprilgrid_detected_tags or 0),
                'known_tags': int(self.aprilgrid_known_tags or 0),
                'unknown_tags': int(self.aprilgrid_unknown_tags or 0),
                'message': self.aprilgrid_message,
                'calibrated': bool(self.aprilgrid_calibrated),
                'result': result or None,
                'result_path': self.aprilgrid_result_path,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'debug_image': dict(self.latest_aprilgrid_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.aprilgrid_started_sec,
                'finished_sec': self.aprilgrid_finished_sec,
                'config': dict(self.aprilgrid_config),
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'aprilgrid')
                },
                'last_command': [
                    self.format_cmd(cmd) for cmd in self.aprilgrid_last_command
                ],
                'aprilgrid_topics': {
                    'debug_image': APRILGRID_DEBUG_TOPIC,
                    'status': APRILGRID_STATUS_TOPIC,
                    'camera_info': APRILGRID_CAMERA_INFO_TOPIC,
                    'horizontal_fov_deg': APRILGRID_HORIZONTAL_FOV_TOPIC,
                    'vertical_fov_deg': APRILGRID_VERTICAL_FOV_TOPIC,
                },
                'logs': list(self.log_tail),
            }

    def aprilgrid_result_file_path(self):
        with self.lock:
            return self.aprilgrid_result_path

    def sharpness_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.sharpness_progress_count or 0)
            target = int(
                self.sharpness_target_samples
                or DEFAULT_SHARPNESS_SAMPLE_COUNT
            )
            config = dict(self.sharpness_config or {})
            config_roi = {
                'roi_x': int(config.get('roi_x') or 0),
                'roi_y': int(config.get('roi_y') or 0),
                'roi_w': int(config.get('roi_w') or 320),
                'roi_h': int(config.get('roi_h') or 240),
            }
            result = dict(self.sharpness_result or {})
            roi = dict(config_roi)
            if result:
                actual_roi = {
                    key: result.get(key)
                    for key in ('roi_x', 'roi_y', 'roi_w', 'roi_h')
                }
                if all(value is not None for value in actual_roi.values()):
                    roi = {
                        key: int(value)
                        for key, value in actual_roi.items()
                    }
            if result:
                result.setdefault(
                    'test_distance',
                    config.get('test_distance') or '1.0 m',
                )
                result.setdefault(
                    'ambient_lux',
                    config.get('ambient_lux', 0.0),
                )
                for key, value in config_roi.items():
                    result.setdefault(key, value)
                if self.sharpness_result_path:
                    result['path'] = self.sharpness_result_path

            sharpness_value = result.get('sharpness')
            if sharpness_value is None:
                sharpness_value = result.get('laplacian_variance')
            has_sharpness = sharpness_value is not None
            status_text = self.sharpness_status_text
            if self.sharpness_running:
                status_text = '采集中'
            elif has_sharpness:
                status_text = '已完成'
            elif self.sharpness_error_message and status_text not in ('未开始', '已停止'):
                status_text = '发生错误'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.sharpness_running),
                'error_message': self.sharpness_error_message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'test_distance': config.get('test_distance') or '1.0 m',
                'ambient_lux': config.get('ambient_lux', 0.0),
                'sharpness': sharpness_value,
                'result': result or None,
                'result_path': self.sharpness_result_path,
                'roi': roi,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'overlay': dict(self.latest_sharpness_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.sharpness_started_sec,
                'finished_sec': self.sharpness_finished_sec,
                'config': config,
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'sharpness')
                },
                'last_command': [
                    self.format_cmd(cmd) for cmd in self.sharpness_last_command
                ],
                'sharpness_topics': {
                    'laplacian_variance': SHARPNESS_RESULT_TOPIC,
                    'overlay_image': SHARPNESS_OVERLAY_TOPIC,
                },
                'logs': list(self.log_tail),
            }

    def mtf50_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.mtf50_progress_count or 0)
            target = int(self.mtf50_target_samples or DEFAULT_MTF50_SAMPLE_COUNT)
            config = dict(self.mtf50_config or {})
            config_roi = {
                'roi_x': int(config.get('roi_x') or 0),
                'roi_y': int(config.get('roi_y') or 0),
                'roi_w': int(config.get('roi_w') or 320),
                'roi_h': int(config.get('roi_h') or 240),
            }
            result = dict(self.mtf50_result or {})
            roi = dict(config_roi)
            if result:
                actual_roi = {
                    key: result.get(key)
                    for key in ('roi_x', 'roi_y', 'roi_w', 'roi_h')
                }
                if all(value is not None for value in actual_roi.values()):
                    roi = {
                        key: int(value)
                        for key, value in actual_roi.items()
                    }
                result.setdefault(
                    'test_distance',
                    config.get('test_distance') or '1.0 m',
                )
                for key, value in config_roi.items():
                    result.setdefault(key, value)
                if self.mtf50_result_path:
                    result['path'] = self.mtf50_result_path

            mtf50_value = result.get('mtf50')
            status_text = self.mtf50_status_text
            if self.mtf50_running:
                status_text = '采集中'
            elif mtf50_value is not None:
                status_text = '已完成'
            elif self.mtf50_error_message and status_text not in ('未开始', '已停止'):
                status_text = '发生错误'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.mtf50_running),
                'error_message': self.mtf50_error_message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'test_distance': config.get('test_distance') or '1.0 m',
                'mtf50': mtf50_value,
                'result': result or None,
                'result_path': self.mtf50_result_path,
                'roi': roi,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'overlay': dict(self.latest_mtf50_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.mtf50_started_sec,
                'finished_sec': self.mtf50_finished_sec,
                'config': config,
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'mtf50')
                },
                'last_command': [
                    self.format_cmd(cmd) for cmd in self.mtf50_last_command
                ],
                'mtf50_topics': {
                    'value': MTF50_RESULT_TOPIC,
                    'overlay_image': MTF50_OVERLAY_TOPIC,
                },
                'logs': list(self.log_tail),
            }

    def snr_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.snr_progress_count or 0)
            target = int(self.snr_target_samples or DEFAULT_SNR_SAMPLE_COUNT)
            config = dict(self.snr_config or {})
            config_roi = {
                'roi_x': int(config.get('roi_x') or 0),
                'roi_y': int(config.get('roi_y') or 0),
                'roi_w': int(config.get('roi_w') or 320),
                'roi_h': int(config.get('roi_h') or 240),
            }
            roi = dict(config_roi)
            result = dict(self.snr_result or {})
            if result:
                actual_roi = {
                    key: result.get(key)
                    for key in ('roi_x', 'roi_y', 'roi_w', 'roi_h')
                }
                if all(value is not None for value in actual_roi.values()):
                    roi = {
                        key: int(value)
                        for key, value in actual_roi.items()
                    }
                result.setdefault(
                    'test_distance',
                    config.get('test_distance') or '1.0 m',
                )
                result.setdefault(
                    'ambient_lux',
                    config.get('ambient_lux', 0.0),
                )
                result.setdefault(
                    'roi_mode',
                    config.get('roi_mode') or 'manual',
                )
                result.setdefault(
                    'result_source',
                    'single_frame_spatial_average',
                )
                for key, value in config_roi.items():
                    result.setdefault(key, value)
                if self.snr_result_path:
                    result['path'] = self.snr_result_path

            has_snr = result.get('snr_db') is not None
            status_text = self.snr_status_text
            if self.snr_running:
                status_text = '采集中'
            elif has_snr:
                status_text = '已完成'
            elif self.snr_error_message and status_text not in ('未开始', '已停止'):
                status_text = '测试失败'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.snr_running),
                'error_message': self.snr_error_message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'test_distance': config.get('test_distance') or '1.0 m',
                'ambient_lux': config.get('ambient_lux', 0.0),
                'roi_mode': config.get('roi_mode') or 'manual',
                'snr_db': result.get('snr_db'),
                'result': result or None,
                'result_path': self.snr_result_path,
                'roi': roi,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.snr_started_sec,
                'finished_sec': self.snr_finished_sec,
                'config': config,
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'snr')
                },
                'last_command': [
                    self.format_cmd(cmd) for cmd in self.snr_last_command
                ],
                'snr_topics': {
                    'result_source': 'snr_eval_node log',
                    'namespace': SNR_TOPIC_PREFIX,
                },
                'logs': list(self.log_tail),
            }

    def ir_fill_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.ir_fill_progress_count or 0)
            target = int(
                self.ir_fill_target_samples
                or DEFAULT_IR_FILL_SAMPLE_COUNT
            )
            config = dict(self.ir_fill_config or {})
            roi = {
                'roi_x': int(config.get('roi_x') or 0),
                'roi_y': int(config.get('roi_y') or 0),
                'roi_w': int(config.get('roi_w') or 320),
                'roi_h': int(config.get('roi_h') or 240),
            }
            result = dict(self.ir_fill_result or {})
            if result:
                result.setdefault(
                    'test_distance',
                    config.get('test_distance') or '1.0 m',
                )
                result.setdefault(
                    'ambient_lux',
                    config.get('ambient_lux', 0.0),
                )
                for key, value in roi.items():
                    result.setdefault(key, value)
                if self.ir_fill_result_path:
                    result['path'] = self.ir_fill_result_path

            has_result = (
                result.get('brightness_mean') is not None
                and result.get('effective_uniformity') is not None
            )
            if result:
                result['completed'] = bool(has_result)
            status_text = self.ir_fill_status_text
            if self.ir_fill_running:
                status_text = '采集中'
            elif has_result:
                status_text = '已完成'
            elif self.ir_fill_error_message and status_text not in ('未开始', '已停止'):
                status_text = '发生错误'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.ir_fill_running),
                'completed': bool(has_result),
                'error_message': self.ir_fill_error_message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'test_distance': config.get('test_distance') or '1.0 m',
                'ambient_lux': config.get('ambient_lux', 0.0),
                'brightness_mean': result.get('brightness_mean'),
                'effective_uniformity': result.get('effective_uniformity'),
                'result': result or None,
                'result_path': self.ir_fill_result_path,
                'roi': roi,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.ir_fill_started_sec,
                'finished_sec': self.ir_fill_finished_sec,
                'config': config,
                'processes': {
                    name: self.process_running(name)
                    for name in ('camera', 'ir_fill')
                },
                'last_command': [
                    self.format_cmd(cmd) for cmd in self.ir_fill_last_command
                ],
                'ir_fill_topics': {
                    'brightness_mean': IR_FILL_BRIGHTNESS_TOPIC,
                    'effective_uniformity': IR_FILL_UNIFORMITY_TOPIC,
                },
                'logs': list(self.log_tail),
            }

    def dynamic_range_status(self):
        with self.lock:
            frame_rate = self.compute_frame_rate_locked()
            progress = int(self.dynamic_range_progress_count or 0)
            target = int(
                self.dynamic_range_target_samples
                or DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT
            )
            config = dict(self.dynamic_range_config or {})
            result = dict(self.dynamic_range_result or {})
            if result and self.dynamic_range_result_path:
                result['path'] = self.dynamic_range_result_path

            roi = {
                'roi_x': int(config.get('roi_x') or 0),
                'roi_y': int(config.get('roi_y') or 0),
                'roi_w': int(config.get('roi_w') or 640),
                'roi_h': int(config.get('roi_h') or 480),
            }
            if result:
                actual_roi = {
                    key: result.get(key)
                    for key in ('roi_x', 'roi_y', 'roi_w', 'roi_h')
                }
                if all(value is not None for value in actual_roi.values()):
                    roi = {
                        key: int(value)
                        for key, value in actual_roi.items()
                    }

            status_text = self.dynamic_range_status_text
            if self.dynamic_range_running:
                status_text = '采集中'
            elif result:
                if status_text not in ('已停止', '发生错误'):
                    status_text = '测试完成'
            elif (
                self.dynamic_range_error_message
                and status_text not in ('未开始', '已停止')
            ):
                status_text = '发生错误'

            message = self.dynamic_range_error_message
            if (
                self.dynamic_range_running
                and progress == 0
                and self.dynamic_range_started_sec
                and time.time() - self.dynamic_range_started_sec > 2.0
                and not self.latest_camera_info
            ):
                message = message or '等待图像流，请检查 image_topic 或摄像头设置'

            return {
                'ok': True,
                'status': status_text,
                'running': bool(self.dynamic_range_running),
                'completed': bool(result and status_text == '测试完成'),
                'error_message': message,
                'sample_count': target,
                'progress_count': progress,
                'progress_ratio': (
                    float(progress) / float(target)
                    if target
                    else 0.0
                ),
                'scene': config.get('scene') or result.get('scene') or '场景1',
                'roi_mode': config.get('roi_mode') or result.get('roi_mode') or 'full',
                'capture_count': target,
                'sat_threshold': config_int(
                    config,
                    'sat_threshold',
                    DEFAULT_DYNAMIC_RANGE_SAT_THRESHOLD,
                ),
                'dark_threshold': config_int(
                    config,
                    'dark_threshold',
                    DEFAULT_DYNAMIC_RANGE_DARK_THRESHOLD,
                ),
                'p_sat': result.get('p_sat'),
                'p_dark': result.get('p_dark'),
                'texture': result.get('texture'),
                'min_gray': result.get('min_gray'),
                'max_gray': result.get('max_gray'),
                'min_channel': result.get('min_channel'),
                'max_channel': result.get('max_channel'),
                'gray_p95': result.get('gray_p95'),
                'gray_p99': result.get('gray_p99'),
                'saturation_basis': result.get('saturation_basis'),
                'dark_basis': result.get('dark_basis'),
                'result': result or None,
                'result_path': self.dynamic_range_result_path,
                'roi': roi,
                'image_topic': self.image_topic,
                'camera': dict(self.latest_camera_info or {}),
                'overlay': dict(self.latest_dynamic_range_info or {}),
                'camera_fps': frame_rate,
                'started_sec': self.dynamic_range_started_sec,
                'finished_sec': self.dynamic_range_finished_sec,
                'config': config,
                'samples_total': len(self.dynamic_range_samples),
                'samples': [
                    dict(item) for item in self.dynamic_range_samples[-120:]
                ],
                'processes': {
                    'camera': self.process_running('camera'),
                    'dynamic_range': bool(self.dynamic_range_running),
                },
                'last_command': [
                    self.format_cmd(cmd)
                    for cmd in self.dynamic_range_last_command
                ],
                'logs': list(self.log_tail),
            }

    def save_current_result(self, metric):
        metric = normalize_resultsnew_metric(metric)
        folder, label = RESULTSNEW_METRICS[metric]
        status_getters = {
            'aprilgrid_calibration': self.aprilgrid_status,
            'response_time': self.status,
            'sharpness': self.sharpness_status,
            'mtf50': self.mtf50_status,
            'snr': self.snr_status,
            'ir_fill': self.ir_fill_status,
            'dynamic_range': self.dynamic_range_status,
        }
        status = status_getters[metric]()
        now = datetime.now(BEIJING_TZ)
        payload = self.build_resultsnew_payload(metric, label, status, now)
        payload = strip_roi_fields(payload)

        output_dir = RESULTSNEW_ROOT / folder
        output_dir.mkdir(parents=True, exist_ok=True)
        filename = f'{folder}_result_{now.strftime("%Y%m%d_%H%M%S")}.json'
        path = unique_resultsnew_path(output_dir / filename)
        with path.open('w', encoding='utf-8') as result_file:
            json.dump(payload, result_file, ensure_ascii=False, indent=2)
            result_file.write('\n')

        self.append_log(f'resultsnew saved: {path}')
        return {
            'ok': True,
            'metric': metric,
            'metric_label': label,
            'beijing_time': format_beijing_datetime(now),
            'path': str(path),
        }

    def save_test_image(self, metric=None):
        if not metric:
            raise ValueError('保存测试图片需要指定测试类型。')
        metric_key = normalize_resultsnew_metric(metric)
        frame_kinds = TEST_IMAGE_FRAME_KINDS.get(metric_key) or ()
        selected_kind = None
        first_frame = None
        last_frame = None

        with self.lock:
            for frame_kind in frame_kinds:
                frames = self.test_image_frames.get((metric_key, frame_kind)) or {}
                first_frame = frames.get('first')
                last_frame = frames.get('last')
                if first_frame and last_frame:
                    selected_kind = frame_kind
                    break

        if not selected_kind:
            raise FileNotFoundError(
                '未捕获到该测试的第一帧和最后一帧，请先开始测试并等待图像出现。'
            )

        now = datetime.now(BEIJING_TZ)
        TEST_IMAGE_ROOT.mkdir(parents=True, exist_ok=True)
        stamp = now.strftime("%Y%m%d_%H%M%S")
        saved_images = []
        for role, label, frame in (
            ('first', '第一帧', first_frame),
            ('last', '最后一帧', last_frame),
        ):
            filename = f'{metric_key}_test_image_{stamp}_{role}.jpg'
            path = unique_resultsnew_path(TEST_IMAGE_ROOT / filename)
            path.write_bytes(frame)
            saved_images.append({
                'role': role,
                'label': label,
                'source': f'{role}_{selected_kind}_frame',
                'path': str(path),
            })

        display_path = '；'.join(
            f'{item["label"]}：{item["path"]}' for item in saved_images
        )
        self.append_log(f'test images saved: {display_path}')
        return {
            'ok': True,
            'metric': metric_key,
            'beijing_time': format_beijing_datetime(now),
            'source': selected_kind,
            'count': len(saved_images),
            'images': saved_images,
            'paths': [item['path'] for item in saved_images],
            'path': display_path,
        }

    def build_resultsnew_payload(self, metric, label, status, now):
        details = {}
        result = status.get('result')
        if result:
            details['result'] = result

        if metric == 'mtf50':
            area = status.get('roi') or {}
            result = result or {}
            x = area.get('roi_x', result.get('roi_x'))
            y = area.get('roi_y', result.get('roi_y'))
            w = area.get('roi_w', result.get('roi_w'))
            h = area.get('roi_h', result.get('roi_h'))
            if all(value is not None for value in (x, y, w, h)):
                details['test_area'] = {
                    'x': int(x),
                    'y': int(y),
                    'w': int(w),
                    'h': int(h),
                    'mode': result.get('roi_mode') or 'manual',
                }

        source_path = status.get('result_path') or status.get('csv_path') or ''
        if source_path:
            details['source_result_file'] = source_path

        if metric == 'response_time':
            filtered = status.get('filtered_result')
            raw = status.get('result')
            outlier_filter = status.get('outlier_filter')
            if filtered:
                details['filtered_result'] = filtered
            if raw:
                details['raw_result'] = raw
            if outlier_filter:
                details['outlier_filter'] = outlier_filter
            details['samples'] = status.get('samples') or []
        elif metric == 'dynamic_range':
            details['samples'] = status.get('samples') or []
            details['samples_total'] = status.get('samples_total') or 0

        return {
            'metric': metric,
            'metric_label': label,
            'saved_beijing_time': format_beijing_datetime(now),
            'saved_beijing_time_iso': now.isoformat(),
            'test_started_beijing_time': epoch_to_beijing_datetime(
                status.get('started_sec')
            ),
            'test_finished_beijing_time': epoch_to_beijing_datetime(
                status.get('finished_sec')
            ),
            'status': status.get('status'),
            'web_output': self.resultsnew_web_output(metric, status),
            'details': details,
        }

    def resultsnew_web_output(self, metric, status):
        progress = progress_text(status)
        result = status.get('result') or {}
        output = {
            '测试状态': status.get('status') or '未开始',
            '采集进度': progress,
        }

        if metric == 'aprilgrid_calibration':
            output.update({
                '当前识别标记': status.get('known_tags'),
                '未知标记': status.get('unknown_tags'),
                '是否完成标定': '是' if status.get('calibrated') else '否',
                '重投影误差_px': result.get('rms_reprojection_error_px'),
                '横向视场角_deg': result.get('horizontal_fov_deg'),
                '竖直视场角_deg': result.get('vertical_fov_deg'),
                '图像宽度_px': result.get('image_width_px'),
                '图像高度_px': result.get('image_height_px'),
                '相机内参矩阵': result.get('camera_matrix'),
                '畸变参数': result.get('distortion_coefficients'),
            })
            return output

        if metric == 'response_time':
            output.update({
                '当前帧响应时间_ms': status.get('latest_delay_ms'),
                '当前平均响应时间_ms': status.get(
                    'current_mean_response_time_ms'
                ),
                '最终平均响应时间_ms': status.get('mean_response_time_ms'),
                '原始平均响应时间_ms': status.get(
                    'raw_mean_response_time_ms'
                ),
            })
            outlier_filter = status.get('outlier_filter') or {}
            if outlier_filter:
                output['异常剔除'] = {
                    '启用': bool(outlier_filter.get('enabled')),
                    '最大有效响应时间_ms': outlier_filter.get(
                        'max_valid_delay_ms'
                    ),
                    '参与统计帧数': outlier_filter.get('included_count'),
                    '剔除帧数': outlier_filter.get('excluded_count'),
                }
            return output

        if metric == 'sharpness':
            output.update({
                '测试距离': status.get('test_distance'),
                '当前照度_lux': status.get('ambient_lux'),
                '清晰度_Laplacian方差': status.get('sharpness'),
                '测试是否完成': (
                    '是'
                    if status.get('status') == '已完成'
                    or result.get('sharpness') is not None
                    else '否'
                ),
                '使用帧数': result.get('frames_used'),
                '单帧清晰度平均值': result.get('frame_score_mean'),
                '单帧清晰度标准差': result.get('frame_score_std'),
                '单帧清晰度最小值': result.get('frame_score_min'),
                '单帧清晰度最大值': result.get('frame_score_max'),
                'ROI平均清晰度': result.get('avg_roi_laplacian_variance'),
            })
            return output

        if metric == 'mtf50':
            area = status.get('roi') or {}
            area_text = '--'
            if all(area.get(key) is not None for key in ('roi_x', 'roi_y', 'roi_w', 'roi_h')):
                area_text = (
                    f"x={area.get('roi_x')}, y={area.get('roi_y')}, "
                    f"w={area.get('roi_w')}, h={area.get('roi_h')}"
                )
            output.update({
                '测试距离': status.get('test_distance'),
                '测试区域': area_text,
                'MTF50_cyc_per_pix': status.get('mtf50'),
                '测试是否完成': (
                    '是'
                    if status.get('status') == '已完成'
                    or result.get('mtf50') is not None
                    else '否'
                ),
                '使用帧数': result.get('frames_used'),
                'MTF50标准差': result.get('mtf50_frame_std'),
                '有效样本数': result.get('valid_samples'),
                '结果来源': result.get('result_source'),
            })
            return output

        if metric == 'snr':
            output.update({
                '测试距离': status.get('test_distance'),
                '当前照度_lux': status.get('ambient_lux'),
                '计算方式': result.get('result_source'),
                'SNR_dB': status.get('snr_db'),
                'SNR_线性值': result.get('snr'),
                '信号平均灰度': result.get('signal_mean'),
                '噪声平均标准差': result.get('noise_mean'),
                '单帧SNR标准差': result.get('frame_snr_std'),
                '单帧SNR_dB平均值': result.get('frame_snr_db_mean'),
                '单帧SNR_dB标准差': result.get('frame_snr_db_std'),
                '使用帧数': result.get('frames_used'),
            })
            return output

        if metric == 'ir_fill':
            output.update({
                '测试距离': status.get('test_distance'),
                '当前环境照度_lux': status.get('ambient_lux'),
                '平均亮度': status.get('brightness_mean'),
                '有效均匀度': status.get('effective_uniformity'),
                '有效面积比例': result.get('valid_area_ratio'),
                '低高均匀度': result.get('uniformity_low_high'),
                '低灰度': result.get('uniformity_low_gray'),
                '高灰度': result.get('uniformity_high_gray'),
                '测试是否完成': '是' if status.get('completed') else '否',
            })
            return output

        if metric == 'dynamic_range':
            output.update({
                '场景名称': status.get('scene'),
                '有效采集帧数': progress,
                '过曝阈值': status.get('sat_threshold'),
                '过暗阈值': status.get('dark_threshold'),
                '过曝比例_P_sat_percent': status.get('p_sat'),
                '过暗比例_P_dark_percent': status.get('p_dark'),
                '纹理度_Texture': status.get('texture'),
                '平均灰度': result.get('mean_gray'),
                '灰度标准差': result.get('std_gray'),
                '最小灰度': result.get('min_gray'),
                '最大灰度': result.get('max_gray'),
                '最小通道值': result.get('min_channel'),
                '最大通道值': result.get('max_channel'),
                '灰度P95': result.get('gray_p95'),
                '灰度P99': result.get('gray_p99'),
                '过曝判断方式': result.get('saturation_basis'),
                '过暗判断方式': result.get('dark_basis'),
            })
            return output

        return output

    def compute_frame_rate_locked(self):
        if len(self.frame_times) < 2:
            return None
        elapsed = self.frame_times[-1] - self.frame_times[0]
        if elapsed <= 0:
            return None
        return float((len(self.frame_times) - 1) / elapsed)

    def process_running(self, name):
        proc = self.processes.get(name)
        return proc is not None and proc.poll() is None

    def stop_process(self, name, expected_proc=None):
        with self.lock:
            proc = self.processes.get(name)
            if expected_proc is not None and proc is not expected_proc:
                return
            if proc is not None:
                self.processes.pop(name, None)
        if proc is None:
            return
        self.append_log(f'stop {name}')
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except ProcessLookupError:
            return
        except Exception as exc:
            self.append_log(f'failed to terminate {name}: {exc}')
            return

        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            self.append_log(f'force kill {name}')
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=2.0)

    def append_log(self, message):
        timestamp = time.strftime('%H:%M:%S')
        with self.lock:
            self.log_tail.append(f'{timestamp} {message}')
        try:
            self.get_logger().info(message)
        except Exception:
            pass

    def format_cmd(self, cmd):
        return ' '.join(shlex.quote(str(part)) for part in cmd)

    def latest_frame(self, kind):
        with self.lock:
            if kind == 'overlay':
                return self.latest_overlay_jpeg
            if kind == 'aprilgrid':
                return self.latest_aprilgrid_jpeg
            if kind == 'sharpness':
                return self.latest_sharpness_jpeg
            if kind == 'mtf50':
                return self.latest_mtf50_jpeg
            if kind == 'dynamic_range':
                return self.latest_dynamic_range_jpeg
            return self.latest_camera_jpeg


def sanitize_roi(config):
    return {
        'roi_x': clamp_int(config.get('roi_x'), 0, 100000, 0),
        'roi_y': clamp_int(config.get('roi_y'), 0, 100000, 0),
        'roi_w': clamp_int(config.get('roi_w'), 1, 100000, 320),
        'roi_h': clamp_int(config.get('roi_h'), 1, 100000, 120),
    }


def sanitize_distance_label(value):
    text = str(value or '').strip()
    if not text:
        return '1.0 m'
    text = re.sub(r'\s+', ' ', text)[:40]
    number_match = re.fullmatch(r'([-+]?\d+(?:\.\d+)?)', text)
    if number_match:
        return f'{float(number_match.group(1)):g} m'
    return text


def sanitize_lux_value(value):
    return clamp_float(value, 0.0, 1000000.0, 0.0)


def sanitize_roi_mode(value):
    text = str(value or 'manual').strip().lower()
    if text in ('center', 'manual'):
        return text
    return 'manual'


def sanitize_dynamic_range_config(config):
    count_value = (
        config.get('capture_count')
        if config.get('capture_count') is not None
        else config.get('sample_count')
    )
    scene = choice_value(
        config.get('scene'),
        {'场景1', '场景2', '场景3'},
        '场景1',
    )
    roi_mode = str(config.get('roi_mode') or 'full').strip().lower()
    if roi_mode in ('full_frame', 'full-frame', 'whole', 'all'):
        roi_mode = 'full'
    if roi_mode not in ('full', 'manual'):
        roi_mode = 'full'

    sat_threshold = clamp_int(
        config.get('sat_threshold'),
        0,
        255,
        DEFAULT_DYNAMIC_RANGE_SAT_THRESHOLD,
    )
    dark_threshold = clamp_int(
        config.get('dark_threshold'),
        0,
        255,
        DEFAULT_DYNAMIC_RANGE_DARK_THRESHOLD,
    )
    if dark_threshold >= sat_threshold:
        raise ValueError('过暗阈值 dark_threshold 必须小于过曝阈值 sat_threshold')

    roi = sanitize_roi(config)
    return {
        'sample_count': clamp_int(
            count_value,
            1,
            10000,
            DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT,
        ),
        'capture_count': clamp_int(
            count_value,
            1,
            10000,
            DEFAULT_DYNAMIC_RANGE_SAMPLE_COUNT,
        ),
        'scene': scene,
        'roi_mode': roi_mode,
        'sat_threshold': sat_threshold,
        'dark_threshold': dark_threshold,
        **roi,
    }


def clamp_roi_to_image(x, y, rw, rh, image_width, image_height):
    width = max(1, int(image_width))
    height = max(1, int(image_height))
    x = max(0, min(width - 1, int(round(x))))
    y = max(0, min(height - 1, int(round(y))))
    rw = max(1, int(round(rw)))
    rh = max(1, int(round(rh)))
    rw = min(rw, width - x)
    rh = min(rh, height - y)
    return x, y, rw, rh


def config_int(config, key, default):
    value = config.get(key) if config else None
    if value is None:
        return int(default)
    try:
        return int(value)
    except (TypeError, ValueError):
        return int(default)


def format_user_exception(exc):
    text = str(exc or '').strip() or exc.__class__.__name__
    return (
        text
        .replace('image_topic', '图像话题 image_topic')
        .replace('sat_threshold', '过曝阈值 sat_threshold')
        .replace('dark_threshold', '过暗阈值 dark_threshold')
        .replace('ROI', 'ROI')
    )


def sanitize_aprilgrid_config(config, sample_count, min_detected_tags):
    tag_family = choice_value(
        config.get('tag_family'),
        {'tag16h5', 'tag25h9', 'tag36h10', 'tag36h11'},
        'tag36h11',
    )
    id_order = choice_value(
        config.get('id_order'),
        {'row_major', 'column_major'},
        'row_major',
    )
    id_origin = choice_value(
        config.get('id_origin'),
        {'top_left', 'bottom_left'},
        'bottom_left',
    )
    origin = choice_value(
        config.get('origin'),
        {'center', 'top_left'},
        'center',
    )
    detection_backend = choice_value(
        config.get('detection_backend'),
        {'auto', 'opencv', 'pupil_apriltags'},
        'opencv',
    )
    return {
        'sample_count': int(sample_count),
        'min_detected_tags': int(min_detected_tags),
        'tag_family': tag_family,
        'rows': clamp_int(config.get('rows'), 1, 1000, 6),
        'cols': clamp_int(config.get('cols'), 1, 1000, 6),
        'tag_size': clamp_float(config.get('tag_size'), 0.000001, 1000.0, 0.088),
        'tag_spacing': clamp_float(config.get('tag_spacing'), 0.0, 1000.0, 0.3),
        'start_id': clamp_int(config.get('start_id'), 0, 1000000, 0),
        'id_order': id_order,
        'id_origin': id_origin,
        'tag_corner_rotation': clamp_int(
            config.get('tag_corner_rotation'),
            0,
            3,
            2,
        ),
        'origin': origin,
        'auto_capture': bool_value(config.get('auto_capture'), True),
        'min_sample_interval_sec': clamp_float(
            config.get('min_sample_interval_sec'),
            0.0,
            60.0,
            0.6,
        ),
        'min_motion_px': clamp_float(config.get('min_motion_px'), 0.0, 10000.0, 45.0),
        'min_area_change_ratio': clamp_float(
            config.get('min_area_change_ratio'),
            0.0,
            100.0,
            0.10,
        ),
        'try_inverted_image': bool_value(config.get('try_inverted_image'), True),
        'detection_backend': detection_backend,
    }


def choice_value(value, allowed, default):
    text = str(value or default).strip()
    return text if text in allowed else default


def bool_value(value, default=False):
    if value is None:
        return bool(default)
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


def clamp_int(value, min_value, max_value, default):
    try:
        number = int(value)
    except (TypeError, ValueError):
        return default
    return max(min_value, min(max_value, number))


def clamp_float(value, min_value, max_value, default):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return max(min_value, min(max_value, number))


def normalize_topic(topic):
    topic = str(topic or DEFAULT_IMAGE_TOPIC).strip() or DEFAULT_IMAGE_TOPIC
    if not topic.startswith('/'):
        topic = '/' + topic
    return topic


def validate_ros_topic(topic, field_name):
    if not ROS_TOPIC_RE.match(topic) or '//' in topic:
        raise ValueError(f'{field_name} 不是合法 ROS topic: {topic}')


def is_allowed_csv_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in CSV_ROOTS)


def is_allowed_aprilgrid_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in APRILGRID_ROOTS)


def is_allowed_sharpness_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in SHARPNESS_ROOTS)


def is_allowed_mtf50_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in MTF50_ROOTS)


def is_allowed_snr_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in SNR_ROOTS)


def is_allowed_ir_fill_path(path):
    try:
        resolved = Path(path).expanduser().resolve(strict=False)
    except OSError:
        return False
    return any(root == resolved or root in resolved.parents for root in IR_FILL_ROOTS)


def parse_aprilgrid_status(text):
    data = {}
    samples_match = re.search(r'samples=(\d+)\s*/\s*(\d+)', text)
    if samples_match:
        data['progress_count'] = int(samples_match.group(1))
        data['sample_count'] = int(samples_match.group(2))

    for key in ('detected_tags', 'known_tags', 'unknown_tags'):
        match = re.search(rf'{key}=(-?\d+)', text)
        if match:
            data[key] = int(match.group(1))

    calibrated_match = re.search(r'calibrated=(True|False|true|false|1|0)', text)
    if calibrated_match:
        data['calibrated'] = bool_value(calibrated_match.group(1), False)

    for key in ('horizontal_fov_deg', 'vertical_fov_deg'):
        match = re.search(rf'{key}=([-+]?\d+(?:\.\d+)?)', text)
        if match:
            data[key] = float(match.group(1))

    message_match = re.search(r'message="(.*)"\s*$', text)
    if message_match:
        data['message'] = message_match.group(1)
    return data


def read_aprilgrid_result_yaml(path):
    try:
        text = Path(path).read_text(encoding='utf-8')
    except OSError:
        return {}

    result = {}
    rms_match = re.search(r'rms_reprojection_error:\s*([-+]?\d+(?:\.\d+)?)', text)
    if rms_match:
        result['rms_reprojection_error_px'] = float(rms_match.group(1))

    matrix_values = extract_yaml_data_list(text, 'camera_matrix')
    if len(matrix_values) >= 9:
        result['camera_matrix'] = [
            matrix_values[0:3],
            matrix_values[3:6],
            matrix_values[6:9],
        ]

    dist_values = extract_yaml_data_list(text, 'distortion_coefficients')
    if dist_values:
        result['distortion_coefficients'] = dist_values

    fov_map = {
        'horizontal_fov_deg': r'horizontal_deg:\s*([-+]?\d+(?:\.\d+)?)',
        'vertical_fov_deg': r'vertical_deg:\s*([-+]?\d+(?:\.\d+)?)',
        'diagonal_fov_deg': r'diagonal_deg:\s*([-+]?\d+(?:\.\d+)?)',
        'fx_px': r'fx_px:\s*([-+]?\d+(?:\.\d+)?)',
        'fy_px': r'fy_px:\s*([-+]?\d+(?:\.\d+)?)',
    }
    for key, pattern in fov_map.items():
        match = re.search(pattern, text)
        if match:
            result[key] = float(match.group(1))

    for key, pattern in (
        ('image_width_px', r'image_width_px:\s*(\d+)'),
        ('image_height_px', r'image_height_px:\s*(\d+)'),
    ):
        match = re.search(pattern, text)
        if match:
            result[key] = int(match.group(1))

    return result


def extract_yaml_data_list(text, section_name):
    pattern = rf'{re.escape(section_name)}:\s*(?:\n\s+[^\n]+)*?\n\s+data:\s*\[([^\]]*)\]'
    match = re.search(pattern, text)
    if not match:
        return []
    return parse_float_list(match.group(1))


def parse_float_list(text):
    values = []
    for item in text.split(','):
        item = item.strip()
        if not item:
            continue
        try:
            values.append(float(item))
        except ValueError:
            continue
    return values


def run_v4l2_ctl(args):
    result = subprocess.run(
        ['v4l2-ctl', *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=3.0,
        check=False,
    )
    if result.returncode != 0:
        raise RuntimeError((result.stdout or '').strip() or 'v4l2-ctl failed')
    return result.stdout or ''


def list_camera_formats(video_device):
    output = run_v4l2_ctl(['-d', video_device, '--list-formats-ext'])
    formats = []
    current_format = None
    current_fourcc = None
    current_size = None
    seen = set()

    for line in output.splitlines():
        format_match = FORMAT_RE.search(line)
        if format_match:
            fourcc = format_match.group(1).strip()
            current_fourcc = fourcc.upper()
            current_format = normalize_usb_cam_pixel_format(fourcc)
            current_size = None
            continue

        size_match = SIZE_RE.search(line)
        if size_match and current_format:
            current_size = (
                int(size_match.group(1)),
                int(size_match.group(2)),
            )
            continue

        fps_match = FPS_RE.search(line)
        if fps_match and current_format and current_size:
            fps = float(fps_match.group(1))
            width, height = current_size
            key = (current_fourcc, current_format, width, height, fps)
            if key in seen:
                continue
            seen.add(key)
            fps_label = f'{fps:g}'
            formats.append({
                'id': f'{current_fourcc}:{width}x{height}:{fps_label}',
                'label': f'{current_fourcc} {width}x{height} @ {fps_label} fps',
                'source_format': current_fourcc,
                'pixel_format': current_format,
                'image_width': width,
                'image_height': height,
                'framerate': fps,
            })

    formats.sort(
        key=lambda item: (
            -int(item['image_width']) * int(item['image_height']),
            -float(item['framerate']),
            item['pixel_format'],
        )
    )
    return formats


def normalize_usb_cam_pixel_format(fourcc):
    normalized = str(fourcc).strip().lower()
    return USB_CAM_PIXEL_FORMATS.get(normalized, normalized)


def list_camera_controls(video_device):
    output = run_v4l2_ctl(['-d', video_device, '--list-ctrls'])
    controls = {}
    for line in output.splitlines():
        match = CTRL_RE.match(line)
        if not match:
            continue
        name, ctrl_type, rest = match.groups()
        control = {
            'type': ctrl_type,
            'raw': rest.strip(),
        }
        for key in ('min', 'max', 'step', 'default', 'value'):
            value_match = re.search(rf'{key}=(-?\d+)', rest)
            if value_match:
                control[key] = int(value_match.group(1))
        if 'inactive' in rest:
            control['inactive'] = True
        controls[name] = control
    return controls


def build_exposure_options(controls):
    auto_control = controls.get('auto_exposure', {})
    exposure_control = controls.get('exposure_time_absolute', {})
    manual_reference = int(
        exposure_control.get('default')
        or exposure_control.get('value')
        or 166
    )
    return {
        'auto_supported': bool(auto_control),
        'manual_supported': bool(exposure_control),
        'auto_mode_value': int(auto_control.get('value') or 3),
        'manual_mode_value': 1,
        'auto_mode_set_value': 3,
        'exposure_time_absolute': {
            'min': int(exposure_control.get('min') or 1),
            'max': int(exposure_control.get('max') or 100000),
            'step': int(exposure_control.get('step') or 1),
            'default': manual_reference,
            'value': int(exposure_control.get('value') or manual_reference),
            'reference': manual_reference,
            'inactive': bool(exposure_control.get('inactive')),
        },
    }


def normalize_resultsnew_metric(metric):
    key = str(metric or '').strip().lower().replace('-', '_')
    key = RESULTSNEW_ALIASES.get(key, key)
    if key not in RESULTSNEW_METRICS:
        supported = ', '.join(sorted(RESULTSNEW_METRICS))
        raise ValueError(f'不支持保存该测试类型: {metric}; 支持: {supported}')
    return key


def format_beijing_datetime(value):
    return value.strftime('%Y-%m-%d %H:%M:%S UTC+08:00')


def epoch_to_beijing_datetime(value):
    if not value:
        return None
    try:
        timestamp = float(value)
    except (TypeError, ValueError):
        return None
    return format_beijing_datetime(
        datetime.fromtimestamp(timestamp, BEIJING_TZ)
    )


def progress_text(status):
    progress = int(status.get('progress_count') or 0)
    target = int(status.get('sample_count') or status.get('capture_count') or 0)
    return f'{progress} / {target}' if target else str(progress)


def strip_roi_fields(value):
    if isinstance(value, dict):
        cleaned = {}
        for key, item in value.items():
            if 'roi' in str(key).lower():
                continue
            cleaned[key] = strip_roi_fields(item)
        return cleaned
    if isinstance(value, list):
        return [strip_roi_fields(item) for item in value]
    return value


def unique_resultsnew_path(path):
    path = Path(path)
    if not path.exists():
        return path
    for index in range(2, 1000):
        candidate = path.with_name(f'{path.stem}_{index:02d}{path.suffix}')
        if not candidate.exists():
            return candidate
    return path.with_name(f'{path.stem}_{time.time_ns()}{path.suffix}')


def latest_test_image_path():
    latest_path = None
    latest_mtime = -1.0
    seen_roots = set()

    for root in TEST_IMAGE_SEARCH_ROOTS:
        root = root.resolve(strict=False)
        if root in seen_roots or not root.exists():
            continue
        seen_roots.add(root)
        for path in root.rglob('*'):
            if path.suffix.lower() not in TEST_IMAGE_SUFFIXES:
                continue
            try:
                if not path.is_file():
                    continue
                mtime = path.stat().st_mtime
            except OSError:
                continue
            if (
                latest_path is None
                or (mtime, str(path)) > (latest_mtime, str(latest_path))
            ):
                latest_path = path
                latest_mtime = mtime

    return latest_path


class ResponseTimeRequestHandler(BaseHTTPRequestHandler):
    bridge = None

    def do_GET(self):
        parsed = urlparse(self.path)
        path = unquote(parsed.path)
        if path == '/':
            self.serve_file(ROOT / 'index.html')
        elif path == '/api/status':
            self.send_json(self.bridge.status())
        elif path == '/api/aprilgrid/status':
            self.send_json(self.bridge.aprilgrid_status())
        elif path == '/api/aprilgrid/result/download':
            self.serve_aprilgrid_result_download()
        elif path == '/api/sharpness/status':
            self.send_json(self.bridge.sharpness_status())
        elif path == '/api/mtf50/status':
            self.send_json(self.bridge.mtf50_status())
        elif path == '/api/snr/status':
            self.send_json(self.bridge.snr_status())
        elif path == '/api/ir_fill/status':
            self.send_json(self.bridge.ir_fill_status())
        elif path == '/api/dynamic_range/status':
            self.send_json(self.bridge.dynamic_range_status())
        elif path == '/api/camera_options':
            query = parse_qs(parsed.query)
            device = query.get('video_device', [DEFAULT_VIDEO_DEVICE])[0]
            try:
                self.send_json(self.bridge.camera_options(device))
            except Exception as exc:
                self.send_json({'ok': False, 'error': str(exc)}, status=400)
        elif path == '/stream/camera.mjpg':
            self.serve_mjpeg('camera')
        elif path == '/stream/overlay.mjpg':
            self.serve_mjpeg('overlay')
        elif path == '/stream/aprilgrid_debug.mjpg':
            self.serve_mjpeg('aprilgrid')
        elif path == '/stream/sharpness_overlay.mjpg':
            self.serve_mjpeg('sharpness')
        elif path == '/stream/mtf50_overlay.mjpg':
            self.serve_mjpeg('mtf50')
        elif path == '/stream/dynamic_range_overlay.mjpg':
            self.serve_mjpeg('dynamic_range')
        else:
            candidate = (ROOT / path.lstrip('/')).resolve()
            if ROOT in candidate.parents or candidate == ROOT:
                self.serve_file(candidate)
            else:
                self.send_error(404)

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == '/api/start':
            self.handle_start()
        elif parsed.path == '/api/resultsnew/save':
            self.handle_resultsnew_save()
        elif parsed.path == '/api/test_image/save':
            self.handle_test_image_save()
        elif parsed.path == '/api/aprilgrid/start':
            self.handle_aprilgrid_start()
        elif parsed.path == '/api/sharpness/start':
            self.handle_sharpness_start()
        elif parsed.path == '/api/mtf50/start':
            self.handle_mtf50_start()
        elif parsed.path == '/api/snr/start':
            self.handle_snr_start()
        elif parsed.path == '/api/ir_fill/start':
            self.handle_ir_fill_start()
        elif parsed.path == '/api/dynamic_range/start':
            self.handle_dynamic_range_start()
        elif parsed.path == '/api/stop':
            self.send_json(self.bridge.stop_test())
        elif parsed.path == '/api/aprilgrid/stop':
            self.send_json(self.bridge.stop_aprilgrid())
        elif parsed.path == '/api/sharpness/stop':
            self.send_json(self.bridge.stop_sharpness())
        elif parsed.path == '/api/mtf50/stop':
            self.send_json(self.bridge.stop_mtf50())
        elif parsed.path == '/api/snr/stop':
            self.send_json(self.bridge.stop_snr())
        elif parsed.path == '/api/ir_fill/stop':
            self.send_json(self.bridge.stop_ir_fill())
        elif parsed.path == '/api/dynamic_range/stop':
            self.send_json(self.bridge.stop_dynamic_range())
        elif parsed.path == '/api/stop_all':
            self.send_json(self.bridge.stop_all())
        elif parsed.path == '/api/aprilgrid/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.aprilgrid_status())
        elif parsed.path == '/api/sharpness/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.sharpness_status())
        elif parsed.path == '/api/mtf50/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.mtf50_status())
        elif parsed.path == '/api/snr/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.snr_status())
        elif parsed.path == '/api/ir_fill/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.ir_fill_status())
        elif parsed.path == '/api/dynamic_range/stop_all':
            self.bridge.stop_all()
            self.send_json(self.bridge.dynamic_range_status())
        else:
            self.send_error(404)

    def handle_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_test(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_resultsnew_save(self):
        try:
            payload = self.read_json()
            result = self.bridge.save_current_result(payload.get('metric'))
            self.send_json(result)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_test_image_save(self):
        try:
            payload = self.read_json()
            result = self.bridge.save_test_image(payload.get('metric'))
            self.send_json(result)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_aprilgrid_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_aprilgrid(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_sharpness_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_sharpness(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_mtf50_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_mtf50(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_snr_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_snr(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_ir_fill_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_ir_fill(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def handle_dynamic_range_start(self):
        try:
            config = self.read_json()
            status = self.bridge.start_dynamic_range(config)
            self.send_json(status)
        except Exception as exc:
            self.send_json({'ok': False, 'error': str(exc)}, status=400)

    def read_json(self):
        length = int(self.headers.get('Content-Length') or 0)
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode('utf-8'))

    def serve_file(self, path):
        if not path.exists() or not path.is_file():
            self.send_error(404)
            return
        content_type = mimetypes.guess_type(str(path))[0] or 'application/octet-stream'
        data = path.read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def serve_aprilgrid_result_download(self):
        result_path = self.bridge.aprilgrid_result_file_path()
        if not result_path or not is_allowed_aprilgrid_path(result_path):
            self.send_error(404)
            return
        self.serve_file_download(Path(result_path).expanduser())

    def serve_file_download(self, path):
        path = path.resolve(strict=False)
        if not path.exists() or not path.is_file():
            self.send_error(404)
            return

        content_type = (
            mimetypes.guess_type(str(path))[0]
            or 'application/octet-stream'
        )
        data = path.read_bytes()
        filename = path.name or 'aprilgrid_calibration.yaml'
        fallback = re.sub(r'[^A-Za-z0-9._-]+', '_', filename).strip('._')
        if not fallback:
            fallback = 'aprilgrid_calibration.yaml'

        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header(
            'Content-Disposition',
            f'attachment; filename="{fallback}"; filename*=UTF-8\'\'{quote(filename)}',
        )
        self.end_headers()
        self.wfile.write(data)

    def serve_mjpeg(self, kind):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last_frame = None
        while True:
            frame = self.bridge.latest_frame(kind)
            if frame is not None and frame is not last_frame:
                try:
                    self.wfile.write(b'--frame\r\n')
                    self.wfile.write(b'Content-Type: image/jpeg\r\n')
                    self.wfile.write(
                        f'Content-Length: {len(frame)}\r\n\r\n'.encode('ascii')
                    )
                    self.wfile.write(frame)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
                    last_frame = frame
                except (BrokenPipeError, ConnectionResetError):
                    break
            time.sleep(0.04)

    def send_json(self, payload, status=200):
        data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, fmt, *args):
        return


def spin_ros(bridge):
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main():
    parser = argparse.ArgumentParser(description='Response time evaluation web UI')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8088)
    args = parser.parse_args()

    rclpy.init()
    bridge = ResponseTimeWebBridge()
    ResponseTimeRequestHandler.bridge = bridge

    ros_thread = threading.Thread(target=spin_ros, args=(bridge,), daemon=True)
    ros_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), ResponseTimeRequestHandler)
    print(f'Response time web UI: http://{args.host}:{args.port}/')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop_all()
        server.server_close()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
