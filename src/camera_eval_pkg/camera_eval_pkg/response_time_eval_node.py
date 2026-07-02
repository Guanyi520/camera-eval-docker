#!/usr/bin/env python3
import csv
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32

from camera_eval_pkg.image_utils import cv_image_to_display_bgr


class ResponseTimeEvalNode(Node):
    TOTAL_CODE_BITS = 24
    DATA_BITS = 20

    def __init__(self):
        super().__init__('response_time_eval_node')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('sample_count', 5)
        self.declare_parameter('min_valid_samples', 5)
        self.declare_parameter('sample_interval_sec', 0.2)
        self.declare_parameter('tick_ms', 10.0)
        self.declare_parameter('max_reasonable_delay_ms', 2000.0)

        self.declare_parameter('refresh_hz', 60.0)
        self.declare_parameter('show_window', True)
        self.declare_parameter(
            'window_name',
            'Response Time Test'
        )
        self.declare_parameter('window_width', 1600)
        self.declare_parameter('window_height', 720)
        self.declare_parameter('stopwatch_width', 760)

        self.declare_parameter('use_manual_roi', False)
        self.declare_parameter('roi_x', 0)
        self.declare_parameter('roi_y', 0)
        self.declare_parameter('roi_w', 0)
        self.declare_parameter('roi_h', 0)
        self.declare_parameter('confirm_roi', True)
        self.declare_parameter('min_code_contrast', 25.0)

        self.declare_parameter('publish_overlay', True)
        self.declare_parameter('save_csv', True)
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/response_time')
        )
        self.declare_parameter('record_video', False)
        self.declare_parameter(
            'video_dir',
            os.path.expanduser('~/ros2_ws/results/response_time')
        )
        self.declare_parameter('video_path', '')
        self.declare_parameter('video_fps', 30.0)
        self.declare_parameter('video_fourcc', 'mp4v')

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.sample_count = max(
            1,
            int(self.get_parameter('sample_count').value)
        )
        self.min_valid_samples = max(
            1,
            int(self.get_parameter('min_valid_samples').value)
        )
        self.sample_interval_sec = max(
            0.0,
            float(self.get_parameter('sample_interval_sec').value)
        )
        self.tick_ms = max(1.0, float(self.get_parameter('tick_ms').value))
        self.max_reasonable_delay_ms = max(
            self.tick_ms,
            float(self.get_parameter('max_reasonable_delay_ms').value)
        )

        self.refresh_hz = max(
            1.0,
            float(self.get_parameter('refresh_hz').value)
        )
        self.show_window = bool(self.get_parameter('show_window').value)
        self.window_name = str(self.get_parameter('window_name').value)
        if self.window_name in ('AprilGrid calibration', 'Camera Evaluation'):
            self.window_name = 'Response Time Test'
        self.window_width = max(
            640,
            int(self.get_parameter('window_width').value)
        )
        self.window_height = max(
            360,
            int(self.get_parameter('window_height').value)
        )
        self.stopwatch_width = int(
            self.get_parameter('stopwatch_width').value
        )
        self.stopwatch_width = max(
            320,
            min(self.window_width - 240, self.stopwatch_width)
        )

        self.use_manual_roi = bool(self.get_parameter('use_manual_roi').value)
        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)
        self.confirm_roi = bool(self.get_parameter('confirm_roi').value)
        self.min_code_contrast = max(
            1.0,
            float(self.get_parameter('min_code_contrast').value)
        )

        self.publish_overlay = bool(
            self.get_parameter('publish_overlay').value
        )
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_dir = str(self.get_parameter('csv_dir').value)
        self.record_video = bool(self.get_parameter('record_video').value)
        self.video_dir = str(self.get_parameter('video_dir').value)
        self.video_path = str(self.get_parameter('video_path').value)
        self.video_fps = max(
            1.0,
            float(self.get_parameter('video_fps').value)
        )
        self.video_fourcc = str(self.get_parameter('video_fourcc').value)

        self.max_counter = 1 << self.DATA_BITS
        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_frame_id = 0
        self.last_processed_frame_id = 0
        self.roi = None
        self.roi_source = 'unset'
        self.samples = []
        self.final_result = None
        self.latest_live_result = None
        self.latest_decode_error = 'No camera frame received.'
        self.last_sample_time = 0.0
        self.start_time = time.monotonic()
        self.measurement_state = 'preview'

        if self.use_manual_roi and self.roi_w > 0 and self.roi_h > 0:
            self.roi = (self.roi_x, self.roi_y, self.roi_w, self.roi_h)
            self.roi_source = 'manual'
            if not self.confirm_roi:
                self.measurement_state = 'capturing'

        self.csv_file = None
        self.csv_writer = None
        self.csv_path = ''
        self.video_writer = None
        self.video_writer_warned = False
        self.video_output_path = ''

        if self.save_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            self.csv_path = os.path.join(
                self.csv_dir,
                f'response_time_log_{timestamp}.csv'
            )
            self.csv_file = open(self.csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'sample_index',
                'wall_time_sec',
                'real_time_ms',
                'camera_time_ms',
                'delay_ms',
                'decoded_counter',
                'confidence',
                'frame_id',
                'roi_x',
                'roi_y',
                'roi_w',
                'roi_h',
                'roi_source'
            ])

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )
        self.delay_pub = self.create_publisher(
            Float32,
            '/response_time/delay_ms',
            10
        )
        self.average_delay_pub = self.create_publisher(
            Float32,
            '/response_time/average_delay_ms',
            10
        )
        self.valid_samples_pub = self.create_publisher(
            Int32,
            '/response_time/valid_samples',
            10
        )
        self.overlay_pub = self.create_publisher(
            Image,
            '/response_time/overlay_image',
            10
        )

        self.timer = self.create_timer(
            1.0 / self.refresh_hz,
            self.timer_callback
        )

        if self.show_window:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(
                self.window_name,
                self.window_width,
                self.window_height
            )
        else:
            self.get_logger().warn(
                'show_window=false hides the OpenCV stopwatch. '
                'The camera must see another copy of the same time code.'
            )

        self.get_logger().info('response_time_eval_node started.')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(
            f'Samples: {self.sample_count}, tick: {self.tick_ms:.1f} ms, '
            f'max delay: {self.max_reasonable_delay_ms:.1f} ms'
        )
        self.get_logger().info(
            'Aim the camera at the left stopwatch panel, press U to select '
            'the time-code strip in the camera image, then press Space.'
        )
        if self.csv_path:
            self.get_logger().info(f'CSV saved to: {self.csv_path}')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )
            frame = cv_image_to_display_bgr(cv_image, msg.encoding.lower())
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return

        self.latest_frame = frame
        self.latest_frame_id += 1

    def timer_callback(self):
        now = time.monotonic()
        real_time_ms = self.elapsed_ms(now)

        stopwatch_panel = self.make_stopwatch_panel(real_time_ms)
        camera_panel = self.make_camera_panel()
        display = np.hstack((stopwatch_panel, camera_panel))

        if self.latest_frame is not None:
            self.process_new_frame(real_time_ms, now)

        self.draw_status_overlay(display)

        if self.publish_overlay:
            self.publish_overlay_image(display)

        self.write_video_frame(display)

        if self.show_window:
            cv2.imshow(self.window_name, display)
            key = cv2.waitKey(1)
            self.handle_window_key(key)

    def elapsed_ms(self, monotonic_time):
        return (monotonic_time - self.start_time) * 1000.0

    # ============================================================
    # Display generation
    # ============================================================
    def make_stopwatch_panel(self, elapsed_ms):
        height = self.window_height
        width = self.stopwatch_width
        panel = np.full((height, width, 3), 245, dtype=np.uint8)

        cv2.rectangle(panel, (0, 0), (width - 1, height - 1), (30, 30, 30), 2)
        cv2.putText(
            panel,
            'Response Time Test',
            (36, 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.15,
            (25, 25, 25),
            2,
            cv2.LINE_AA
        )

        text = self.format_stopwatch_text(elapsed_ms)
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = self.fit_text_scale(
            text,
            font,
            3.8,
            max(160, width - 60),
            120,
            8
        )
        text_size, _ = cv2.getTextSize(text, font, font_scale, 8)
        x = max(20, (width - text_size[0]) // 2)
        y = height // 2 - 40
        cv2.putText(
            panel,
            text,
            (x, y),
            font,
            font_scale,
            (0, 0, 0),
            8,
            cv2.LINE_AA
        )

        code_h = max(86, min(150, height // 6))
        code_x = 42
        code_w = width - 2 * code_x
        code_y = height - code_h - 118
        counter = self.counter_from_elapsed_ms(elapsed_ms)
        self.draw_time_code(panel, counter, code_x, code_y, code_w, code_h)

        cv2.putText(
            panel,
            'Select this strip in camera preview',
            (code_x, code_y + code_h + 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (40, 40, 40),
            2,
            cv2.LINE_AA
        )
        cv2.putText(
            panel,
            f'tick={self.tick_ms:.0f}ms  code={counter:06d}',
            (code_x, code_y + code_h + 78),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (70, 70, 70),
            2,
            cv2.LINE_AA
        )
        return panel

    def make_camera_panel(self):
        height = self.window_height
        width = self.window_width - self.stopwatch_width
        panel = np.full((height, width, 3), 28, dtype=np.uint8)

        if self.latest_frame is None:
            self.draw_centered_text(
                panel,
                'Waiting for camera image...',
                height // 2,
                0.9,
                (230, 230, 230)
            )
            return panel

        frame = self.latest_frame
        fh, fw = frame.shape[:2]
        scale = min(width / fw, height / fh)
        scaled_w = max(1, int(fw * scale))
        scaled_h = max(1, int(fh * scale))
        resized = cv2.resize(frame, (scaled_w, scaled_h))
        x0 = (width - scaled_w) // 2
        y0 = (height - scaled_h) // 2
        panel[y0:y0 + scaled_h, x0:x0 + scaled_w] = resized

        if self.roi is not None:
            x, y, rw, rh = self.clamp_roi(self.roi, frame.shape)
            pt1 = (x0 + int(x * scale), y0 + int(y * scale))
            pt2 = (
                x0 + int((x + rw) * scale),
                y0 + int((y + rh) * scale)
            )
            cv2.rectangle(panel, pt1, pt2, (0, 220, 255), 2)
            cv2.putText(
                panel,
                'time-code ROI',
                (pt1[0], max(24, pt1[1] - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 220, 255),
                2,
                cv2.LINE_AA
            )

        cv2.rectangle(panel, (0, 0), (width - 1, height - 1), (70, 70, 70), 1)
        return panel

    def draw_status_overlay(self, display):
        state_text = self.measurement_state.upper()
        cv2.rectangle(display, (0, 0), (self.window_width, 42), (0, 0, 0), -1)

        if self.latest_live_result is not None:
            live = self.latest_live_result
            live_text = (
                f"delay={live['delay_ms']:.1f} ms  "
                f"valid={len(self.samples)}/{self.sample_count}"
            )
        else:
            live_text = self.latest_decode_error

        text = (
            f'{state_text} | {live_text} | '
            'U: select ROI  Space: start/restart  R: reset  Q: quit'
        )
        cv2.putText(
            display,
            text,
            (16, 29),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (240, 240, 240),
            2,
            cv2.LINE_AA
        )

        if self.final_result is not None:
            summary = (
                f"AVG {self.final_result['mean_ms']:.1f} ms  "
                f"STD {self.final_result['std_ms']:.1f} ms  "
                f"MIN {self.final_result['min_ms']:.1f} ms  "
                f"MAX {self.final_result['max_ms']:.1f} ms"
            )
            y = self.window_height - 24
            cv2.rectangle(
                display,
                (0, self.window_height - 58),
                (self.window_width, self.window_height),
                (0, 0, 0),
                -1
            )
            cv2.putText(
                display,
                summary,
                (16, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.78,
                (255, 255, 255),
                2,
                cv2.LINE_AA
            )

    def draw_time_code(self, panel, counter, x, y, width, height):
        bits = self.encode_counter(counter)
        cell_w = width / float(self.TOTAL_CODE_BITS)

        cv2.rectangle(
            panel,
            (x - 4, y - 4),
            (x + width + 4, y + height + 4),
            (0, 0, 0),
            2
        )

        for i, bit in enumerate(bits):
            x0 = int(round(x + i * cell_w))
            x1 = int(round(x + (i + 1) * cell_w))
            color = (0, 0, 0) if bit else (255, 255, 255)
            cv2.rectangle(panel, (x0, y), (x1, y + height), color, -1)
            cv2.rectangle(panel, (x0, y), (x1, y + height), (150, 150, 150), 1)

    def draw_centered_text(self, image, text, y, scale, color):
        font = cv2.FONT_HERSHEY_SIMPLEX
        thickness = 2
        text_size, _ = cv2.getTextSize(text, font, scale, thickness)
        x = max(8, (image.shape[1] - text_size[0]) // 2)
        cv2.putText(
            image,
            text,
            (x, y),
            font,
            scale,
            color,
            thickness,
            cv2.LINE_AA
        )

    def fit_text_scale(
        self,
        text,
        font,
        initial_scale,
        max_width,
        max_height,
        thickness
    ):
        scale = float(initial_scale)
        while scale > 0.4:
            (w, h), _ = cv2.getTextSize(text, font, scale, thickness)
            if w <= max_width and h <= max_height:
                return scale
            scale *= 0.92
        return scale

    # ============================================================
    # Time-code encode/decode
    # ============================================================
    def counter_from_elapsed_ms(self, elapsed_ms):
        return int(elapsed_ms / self.tick_ms) % self.max_counter

    def encode_counter(self, counter):
        counter = int(counter) & (self.max_counter - 1)
        checksum = self.checksum4(counter)
        bits = []

        for bit_index in range(self.DATA_BITS - 1, -1, -1):
            bits.append((counter >> bit_index) & 1)
        for bit_index in range(3, -1, -1):
            bits.append((checksum >> bit_index) & 1)
        return bits

    def checksum4(self, counter):
        checksum = 0
        value = int(counter)
        for _ in range(5):
            checksum ^= value & 0xF
            value >>= 4
        return checksum & 0xF

    def decode_counter_from_bits(self, bits):
        if len(bits) != self.TOTAL_CODE_BITS:
            return None

        counter = 0
        for bit in bits[:self.DATA_BITS]:
            counter = (counter << 1) | int(bit)

        checksum = 0
        for bit in bits[self.DATA_BITS:]:
            checksum = (checksum << 1) | int(bit)

        if checksum != self.checksum4(counter):
            return None
        return counter

    def decode_time_code(self, frame):
        if self.roi is None:
            return None, 0.0, 'No ROI selected.'

        x, y, rw, rh = self.clamp_roi(self.roi, frame.shape)
        if rw < self.TOTAL_CODE_BITS or rh < 8:
            return None, 0.0, 'ROI is too small.'

        roi = frame[y:y + rh, x:x + rw]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)

        means = []
        cell_w = rw / float(self.TOTAL_CODE_BITS)
        sample_y0 = int(rh * 0.24)
        sample_y1 = int(rh * 0.76)
        sample_y1 = max(sample_y0 + 1, sample_y1)

        for i in range(self.TOTAL_CODE_BITS):
            x0 = int(round((i + 0.25) * cell_w))
            x1 = int(round((i + 0.75) * cell_w))
            x1 = max(x0 + 1, x1)
            cell = gray[sample_y0:sample_y1, x0:x1]
            means.append(float(np.mean(cell)))

        min_mean = min(means)
        max_mean = max(means)
        contrast = max_mean - min_mean
        if contrast < self.min_code_contrast:
            error = f'Low code contrast: {contrast:.1f}'
            return None, contrast, error

        threshold = (min_mean + max_mean) * 0.5
        bits = [1 if mean < threshold else 0 for mean in means]
        candidates = [
            bits,
            list(reversed(bits)),
        ]

        for candidate in candidates:
            counter = self.decode_counter_from_bits(candidate)
            if counter is not None:
                confidence = self.estimate_decode_confidence(
                    means,
                    threshold,
                    contrast
                )
                return counter, confidence, ''

        return None, contrast, 'Checksum failed.'

    def estimate_decode_confidence(self, means, threshold, contrast):
        margins = [abs(value - threshold) for value in means]
        min_margin = min(margins) if margins else 0.0
        if contrast <= 0.0:
            return 0.0
        return max(0.0, min(1.0, min_margin / contrast * 2.0))

    # ============================================================
    # Measurement
    # ============================================================
    def process_new_frame(self, real_time_ms, monotonic_now):
        if self.latest_frame_id == self.last_processed_frame_id:
            return

        frame = self.latest_frame
        frame_id = self.latest_frame_id
        self.last_processed_frame_id = frame_id

        counter, confidence, error = self.decode_time_code(frame)
        if counter is None:
            self.latest_live_result = None
            self.latest_decode_error = error
            return

        real_counter = self.counter_from_elapsed_ms(real_time_ms)
        delay_ticks = (real_counter - counter) % self.max_counter
        delay_ms = delay_ticks * self.tick_ms

        if delay_ms > self.max_reasonable_delay_ms:
            self.latest_live_result = None
            self.latest_decode_error = (
                f'Decoded delay {delay_ms:.1f} ms exceeds '
                f'{self.max_reasonable_delay_ms:.1f} ms.'
            )
            return

        camera_time_ms = real_time_ms - delay_ms
        sample = {
            'wall_time_sec': time.time(),
            'real_time_ms': real_time_ms,
            'camera_time_ms': camera_time_ms,
            'delay_ms': delay_ms,
            'decoded_counter': counter,
            'confidence': confidence,
            'frame_id': frame_id,
        }
        self.latest_live_result = sample
        self.latest_decode_error = ''

        self.delay_pub.publish(Float32(data=float(delay_ms)))

        if self.measurement_state != 'capturing':
            return

        if monotonic_now - self.last_sample_time < self.sample_interval_sec:
            return

        self.capture_sample(sample)
        self.last_sample_time = monotonic_now

        if len(self.samples) >= self.sample_count:
            self.finish_capture()

    def capture_sample(self, sample):
        sample = dict(sample)
        sample['sample_index'] = len(self.samples) + 1
        self.samples.append(sample)
        self.valid_samples_pub.publish(Int32(data=len(self.samples)))

        if self.csv_writer:
            x, y, rw, rh = self.roi if self.roi is not None else (0, 0, 0, 0)
            self.csv_writer.writerow([
                sample['sample_index'],
                f"{sample['wall_time_sec']:.6f}",
                f"{sample['real_time_ms']:.3f}",
                f"{sample['camera_time_ms']:.3f}",
                f"{sample['delay_ms']:.3f}",
                sample['decoded_counter'],
                f"{sample['confidence']:.3f}",
                sample['frame_id'],
                x,
                y,
                rw,
                rh,
                self.roi_source
            ])
            self.csv_file.flush()

        self.get_logger().info(
            f"Sample {sample['sample_index']}/{self.sample_count}: "
            f"delay={sample['delay_ms']:.1f} ms, "
            f"confidence={sample['confidence']:.2f}"
        )

    def finish_capture(self):
        if len(self.samples) < self.min_valid_samples:
            self.get_logger().warn(
                f'Only {len(self.samples)} valid samples collected; '
                f'min_valid_samples={self.min_valid_samples}.'
            )
            self.measurement_state = 'done'
            return

        delays = np.array(
            [sample['delay_ms'] for sample in self.samples],
            dtype=np.float32
        )
        self.final_result = {
            'count': int(delays.size),
            'mean_ms': float(np.mean(delays)),
            'std_ms': float(np.std(delays)),
            'min_ms': float(np.min(delays)),
            'max_ms': float(np.max(delays)),
        }
        self.measurement_state = 'done'
        self.average_delay_pub.publish(
            Float32(data=self.final_result['mean_ms'])
        )

        self.get_logger().info(
            'Response time result: '
            f"count={self.final_result['count']}, "
            f"avg={self.final_result['mean_ms']:.1f} ms, "
            f"std={self.final_result['std_ms']:.1f} ms, "
            f"min={self.final_result['min_ms']:.1f} ms, "
            f"max={self.final_result['max_ms']:.1f} ms"
        )

    def reset_capture(self, clear_roi=False):
        self.samples = []
        self.final_result = None
        self.latest_live_result = None
        self.last_sample_time = 0.0
        if clear_roi:
            self.roi = None
            self.roi_source = 'unset'

    # ============================================================
    # ROI and keys
    # ============================================================
    def handle_window_key(self, key):
        if key < 0:
            return

        key = key & 0xFF

        if key in (27, ord('q'), ord('Q')):
            self.get_logger().info('Quit requested from response-time window.')
            rclpy.shutdown()
            return

        if key in (ord('u'), ord('U')):
            self.select_roi_from_latest_frame()
            return

        if key in (ord('r'), ord('R')):
            self.reset_capture(clear_roi=False)
            self.measurement_state = 'preview'
            self.get_logger().info('Measurement reset.')
            return

        if key in (10, 13, 32, ord('s'), ord('S'), ord('c'), ord('C')):
            if self.roi is None:
                self.get_logger().warn(
                    'No time-code ROI selected. Press U and drag around the '
                    'code strip in the camera image first.'
                )
                return

            self.reset_capture(clear_roi=False)
            self.measurement_state = 'capturing'
            self.get_logger().info(
                f'Start capturing {self.sample_count} response-time samples.'
            )

    def select_roi_from_latest_frame(self):
        if self.latest_frame is None:
            self.get_logger().warn('Cannot select ROI before receiving image.')
            return

        selection_window = 'Select time-code ROI'
        frame = self.latest_frame.copy()
        cv2.namedWindow(selection_window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(selection_window, min(1280, frame.shape[1]), 720)
        roi = cv2.selectROI(
            selection_window,
            frame,
            showCrosshair=True,
            fromCenter=False
        )
        cv2.destroyWindow(selection_window)

        x, y, rw, rh = [int(v) for v in roi]
        if rw <= 0 or rh <= 0:
            self.get_logger().warn('ROI selection cancelled.')
            return

        self.roi = self.clamp_roi((x, y, rw, rh), frame.shape)
        self.roi_source = 'interactive'
        x, y, rw, rh = self.roi
        self.get_logger().info(
            f'Time-code ROI selected: x={x}, y={y}, w={rw}, h={rh}.'
        )

    def clamp_roi(self, roi, frame_shape):
        h, w = frame_shape[:2]
        x, y, rw, rh = [int(v) for v in roi]
        x = max(0, min(x, w - 1))
        y = max(0, min(y, h - 1))
        rw = max(1, min(rw, w - x))
        rh = max(1, min(rh, h - y))
        return x, y, rw, rh

    # ============================================================
    # Output
    # ============================================================
    def publish_overlay_image(self, display):
        try:
            msg = self.bridge.cv2_to_imgmsg(display, encoding='bgr8')
            self.overlay_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish overlay: {e}')

    def write_video_frame(self, display):
        if not self.record_video:
            return

        if self.video_writer is None:
            self.open_video_writer(display.shape[1], display.shape[0])

        if self.video_writer is not None and self.video_writer.isOpened():
            self.video_writer.write(display)

    def open_video_writer(self, width, height):
        if self.video_path:
            path = os.path.expanduser(self.video_path)
        else:
            os.makedirs(self.video_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            path = os.path.join(
                self.video_dir,
                f'response_time_record_{timestamp}.mp4'
            )

        os.makedirs(os.path.dirname(path), exist_ok=True)
        fourcc_text = (self.video_fourcc or 'mp4v')[:4].ljust(4)
        fourcc = cv2.VideoWriter_fourcc(*fourcc_text)
        self.video_writer = cv2.VideoWriter(
            path,
            fourcc,
            self.video_fps,
            (width, height)
        )

        if self.video_writer.isOpened():
            self.video_output_path = path
            self.get_logger().info(f'Recording display video to: {path}')
        elif not self.video_writer_warned:
            self.video_writer_warned = True
            self.record_video = False
            self.get_logger().warn(f'Failed to open video writer: {path}')

    def close_outputs(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
        if self.video_writer:
            self.video_writer.release()
            self.video_writer = None
        if self.show_window:
            cv2.destroyAllWindows()

    def format_stopwatch_text(self, elapsed_ms):
        total_ms = int(max(0.0, elapsed_ms))
        minutes = total_ms // 60000
        seconds = (total_ms // 1000) % 60
        millis = total_ms % 1000
        return f'{minutes:02d}:{seconds:02d}.{millis:03d}'


def main(args=None):
    rclpy.init(args=args)
    node = ResponseTimeEvalNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_outputs()
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
