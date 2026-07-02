#!/usr/bin/env python3

import csv
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from camera_eval_pkg.image_utils import (
    cv_image_to_display_bgr,
    cv_image_to_gray,
    gray_to_display_u8,
)


def read_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


class DynamicRangeEvalNode(Node):
    def __init__(self):
        super().__init__('dynamic_range_eval_node')

        self.declare_parameter('image_topic', '/image_raw')

        self.declare_parameter('use_full_frame_roi', True)
        self.declare_parameter('roi_ratio', 1.0)
        self.declare_parameter('use_manual_roi', False)
        self.declare_parameter('roi_x', 0)
        self.declare_parameter('roi_y', 0)
        self.declare_parameter('roi_w', 640)
        self.declare_parameter('roi_h', 480)

        self.declare_parameter('overexposed_threshold', 250)
        self.declare_parameter('underexposed_threshold', 5)
        self.declare_parameter('texture_gradient_threshold', 20.0)
        self.declare_parameter('exclude_clipped_from_texture', True)
        self.declare_parameter('smooth_window', 5)

        self.declare_parameter('show_window', True)
        self.declare_parameter('publish_overlay', True)
        self.declare_parameter(
            'overlay_topic',
            '/dynamic_range/overlay_image'
        )
        self.declare_parameter(
            'summary_topic',
            '/dynamic_range/status'
        )
        self.declare_parameter('window_name', 'Dynamic Range Evaluation')

        self.declare_parameter('save_csv', True)
        self.declare_parameter('csv_period_sec', 1.0)
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/dynamic_range')
        )

        self.image_topic = str(self.get_parameter('image_topic').value)

        self.use_full_frame_roi = read_bool(
            self.get_parameter('use_full_frame_roi').value
        )
        self.roi_ratio = float(self.get_parameter('roi_ratio').value)
        self.use_manual_roi = read_bool(
            self.get_parameter('use_manual_roi').value
        )
        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)

        self.overexposed_threshold = self.clamp_u8_threshold(
            int(self.get_parameter('overexposed_threshold').value)
        )
        self.underexposed_threshold = self.clamp_u8_threshold(
            int(self.get_parameter('underexposed_threshold').value)
        )
        self.texture_gradient_threshold = max(
            0.0,
            float(self.get_parameter('texture_gradient_threshold').value)
        )
        self.exclude_clipped_from_texture = read_bool(
            self.get_parameter('exclude_clipped_from_texture').value
        )
        self.smooth_window = max(
            1,
            int(self.get_parameter('smooth_window').value)
        )

        self.show_window = read_bool(self.get_parameter('show_window').value)
        self.publish_overlay = read_bool(
            self.get_parameter('publish_overlay').value
        )
        self.overlay_topic = str(self.get_parameter('overlay_topic').value)
        self.summary_topic = str(self.get_parameter('summary_topic').value)
        self.window_name = str(self.get_parameter('window_name').value)
        if self.window_name == 'AprilGrid calibration':
            self.window_name = 'Dynamic Range Evaluation'

        self.save_csv = read_bool(self.get_parameter('save_csv').value)
        self.csv_period_sec = max(
            0.0,
            float(self.get_parameter('csv_period_sec').value)
        )
        self.csv_dir = str(self.get_parameter('csv_dir').value)

        if self.underexposed_threshold >= self.overexposed_threshold:
            self.get_logger().warn(
                'underexposed_threshold >= overexposed_threshold; '
                'using defaults 5 and 250.'
            )
            self.underexposed_threshold = 5
            self.overexposed_threshold = 250

        self.bridge = CvBridge()
        self.result_buffer = deque(maxlen=self.smooth_window)
        self.frame_count = 0
        self.last_frame_time = None
        self.last_csv_time = 0.0
        self.window_failed = False

        self.csv_file = None
        self.csv_writer = None
        self.csv_path = ''
        if self.save_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            self.csv_path = os.path.join(
                self.csv_dir,
                f'dynamic_range_log_{timestamp}.csv'
            )
            self.csv_file = open(self.csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(self.csv_header())

        self.sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.texture_degree_pub = self.create_publisher(
            Float32,
            '/dynamic_range/texture_degree',
            10
        )
        self.texture_score_pub = self.create_publisher(
            Float32,
            '/dynamic_range/texture_score',
            10
        )
        self.overexposed_pub = self.create_publisher(
            Float32,
            '/dynamic_range/overexposed_ratio',
            10
        )
        self.underexposed_pub = self.create_publisher(
            Float32,
            '/dynamic_range/underexposed_ratio',
            10
        )
        self.overlay_pub = self.create_publisher(
            Image,
            self.overlay_topic,
            10
        )
        self.summary_pub = self.create_publisher(
            String,
            self.summary_topic,
            10
        )
        self.status_timer = self.create_timer(2.0, self.status_timer_callback)

        self.get_logger().info('dynamic_range_eval_node started.')
        self.get_logger().info(
            'Scene mode: no gray chart required; metrics are computed '
            'directly from the configured scene ROI.'
        )
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(
            f'ROI: full_frame={self.use_full_frame_roi}, '
            f'roi_ratio={self.roi_ratio}, manual={self.use_manual_roi}'
        )
        self.get_logger().info(
            f'Thresholds: under <= {self.underexposed_threshold}, '
            f'over >= {self.overexposed_threshold}, '
            f'texture gradient >= {self.texture_gradient_threshold:.1f}'
        )
        self.get_logger().info(
            f'Overlay topic: {self.overlay_topic}, show_window={self.show_window}'
        )
        if self.csv_path:
            self.get_logger().info(f'CSV saved to: {self.csv_path}')

    @staticmethod
    def clamp_u8_threshold(value):
        return max(0, min(255, int(value)))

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
            display = cv_image_to_display_bgr(cv_image, msg.encoding, gray)
        except Exception as exc:
            self.get_logger().error(f'Image conversion failed: {exc}')
            return

        x, y, rw, rh, roi_mode = self.get_active_roi(gray_u8)
        roi = gray_u8[y:y + rh, x:x + rw]

        result = self.compute_metrics(roi, x, y, rw, rh, roi_mode)
        self.result_buffer.append(result)
        smoothed = self.smooth_result()

        self.publish_metrics(smoothed)
        self.publish_summary(smoothed)
        self.write_csv_if_needed(smoothed)

        if self.publish_overlay or self.show_window:
            overlay = self.make_overlay(display, roi, result, smoothed)
            if self.publish_overlay:
                self.publish_overlay_image(overlay, msg.header)
            if self.show_window:
                self.show_overlay_window(overlay)

    def get_active_roi(self, gray):
        if self.use_full_frame_roi:
            h, w = gray.shape[:2]
            return 0, 0, w, h, 'full_frame'

        if self.use_manual_roi:
            return self.get_manual_roi(gray)

        return self.get_center_roi(gray, self.roi_ratio)

    def get_manual_roi(self, gray):
        h, w = gray.shape[:2]
        x = max(0, min(self.roi_x, w - 1))
        y = max(0, min(self.roi_y, h - 1))
        rw = max(1, min(max(1, self.roi_w), w - x))
        rh = max(1, min(max(1, self.roi_h), h - y))
        return x, y, rw, rh, 'manual'

    def get_center_roi(self, gray, roi_ratio):
        h, w = gray.shape[:2]
        ratio = max(0.05, min(1.0, float(roi_ratio)))
        rw = max(1, int(w * ratio))
        rh = max(1, int(h * ratio))
        x = (w - rw) // 2
        y = (h - rh) // 2
        return x, y, rw, rh, 'center'

    def compute_metrics(self, roi, x, y, rw, rh, roi_mode):
        total = int(roi.size)
        if total <= 0:
            return self.empty_result(x, y, rw, rh, roi_mode)

        over_mask = roi >= self.overexposed_threshold
        under_mask = roi <= self.underexposed_threshold
        clipped_mask = np.logical_or(over_mask, under_mask)
        valid_mask = np.logical_not(clipped_mask)

        over_count = int(np.count_nonzero(over_mask))
        under_count = int(np.count_nonzero(under_mask))
        valid_count = int(np.count_nonzero(valid_mask))

        texture_degree, texture_strength, texture_mask = self.compute_texture(
            roi,
            valid_mask
        )
        over_region_count, over_largest_ratio = self.compute_region_stats(
            over_mask,
            total
        )
        under_region_count, under_largest_ratio = self.compute_region_stats(
            under_mask,
            total
        )

        return {
            'time_sec': time.time(),
            'texture_degree': texture_degree,
            'texture_score': texture_degree,
            'texture_strength': texture_strength,
            'overexposed_ratio': over_count / total,
            'overexposed_region_count': over_region_count,
            'overexposed_largest_region_ratio': over_largest_ratio,
            'underexposed_ratio': under_count / total,
            'underexposed_region_count': under_region_count,
            'underexposed_largest_region_ratio': under_largest_ratio,
            'valid_ratio': valid_count / total,
            'mean_gray': float(np.mean(roi)),
            'std_gray': float(np.std(roi)),
            'roi_x': int(x),
            'roi_y': int(y),
            'roi_w': int(rw),
            'roi_h': int(rh),
            'roi_mode': roi_mode,
            'over_mask': over_mask,
            'under_mask': under_mask,
            'texture_mask': texture_mask,
        }

    def empty_result(self, x, y, rw, rh, roi_mode):
        mask = np.zeros((max(1, rh), max(1, rw)), dtype=bool)
        return {
            'time_sec': time.time(),
            'texture_degree': 0.0,
            'texture_score': 0.0,
            'texture_strength': 0.0,
            'overexposed_ratio': 0.0,
            'overexposed_region_count': 0,
            'overexposed_largest_region_ratio': 0.0,
            'underexposed_ratio': 0.0,
            'underexposed_region_count': 0,
            'underexposed_largest_region_ratio': 0.0,
            'valid_ratio': 0.0,
            'mean_gray': float('nan'),
            'std_gray': float('nan'),
            'roi_x': int(x),
            'roi_y': int(y),
            'roi_w': int(rw),
            'roi_h': int(rh),
            'roi_mode': roi_mode,
            'over_mask': mask,
            'under_mask': mask,
            'texture_mask': mask,
        }

    def compute_texture(self, roi, valid_mask):
        blurred = cv2.GaussianBlur(roi, (3, 3), 0)
        gx = cv2.Sobel(blurred, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(blurred, cv2.CV_32F, 0, 1, ksize=3)
        magnitude = cv2.magnitude(gx, gy)
        texture_mask = magnitude >= self.texture_gradient_threshold

        if self.exclude_clipped_from_texture and np.any(valid_mask):
            values = magnitude[valid_mask]
            texture_pixels = texture_mask[valid_mask]
        else:
            values = magnitude.reshape(-1)
            texture_pixels = texture_mask.reshape(-1)

        if values.size == 0:
            return 0.0, 0.0, texture_mask

        texture_score = 100.0 * float(np.count_nonzero(texture_pixels)) / values.size
        texture_strength = float(np.mean(values))
        return texture_score, texture_strength, texture_mask

    def compute_region_stats(self, mask, total):
        if total <= 0 or not np.any(mask):
            return 0, 0.0

        labels_count, _, stats, _ = cv2.connectedComponentsWithStats(
            mask.astype(np.uint8),
            connectivity=8
        )
        if labels_count <= 1:
            return 0, 0.0

        areas = stats[1:, cv2.CC_STAT_AREA]
        largest_area = int(np.max(areas))
        return int(labels_count - 1), largest_area / float(total)

    def smooth_result(self):
        if not self.result_buffer:
            return None

        latest = self.result_buffer[-1].copy()
        numeric_keys = (
            'texture_score',
            'texture_degree',
            'texture_strength',
            'overexposed_ratio',
            'overexposed_largest_region_ratio',
            'underexposed_ratio',
            'underexposed_largest_region_ratio',
            'valid_ratio',
            'mean_gray',
            'std_gray',
        )
        for key in numeric_keys:
            latest[key] = float(np.mean([
                item[key] for item in self.result_buffer
            ]))
        latest['texture_score'] = latest['texture_degree']
        return latest

    def publish_metrics(self, result):
        if result is None:
            return

        texture_msg = Float32()
        texture_msg.data = float(result['texture_degree'])
        self.texture_degree_pub.publish(texture_msg)
        self.texture_score_pub.publish(texture_msg)

        over_msg = Float32()
        over_msg.data = float(result['overexposed_ratio'])
        self.overexposed_pub.publish(over_msg)

        under_msg = Float32()
        under_msg.data = float(result['underexposed_ratio'])
        self.underexposed_pub.publish(under_msg)

    def publish_summary(self, result):
        if result is None:
            return

        msg = String()
        msg.data = (
            f'texture_degree={result["texture_degree"]:.3f}; '
            f'overexposed_ratio={result["overexposed_ratio"]:.6f}; '
            f'overexposed_regions={result["overexposed_region_count"]}; '
            f'overexposed_largest_region_ratio='
            f'{result["overexposed_largest_region_ratio"]:.6f}; '
            f'underexposed_ratio={result["underexposed_ratio"]:.6f}; '
            f'underexposed_regions={result["underexposed_region_count"]}; '
            f'underexposed_largest_region_ratio='
            f'{result["underexposed_largest_region_ratio"]:.6f}; '
            f'valid_ratio={result["valid_ratio"]:.6f}; '
            f'mean_gray={result["mean_gray"]:.3f}; '
            f'std_gray={result["std_gray"]:.3f}; '
            f'roi={result["roi_x"]},{result["roi_y"]},'
            f'{result["roi_w"]},{result["roi_h"]}; '
            f'roi_mode={result["roi_mode"]}'
        )
        self.summary_pub.publish(msg)

    def write_csv_if_needed(self, result):
        if not self.csv_writer or result is None:
            return

        now = time.time()
        if self.csv_period_sec > 0.0:
            if now - self.last_csv_time < self.csv_period_sec:
                return
        self.last_csv_time = now

        self.csv_writer.writerow([
            '{:.6f}'.format(result['time_sec']),
            '{:.6f}'.format(result['texture_degree']),
            '{:.6f}'.format(result['texture_strength']),
            '{:.9f}'.format(result['overexposed_ratio']),
            result['overexposed_region_count'],
            '{:.9f}'.format(result['overexposed_largest_region_ratio']),
            '{:.9f}'.format(result['underexposed_ratio']),
            result['underexposed_region_count'],
            '{:.9f}'.format(result['underexposed_largest_region_ratio']),
            '{:.9f}'.format(result['valid_ratio']),
            '{:.6f}'.format(result['mean_gray']),
            '{:.6f}'.format(result['std_gray']),
            result['roi_x'],
            result['roi_y'],
            result['roi_w'],
            result['roi_h'],
            result['roi_mode'],
        ])
        self.csv_file.flush()

    def csv_header(self):
        return [
            'time_sec',
            'texture_degree_0_to_100',
            'texture_strength_mean_gradient',
            'overexposed_ratio',
            'overexposed_region_count',
            'overexposed_largest_region_ratio',
            'underexposed_ratio',
            'underexposed_region_count',
            'underexposed_largest_region_ratio',
            'valid_ratio',
            'mean_gray',
            'std_gray',
            'roi_x',
            'roi_y',
            'roi_w',
            'roi_h',
            'roi_mode',
        ]

    def make_overlay(self, frame, roi, live_result, smoothed):
        overlay = frame.copy()
        x = live_result['roi_x']
        y = live_result['roi_y']
        rw = live_result['roi_w']
        rh = live_result['roi_h']

        x2 = min(x + rw, overlay.shape[1])
        y2 = min(y + rh, overlay.shape[0])
        roi_vis = overlay[y:y2, x:x2]
        if roi_vis.size:
            self.apply_mask_overlay(
                roi_vis,
                live_result['texture_mask'],
                (0, 220, 220),
                0.18
            )
            self.apply_mask_overlay(
                roi_vis,
                live_result['under_mask'],
                (255, 80, 0),
                0.45
            )
            self.apply_mask_overlay(
                roi_vis,
                live_result['over_mask'],
                (0, 0, 255),
                0.45
            )

        cv2.rectangle(overlay, (x, y), (x2 - 1, y2 - 1), (0, 255, 0), 2)
        self.draw_text(overlay, smoothed)
        return overlay

    def apply_mask_overlay(self, image, mask, color, alpha):
        if mask.shape[:2] != image.shape[:2]:
            mask = mask[:image.shape[0], :image.shape[1]]

        if not np.any(mask):
            return

        color_layer = np.zeros_like(image)
        color_layer[:, :] = color
        blended = cv2.addWeighted(image, 1.0 - alpha, color_layer, alpha, 0.0)
        image[mask] = blended[mask]

    def draw_text(self, image, result):
        if result is None:
            return

        lines = [
            'Dynamic Range Evaluation',
            'scene texture degree: {:.2f}/100 | strength: {:.2f}'.format(
                result['texture_degree'],
                result['texture_strength']
            ),
            'overexposed: {:.2f}% | underexposed: {:.2f}%'.format(
                result['overexposed_ratio'] * 100.0,
                result['underexposed_ratio'] * 100.0
            ),
            'over regions: {} max {:.2f}% | under regions: {} max {:.2f}%'.format(
                int(round(result['overexposed_region_count'])),
                result['overexposed_largest_region_ratio'] * 100.0,
                int(round(result['underexposed_region_count'])),
                result['underexposed_largest_region_ratio'] * 100.0
            ),
            'valid: {:.2f}% | mean: {:.1f} | std: {:.1f}'.format(
                result['valid_ratio'] * 100.0,
                result['mean_gray'],
                result['std_gray']
            ),
            'ROI {}: x={} y={} w={} h={}'.format(
                result['roi_mode'],
                result['roi_x'],
                result['roi_y'],
                result['roi_w'],
                result['roi_h']
            ),
            'red=overexposed blue=underexposed yellow=texture',
        ]

        x = 12
        y = 30
        for index, line in enumerate(lines):
            color = (0, 255, 0) if index == 0 else (0, 255, 255)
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

    def publish_overlay_image(self, image, header=None):
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        if header is not None:
            msg.header = header
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.overlay_pub.publish(msg)

    def show_overlay_window(self, image):
        if self.window_failed:
            return

        try:
            cv2.imshow(self.window_name, image)
            key = cv2.waitKey(1) & 0xFF
        except Exception as exc:
            self.window_failed = True
            self.get_logger().warn(
                f'OpenCV window failed: {exc}. '
                f'Use rqt_image_view on {self.overlay_topic} instead.'
            )
            return

        if key in (27, ord('q'), ord('Q')):
            self.get_logger().info('Quit requested from dynamic range window.')
            rclpy.shutdown()
        elif key in (ord('r'), ord('R')):
            self.result_buffer.clear()
            self.get_logger().info('Dynamic range smoothing buffer reset.')

    def status_timer_callback(self):
        publisher_count = self.count_publishers(self.image_topic)
        if self.frame_count == 0:
            text = (
                f'Waiting for images on {self.image_topic}; '
                f'publishers={publisher_count}'
            )
            self.get_logger().warn(text)
            self.show_status_image(text)
            return

        if self.last_frame_time is None:
            return

        age = (
            self.get_clock().now() - self.last_frame_time
        ).nanoseconds / 1e9
        if age > 2.0:
            text = (
                f'No new image for {age:.1f}s on {self.image_topic}; '
                f'publishers={publisher_count}'
            )
            self.get_logger().warn(text)
            self.show_status_image(text)

    def show_status_image(self, text):
        image = np.zeros((480, 960, 3), dtype=np.uint8)
        lines = [
            'Dynamic Range Evaluation',
            text,
            'The node is not receiving image frames.',
            'Check image_topic, start_camera, or your camera driver.',
            'Press q or Esc to close this window.',
        ]
        self.draw_status_text(image, lines)

        if self.publish_overlay:
            self.publish_overlay_image(image)
        if self.show_window:
            self.show_overlay_window(image)

    def draw_status_text(self, image, lines):
        x = 32
        y = 80
        for index, line in enumerate(lines):
            if index == 0:
                color = (0, 255, 0)
                scale = 1.0
            elif index == 1:
                color = (0, 255, 255)
                scale = 0.72
            else:
                color = (220, 220, 220)
                scale = 0.68

            cv2.putText(
                image,
                line[:96],
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                scale,
                color,
                2,
                cv2.LINE_AA
            )
            y += 58 if index == 0 else 48

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        if self.show_window and not self.window_failed:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DynamicRangeEvalNode()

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
