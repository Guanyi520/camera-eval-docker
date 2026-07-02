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
from std_msgs.msg import Float32

from camera_eval_pkg.image_utils import (
    cv_image_to_display_bgr,
    cv_image_to_gray,
    gray_to_display_u8,
)


class SharpnessEvalNode(Node):
    def __init__(self):
        super().__init__('sharpness_eval_node')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('sample_count', 30)
        self.declare_parameter('roi_ratio', 0.8)

        self.declare_parameter('use_manual_roi', False)
        self.declare_parameter('roi_x', 0)
        self.declare_parameter('roi_y', 0)
        self.declare_parameter('roi_w', 640)
        self.declare_parameter('roi_h', 480)

        self.declare_parameter('confirm_roi', True)
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'Sharpness Evaluation')
        self.declare_parameter('repeat', False)

        self.declare_parameter('laplacian_ksize', 1)
        self.declare_parameter('blur_ksize', 0)

        self.declare_parameter('save_csv', True)
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/sharpness')
        )

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.sample_count = max(1, int(self.get_parameter('sample_count').value))
        self.roi_ratio = float(self.get_parameter('roi_ratio').value)

        self.use_manual_roi = bool(self.get_parameter('use_manual_roi').value)
        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)

        self.confirm_roi = bool(self.get_parameter('confirm_roi').value)
        self.show_window = bool(self.get_parameter('show_window').value)
        self.window_name = str(self.get_parameter('window_name').value)
        self.repeat = bool(self.get_parameter('repeat').value)

        self.laplacian_ksize = self.normalize_laplacian_ksize(
            self.get_parameter('laplacian_ksize').value
        )
        self.blur_ksize = self.normalize_blur_ksize(
            self.get_parameter('blur_ksize').value
        )

        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_dir = str(self.get_parameter('csv_dir').value)

        self.bridge = CvBridge()
        self.frames = []
        self.confirmed_roi = None
        self.final_result = None
        self.latest_capture_count = 0

        if self.confirm_roi and self.show_window:
            self.measurement_state = 'preview'
        else:
            self.measurement_state = 'capturing'

        self.csv_file = None
        self.csv_writer = None
        self.csv_path = ''

        if self.save_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            self.csv_path = os.path.join(
                self.csv_dir,
                f'sharpness_log_{timestamp}.csv'
            )
            self.csv_file = open(self.csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'time_sec',
                'laplacian_variance',
                'frame_score_mean',
                'frame_score_std',
                'frame_score_min',
                'frame_score_max',
                'avg_roi_laplacian_variance',
                'frames_used',
                'roi_x',
                'roi_y',
                'roi_w',
                'roi_h',
                'roi_mode',
                'laplacian_ksize',
                'blur_ksize',
                'result_source'
            ])

        self.sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.sharpness_pub = self.create_publisher(
            Float32,
            '/sharpness/laplacian_variance',
            10
        )
        self.overlay_pub = self.create_publisher(
            Image,
            '/sharpness/overlay_image',
            10
        )

        self.get_logger().info('sharpness_eval_node started.')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(f'Sample count: {self.sample_count}')
        self.get_logger().info(f'ROI ratio: {self.roi_ratio}')
        self.get_logger().info(f'use_manual_roi: {self.use_manual_roi}')
        self.get_logger().info(f'mode: {self.measurement_state}')
        self.get_logger().info(f'window_name: {self.window_name}')
        self.get_logger().info(
            f'Laplacian ksize: {self.laplacian_ksize}, '
            f'blur ksize: {self.blur_ksize}'
        )
        if self.csv_path:
            self.get_logger().info(f'CSV saved to: {self.csv_path}')

        if self.confirm_roi and not self.show_window:
            self.get_logger().warn(
                'confirm_roi=true requires show_window=true; '
                'starting sharpness capture without keyboard confirmation.'
            )

    def image_callback(self, msg):
        try:
            gray, display_frame = self.ros_image_to_gray_and_bgr(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return

        x, y, rw, rh, roi_mode = self.get_active_roi(gray)
        roi = gray[y:y + rh, x:x + rw]
        live_score = self.compute_laplacian_variance(roi)
        display_result = self.final_result

        if self.measurement_state == 'capturing':
            self.capture_sample(roi)
            self.get_logger().info(
                f'Collected frame {len(self.frames)}/{self.sample_count}'
            )

            if len(self.frames) >= self.sample_count:
                display_result = self.finish_capture(x, y, rw, rh, roi_mode)

        elif self.measurement_state == 'done':
            display_result = self.final_result

        overlay = self.make_overlay(
            display_frame,
            x,
            y,
            rw,
            rh,
            roi_mode,
            live_score,
            display_result
        )
        self.publish_overlay(overlay, msg)

        if self.show_window:
            cv2.imshow(self.window_name, overlay)
            key = cv2.waitKey(1)
            self.handle_window_key(key, (x, y, rw, rh, roi_mode))

    def ros_image_to_gray_and_bgr(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        encoding = msg.encoding.lower()
        raw_gray = cv_image_to_gray(cv_image, encoding)
        gray = gray_to_display_u8(raw_gray)
        display_bgr = cv_image_to_display_bgr(cv_image, encoding, gray)
        return gray, display_bgr

    def ros_image_to_gray(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        raw_gray = cv_image_to_gray(cv_image, msg.encoding.lower())
        return gray_to_display_u8(raw_gray)

    # ============================================================
    # ROI and capture
    # ============================================================
    def get_active_roi(self, gray):
        if self.confirmed_roi is None:
            return self.get_configured_roi(gray)

        x, y, rw, rh, roi_mode = self.confirmed_roi
        h, w = gray.shape[:2]

        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        rw = max(1, min(max(1, int(rw)), w - x))
        rh = max(1, min(max(1, int(rh)), h - y))

        return x, y, rw, rh, self.confirmed_roi_mode(roi_mode)

    def get_configured_roi(self, gray):
        if self.use_manual_roi:
            return self.get_manual_roi(gray)

        x, y, rw, rh = self.get_center_roi(gray, self.roi_ratio)
        return x, y, rw, rh, 'center'

    def get_center_roi(self, gray, roi_ratio):
        h, w = gray.shape[:2]
        roi_ratio = max(0.1, min(1.0, float(roi_ratio)))
        roi_w = max(1, int(w * roi_ratio))
        roi_h = max(1, int(h * roi_ratio))
        x0 = (w - roi_w) // 2
        y0 = (h - roi_h) // 2
        return x0, y0, roi_w, roi_h

    def get_manual_roi(self, gray):
        h, w = gray.shape[:2]
        x = max(0, min(self.roi_x, w - 1))
        y = max(0, min(self.roi_y, h - 1))
        rw = max(1, min(max(1, self.roi_w), w - x))
        rh = max(1, min(max(1, self.roi_h), h - y))
        return x, y, rw, rh, 'manual'

    def confirmed_roi_mode(self, roi_mode):
        if roi_mode.startswith('confirmed_'):
            return roi_mode
        return f'confirmed_{roi_mode}'

    def handle_window_key(self, key, current_roi):
        if key < 0:
            return

        key = key & 0xFF

        if key in (27, ord('q'), ord('Q')):
            self.get_logger().info('Quit requested from sharpness window.')
            rclpy.shutdown()
            return

        confirm_keys = (10, 13, 32, ord('c'), ord('C'), ord('s'), ord('S'))
        if key in confirm_keys:
            if self.measurement_state == 'preview':
                self.confirmed_roi = current_roi
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                x, y, rw, rh, roi_mode = current_roi
                self.get_logger().info(
                    f'ROI confirmed: mode={roi_mode}, '
                    f'x={x}, y={y}, w={rw}, h={rh}. '
                    f'Start capturing {self.sample_count} frames.'
                )
            elif self.measurement_state == 'done':
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                self.get_logger().info(
                    f'Restart capturing {self.sample_count} frames '
                    'with confirmed ROI.'
                )
            return

        if key in (ord('r'), ord('R')):
            self.confirmed_roi = None
            self.reset_capture(clear_result=True)
            if self.confirm_roi and self.show_window:
                self.measurement_state = 'preview'
            else:
                self.measurement_state = 'capturing'
            self.get_logger().info('ROI/capture reset requested.')

    def reset_capture(self, clear_result):
        self.frames.clear()
        self.latest_capture_count = 0
        if clear_result:
            self.final_result = None

    def capture_sample(self, roi):
        if len(self.frames) >= self.sample_count:
            return

        self.frames.append(np.asarray(roi, dtype=np.uint8).copy())
        self.latest_capture_count = len(self.frames)

    def finish_capture(self, x, y, rw, rh, roi_mode):
        result = self.compute_sharpness(self.frames, x, y, rw, rh, roi_mode)
        self.final_result = result

        if result is None:
            self.get_logger().warn(
                f'Sharpness evaluation failed after {len(self.frames)} frames.'
            )
        else:
            self.publish_result(result)
            self.log_result(result)
            self.write_csv_result(result)

        if self.repeat:
            self.frames.clear()
            self.latest_capture_count = 0
            self.measurement_state = 'capturing'
            self.get_logger().info('Start next sharpness evaluation round.')
        else:
            self.measurement_state = 'done'
            self.get_logger().info(
                'Sharpness evaluation finished. Press C/Space to recapture, '
                'R to choose ROI again, or Ctrl+C to exit.'
            )

        return result

    # ============================================================
    # Sharpness calculation
    # ============================================================
    def normalize_laplacian_ksize(self, value):
        try:
            ksize = int(value)
        except (TypeError, ValueError):
            ksize = 3

        if ksize <= 1:
            return 1
        if ksize % 2 == 0:
            ksize += 1
        return max(3, min(31, ksize))

    def normalize_blur_ksize(self, value):
        try:
            ksize = int(value)
        except (TypeError, ValueError):
            ksize = 0

        if ksize < 3:
            return 0
        if ksize % 2 == 0:
            ksize += 1
        return max(3, min(31, ksize))

    def compute_laplacian_variance(self, gray):
        image = np.asarray(gray)
        if image.size == 0:
            return float('nan')

        image = image.astype(np.float64)
        if image.size and np.nanmax(image) > 255.0:
            image *= 255.0 / 65535.0
        image = np.nan_to_num(image, nan=0.0, posinf=255.0, neginf=0.0)
        image = np.clip(image, 0.0, 255.0)

        if self.blur_ksize > 0:
            image = cv2.GaussianBlur(
                image,
                (self.blur_ksize, self.blur_ksize),
                0
            )

        laplacian = cv2.Laplacian(
            np.ascontiguousarray(image),
            cv2.CV_64F,
            ksize=self.laplacian_ksize
        )
        return float(np.var(laplacian))

    def compute_sharpness(self, frames, x, y, rw, rh, roi_mode):
        if not frames:
            return None

        frame_scores = np.array(
            [self.compute_laplacian_variance(frame) for frame in frames],
            dtype=np.float64
        )
        valid_scores = frame_scores[np.isfinite(frame_scores)]
        if valid_scores.size == 0:
            return None

        frame_stack = np.stack(frames, axis=0).astype(np.float32)
        avg_roi = np.mean(frame_stack, axis=0)
        avg_roi_score = self.compute_laplacian_variance(avg_roi)

        score_mean = float(np.mean(valid_scores))
        score_std = 0.0
        if valid_scores.size > 1:
            score_std = float(np.std(valid_scores, ddof=1))

        return {
            'frames_used': len(frames),
            'roi_x': x,
            'roi_y': y,
            'roi_w': rw,
            'roi_h': rh,
            'roi_mode': roi_mode,
            'laplacian_variance': score_mean,
            'frame_score_mean': score_mean,
            'frame_score_std': score_std,
            'frame_score_min': float(np.min(valid_scores)),
            'frame_score_max': float(np.max(valid_scores)),
            'avg_roi_laplacian_variance': float(avg_roi_score),
            'laplacian_ksize': self.laplacian_ksize,
            'blur_ksize': self.blur_ksize,
            'result_source': 'mean_frame_laplacian_variance'
        }

    def publish_result(self, result):
        msg = Float32()
        msg.data = float(result['laplacian_variance'])
        self.sharpness_pub.publish(msg)

    def publish_overlay(self, overlay, source_msg):
        try:
            overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            overlay_msg.header = source_msg.header
            self.overlay_pub.publish(overlay_msg)
        except Exception as e:
            self.get_logger().warn(f'overlay image publish failed: {e}')

    def log_result(self, result):
        self.get_logger().info('========== Sharpness Evaluation Result ==========')
        self.get_logger().info(f'Frames used: {result["frames_used"]}')
        self.get_logger().info(
            f'ROI: x={result["roi_x"]}, y={result["roi_y"]}, '
            f'w={result["roi_w"]}, h={result["roi_h"]}, '
            f'mode={result["roi_mode"]}'
        )
        self.get_logger().info(
            f'Laplacian variance: {result["laplacian_variance"]:.3f}'
        )
        self.get_logger().info(
            f'Frame score mean/std/min/max: '
            f'{result["frame_score_mean"]:.3f} / '
            f'{result["frame_score_std"]:.3f} / '
            f'{result["frame_score_min"]:.3f} / '
            f'{result["frame_score_max"]:.3f}'
        )
        self.get_logger().info(
            f'Avg ROI Laplacian variance: '
            f'{result["avg_roi_laplacian_variance"]:.3f}'
        )
        self.get_logger().info(
            f'Laplacian ksize: {result["laplacian_ksize"]}, '
            f'blur ksize: {result["blur_ksize"]}'
        )
        if self.csv_path:
            self.get_logger().info(f'CSV result file: {self.csv_path}')
        self.get_logger().info('================================================')

    def write_csv_result(self, result):
        if self.csv_writer is None:
            return

        self.csv_writer.writerow([
            time.time(),
            result['laplacian_variance'],
            result['frame_score_mean'],
            result['frame_score_std'],
            result['frame_score_min'],
            result['frame_score_max'],
            result['avg_roi_laplacian_variance'],
            result['frames_used'],
            result['roi_x'],
            result['roi_y'],
            result['roi_w'],
            result['roi_h'],
            result['roi_mode'],
            result['laplacian_ksize'],
            result['blur_ksize'],
            result['result_source']
        ])
        self.csv_file.flush()

    # ============================================================
    # Visualization
    # ============================================================
    def make_overlay(self, frame, x, y, rw, rh, roi_mode, live_score, result):
        overlay = frame.copy()
        roi_color = self.get_roi_color(roi_mode)

        cv2.rectangle(
            overlay,
            (x, y),
            (x + rw - 1, y + rh - 1),
            roi_color,
            2
        )

        lines = self.overlay_lines(roi_mode, x, y, rw, rh, live_score, result)
        y0 = 36
        for text, color in lines:
            self.put_overlay_text(overlay, text, (20, y0), color)
            y0 += 32

        return overlay

    def overlay_lines(self, roi_mode, x, y, rw, rh, live_score, result):
        if self.measurement_state == 'preview':
            status = 'Preview ROI - Enter/Space/C to confirm, R reset, Q quit'
        elif self.measurement_state == 'capturing':
            status = (
                f'Capturing {self.latest_capture_count}/{self.sample_count} '
                '- keep camera/target fixed'
            )
        elif self.measurement_state == 'done':
            status = 'Done - C/Space recapture same ROI, R choose ROI again, Q quit'
        else:
            status = self.measurement_state

        roi_text = (
            f'ROI {roi_mode}: x={x}, y={y}, w={rw}, h={rh}, '
            f'live LapVar={live_score:.2f}'
        )

        if result is None:
            result_text = 'Sharpness --'
            result_color = (255, 255, 255)
        else:
            result_text = (
                f'Sharpness {result["laplacian_variance"]:.3f}, '
                f'frame std={result["frame_score_std"]:.3f}'
            )
            result_color = (0, 255, 0)

        return [
            (status, (255, 255, 255)),
            (roi_text, self.get_roi_color(roi_mode)),
            (result_text, result_color)
        ]

    def get_roi_color(self, roi_mode):
        if 'confirmed' in roi_mode:
            return (255, 180, 0)
        if 'manual' in roi_mode:
            return (255, 0, 0)
        return (0, 255, 255)

    def put_overlay_text(self, image, text, origin, color):
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (0, 0, 0),
            4,
            cv2.LINE_AA
        )
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            color,
            2,
            cv2.LINE_AA
        )

    def destroy_node(self):
        if self.csv_file is not None:
            self.csv_file.close()

        if self.show_window:
            cv2.destroyAllWindows()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SharpnessEvalNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
