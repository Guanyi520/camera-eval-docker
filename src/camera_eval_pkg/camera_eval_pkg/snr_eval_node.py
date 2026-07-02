#!/usr/bin/env python3
import csv
import math
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from camera_eval_pkg.image_utils import (
    cv_image_to_display_bgr,
    cv_image_to_gray,
)


class SnrEvalNode(Node):
    def __init__(self):
        super().__init__('snr_eval_node')

        # 图像话题，默认 /camera/image_raw，运行时可以改成 /image_raw
        self.declare_parameter('image_topic', '/camera/image_raw')

        # 采集多少帧用于计算 SNR
        self.declare_parameter('sample_count', 30)

        # 中心 ROI 比例，例如 0.8 表示取中心 80% 区域
        self.declare_parameter('roi_ratio', 0.8)

        # 默认使用中心 ROI；如果 use_manual_roi=true，则使用下面的 ROI 参数
        self.declare_parameter('use_manual_roi', False)
        self.declare_parameter('roi_x', 0)
        self.declare_parameter('roi_y', 0)
        self.declare_parameter('roi_w', 640)
        self.declare_parameter('roi_h', 480)

        # 先显示 ROI，按键确认后再开始采集
        self.declare_parameter('confirm_roi', True)

        # 是否显示 OpenCV 窗口
        self.declare_parameter('show_window', True)

        # 计算完成后是否继续下一轮，继续时沿用已确认 ROI
        self.declare_parameter('repeat', False)

        # 是否保存结果 CSV
        self.declare_parameter('save_csv', True)
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/snr')
        )

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.sample_count = max(2, int(self.get_parameter('sample_count').value))
        self.roi_ratio = float(self.get_parameter('roi_ratio').value)
        self.use_manual_roi = bool(self.get_parameter('use_manual_roi').value)
        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)
        self.confirm_roi = bool(self.get_parameter('confirm_roi').value)
        self.show_window = bool(self.get_parameter('show_window').value)
        self.repeat = bool(self.get_parameter('repeat').value)
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_dir = str(self.get_parameter('csv_dir').value)

        self.bridge = CvBridge()
        self.frames = []
        self.done = False
        self.confirmed_roi = None
        self.final_result = None
        self.latest_capture_count = 0
        self.csv_file = None
        self.csv_writer = None
        self.csv_path = ''

        if self.confirm_roi and self.show_window:
            self.measurement_state = 'preview'
        else:
            self.measurement_state = 'capturing'

        if self.save_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            self.csv_path = os.path.join(
                self.csv_dir,
                f'snr_log_{timestamp}.csv'
            )
            self.csv_file = open(self.csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'time_sec',
                'snr_db',
                'snr',
                'signal_mean',
                'noise_mean',
                'frame_roi_mean_std',
                'frame_noise_mean_std',
                'frame_snr_std',
                'frame_snr_db_mean',
                'frame_snr_db_std',
                'frames_used',
                'roi_x',
                'roi_y',
                'roi_w',
                'roi_h',
                'roi_mode',
                'result_source'
            ])

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('SNR evaluation node started.')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(f'Sample count: {self.sample_count}')
        self.get_logger().info(f'ROI ratio: {self.roi_ratio}')
        self.get_logger().info(f'use_manual_roi: {self.use_manual_roi}')
        self.get_logger().info(f'mode: {self.measurement_state}')
        if self.csv_path:
            self.get_logger().info(f'CSV saved to: {self.csv_path}')

        if self.confirm_roi and not self.show_window:
            self.get_logger().warn(
                'confirm_roi=true requires show_window=true; '
                'starting SNR capture without keyboard confirmation.'
            )

    def image_callback(self, msg):
        try:
            gray, display_frame = self.ros_image_to_gray_and_bgr(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return

        x, y, rw, rh, roi_mode = self.get_active_roi(gray)
        roi = gray[y:y + rh, x:x + rw]
        roi_mean = float(np.mean(roi)) if roi.size else float('nan')
        display_result = self.final_result

        if self.measurement_state == 'capturing':
            self.capture_snr_sample(roi)

            self.get_logger().info(
                f'Collected frame {len(self.frames)}/{self.sample_count}'
            )

            if len(self.frames) >= self.sample_count:
                display_result = self.finish_capture(x, y, rw, rh, roi_mode)

        elif self.measurement_state == 'done':
            display_result = self.final_result

        if self.show_window:
            overlay = self.make_overlay(
                display_frame,
                x,
                y,
                rw,
                rh,
                roi_mode,
                roi_mean,
                display_result
            )
            cv2.imshow('SNR Evaluation', overlay)
            key = cv2.waitKey(1)
            self.handle_window_key(key, (x, y, rw, rh, roi_mode))

    def ros_image_to_gray_and_bgr(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        encoding = msg.encoding.lower()
        gray = cv_image_to_gray(cv_image, encoding)
        display_bgr = cv_image_to_display_bgr(cv_image, encoding, gray)
        return gray, display_bgr

    def ros_image_to_gray(self, msg):
        """
        将 ROS2 的 sensor_msgs/Image 转成灰度图。
        """
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        return cv_image_to_gray(cv_image, msg.encoding.lower())

    # ============================================================
    # ROI 确认与采样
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
        """
        提取中心 ROI 区域。
        roi_ratio=0.8 表示取中心 80% 宽度和 80% 高度。
        """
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
            self.get_logger().info('Quit requested from SNR window.')
            rclpy.shutdown()
            return

        confirm_keys = (10, 13, 32, ord('c'), ord('C'), ord('s'), ord('S'))
        if key in confirm_keys:
            if self.measurement_state == 'preview':
                self.confirmed_roi = current_roi
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                self.done = False
                x, y, rw, rh, roi_mode = current_roi
                self.get_logger().info(
                    f'ROI confirmed: mode={roi_mode}, '
                    f'x={x}, y={y}, w={rw}, h={rh}. '
                    f'Start capturing {self.sample_count} frames.'
                )
            elif self.measurement_state == 'done':
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                self.done = False
                self.get_logger().info(
                    f'Restart capturing {self.sample_count} frames '
                    'with confirmed ROI.'
                )
            return

        if key in (ord('r'), ord('R')):
            self.confirmed_roi = None
            self.reset_capture(clear_result=True)
            self.done = False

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

    def capture_snr_sample(self, roi):
        if len(self.frames) >= self.sample_count:
            return

        self.frames.append(roi.astype(np.float32))
        self.latest_capture_count = len(self.frames)

    def finish_capture(self, x, y, rw, rh, roi_mode):
        result = self.compute_snr(self.frames, x, y, rw, rh, roi_mode)
        self.final_result = result
        self.done = True

        if result is None:
            self.get_logger().warn(
                f'SNR evaluation failed after {len(self.frames)} frames.'
            )
        else:
            self.log_snr_result(result)
            self.write_csv_result(result)

        if self.repeat:
            self.frames.clear()
            self.latest_capture_count = 0
            self.measurement_state = 'capturing'
            self.done = False
            self.get_logger().info('Start next SNR evaluation round.')
        else:
            self.measurement_state = 'done'
            self.get_logger().info(
                'SNR evaluation finished. Press C/Space to recapture, '
                'R to choose ROI again, or Ctrl+C to exit.'
            )

        return result

    # ============================================================
    # SNR 计算
    # ============================================================
    def compute_snr(self, frames, x, y, rw, rh, roi_mode):
        """
        使用白板/均匀亮面 ROI 的单帧空间噪声计算 SNR，再对多帧求平均。

        signal_i = 第 i 帧 ROI 内的平均灰度
        noise_i  = 第 i 帧 ROI 内的空间灰度标准差
        SNR_i    = signal_i / noise_i
        SNR      = mean(SNR_i)
        SNR_dB   = 20 * log10(SNR)
        """
        if len(frames) < 2:
            return None

        frame_stack = np.stack(frames, axis=0)
        pixel_count = frame_stack.shape[1] * frame_stack.shape[2]
        spatial_ddof = 1 if pixel_count > 1 else 0

        frame_roi_means = np.mean(frame_stack, axis=(1, 2))
        frame_roi_stds = np.std(frame_stack, axis=(1, 2), ddof=spatial_ddof)

        eps = 1e-6
        frame_snrs = frame_roi_means / (frame_roi_stds + eps)
        frame_snr_dbs = 20.0 * np.log10(frame_snrs + eps)

        signal_mean = float(np.mean(frame_roi_means))
        noise_mean = float(np.mean(frame_roi_stds))
        frame_roi_mean_avg = float(np.mean(frame_roi_means))
        frame_roi_mean_std = float(np.std(frame_roi_means, ddof=1))
        frame_noise_mean_std = float(np.std(frame_roi_stds, ddof=1))
        frame_snr_std = float(np.std(frame_snrs, ddof=1))
        frame_snr_db_mean = float(np.mean(frame_snr_dbs))
        frame_snr_db_std = float(np.std(frame_snr_dbs, ddof=1))

        snr = float(np.mean(frame_snrs))
        snr_db = 20.0 * math.log10(snr + eps)

        return {
            'frames_used': len(frames),
            'roi_x': x,
            'roi_y': y,
            'roi_w': rw,
            'roi_h': rh,
            'roi_mode': roi_mode,
            'signal_mean': signal_mean,
            'noise_mean': noise_mean,
            'frame_roi_mean_avg': frame_roi_mean_avg,
            'frame_roi_mean_std': frame_roi_mean_std,
            'frame_noise_mean_std': frame_noise_mean_std,
            'frame_snr_std': frame_snr_std,
            'frame_snr_db_mean': frame_snr_db_mean,
            'frame_snr_db_std': frame_snr_db_std,
            'snr': snr,
            'snr_db': snr_db,
            'result_source': 'single_frame_spatial_average'
        }

    def log_snr_result(self, result):
        self.get_logger().info('========== SNR Evaluation Result ==========')
        self.get_logger().info(f'Frames used: {result["frames_used"]}')
        self.get_logger().info(
            f'ROI: x={result["roi_x"]}, y={result["roi_y"]}, '
            f'w={result["roi_w"]}, h={result["roi_h"]}, '
            f'mode={result["roi_mode"]}'
        )
        self.get_logger().info(
            f'ROI size: {result["roi_w"]} x {result["roi_h"]}'
        )
        self.get_logger().info(
            f'Signal mean gray: {result["signal_mean"]:.3f}'
        )
        self.get_logger().info(
            f'Noise mean std: {result["noise_mean"]:.3f}'
        )
        self.get_logger().info(
            f'Frame ROI mean avg/std: '
            f'{result["frame_roi_mean_avg"]:.3f} / '
            f'{result["frame_roi_mean_std"]:.3f}'
        )
        self.get_logger().info(
            f'Frame noise std avg/std: '
            f'{result["noise_mean"]:.3f} / '
            f'{result["frame_noise_mean_std"]:.3f}'
        )
        self.get_logger().info(
            f'Frame SNR avg/std: '
            f'{result["snr"]:.3f} / '
            f'{result["frame_snr_std"]:.3f}'
        )
        self.get_logger().info(
            f'Frame SNR(dB) avg/std: '
            f'{result["frame_snr_db_mean"]:.3f} / '
            f'{result["frame_snr_db_std"]:.3f}'
        )
        self.get_logger().info(f'SNR: {result["snr"]:.3f}')
        self.get_logger().info(f'SNR(dB): {result["snr_db"]:.3f} dB')
        self.get_logger().info(f'SNR method: {result["result_source"]}')
        if self.csv_path:
            self.get_logger().info(f'CSV result file: {self.csv_path}')
        self.get_logger().info('==========================================')

    def write_csv_result(self, result):
        if self.csv_writer is None:
            return

        self.csv_writer.writerow([
            time.time(),
            result['snr_db'],
            result['snr'],
            result['signal_mean'],
            result['noise_mean'],
            result['frame_roi_mean_std'],
            result['frame_noise_mean_std'],
            result['frame_snr_std'],
            result['frame_snr_db_mean'],
            result['frame_snr_db_std'],
            result['frames_used'],
            result['roi_x'],
            result['roi_y'],
            result['roi_w'],
            result['roi_h'],
            result['roi_mode'],
            result['result_source']
        ])
        self.csv_file.flush()

    # ============================================================
    # 可视化
    # ============================================================
    def make_overlay(self, frame, x, y, rw, rh, roi_mode, roi_mean, result):
        overlay = frame.copy()
        roi_color = self.get_roi_color(roi_mode)

        cv2.rectangle(
            overlay,
            (x, y),
            (x + rw - 1, y + rh - 1),
            roi_color,
            2
        )

        lines = self.overlay_lines(roi_mode, x, y, rw, rh, roi_mean, result)
        y0 = 36

        for text, color in lines:
            self.put_overlay_text(overlay, text, (20, y0), color)
            y0 += 32

        return overlay

    def overlay_lines(self, roi_mode, x, y, rw, rh, roi_mean, result):
        if self.measurement_state == 'preview':
            status = 'Preview ROI - Enter/Space/C to confirm, R reset, Q quit'
        elif self.measurement_state == 'capturing':
            status = (
                f'Capturing {self.latest_capture_count}/{self.sample_count} '
                '- keep camera/light fixed'
            )
        elif self.measurement_state == 'done':
            status = 'Done - C/Space recapture same ROI, R choose ROI again, Q quit'
        else:
            status = self.measurement_state

        roi_text = (
            f'ROI {roi_mode}: x={x}, y={y}, w={rw}, h={rh}, '
            f'mean={roi_mean:.2f}'
        )

        if result is None:
            result_text = 'SNR -- dB'
            result_color = (255, 255, 255)
        else:
            result_text = (
                f'SNR {result["snr_db"]:.3f} dB, '
                f'signal={result["signal_mean"]:.3f}, '
                f'noise={result["noise_mean"]:.3f}'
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
    node = SnrEvalNode()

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
