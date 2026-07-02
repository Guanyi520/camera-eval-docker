#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 MTF50 evaluation node.

修改重点：
1. 使用更接近标准 slanted-edge 的“亚像素分箱”方法，而不是简单逐列/逐行平均。
2. 拟合斜边后，用每个像素到斜边的垂直距离生成超采样 ESF。
3. ESF 计算使用原始 ROI，不再使用 GaussianBlur 后的 ROI，避免人为降低 MTF50。
4. 多帧采样时，默认“每帧单独算 MTF50 后取平均”，不再优先对图像 ROI 先平均。
"""

import csv
import os
import time
from collections import deque

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class MTF50EvalNode(Node):
    def __init__(self):
        super().__init__('mtf50_eval_node')

        # =========================
        # 1. 参数声明
        # =========================
        self.declare_parameter('image_topic', '/image_raw')

        # 手动 ROI 参数
        self.declare_parameter('roi_x', 220)
        self.declare_parameter('roi_y', 140)
        self.declare_parameter('roi_w', 200)
        self.declare_parameter('roi_h', 200)

        # 是否启用自动 ROI
        self.declare_parameter('auto_roi', False)

        # 自动 ROI 参数
        self.declare_parameter('auto_roi_min_line_len', 80)
        self.declare_parameter('auto_roi_angle_min_deg', 3.0)
        self.declare_parameter('auto_roi_angle_max_deg', 25.0)
        self.declare_parameter('auto_roi_use_last_if_fail', True)

        # 对比度太低时不计算
        self.declare_parameter('min_contrast', 30.0)

        # MTF 参数
        self.declare_parameter('oversample', 4)          # ESF 超采样倍数，常用 4
        self.declare_parameter('esf_half_width', 32.0)   # 只取斜边两侧多少像素生成 ESF
        self.declare_parameter('min_edge_rows', 20)      # 至少多少行检测到边缘
        self.declare_parameter('use_derivative_correction', True)

        # 是否显示 OpenCV 窗口
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'MTF50 Evaluation')
        self.declare_parameter('interactive_roi', True)

        # 是否保存 CSV
        self.declare_parameter('save_csv', True)
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/mtf50')
        )

        # 连续模式滑动平均窗口长度
        self.declare_parameter('smooth_window', 5)

        # 预览 ROI，按键确认后采样
        self.declare_parameter('confirm_roi', True)

        # 确认 ROI 后采集多帧并取平均；关闭后连续逐帧计算
        self.declare_parameter('capture_after_confirm', True)

        # 固定相机时采集多少帧用于最终平均
        self.declare_parameter('capture_count', 30)

        # 读取参数
        self.image_topic = self.get_parameter('image_topic').value

        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)

        self.auto_roi = bool(self.get_parameter('auto_roi').value)
        self.auto_roi_min_line_len = int(self.get_parameter('auto_roi_min_line_len').value)
        self.auto_roi_angle_min_deg = float(self.get_parameter('auto_roi_angle_min_deg').value)
        self.auto_roi_angle_max_deg = float(self.get_parameter('auto_roi_angle_max_deg').value)
        self.auto_roi_use_last_if_fail = bool(self.get_parameter('auto_roi_use_last_if_fail').value)

        self.min_contrast = float(self.get_parameter('min_contrast').value)
        self.oversample = max(2, int(self.get_parameter('oversample').value))
        self.esf_half_width = max(8.0, float(self.get_parameter('esf_half_width').value))
        self.min_edge_rows = max(5, int(self.get_parameter('min_edge_rows').value))
        self.use_derivative_correction = bool(
            self.get_parameter('use_derivative_correction').value
        )

        self.show_window = bool(self.get_parameter('show_window').value)
        self.window_name = str(self.get_parameter('window_name').value)
        if self.window_name in ('AprilGrid calibration', 'Camera Evaluation'):
            self.window_name = 'MTF50 Evaluation'
        self.interactive_roi = bool(self.get_parameter('interactive_roi').value)
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_dir = str(self.get_parameter('csv_dir').value)
        self.smooth_window = max(1, int(self.get_parameter('smooth_window').value))
        self.confirm_roi = bool(self.get_parameter('confirm_roi').value)
        self.capture_after_confirm = bool(
            self.get_parameter('capture_after_confirm').value
        )
        self.capture_count = max(1, int(self.get_parameter('capture_count').value))

        self.bridge = CvBridge()
        self.mtf_buffer = deque(maxlen=self.smooth_window)

        # 保存上一帧成功检测到的自动 ROI
        self.last_auto_roi = None

        # ROI 确认与采样状态
        self.confirmed_roi = None
        self.capture_mtf50_values = []
        self.capture_contrast_values = []

        self.final_mtf50 = None
        self.final_mtf50_std = float('nan')
        self.final_contrast = float('nan')
        self.final_valid_samples = 0
        self.final_result_source = ''
        self.latest_capture_count = 0

        # OpenCV 窗口鼠标框选 ROI 状态
        self.window_initialized = False
        self.latest_image_shape = None
        self.mouse_dragging = False
        self.mouse_drag_start = None
        self.mouse_drag_end = None
        self.mouse_roi = None

        if self.capture_after_confirm:
            if self.confirm_roi and self.show_window:
                self.measurement_state = 'preview'
            else:
                self.measurement_state = 'capturing'
        else:
            self.measurement_state = 'continuous'

        # =========================
        # 2. ROS 输入输出
        # =========================
        self.sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.mtf_pub = self.create_publisher(Float32, '/mtf50/value', 10)
        self.overlay_pub = self.create_publisher(Image, '/mtf50/overlay_image', 10)

        # =========================
        # 3. CSV 文件
        # =========================
        self.csv_file = None
        self.csv_writer = None

        if self.save_csv:
            log_dir = os.path.expanduser(self.csv_dir)
            os.makedirs(log_dir, exist_ok=True)

            timestamp = time.strftime('%Y%m%d_%H%M%S')
            csv_path = os.path.join(log_dir, f'mtf50_log_{timestamp}.csv')

            self.csv_file = open(csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'time_sec',
                'mtf50_cycles_per_pixel',
                'mtf50_frame_std',
                'contrast',
                'capture_count',
                'valid_samples',
                'roi_x',
                'roi_y',
                'roi_w',
                'roi_h',
                'roi_mode',
                'state',
                'result_source'
            ])

            self.get_logger().info(f'CSV log saved to: {csv_path}')

        self.get_logger().info('MTF50 evaluation node started.')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(f'auto_roi = {self.auto_roi}')
        self.get_logger().info(
            f'MTF50 mode = {self.measurement_state}, '
            f'capture_count = {self.capture_count}, '
            f'oversample = {self.oversample}, '
            f'esf_half_width = {self.esf_half_width}'
        )
        self.get_logger().info(
            f'window_name = {self.window_name}, '
            f'interactive_roi = {self.interactive_roi}'
        )

        if self.confirm_roi and not self.show_window:
            self.get_logger().warn(
                'confirm_roi=true requires show_window=true; '
                'starting capture without keyboard confirmation.'
            )

    # ============================================================
    # ROS 回调
    # ============================================================
    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion failed: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.latest_image_shape = gray.shape[:2]

        x, y, rw, rh, roi_mode, line_abs = self.get_active_roi(gray)
        roi = gray[y:y + rh, x:x + rw]

        mtf50, contrast = self.compute_mtf50_slanted_edge(roi)

        mtf50_display = float('nan')

        if self.measurement_state == 'continuous':
            mtf50_display = self.process_continuous_result(
                mtf50, contrast, x, y, rw, rh, roi_mode
            )

        elif self.measurement_state == 'capturing':
            if self.confirmed_roi is None:
                self.confirmed_roi = (x, y, rw, rh, roi_mode, line_abs)
                roi_mode = self.confirmed_roi_mode(roi_mode)
                self.get_logger().info(
                    f'ROI locked: mode={roi_mode}, x={x}, y={y}, w={rw}, h={rh}'
                )

            self.capture_mtf50_sample(mtf50, contrast)
            mtf50_display = mtf50 if mtf50 is not None else float('nan')

            if self.latest_capture_count >= self.capture_count:
                self.finish_capture(x, y, rw, rh, roi_mode)
                mtf50_display = self.final_mtf50 if self.final_mtf50 is not None else float('nan')

        elif self.measurement_state == 'done':
            mtf50_display = self.final_mtf50 if self.final_mtf50 is not None else float('nan')

        overlay = self.make_overlay(
            frame, x, y, rw, rh, roi_mode, line_abs, mtf50, contrast, mtf50_display
        )

        try:
            overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            overlay_msg.header = msg.header
            self.overlay_pub.publish(overlay_msg)
        except Exception as e:
            self.get_logger().warn(f'overlay image publish failed: {e}')

        if self.show_window:
            self.ensure_window()
            cv2.imshow(self.window_name, overlay)
            key = cv2.waitKey(1)
            self.handle_window_key(key, (x, y, rw, rh, roi_mode, line_abs))

    # ============================================================
    # ROI 选择
    # ============================================================
    def get_active_roi(self, gray):
        if self.confirmed_roi is None:
            return self.select_roi(gray)

        x, y, rw, rh, roi_mode, line_abs = self.confirmed_roi
        h, w = gray.shape[:2]

        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        rw = max(10, min(int(rw), w - x))
        rh = max(10, min(int(rh), h - y))

        return x, y, rw, rh, self.confirmed_roi_mode(roi_mode), line_abs

    def confirmed_roi_mode(self, roi_mode):
        if roi_mode.startswith('confirmed_'):
            return roi_mode
        return f'confirmed_{roi_mode}'

    def select_roi(self, gray):
        interactive_roi = self.get_interactive_roi(gray)
        if interactive_roi is not None:
            x, y, rw, rh, roi_mode = interactive_roi
            return x, y, rw, rh, roi_mode, None

        if self.auto_roi:
            result = self.find_auto_roi(gray)

            if result is not None:
                x, y, rw, rh, line_abs = result
                self.last_auto_roi = result
                return x, y, rw, rh, 'auto', line_abs

            if self.auto_roi_use_last_if_fail and self.last_auto_roi is not None:
                x, y, rw, rh, line_abs = self.last_auto_roi
                return x, y, rw, rh, 'last_auto', line_abs

            x, y, rw, rh = self.get_manual_roi(gray)
            return x, y, rw, rh, 'fallback_manual', None

        x, y, rw, rh = self.get_manual_roi(gray)
        return x, y, rw, rh, 'manual', None

    def get_manual_roi(self, gray):
        h, w = gray.shape[:2]

        x = max(0, min(self.roi_x, w - 1))
        y = max(0, min(self.roi_y, h - 1))
        rw = max(10, min(self.roi_w, w - x))
        rh = max(10, min(self.roi_h, h - y))

        return x, y, rw, rh

    def get_interactive_roi(self, gray):
        if not self.interactive_roi_active():
            return None

        if self.mouse_dragging and self.mouse_drag_start and self.mouse_drag_end:
            roi = self.roi_from_points(
                self.mouse_drag_start,
                self.mouse_drag_end,
                gray.shape[:2],
                require_min_size=False
            )
            if roi is not None:
                x, y, rw, rh = roi
                return x, y, rw, rh, 'drawing'

        if self.mouse_roi is None:
            return None

        x, y, rw, rh = self.clip_roi(self.mouse_roi, gray.shape[:2])
        self.mouse_roi = (x, y, rw, rh)
        return x, y, rw, rh, 'mouse'

    def clip_point(self, x, y):
        if self.latest_image_shape is None:
            return int(x), int(y)

        h, w = self.latest_image_shape
        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        return x, y

    def clip_roi(self, roi, image_shape):
        h, w = image_shape[:2]
        x, y, rw, rh = roi

        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        rw = max(10, min(int(rw), w - x))
        rh = max(10, min(int(rh), h - y))

        return x, y, rw, rh

    def roi_from_points(self, start, end, image_shape, require_min_size=True):
        x1, y1 = start
        x2, y2 = end

        x1, y1 = self.clip_point_to_shape(x1, y1, image_shape)
        x2, y2 = self.clip_point_to_shape(x2, y2, image_shape)

        x = min(x1, x2)
        y = min(y1, y2)
        rw = abs(x2 - x1) + 1
        rh = abs(y2 - y1) + 1

        if require_min_size and (rw < 20 or rh < 20):
            return None

        return self.clip_roi((x, y, rw, rh), image_shape)

    def clip_point_to_shape(self, x, y, image_shape):
        h, w = image_shape[:2]
        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        return x, y

    def clip_roi_from_center(self, cx, cy, rw, rh, img_w, img_h):
        rw = max(10, min(int(rw), img_w))
        rh = max(10, min(int(rh), img_h))

        x = int(round(cx - rw / 2.0))
        y = int(round(cy - rh / 2.0))

        x = max(0, min(x, img_w - rw))
        y = max(0, min(y, img_h - rh))

        return x, y, rw, rh

    def find_auto_roi(self, gray):
        """
        自动检测黑白斜边，并以斜边中心生成 ROI。
        """
        img_h, img_w = gray.shape[:2]

        roi_w = min(self.roi_w, img_w)
        roi_h = min(self.roi_h, img_h)

        blur = cv2.GaussianBlur(gray, (5, 5), 0)

        med = np.median(blur)
        lower = int(max(0, 0.66 * med))
        upper = int(min(255, 1.33 * med))
        if upper <= lower + 5:
            lower, upper = 50, 150

        edges = cv2.Canny(blur, lower, upper)

        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180.0,
            threshold=50,
            minLineLength=self.auto_roi_min_line_len,
            maxLineGap=20
        )

        if lines is None:
            return None

        img_cx = img_w / 2.0
        img_cy = img_h / 2.0

        best = None
        best_score = -1e18

        for item in lines:
            x1, y1, x2, y2 = item[0]
            dx = x2 - x1
            dy = y2 - y1

            length = float(np.hypot(dx, dy))
            if length < self.auto_roi_min_line_len:
                continue

            angle = float(np.degrees(np.arctan2(dy, dx)))
            horizontal_slant = min(abs(angle), abs(abs(angle) - 180.0))
            vertical_slant = abs(abs(angle) - 90.0)
            slant = min(horizontal_slant, vertical_slant)

            if slant < self.auto_roi_angle_min_deg:
                continue
            if slant > self.auto_roi_angle_max_deg:
                continue

            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

            rx, ry, rw, rh = self.clip_roi_from_center(
                cx, cy, roi_w, roi_h, img_w, img_h
            )

            roi = gray[ry:ry + rh, rx:rx + rw]
            if roi.size == 0:
                continue

            p5 = np.percentile(roi, 5)
            p95 = np.percentile(roi, 95)
            contrast = float(p95 - p5)

            if contrast < self.min_contrast:
                continue

            center_dist = float(np.hypot(cx - img_cx, cy - img_cy))

            preferred_slant = 8.0
            score = (
                contrast
                + 0.03 * length
                - 0.05 * center_dist
                - 1.0 * abs(slant - preferred_slant)
            )

            if score > best_score:
                best_score = score
                best = (
                    rx,
                    ry,
                    rw,
                    rh,
                    (int(x1), int(y1), int(x2), int(y2))
                )

        return best

    # ============================================================
    # MTF50 计算：改进版 slanted-edge
    # ============================================================
    def compute_mtf50_slanted_edge(self, roi_gray):
        """
        输入：
            roi_gray: ROI 灰度图，要求 ROI 中包含一条干净的黑白斜边

        输出：
            mtf50: cycles/pixel
            contrast: ROI 内 p95-p5 灰度对比度

        算法：
            1. 判断 ROI 对比度；
            2. 自动判断边缘方向，必要时转置；
            3. 只用模糊图做边缘检测和直线拟合；
            4. 用原始 ROI 按“像素到斜边的垂直距离”做超采样 ESF；
            5. ESF 求导得到 LSF；
            6. FFT 得到 MTF；
            7. 插值得到 MTF50。
        """
        roi = roi_gray.astype(np.float32)

        p5 = np.percentile(roi, 5)
        p95 = np.percentile(roi, 95)
        contrast = float(p95 - p5)

        if contrast < self.min_contrast:
            return None, contrast

        roi_oriented = self.orient_roi_for_vertical_edge(roi)
        mtf50 = self.compute_mtf50_for_vertical_edge(roi_oriented)

        # 保险：如果失败，转置后再试一次
        if mtf50 is None:
            roi_try = np.ascontiguousarray(roi_oriented.T)
            mtf50 = self.compute_mtf50_for_vertical_edge(roi_try)

        return mtf50, contrast

    def orient_roi_for_vertical_edge(self, roi):
        """
        判断 ROI 中主边缘方向。
        如果边缘更接近水平，则转置成“接近竖直边缘”再处理。
        """
        roi_blur = cv2.GaussianBlur(roi, (3, 3), 0)

        grad_x = cv2.Sobel(roi_blur, cv2.CV_32F, 1, 0, ksize=3)
        grad_y = cv2.Sobel(roi_blur, cv2.CV_32F, 0, 1, ksize=3)
        mag = np.sqrt(grad_x ** 2 + grad_y ** 2)

        if np.max(mag) < 1e-6:
            return roi

        edge_mask = mag > np.percentile(mag, 90)
        ys, xs = np.nonzero(edge_mask)

        if len(xs) < 20:
            return roi

        coords = np.column_stack([xs, ys]).astype(np.float32)

        try:
            coords_mean = np.mean(coords, axis=0)
            coords_centered = coords - coords_mean
            cov = np.cov(coords_centered, rowvar=False)

            eigvals, eigvecs = np.linalg.eigh(cov)
            v = eigvecs[:, np.argmax(eigvals)]

            angle = float(np.degrees(np.arctan2(v[1], v[0])))

            horizontal_slant = min(abs(angle), abs(abs(angle) - 180.0))
            vertical_slant = abs(abs(angle) - 90.0)

            # 主边缘更接近水平，则转置
            if horizontal_slant < vertical_slant:
                return np.ascontiguousarray(roi.T)

        except Exception:
            return roi

        return roi

    def fit_vertical_edge_line(self, roi):
        """
        对接近竖直的斜边拟合 x = a*y + b。

        注意：
        - 只用模糊图和 Sobel 梯度找边缘位置；
        - 后续 ESF 仍使用原始 ROI。
        """
        h, w = roi.shape[:2]

        if h < 20 or w < 20:
            return None

        roi_blur = cv2.GaussianBlur(roi, (3, 3), 0)
        grad_x = cv2.Sobel(roi_blur, cv2.CV_32F, 1, 0, ksize=3)
        abs_gx = np.abs(grad_x)

        ys = []
        xs = []

        # 每一行用梯度重心估计边缘横坐标
        for y in range(h):
            row_g = abs_gx[y, :]
            max_g = float(np.max(row_g))

            if max_g < 1e-6:
                continue

            # 只用强梯度区域做重心，抑制噪声
            mask = row_g > 0.3 * max_g
            if np.count_nonzero(mask) < 2:
                continue

            x_idx = np.arange(w, dtype=np.float32)
            weights = row_g * mask.astype(np.float32)
            weight_sum = float(np.sum(weights))

            if weight_sum < 1e-6:
                continue

            edge_x = float(np.sum(x_idx * weights) / weight_sum)

            if 1 <= edge_x <= w - 2:
                ys.append(float(y))
                xs.append(edge_x)

        if len(xs) < self.min_edge_rows:
            return None

        ys = np.array(ys, dtype=np.float32)
        xs = np.array(xs, dtype=np.float32)

        try:
            a, b = np.polyfit(ys, xs, 1)
        except Exception:
            return None

        a = float(a)
        b = float(b)

        # 斜边不能完全垂直，否则亚像素采样效果差；但这里不直接拒绝，只给一个基本范围
        slant_deg = float(np.degrees(np.arctan(abs(a))))
        if slant_deg < 0.5 or slant_deg > 45.0:
            return None

        return a, b, slant_deg

    def compute_mtf50_for_vertical_edge(self, roi):
        """
        对接近竖直的斜边计算 MTF50。
        """
        roi = roi.astype(np.float32)
        h, w = roi.shape[:2]

        line = self.fit_vertical_edge_line(roi)
        if line is None:
            return None

        a, b, _ = line

        # 生成每个像素到边缘直线 x = a*y + b 的有符号垂直距离
        yy, xx = np.indices((h, w), dtype=np.float32)
        dist = (xx - (a * yy + b)) / np.sqrt(1.0 + a * a)

        values = roi

        # 只取边缘两侧一定范围，避免远离边缘的区域主导 ESF
        half_width = min(self.esf_half_width, max(8.0, (w - 4) / 2.0))
        valid = np.abs(dist) <= half_width

        d = dist[valid].ravel()
        v = values[valid].ravel()

        if len(d) < 100:
            return None

        bin_width = 1.0 / float(self.oversample)
        num_bins = int(np.floor(2.0 * half_width / bin_width)) + 1

        bin_index = np.floor((d + half_width) / bin_width).astype(np.int32)
        ok = (bin_index >= 0) & (bin_index < num_bins)

        if np.count_nonzero(ok) < 100:
            return None

        bin_index = bin_index[ok]
        v = v[ok]

        sums = np.bincount(bin_index, weights=v, minlength=num_bins).astype(np.float64)
        counts = np.bincount(bin_index, minlength=num_bins).astype(np.float64)

        valid_bins = counts > 0
        if np.count_nonzero(valid_bins) < 20:
            return None

        esf = np.empty(num_bins, dtype=np.float64)
        esf[:] = np.nan
        esf[valid_bins] = sums[valid_bins] / counts[valid_bins]

        # 插值补齐空 bin
        x_bins = np.arange(num_bins, dtype=np.float64)
        esf = np.interp(x_bins, x_bins[valid_bins], esf[valid_bins])

        # 让 ESF 从暗到亮；方向不影响 MTF，但这样便于调试
        if esf[0] > esf[-1]:
            esf = esf[::-1]

        # 去除直流偏置并归一化到 0~1
        low = np.percentile(esf, 5)
        high = np.percentile(esf, 95)
        if high - low < 1e-6:
            return None

        esf = (esf - low) / (high - low)
        esf = np.clip(esf, 0.0, 1.0)

        # 可选：非常轻微平滑 ESF，减少噪声；不要用强滤波
        if len(esf) >= 5:
            kernel = np.array([1, 2, 3, 2, 1], dtype=np.float64)
            kernel /= np.sum(kernel)
            esf = np.convolve(esf, kernel, mode='same')

        # LSF = ESF 导数
        lsf = np.gradient(esf, bin_width)

        # 去除 LSF 两端不稳定部分
        trim = max(2 * self.oversample, 4)
        if len(lsf) > 2 * trim + 20:
            lsf = lsf[trim:-trim]

        if len(lsf) < 20:
            return None

        # 加窗减少频谱旁瓣
        window = np.hamming(len(lsf))
        lsf_windowed = lsf * window

        mtf = np.abs(np.fft.rfft(lsf_windowed))
        if len(mtf) < 3 or mtf[0] < 1e-9:
            return None

        mtf = mtf / mtf[0]
        freqs = np.fft.rfftfreq(len(lsf), d=bin_width)

        # 简单导数修正：差分求导会带来 sinc 响应
        if self.use_derivative_correction:
            correction = np.ones_like(freqs)
            nonzero = freqs > 1e-12
            # np.sinc(x) = sin(pi*x)/(pi*x)
            correction[nonzero] = 1.0 / np.sinc(freqs[nonzero] * bin_width)
            correction = np.clip(correction, 1.0, 10.0)
            mtf = mtf * correction
            mtf = mtf / mtf[0]

        # 只考虑图像采样 Nyquist 以内：0~0.5 cycles/pixel
        valid_freq = freqs <= 0.5
        freqs = freqs[valid_freq]
        mtf = mtf[valid_freq]

        if len(freqs) < 3:
            return None

        # 为避免噪声造成局部上升，只找从低频开始第一次跌破 0.5 的点
        below = np.where(mtf <= 0.5)[0]

        if len(below) == 0:
            # 说明在 Nyquist 内还没有跌到 0.5，MTF50 高于 0.5 cy/pix。
            # 实际上已经超过可可靠测量范围，这里返回 0.5 作为上限。
            return 0.5

        idx = int(below[0])

        if idx == 0:
            return float(freqs[0])

        f1, f2 = freqs[idx - 1], freqs[idx]
        m1, m2 = mtf[idx - 1], mtf[idx]

        if abs(m2 - m1) < 1e-12:
            mtf50 = f2
        else:
            mtf50 = f1 + (0.5 - m1) * (f2 - f1) / (m2 - m1)

        if not np.isfinite(mtf50):
            return None

        return float(mtf50)

    # ============================================================
    # 连续模式 / 采样模式
    # ============================================================
    def process_continuous_result(self, mtf50, contrast, x, y, rw, rh, roi_mode):
        mtf50_smooth = float('nan')

        if mtf50 is None or not np.isfinite(mtf50):
            return mtf50_smooth

        self.mtf_buffer.append(float(mtf50))
        mtf50_smooth = float(np.mean(self.mtf_buffer))
        self.publish_mtf50_value(mtf50_smooth)

        self.write_csv_result(
            mtf50=mtf50_smooth,
            mtf50_std=0.0,
            contrast=contrast,
            x=x,
            y=y,
            rw=rw,
            rh=rh,
            roi_mode=roi_mode,
            state='continuous',
            capture_count=1,
            valid_samples=1,
            result_source='single_frame_slanted_edge'
        )

        return mtf50_smooth

    def capture_mtf50_sample(self, mtf50, contrast):
        if self.latest_capture_count >= self.capture_count:
            return

        self.latest_capture_count += 1

        if np.isfinite(contrast):
            self.capture_contrast_values.append(float(contrast))

        if mtf50 is not None and np.isfinite(mtf50):
            self.capture_mtf50_values.append(float(mtf50))

        self.get_logger().info(
            f'Collected frame {self.latest_capture_count}/{self.capture_count}'
        )

    def finish_capture(self, x, y, rw, rh, roi_mode):
        valid_mtf = np.array(self.capture_mtf50_values, dtype=np.float32)

        if len(valid_mtf) > 0:
            final_mtf50 = float(np.mean(valid_mtf))
            if len(valid_mtf) > 1:
                mtf50_std = float(np.std(valid_mtf, ddof=1))
            else:
                mtf50_std = 0.0
            result_source = 'frame_mean_slanted_edge'
        else:
            final_mtf50 = None
            mtf50_std = float('nan')
            result_source = 'invalid'

        if self.capture_contrast_values:
            contrast_mean = float(np.mean(self.capture_contrast_values))
        else:
            contrast_mean = float('nan')

        self.final_mtf50 = final_mtf50
        self.final_mtf50_std = mtf50_std
        self.final_contrast = contrast_mean
        self.final_valid_samples = int(len(valid_mtf))
        self.final_result_source = result_source
        self.measurement_state = 'done'

        if final_mtf50 is not None:
            self.publish_mtf50_value(final_mtf50)

        self.write_csv_result(
            mtf50=final_mtf50,
            mtf50_std=mtf50_std,
            contrast=contrast_mean,
            x=x,
            y=y,
            rw=rw,
            rh=rh,
            roi_mode=roi_mode,
            state='done',
            capture_count=self.capture_count,
            valid_samples=len(valid_mtf),
            result_source=result_source
        )

        if final_mtf50 is None:
            self.get_logger().warn(
                f'MTF50 capture finished but no valid result. '
                f'valid_samples={len(valid_mtf)}/{self.capture_count}'
            )
        else:
            self.get_logger().info(
                f'MTF50 capture result: mean={final_mtf50:.6f} cyc/pix, '
                f'std={mtf50_std:.6f}, '
                f'valid_samples={len(valid_mtf)}/{self.capture_count}'
            )

    # ============================================================
    # 显示与按键
    # ============================================================
    def ensure_window(self):
        if self.window_initialized:
            return

        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        if self.interactive_roi:
            cv2.setMouseCallback(self.window_name, self.handle_mouse_event)
        self.window_initialized = True

    def interactive_roi_active(self):
        if not self.interactive_roi or not self.show_window:
            return False
        if self.confirmed_roi is not None:
            return False
        return self.measurement_state in ('preview', 'continuous')

    def handle_mouse_event(self, event, x, y, _flags, _param):
        if event == cv2.EVENT_RBUTTONDOWN:
            if self.mouse_roi is not None or self.mouse_dragging:
                self.clear_interactive_roi()
                self.reset_capture(clear_result=True)
                self.mtf_buffer.clear()
                self.get_logger().info('Mouse ROI cleared.')
            return

        if not self.interactive_roi_active():
            return
        if self.latest_image_shape is None:
            return

        x, y = self.clip_point(x, y)

        if event == cv2.EVENT_LBUTTONDOWN:
            self.mouse_dragging = True
            self.mouse_drag_start = (x, y)
            self.mouse_drag_end = (x, y)
            return

        if event == cv2.EVENT_MOUSEMOVE and self.mouse_dragging:
            self.mouse_drag_end = (x, y)
            return

        if event != cv2.EVENT_LBUTTONUP or not self.mouse_dragging:
            return

        self.mouse_drag_end = (x, y)
        roi = self.roi_from_points(
            self.mouse_drag_start,
            self.mouse_drag_end,
            self.latest_image_shape,
            require_min_size=True
        )
        self.mouse_dragging = False
        self.mouse_drag_start = None
        self.mouse_drag_end = None

        if roi is None:
            self.get_logger().warn('Mouse ROI is too small; drag a larger area.')
            return

        self.set_mouse_roi(roi)

    def set_mouse_roi(self, roi):
        x, y, rw, rh = self.clip_roi(roi, self.latest_image_shape)
        self.mouse_roi = (x, y, rw, rh)
        self.mtf_buffer.clear()
        self.reset_capture(clear_result=True)
        self.get_logger().info(
            f'Mouse ROI selected: x={x}, y={y}, w={rw}, h={rh}. '
            'Press Enter/Space/C to start capture.'
        )

    def clear_interactive_roi(self):
        self.mouse_dragging = False
        self.mouse_drag_start = None
        self.mouse_drag_end = None
        self.mouse_roi = None

    def commit_current_roi(self, current_roi):
        x, y, rw, rh, roi_mode, line_abs = current_roi

        if roi_mode == 'drawing':
            roi_mode = 'mouse'
            self.mouse_roi = (x, y, rw, rh)

        self.mouse_dragging = False
        self.mouse_drag_start = None
        self.mouse_drag_end = None

        return x, y, rw, rh, roi_mode, line_abs

    def handle_window_key(self, key, current_roi):
        if key < 0:
            return

        key = key & 0xFF

        if key in (27, ord('q'), ord('Q')):
            self.get_logger().info('Quit requested from MTF50 window.')
            rclpy.shutdown()
            return

        confirm_keys = (10, 13, 32, ord('c'), ord('C'), ord('s'), ord('S'))
        if key in confirm_keys:
            if self.measurement_state == 'preview':
                current_roi = self.commit_current_roi(current_roi)
                self.confirmed_roi = current_roi
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                x, y, rw, rh, roi_mode, _ = current_roi
                self.get_logger().info(
                    f'ROI confirmed: mode={roi_mode}, '
                    f'x={x}, y={y}, w={rw}, h={rh}. '
                    f'Start capturing {self.capture_count} frames.'
                )
            elif self.measurement_state == 'done':
                self.reset_capture(clear_result=True)
                self.measurement_state = 'capturing'
                self.get_logger().info(
                    f'Restart capturing {self.capture_count} frames '
                    'with confirmed ROI.'
                )
            return

        if key in (ord('r'), ord('R')):
            self.confirmed_roi = None
            self.clear_interactive_roi()
            self.reset_capture(clear_result=True)
            self.mtf_buffer.clear()

            if self.capture_after_confirm and self.confirm_roi:
                self.measurement_state = 'preview'
            elif self.capture_after_confirm:
                self.measurement_state = 'capturing'
            else:
                self.measurement_state = 'continuous'

            self.get_logger().info('ROI/capture reset requested.')

    def reset_capture(self, clear_result):
        self.capture_mtf50_values.clear()
        self.capture_contrast_values.clear()
        self.latest_capture_count = 0

        if clear_result:
            self.final_mtf50 = None
            self.final_mtf50_std = float('nan')
            self.final_contrast = float('nan')
            self.final_valid_samples = 0
            self.final_result_source = ''

    def make_overlay(
        self,
        frame,
        x,
        y,
        rw,
        rh,
        roi_mode,
        line_abs,
        mtf50,
        contrast,
        mtf50_display
    ):
        overlay = frame.copy()
        roi_color = self.get_roi_color(roi_mode)

        cv2.rectangle(overlay, (x, y), (x + rw, y + rh), roi_color, 2)

        if line_abs is not None:
            x1, y1, x2, y2 = line_abs
            cv2.line(overlay, (x1, y1), (x2, y2), (0, 0, 255), 2)

        lines = self.overlay_lines(
            mtf50, contrast, mtf50_display, roi_mode, x, y, rw, rh
        )

        y0 = 36
        for text, color in lines:
            self.put_overlay_text(overlay, text, (20, y0), color)
            y0 += 32

        return overlay

    def overlay_lines(
        self,
        mtf50,
        contrast,
        mtf50_display,
        roi_mode,
        x,
        y,
        rw,
        rh
    ):
        if self.measurement_state == 'preview':
            if self.interactive_roi and self.show_window:
                status = 'Drag ROI - Enter/Space/C confirm, R reset, Q quit'
            else:
                status = 'Preview ROI - Enter/Space/C to confirm, R reset, Q quit'
            if mtf50 is None:
                result = f'Live MTF50 invalid, contrast={contrast:.1f}'
                color = (0, 0, 255)
            else:
                result = f'Live MTF50 {mtf50:.4f} cyc/pix, contrast={contrast:.1f}'
                color = (0, 255, 0)

        elif self.measurement_state == 'capturing':
            status = (
                f'Capturing {self.latest_capture_count}/{self.capture_count} '
                '- keep camera fixed'
            )
            if mtf50 is None:
                result = f'Current frame invalid, contrast={contrast:.1f}'
                color = (0, 0, 255)
            else:
                result = f'Current MTF50 {mtf50:.4f} cyc/pix, contrast={contrast:.1f}'
                color = (0, 255, 0)

        elif self.measurement_state == 'done':
            status = 'Done - C/Space recapture same ROI, R choose ROI again, Q quit'
            if self.final_mtf50 is None:
                result = (
                    f'Final MTF50 invalid, '
                    f'valid={self.final_valid_samples}/{self.capture_count}'
                )
                color = (0, 0, 255)
            else:
                result = (
                    f'Final mean {self.final_mtf50:.4f} cyc/pix, '
                    f'std={self.final_mtf50_std:.4f}, '
                    f'valid={self.final_valid_samples}/{self.capture_count}'
                )
                color = (0, 255, 0)

        else:
            if self.interactive_roi and self.show_window:
                status = 'Continuous MTF50 - drag ROI to change, Q quit'
            else:
                status = 'Continuous MTF50'
            if mtf50 is None:
                result = f'MTF50 invalid, contrast={contrast:.1f}'
                color = (0, 0, 255)
            else:
                result = (
                    f'MTF50 {mtf50_display:.4f} cyc/pix, '
                    f'contrast={contrast:.1f}'
                )
                color = (0, 255, 0)

        roi_text = f'ROI {roi_mode}: x={x}, y={y}, w={rw}, h={rh}'
        extra = ''

        if self.measurement_state == 'done' and self.final_mtf50 is not None:
            extra = f'source={self.final_result_source}'

        lines = [
            (status, (255, 255, 255)),
            (result, color),
            (roi_text, self.get_roi_color(roi_mode)),
        ]

        if extra:
            lines.append((extra, (0, 220, 255)))

        return lines

    def get_roi_color(self, roi_mode):
        if 'auto' in roi_mode and 'fallback' not in roi_mode:
            return (0, 255, 0)
        if 'fallback' in roi_mode:
            return (0, 200, 255)
        if 'confirmed' in roi_mode:
            return (255, 180, 0)
        return (255, 0, 0)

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

    # ============================================================
    # 发布 / CSV
    # ============================================================
    def publish_mtf50_value(self, mtf50_value):
        if mtf50_value is None or not np.isfinite(mtf50_value):
            return

        msg_out = Float32()
        msg_out.data = float(mtf50_value)
        self.mtf_pub.publish(msg_out)

    def write_csv_result(
        self,
        mtf50,
        mtf50_std,
        contrast,
        x,
        y,
        rw,
        rh,
        roi_mode,
        state,
        capture_count,
        valid_samples,
        result_source
    ):
        if self.csv_writer is None:
            return

        self.csv_writer.writerow([
            self.get_clock().now().nanoseconds * 1e-9,
            self.float_or_nan(mtf50),
            self.float_or_nan(mtf50_std),
            self.float_or_nan(contrast),
            capture_count,
            valid_samples,
            x,
            y,
            rw,
            rh,
            roi_mode,
            state,
            result_source
        ])
        self.csv_file.flush()

    def float_or_nan(self, value):
        if value is None:
            return float('nan')
        try:
            return float(value)
        except (TypeError, ValueError):
            return float('nan')

    def destroy_node(self):
        if self.csv_file is not None:
            self.csv_file.close()

        if self.show_window:
            cv2.destroyAllWindows()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MTF50EvalNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
