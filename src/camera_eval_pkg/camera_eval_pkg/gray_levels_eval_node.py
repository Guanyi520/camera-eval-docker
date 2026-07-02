#!/usr/bin/env python3
import csv
import os
import time
from collections import deque

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32
from cv_bridge import CvBridge


class GrayLevelsEvalNode(Node):
    def __init__(self):
        super().__init__('gray_levels_eval_node')

        # =========================
        # 1. 参数声明
        # =========================
        self.declare_parameter('image_topic', '/image_raw')

        # 横向 20 阶灰阶卡
        self.declare_parameter('num_steps', 20)

        # ROI 参数：默认仍然使用整张图像；如果 use_full_frame_roi=false，
        # 则使用 roi_x, roi_y, roi_w, roi_h。
        self.declare_parameter('use_full_frame_roi', True)
        self.declare_parameter('roi_x', 0)
        self.declare_parameter('roi_y', 0)
        self.declare_parameter('roi_w', 640)
        self.declare_parameter('roi_h', 480)

        # 每个灰阶块内部裁掉边缘比例
        # 例如 0.35 表示每个小块左右、上下都裁掉一部分，只取中间区域
        self.declare_parameter('inner_margin_ratio', 0.35)

        # 是否使用噪声判据
        # false：只判断相邻灰阶均值差是否大于 min_delta_y
        # true ：判断相邻灰阶均值差是否大于 max(min_delta_y, k_sigma * noise)
        self.declare_parameter('use_noise_threshold', False)

        # 可分辨判据
        self.declare_parameter('k_sigma', 2.0)
        self.declare_parameter('min_delta_y', 4.0)

        # 过曝、死黑阈值，针对 8-bit 图像
        self.declare_parameter('sat_threshold', 250)
        self.declare_parameter('dark_threshold', 5)

        # 先预览 ROI，按键确认后再开始采样
        self.declare_parameter('confirm_roi', True)

        # 确认 ROI 后采集多帧并取平均；关闭后恢复连续逐帧计算
        self.declare_parameter('capture_after_confirm', True)

        # 固定相机时采集多少帧用于最终平均
        self.declare_parameter('capture_count', 30)

        # 是否显示 OpenCV 窗口
        self.declare_parameter('show_window', True)

        # 是否保存 CSV
        self.declare_parameter('save_csv', True)

        # CSV 保存目录
        self.declare_parameter(
            'csv_dir',
            os.path.expanduser('~/ros2_ws/results/gray_levels')
        )

        # 平滑窗口长度，只用于 capture_after_confirm=false 的连续模式
        self.declare_parameter('smooth_window', 10)

        # =========================
        # 2. 读取参数
        # =========================
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.num_steps = max(2, int(self.get_parameter('num_steps').value))

        self.use_full_frame_roi = bool(
            self.get_parameter('use_full_frame_roi').value
        )
        self.roi_x = int(self.get_parameter('roi_x').value)
        self.roi_y = int(self.get_parameter('roi_y').value)
        self.roi_w = int(self.get_parameter('roi_w').value)
        self.roi_h = int(self.get_parameter('roi_h').value)

        self.inner_margin_ratio = float(
            self.get_parameter('inner_margin_ratio').value
        )

        self.use_noise_threshold = bool(
            self.get_parameter('use_noise_threshold').value
        )
        self.k_sigma = float(self.get_parameter('k_sigma').value)
        self.min_delta_y = float(self.get_parameter('min_delta_y').value)

        self.sat_threshold = int(self.get_parameter('sat_threshold').value)
        self.dark_threshold = int(self.get_parameter('dark_threshold').value)

        self.confirm_roi = bool(self.get_parameter('confirm_roi').value)
        self.capture_after_confirm = bool(
            self.get_parameter('capture_after_confirm').value
        )
        self.capture_count = max(1, int(self.get_parameter('capture_count').value))

        self.show_window = bool(self.get_parameter('show_window').value)
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_dir = str(self.get_parameter('csv_dir').value)

        self.smooth_window = max(1, int(self.get_parameter('smooth_window').value))

        # =========================
        # 3. ROS 通信
        # =========================
        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.pub_n = self.create_publisher(
            Int32,
            '/gray_levels/n_res',
            10
        )

        self.pub_gpr = self.create_publisher(
            Float32,
            '/gray_levels/gpr',
            10
        )

        self.pub_sat = self.create_publisher(
            Float32,
            '/gray_levels/sat_ratio',
            10
        )

        self.pub_dark = self.create_publisher(
            Float32,
            '/gray_levels/dark_ratio',
            10
        )

        # =========================
        # 4. 平滑缓存和采样状态
        # =========================
        self.n_buffer = deque(maxlen=self.smooth_window)
        self.gpr_buffer = deque(maxlen=self.smooth_window)

        self.confirmed_roi = None
        self.capture_rois = []
        self.latest_capture_count = 0
        self.final_result = None
        self.final_result_source = ''
        self.final_valid_samples = 0

        if self.capture_after_confirm:
            if self.confirm_roi and self.show_window:
                self.measurement_state = 'preview'
            else:
                self.measurement_state = 'capturing'
        else:
            self.measurement_state = 'continuous'

        # =========================
        # 5. CSV 初始化
        # =========================
        self.csv_file = None
        self.csv_writer = None

        if self.save_csv:
            os.makedirs(self.csv_dir, exist_ok=True)

            timestamp = time.strftime('%Y%m%d_%H%M%S')
            csv_path = os.path.join(
                self.csv_dir,
                f'gray_levels_roi_{timestamp}.csv'
            )

            self.csv_file = open(csv_path, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(self.csv_header())

            self.get_logger().info(f'CSV saved to: {csv_path}')

        self.get_logger().info('gray_levels_eval_node started.')
        self.get_logger().info('Mode: ROI, HORIZONTAL GRAY STEPS')
        self.get_logger().info(f'Subscribing image topic: {self.image_topic}')
        self.get_logger().info(
            f'gray level mode = {self.measurement_state}, '
            f'capture_count = {self.capture_count}'
        )
        if self.confirm_roi and not self.show_window:
            self.get_logger().warn(
                'confirm_roi=true requires show_window=true; '
                'starting capture without keyboard confirmation.'
            )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().error(f'cv_bridge convert failed: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        img_h, img_w = gray.shape[:2]

        x, y, rw, rh, roi_mode = self.get_active_roi(gray)
        roi_gray = gray[y:y + rh, x:x + rw]

        live_result = self.compute_gray_levels(
            roi_gray,
            x,
            y,
            img_w,
            img_h
        )
        display_result = live_result

        if self.measurement_state == 'continuous':
            if live_result is not None:
                self.process_continuous_result(live_result, roi_mode)

        elif self.measurement_state == 'capturing':
            if self.confirmed_roi is None:
                self.confirmed_roi = (x, y, rw, rh, roi_mode)
                roi_mode = self.confirmed_roi_mode(roi_mode)
                self.get_logger().info(
                    f'ROI locked: mode={roi_mode}, '
                    f'x={x}, y={y}, w={rw}, h={rh}'
                )

            self.capture_gray_sample(roi_gray)

            if len(self.capture_rois) >= self.capture_count:
                self.finish_capture(x, y, rw, rh, roi_mode, img_w, img_h)
                display_result = self.final_result

        elif self.measurement_state == 'done':
            display_result = self.final_result

        if self.show_window:
            vis = self.make_overlay(
                frame,
                display_result,
                x,
                y,
                rw,
                rh,
                roi_mode
            )
            cv2.imshow('Gray Levels HDR Evaluation', vis)
            key = cv2.waitKey(1)
            self.handle_window_key(key, (x, y, rw, rh, roi_mode))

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
        h, w = gray.shape[:2]

        if self.use_full_frame_roi:
            return 0, 0, w, h, 'full_frame'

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
            self.get_logger().info('Quit requested from gray-level window.')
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
            self.reset_capture(clear_result=True)
            if self.capture_after_confirm and self.confirm_roi:
                self.measurement_state = 'preview'
            elif self.capture_after_confirm:
                self.measurement_state = 'capturing'
            else:
                self.measurement_state = 'continuous'
            self.get_logger().info('ROI/capture reset requested.')

    def reset_capture(self, clear_result):
        self.capture_rois.clear()
        self.latest_capture_count = 0

        if clear_result:
            self.final_result = None
            self.final_result_source = ''
            self.final_valid_samples = 0

    def capture_gray_sample(self, roi_gray):
        if len(self.capture_rois) >= self.capture_count:
            return

        self.capture_rois.append(roi_gray.astype(np.float32))
        self.latest_capture_count = len(self.capture_rois)

    def finish_capture(self, x, y, rw, rh, roi_mode, img_w, img_h):
        if not self.capture_rois:
            return

        frame_stack = np.stack(self.capture_rois, axis=0)
        averaged_roi = np.mean(frame_stack, axis=0)
        result = self.compute_gray_levels(
            averaged_roi,
            x,
            y,
            img_w,
            img_h
        )

        self.final_result = result
        self.final_result_source = 'averaged_roi' if result else 'invalid'
        self.final_valid_samples = len(self.capture_rois)
        self.measurement_state = 'done'

        if result is None:
            self.get_logger().warn(
                f'Gray-level capture finished but result is invalid. '
                f'samples={len(self.capture_rois)}/{self.capture_count}'
            )
            return

        self.publish_result(result, smooth=False)
        self.write_csv_result(
            result,
            roi_mode,
            state='done',
            sample_index=len(self.capture_rois),
            capture_count=self.capture_count,
            valid_samples=len(self.capture_rois),
            result_source=self.final_result_source
        )

        self.get_logger().info(
            f'Gray-level capture result: '
            f'N_res={result["n_res"]}/{self.num_steps}, '
            f'GPR={result["gpr"]:.4f}, '
            f'Sat={result["sat_ratio"]:.6f}, '
            f'Dark={result["dark_ratio"]:.6f}, '
            f'samples={len(self.capture_rois)}/{self.capture_count}'
        )

    # ============================================================
    # 灰阶/HDR 计算
    # ============================================================
    def compute_gray_levels(self, roi_gray, roi_x, roi_y, image_w, image_h):
        if roi_gray is None or roi_gray.size == 0:
            return None

        roi = roi_gray.astype(np.float32)
        rh, rw = roi.shape[:2]

        if rw < self.num_steps or rh < 2:
            return None

        means = []
        stds = []
        step_rects = []

        step_w = rw / float(self.num_steps)

        for i in range(self.num_steps):
            lx1 = int(i * step_w)
            lx2 = int((i + 1) * step_w)
            if i == self.num_steps - 1:
                lx2 = rw

            ly1 = 0
            ly2 = rh

            if lx2 <= lx1:
                lx2 = min(rw, lx1 + 1)

            ilx1, ily1, ilx2, ily2 = self.shrink_rect(
                lx1,
                ly1,
                lx2,
                ly2,
                self.inner_margin_ratio
            )

            patch = roi[ily1:ily2, ilx1:ilx2]

            if patch.size == 0:
                return None

            means.append(float(np.mean(patch)))
            stds.append(float(np.std(patch)))

            step_rects.append((
                roi_x + lx1,
                roi_y + ly1,
                roi_x + lx2,
                roi_y + ly2,
                roi_x + ilx1,
                roi_y + ily1,
                roi_x + ilx2,
                roi_y + ily2
            ))

        means = np.array(means, dtype=np.float32)
        stds = np.array(stds, dtype=np.float32)

        distinguishable_boundaries = []

        for i in range(self.num_steps - 1):
            delta = abs(float(means[i] - means[i + 1]))

            if self.use_noise_threshold:
                noise = float(
                    np.sqrt(stds[i] ** 2 + stds[i + 1] ** 2)
                )
                threshold = max(
                    self.min_delta_y,
                    self.k_sigma * noise
                )
            else:
                threshold = self.min_delta_y

            distinguishable_boundaries.append(delta > threshold)

        n_res = 1 + int(np.sum(distinguishable_boundaries))
        gpr = float(n_res) / float(self.num_steps)

        sat_ratio = float(np.mean(roi >= self.sat_threshold))
        dark_ratio = float(np.mean(roi <= self.dark_threshold))

        return {
            'n_res': n_res,
            'gpr': gpr,
            'sat_ratio': sat_ratio,
            'dark_ratio': dark_ratio,
            'image_w': int(image_w),
            'image_h': int(image_h),
            'roi_x': int(roi_x),
            'roi_y': int(roi_y),
            'roi_w': int(rw),
            'roi_h': int(rh),
            'means': means,
            'stds': stds,
            'boundaries': distinguishable_boundaries,
            'step_rects': step_rects
        }

    def process_continuous_result(self, result, roi_mode):
        self.n_buffer.append(result['n_res'])
        self.gpr_buffer.append(result['gpr'])

        n_res_smooth = int(round(np.mean(self.n_buffer)))
        gpr_smooth = float(np.mean(self.gpr_buffer))

        self.publish_values(
            n_res_smooth,
            gpr_smooth,
            result['sat_ratio'],
            result['dark_ratio']
        )

        self.write_csv_result(
            result,
            roi_mode,
            state='continuous',
            sample_index=1,
            capture_count=1,
            valid_samples=1,
            result_source='single_frame'
        )

    def publish_result(self, result, smooth):
        if smooth:
            self.process_continuous_result(result, 'continuous')
            return

        self.publish_values(
            result['n_res'],
            result['gpr'],
            result['sat_ratio'],
            result['dark_ratio']
        )

    def publish_values(self, n_res, gpr, sat_ratio, dark_ratio):
        self.pub_n.publish(Int32(data=int(n_res)))
        self.pub_gpr.publish(Float32(data=float(gpr)))
        self.pub_sat.publish(Float32(data=float(sat_ratio)))
        self.pub_dark.publish(Float32(data=float(dark_ratio)))

    # ============================================================
    # CSV
    # ============================================================
    def csv_header(self):
        header = [
            'time_sec',
            'n_res',
            'gpr',
            'sat_ratio',
            'dark_ratio',
            'frames_used',
            'roi_x',
            'roi_y',
            'roi_w',
            'roi_h',
            'roi_mode',
            'result_source'
        ]

        return header

    def write_csv_result(
        self,
        result,
        roi_mode,
        state,
        sample_index,
        capture_count,
        valid_samples,
        result_source
    ):
        if self.csv_writer is None or result is None:
            return

        row = [
            time.time(),
            result['n_res'],
            result['gpr'],
            result['sat_ratio'],
            result['dark_ratio'],
            valid_samples,
            result['roi_x'],
            result['roi_y'],
            result['roi_w'],
            result['roi_h'],
            roi_mode,
            result_source
        ]

        self.csv_writer.writerow(row)
        self.csv_file.flush()

    # ============================================================
    # 可视化
    # ============================================================
    def make_overlay(self, frame, result, x, y, rw, rh, roi_mode):
        vis = frame.copy()
        roi_color = self.get_roi_color(roi_mode)

        cv2.rectangle(
            vis,
            (x, y),
            (x + rw - 1, y + rh - 1),
            roi_color,
            2
        )

        if result is not None:
            for i, rect in enumerate(result['step_rects']):
                x1, y1, x2, y2, ix1, iy1, ix2, iy2 = rect

                cv2.rectangle(
                    vis,
                    (x1, y1),
                    (x2, y2),
                    (255, 0, 0),
                    1
                )

                cv2.rectangle(
                    vis,
                    (ix1, iy1),
                    (ix2, iy2),
                    (0, 255, 0),
                    1
                )

                text = f'{i + 1}:{result["means"][i]:.0f}'
                text_y = max(y + 22, y1 + 18)
                self.put_overlay_text(
                    vis,
                    text,
                    (x1 + 2, text_y),
                    (0, 255, 0),
                    scale=0.38,
                    thickness=1
                )

        lines = self.overlay_lines(result, roi_mode, x, y, rw, rh)
        y0 = 36

        for text, color in lines:
            self.put_overlay_text(vis, text, (20, y0), color)
            y0 += 32

        return vis

    def overlay_lines(self, result, roi_mode, x, y, rw, rh):
        if self.measurement_state == 'preview':
            status = 'Preview ROI - Enter/Space/C to confirm, R reset, Q quit'
        elif self.measurement_state == 'capturing':
            status = (
                f'Capturing {self.latest_capture_count}/{self.capture_count} '
                '- keep camera fixed'
            )
        elif self.measurement_state == 'done':
            status = 'Done - C/Space recapture same ROI, R choose ROI again, Q quit'
        else:
            status = 'Continuous gray-level/HDR evaluation'

        if result is None:
            metrics = 'Gray-level result invalid'
            metrics_color = (0, 0, 255)
        else:
            metrics = (
                f'N_res={result["n_res"]}/{self.num_steps}, '
                f'GPR={result["gpr"]:.2f}, '
                f'Sat={result["sat_ratio"]:.3f}, '
                f'Dark={result["dark_ratio"]:.3f}'
            )
            metrics_color = (0, 255, 255)

        roi_text = f'ROI {roi_mode}: x={x}, y={y}, w={rw}, h={rh}'
        source_text = ''

        if self.measurement_state == 'done':
            source_text = (
                f'source={self.final_result_source}, '
                f'samples={self.final_valid_samples}/{self.capture_count}'
            )

        lines = [
            (status, (255, 255, 255)),
            (metrics, metrics_color),
            (roi_text, self.get_roi_color(roi_mode)),
        ]

        if source_text:
            lines.append((source_text, (0, 220, 255)))

        return lines

    def get_roi_color(self, roi_mode):
        if 'confirmed' in roi_mode:
            return (255, 180, 0)
        if 'full_frame' in roi_mode:
            return (0, 255, 255)
        return (255, 0, 0)

    def put_overlay_text(
        self,
        image,
        text,
        origin,
        color,
        scale=0.68,
        thickness=2
    ):
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            thickness + 2,
            cv2.LINE_AA
        )
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            color,
            thickness,
            cv2.LINE_AA
        )

    def shrink_rect(self, x1, y1, x2, y2, margin_ratio):
        """
        对每个灰阶块内部取样，裁掉边缘，避免分界线、边框影响统计。
        """
        w = x2 - x1
        h = y2 - y1

        mx = int(w * margin_ratio)
        my = int(h * margin_ratio)

        ix1 = x1 + mx
        ix2 = x2 - mx
        iy1 = y1 + my
        iy2 = y2 - my

        if ix2 <= ix1:
            ix1, ix2 = x1, x2

        if iy2 <= iy1:
            iy1, iy2 = y1, y2

        return ix1, iy1, ix2, iy2

    def destroy_node(self):
        if self.csv_file is not None:
            self.csv_file.close()

        if self.show_window:
            cv2.destroyAllWindows()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = GrayLevelsEvalNode()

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
