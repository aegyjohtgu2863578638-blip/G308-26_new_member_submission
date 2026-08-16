#!/usr/bin/env python3
"""
数学题识别管线节点：摄像头取流 → 屏幕定位 → 预处理 → OCR 识别 → 解析计算 → ROS2 发布。

双定时器架构：
    - 快速定时器 (30fps)：摄像头取流 + 屏幕定位 + 预览窗口更新，流畅不卡顿
    - 慢速定时器 (0.5s)：OCR 识别 + 解析计算 + ROS2 发布，避免 OCR 阻塞预览

发布话题：
    /calculation_result (CalculationResult) — 识别到的原始表达式和计算结果

运行方式：
    ros2 run math_quiz recognizer_node.py
    或通过 launch 文件启动
"""

import re
import threading

import cv2
import numpy as np
import pytesseract
import rclpy
from rclpy.node import Node
from math_quiz.msg import CalculationResult  # 自定义消息类型


class RecognizerNode(Node):
    """数学题识别管线节点。

    从摄像头实时取流，定位手机/显示器屏幕区域，
    OCR 识别数学表达式，计算结果并发布到 ROS2 话题。

    ROS2 参数（可通过 launch 文件配置）：
        camera_device              — 摄像头设备编号（默认 0）
        camera_width               — 采集分辨率宽度（默认 1280）
        camera_height              — 采集分辨率高度（默认 720）
        capture_interval           — OCR 识别间隔，单位秒（默认 0.5）
        ocr_confidence_threshold   — OCR 结果最低置信度（默认 0.3）
        best_of_window             — 累积多少次取置信度最高的发布（默认 10）
        show_preview               — 是否显示调试预览窗口（默认 true）
    """

    def __init__(self):
        """初始化识别节点：打开摄像头、创建发布者、加载配置参数。"""
        super().__init__('recognizer_node')

        # ---- 声明并读取 ROS2 参数 ----
        self.declare_parameter('camera_device', 0)
        self.declare_parameter('camera_width', 1280)
        self.declare_parameter('camera_height', 720)
        self.declare_parameter('capture_interval', 0.5)
        self.declare_parameter('ocr_confidence_threshold', 0.3)
        self.declare_parameter('best_of_window', 10)
        self.declare_parameter('show_preview', True)

        camera_device = self.get_parameter('camera_device').value
        camera_width = self.get_parameter('camera_width').value
        camera_height = self.get_parameter('camera_height').value
        self.capture_interval = self.get_parameter('capture_interval').value
        self.ocr_threshold = self.get_parameter('ocr_confidence_threshold').value
        self.best_of_window = self.get_parameter('best_of_window').value
        self.show_preview = self.get_parameter('show_preview').value

        # ---- 创建发布者 ----
        self.result_publisher = self.create_publisher(
            CalculationResult, '/calculation_result', 10
        )

        # ---- 打开摄像头 ----
        self.get_logger().info(f'正在打开摄像头 /dev/video{camera_device} ...')
        self.cap = cv2.VideoCapture(camera_device)
        if not self.cap.isOpened():
            self.get_logger().error(f'无法打开摄像头 /dev/video{camera_device}！')
            raise RuntimeError(f'Camera device {camera_device} not available')

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera_width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera_height)
        actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        self.get_logger().info(f'摄像头已就绪，分辨率: {actual_w}x{actual_h}')

        # ---- 共享状态（快速定时器写入，慢速定时器读取） ----
        self._lock = threading.Lock()
        self._latest_frame = None       # 最新原始帧
        self._latest_vis = None         # 带定位框标注的画面
        self._latest_roi = None         # 矫正后的 ROI 图像
        self._latest_processed = None   # 预处理后的二值图像

        # ---- 快速定时器：30fps 取流 + 定位 + 预览 ----
        self.fast_timer = self.create_timer(1.0 / 30.0, self._fast_loop)

        # ---- 慢速定时器：OCR + 计算 + 发布 ----
        self.ocr_timer = self.create_timer(self.capture_interval, self._ocr_loop)

        # ---- 预览窗口 ----
        self.preview_name = 'Camera Preview (Q=关闭预览)'
        if self.show_preview:
            cv2.namedWindow(self.preview_name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.preview_name, 960, 540)

        # ---- 置信度最优选择：累积多次 OCR 结果，取置信度最高的发布 ----
        self._result_buffer = []       # [(expression, result_str, confidence), ...]
        self.last_published_result = None

        self.get_logger().info(
            f'Recognizer Node 已启动（预览 30fps / OCR 间隔 {self.capture_interval:.1f}s / '
            f'取最优 {self.best_of_window} 次）')

    # ================================================================
    # 快速循环：取流 + 屏幕定位 + 预览（30fps，不阻塞）
    # ================================================================

    def _fast_loop(self):
        """快速定时器回调（30fps）：取流 → 定位 → 预处理 → 更新预览。

        与 OCR 管线分离，OCR 不阻塞预览刷新。
        """
        # 取流
        frame = self._capture()
        if frame is None:
            return

        # 屏幕定位
        warped, vis = self._locate(frame)
        roi = warped if warped is not None else frame

        # 快速预处理（轻量，仅为预览）
        processed = self._preprocess(roi)

        # 更新共享状态
        with self._lock:
            self._latest_frame = frame
            self._latest_vis = vis
            self._latest_roi = roi
            self._latest_processed = processed

        # 更新预览窗口
        self._draw_preview(frame, vis, roi, processed)

    def _capture(self):
        """读取一帧（快，<1ms）。"""
        if self.cap is None or not self.cap.isOpened():
            return None
        ret, frame = self.cap.read()
        return frame if ret else None

    def _locate(self, frame):
        """屏幕定位 + 透视矫正（快，~5ms）。"""
        h, w = frame.shape[:2]
        vis = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 50, 150)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        screen_contour = None
        if contours:
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            for cnt in contours:
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.02 * peri, True)
                if len(approx) == 4 and cv2.isContourConvex(approx):
                    if cv2.contourArea(approx) > (w * h * 0.03):
                        screen_contour = approx
                        break

            if screen_contour is None:
                largest = max(contours, key=cv2.contourArea)
                rect = cv2.minAreaRect(largest)
                box = cv2.boxPoints(rect)
                box = np.intp(box)
                if cv2.contourArea(box) > (w * h * 0.03):
                    screen_contour = box

        if screen_contour is not None:
            cv2.drawContours(vis, [screen_contour], -1, (0, 255, 0), 2)
            pts = screen_contour.reshape(4, 2).astype(np.float32)
            ordered = self._order_pts(pts)
            (tl, tr, br, bl) = ordered
            mw = max(int(np.linalg.norm(tr - tl)), int(np.linalg.norm(br - bl)))
            mh = max(int(np.linalg.norm(bl - tl)), int(np.linalg.norm(br - tr)))
            dst = np.array([[0,0],[mw-1,0],[mw-1,mh-1],[0,mh-1]], dtype=np.float32)
            M = cv2.getPerspectiveTransform(ordered, dst)
            warped = cv2.warpPerspective(frame, M, (mw, mh))
            return warped, vis

        return None, vis

    @staticmethod
    def _order_pts(pts):
        y_sorted = pts[np.argsort(pts[:, 1])]
        top, bottom = y_sorted[:2], y_sorted[2:]
        top = top[np.argsort(top[:, 0])]
        bottom = bottom[np.argsort(bottom[:, 0])[::-1]]
        return np.array([top[0], top[1], bottom[0], bottom[1]], dtype=np.float32)

    def _preprocess(self, image):
        """图像预处理：CLAHE + Otsu 二值化 + 连通域降噪。

        关键设计：
            - 手机屏幕光照均匀，用 Otsu 比自适应阈值效果更好
            - 不做膨胀（dilate），避免相邻字符粘连
            - 连通域分析剔除小噪点，防止被 OCR 误读为字符（如 1）
            - 不做锐化，避免引入边缘伪影

        Tesseract 最佳输入：白底 (#FFF) + 黑字 (#000) + 足够分辨率
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # 高斯模糊去噪（轻微，保留文字边缘）
        blurred = cv2.GaussianBlur(gray, (3, 3), 0)

        # CLAHE 增强对比度
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(blurred)

        # 放大到宽度至少 1200px（Tesseract 需要足够分辨率）
        h, w = enhanced.shape
        if w < 1200:
            scale = 1200.0 / w
            enhanced = cv2.resize(enhanced, None, fx=scale, fy=scale,
                                  interpolation=cv2.INTER_CUBIC)

        # Otsu 二值化（手机屏幕光照均匀，Otsu 比自适应阈值更干净）
        _, binary = cv2.threshold(enhanced, 0, 255,
                                  cv2.THRESH_BINARY + cv2.THRESH_OTSU)

        # 确保白底黑字（Tesseract 要求）
        black_ratio = np.count_nonzero(binary == 0) / binary.size
        if black_ratio > 0.5:
            binary = cv2.bitwise_not(binary)

        # 连通域降噪：剔除面积小于阈值的小噪点
        # 这些噪点可能来自屏幕边框、灰尘或传感器噪声，会被 OCR 误读为字符
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
            cv2.bitwise_not(binary), connectivity=8)
        min_area = 30  # 最小连通域面积（像素），小于此值的视为噪点
        mask = np.zeros_like(binary)
        for i in range(1, num_labels):
            if stats[i, cv2.CC_STAT_AREA] >= min_area:
                mask[labels == i] = 255
        denoised = cv2.bitwise_not(mask)

        # 中值滤波去噪
        denoised = cv2.medianBlur(denoised, 3)

        # 白色边框（帮助 Tesseract 确定文字边界）
        border = 30
        denoised = cv2.copyMakeBorder(denoised, border, border, border, border,
                                       cv2.BORDER_CONSTANT, value=255)

        return denoised

    # ================================================================
    # 预览窗口绘制
    # ================================================================

    def _draw_preview(self, raw, vis, roi, processed):
        """绘制预览窗口（快，~2ms）。"""
        if not self.show_preview:
            return
        try:
            h, w = raw.shape[:2]
            dw = 640
            scale = dw / w
            disp_raw = cv2.resize(vis, (dw, int(h * scale)))
            ph = disp_raw.shape[0]
            rw = 320
            panel = np.ones((ph, rw, 3), dtype=np.uint8) * 50

            if roi is not None:
                rh2 = ph // 2 - 15
                s = cv2.resize(roi, (rw - 10, rh2))
                panel[5:5+rh2, 5:5+rw-10] = s
                cv2.putText(panel, 'ROI', (10, rh2 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

            if processed is not None:
                rh2 = ph // 2 - 15
                py = ph // 2 + 10
                pb = cv2.cvtColor(processed, cv2.COLOR_GRAY2BGR)
                s = cv2.resize(pb, (rw - 10, rh2))
                panel[py:py+rh2, 5:5+rw-10] = s
                cv2.putText(panel, 'Binary', (10, py + rh2 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

            preview = np.hstack([disp_raw, panel])
            cv2.imshow(self.preview_name, preview)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == ord('Q'):
                self.get_logger().info('用户按 Q 关闭预览')
                cv2.destroyWindow(self.preview_name)
                self.show_preview = False
        except Exception:
            pass

    # ================================================================
    # OCR 管线（慢速循环，由 ROS2 定时器触发）
    # ================================================================

    def _ocr_loop(self):
        """OCR 定时器回调：读取最新预处理图像 → OCR → 计算 → 累积 → 取最优发布。

        累积 best_of_window 次有效识别结果，选取置信度最高的表达式发布。
        如果检测到表达式变化（设备 A 更换了题目），立即清空缓冲区重新累积。
        """
        # 从共享状态读取最新数据
        with self._lock:
            processed = self._latest_processed

        if processed is None:
            return

        # OCR 识别
        raw_text, confidence = self._ocr(processed)
        if not raw_text:
            return

        # 后处理
        cleaned = self._postprocess(raw_text)
        if not cleaned:
            return

        # 正则校验
        if not re.match(r'^\d+[+\-×÷]\d+([+\-×÷]\d+)*$', cleaned):
            return

        # 置信度过滤
        if confidence < self.ocr_threshold:
            self.get_logger().info(
                f'置信度过低 ({confidence:.0%}<{self.ocr_threshold:.0%}): {cleaned}')
            return

        # 计算
        result_str = self.calculate(cleaned)
        if result_str is None:
            self.get_logger().warn(f'计算失败: {cleaned}')
            return

        # ---- 检查表达式是否变化（设备 A 换了新题目） ----
        if self._result_buffer:
            buf_exprs = {e for e, _, _ in self._result_buffer}
            if cleaned not in buf_exprs and len(buf_exprs) >= 2:
                # 出现了新表达式，发布缓冲区中的最优结果，然后清空
                self._publish_best()
                self._result_buffer = []

        # ---- 加入缓冲区 ----
        self._result_buffer.append((cleaned, result_str, confidence))
        self.get_logger().info(
            f'收集 [{len(self._result_buffer)}/{self.best_of_window}]: '
            f'{cleaned} = {result_str} ({confidence:.0%})')

        # ---- 缓冲区满，取最优发布 ----
        if len(self._result_buffer) >= self.best_of_window:
            self._publish_best()
            self._result_buffer = []

    def _publish_best(self):
        """从缓冲区选取置信度最高的结果发布。"""
        if not self._result_buffer:
            return

        best_expr, best_result, best_conf = max(
            self._result_buffer, key=lambda x: x[2])

        # 去重：和上次发布结果相同则跳过
        if best_expr == self.last_published_result:
            self.get_logger().info(
                f'与上次相同，跳过: {best_expr} = {best_result}')
            return

        msg = CalculationResult()
        msg.expression = best_expr
        msg.result = best_result
        msg.confidence = float(best_conf)
        self.result_publisher.publish(msg)
        self.last_published_result = best_expr

        # 统计信息
        all_confs = [c for _, _, c in self._result_buffer]
        self.get_logger().info(
            f'发布最优: {best_expr} = {best_result} '
            f'(置信度: {best_conf:.0%}, '
            f'采样 {len(self._result_buffer)} 次, '
            f'平均 {sum(all_confs)/len(all_confs):.0%})')

    def _ocr(self, image):
        """Tesseract OCR 识别。

        使用 image_to_string 提取文本（对无空格数学表达式比 image_to_data 更准确），
        再用 image_to_data 获取逐词置信度。

        --psm 7: 单行文本（数学表达式无空格，适合单行识别）
        --oem 3: LSTM + Legacy 混合引擎
        """
        whitelist = '0123456789+-xX*/:÷'
        config = f'--psm 7 --oem 3 -c tessedit_char_whitelist={whitelist}'
        try:
            # image_to_string：直接提取全部文字，不会错误拆分
            raw = pytesseract.image_to_string(image, config=config)
            raw = raw.replace('\n', '').replace(' ', '').strip()
            if not raw:
                return '', 0.0

            # image_to_data：获取逐词置信度
            data = pytesseract.image_to_data(
                image, config=config, output_type=pytesseract.Output.DICT)
            confs = [int(data['conf'][i]) for i, t in enumerate(data['text'])
                     if t.strip() and int(data['conf'][i]) > 0]
            conf = (sum(confs) / len(confs) / 100.0) if confs else 0.3

            self.get_logger().info(f'OCR: "{raw}" ({conf:.0%})')
            return raw, conf

        except Exception as e:
            self.get_logger().error(f'OCR 异常: {e}')
            return '', 0.0

    def _postprocess(self, text):
        """后处理纠错。"""
        if not text:
            return ''
        text = re.sub(r'\s+', '', text)
        corrections = {'x': '×', 'X': '×', '*': '×',
                       ':': '÷', '/': '÷',
                       '—': '-', '_': '-', '=': ''}
        return ''.join(corrections.get(ch, ch) for ch in text)

    # ================================================================
    # 表达式计算
    # ================================================================

    @staticmethod
    def calculate(expr_str):
        """安全计算数学表达式（两遍扫描，不用 eval）。"""
        tokens = re.findall(r'\d+|[+\-×÷]', expr_str)
        if not tokens or len(tokens) % 2 == 0:
            return None
        for i, tok in enumerate(tokens):
            if i % 2 == 0:
                if not tok.isdigit():
                    return None
            elif tok not in ('+', '-', '×', '÷'):
                return None
        nums, ops = [], []
        for i, tok in enumerate(tokens):
            (nums if i % 2 == 0 else ops).append(int(tok) if i % 2 == 0 else tok)
        i = 0
        while i < len(ops):
            if ops[i] == '×':
                nums[i] *= nums[i + 1]
                nums.pop(i + 1); ops.pop(i)
            elif ops[i] == '÷':
                if nums[i + 1] == 0:
                    return None
                nums[i] /= nums[i + 1]
                nums.pop(i + 1); ops.pop(i)
            else:
                i += 1
        result = float(nums[0])
        for i, op in enumerate(ops):
            result += float(nums[i + 1]) if op == '+' else -float(nums[i + 1])
        return str(int(result)) if result == int(result) else f'{result:.4f}'.rstrip('0').rstrip('.')

    # ================================================================
    # 清理
    # ================================================================

    def destroy_node(self):
        """销毁节点：释放摄像头、关闭预览窗口。"""
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        cv2.destroyAllWindows()
        self.get_logger().info('摄像头已释放，预览窗口已关闭')
        super().destroy_node()


def main(args=None):
    """主函数：初始化 ROS2，创建识别管线节点，进入事件循环。"""
    rclpy.init(args=args)
    node = RecognizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
