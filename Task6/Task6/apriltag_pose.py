#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AprilTag 视觉基准定位系统（Tag36h11）

功能（对应任务要求）:
  1. 从摄像头实时检测 AprilTag（Tag36h11 家族，pupil_apriltags 库）
  2. 输出每个 Tag 的 ID、中心像素坐标 (x, y)
  3. 估计 Tag 相对相机的三维位姿（平移 t 和旋转 R，需要相机内参）
  4. 在图像上绘制 Tag 边框、ID 标签和坐标轴（X 红 / Y 绿 / Z 蓝）

用法:
  python3 apriltag_pose.py                        # 默认: 摄像头0, 标签边长 18.6cm (平板实测)
  python3 apriltag_pose.py --tag-size 0.07        # 打印页标签 (7cm); 其他尺寸同理传实测值
  python3 apriltag_pose.py --calib calib.json     # 使用标定内参（calibrate.py 生成）
  python3 apriltag_pose.py --camera 1 --width 640 --height 480

按键:
  q / ESC  退出
  s        保存当前帧为 snapshot_*.png

坐标约定:
  - 像素坐标: 图像左上角为原点, x 向右, y 向下
  - 相机坐标系: 原点在光心, x 向右, y 向下, z 沿光轴指向前方（单位: 米）
  - 标签坐标系: 原点在标签中心, x 向右, y 向下, z 垂直标签平面指向相机
  - 旋转 R 满足  p_cam = R * p_tag + t, 同时以欧拉角 RPY（度）打印
"""

import argparse
import json
import math
import time

import pupil_apriltags as apriltag
import cv2
import numpy as np


# ---------------------------------------------------------------------------
# 相机内参
# ---------------------------------------------------------------------------

def default_intrinsics(w, h, hfov_deg=70.0):
    """未标定时用默认内参: 假设水平视场角 hfov_deg、像素为正方形、主点在图像中心。

    返回 (fx, fy, cx, cy)。
    注意: 这只是近似值, 位姿的绝对尺度会有误差; 精确位姿请用 calibrate.py 标定。
    """
    fx = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return fx, fx, w / 2.0, h / 2.0


def load_intrinsics(path):
    """从 calibrate.py 生成的 JSON 读取内参, 返回 (fx, fy, cx, cy, dist); 文件不存在返回 None。

    dist 为畸变系数向量 (可能为 None, 表示无畸变)。
    """
    if path is None:
        return None
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    dist = d.get("dist")
    if dist is not None:
        dist = np.asarray(dist, dtype=np.float64).reshape(-1, 1)
    return (float(d["fx"]), float(d["fy"]), float(d["cx"]), float(d["cy"]), dist)


# ---------------------------------------------------------------------------
# 旋转矩阵 -> 欧拉角
# ---------------------------------------------------------------------------

def rotation_to_euler_deg(R):
    """把 3x3 旋转矩阵分解为绕 X/Y/Z 轴的欧拉角 (roll, pitch, yaw), 单位: 度。

    采用通用的小角度分解（相机视觉里常用的约定）:
      rx = atan2(R[2,1], R[2,2]), ry = asin(-R[2,0]), rz = atan2(R[1,0], R[0,0])
    """
    rx = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    ry = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
    rz = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return rx, ry, rz


# ---------------------------------------------------------------------------
# 可视化
# ---------------------------------------------------------------------------

def draw_detection(img, det, tag_size, K, dist=None):
    """在图像上绘制一个检测结果: 边框 + 中心点 + ID 标签 + 坐标轴 + 位姿文本。

    参数:
      img       BGR 图像 (原地绘制)
      det       pupil_apriltags 的 Detection 对象
      tag_size  标签物理边长 (米), 坐标轴长度与之相同
      K         3x3 相机内参矩阵
      dist      畸变系数 (None 表示无畸变)
    """
    # --- 1. 标签边框（绿色四边形）---
    corners = det.corners.astype(np.int32)
    cv2.polylines(img, [corners], True, (0, 255, 0), 2)

    # --- 2. 中心像素坐标（黄色圆点）---
    cx, cy = det.center
    cv2.circle(img, (int(cx), int(cy)), 4, (0, 255, 255), -1)

    # --- 3. ID 标签（放在最上方的角点处）---
    top_idx = int(np.argmin(corners[:, 1]))          # y 最小的角点
    label_pos = (int(corners[top_idx, 0]), int(corners[top_idx, 1]) - 10)
    cv2.putText(img, f"ID {det.tag_id}", label_pos,
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

    # --- 4. 坐标轴: 用位姿把标签坐标系的三条轴投影回图像 ---
    # 轴端点（标签坐标系, 单位米）: 原点 + X/Y 在标签平面内, Z 垂直平面指向相机
    axis_len = tag_size
    axis_pts = np.float32([
        [0, 0, 0],
        [axis_len, 0, 0],          # X 轴: 标签平面内向右 (红色)
        [0, axis_len, 0],          # Y 轴: 标签平面内向下 (绿色)
        [0, 0, axis_len],          # Z 轴: 垂直标签指向相机 (蓝色)
    ])
    rvec, _ = cv2.Rodrigues(det.pose_R)
    tvec = det.pose_t.reshape(3)
    img_pts, _ = cv2.projectPoints(axis_pts, rvec, tvec, K,
                                   np.zeros(5, np.float64) if dist is None else dist)
    origin = tuple(img_pts[0].ravel().astype(int))
    cv2.line(img, origin, tuple(img_pts[1].ravel().astype(int)), (0, 0, 255), 3)   # X 红
    cv2.line(img, origin, tuple(img_pts[2].ravel().astype(int)), (0, 255, 0), 3)   # Y 绿
    cv2.line(img, origin, tuple(img_pts[3].ravel().astype(int)), (255, 0, 0), 3)   # Z 蓝

    # --- 5. 位姿文本（相机坐标系下的平移, 米; RPY 欧拉角, 度）---
    t = det.pose_t.ravel()
    rx, ry, rz = rotation_to_euler_deg(det.pose_R)
    info1 = f"t=({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) m"
    info2 = f"RPY=({rx:.1f}, {ry:.1f}, {rz:.1f}) deg"
    txt_pos = (int(cx) + 12, int(cy) - 10)
    cv2.putText(img, info1, txt_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
    cv2.putText(img, info2, (txt_pos[0], txt_pos[1] + 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)


# ---------------------------------------------------------------------------
# 主循环
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="AprilTag 实时检测与位姿估计 (Tag36h11)")
    parser.add_argument("--camera", type=int, default=0, help="摄像头编号 (默认 0)")
    parser.add_argument("--width", type=int, default=1280, help="期望画面宽度 (默认 1280)")
    parser.add_argument("--height", type=int, default=720, help="期望画面高度 (默认 720)")
    parser.add_argument("--tag-size", type=float, default=0.186,
                        help="标签物理边长, 单位米 (默认 0.186 = 平板实测 18.6 cm; "
                             "打印页标签请用 --tag-size 0.07)")
    parser.add_argument("--family", type=str, default="tag36h11", help="AprilTag 家族")
    parser.add_argument("--calib", type=str, default=None,
                        help="标定文件 calib.json (缺省时使用默认内参)")
    args = parser.parse_args()

    # --- 打开摄像头 ---
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"[错误] 无法打开摄像头 {args.camera}, 换 --camera 试试 (例如 --camera 1)")
        return
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    ok, frame = cap.read()
    if not ok:
        print("[错误] 摄像头取不到画面")
        return
    h, w = frame.shape[:2]

    # --- 相机内参: 优先标定文件, 否则默认近似内参 ---
    intrinsics = load_intrinsics(args.calib)
    if intrinsics is None:
        intrinsics = default_intrinsics(w, h) + (None,)     # 无畸变
        print(f"[提示] 未提供标定文件, 使用默认近似内参 (水平视场角按 70° 估计)")
    fx, fy, cx, cy, dist = intrinsics
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)

    print(f"摄像头: /dev/video{args.camera}  分辨率: {w}x{h}")
    print(f"标签家族: {args.family}  标签边长: {args.tag_size} m")
    print(f"相机内参: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}"
          f"{' (标定)' if intrinsics is not None and args.calib else ' (默认近似)'}")
    print("按键: q/ESC 退出 | s 保存当前帧")
    print("-" * 78)

    detector = apriltag.Detector(families=args.family)

    last_no_tag_time = 0.0       # 控制 "无标签" 提示的打印频率
    fps_t = time.monotonic()
    fps_frames = 0
    fps = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detections = detector.detect(gray, estimate_tag_pose=True,
                                     camera_params=(fx, fy, cx, cy),
                                     tag_size=args.tag_size)

        # --- 输出每个 Tag 的信息 (任务要求 2) ---
        for det in detections:
            t = det.pose_t.ravel()
            rx, ry, rz = rotation_to_euler_deg(det.pose_R)
            print(f"[ID {det.tag_id:2d}] center=({det.center[0]:7.1f}, {det.center[1]:7.1f}) px"
                  f" | t=({t[0]: .3f}, {t[1]: .3f}, {t[2]: .3f}) m"
                  f" | RPY=({rx:6.1f}, {ry:6.1f}, {rz:6.1f}) deg")

            draw_detection(frame, det, args.tag_size, K, dist)

        if not detections:
            now = time.monotonic()
            if now - last_no_tag_time > 1.0:      # 每秒最多提示一次
                print("[无检测] 未发现 AprilTag, 请确保标签完整出现在画面中且光照充足")
                last_no_tag_time = now
            cv2.putText(frame, "No AprilTag detected", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # --- FPS ---
        fps_frames += 1
        if time.monotonic() - fps_t >= 1.0:
            fps = fps_frames / (time.monotonic() - fps_t)
            fps_frames = 0
            fps_t = time.monotonic()
        cv2.putText(frame, f"FPS {fps:.1f}  |  {len(detections)} tag(s)", (20, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("AprilTag Pose (q: quit, s: save)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord("s"):
            name = time.strftime("snapshot_%Y%m%d_%H%M%S.png")
            cv2.imwrite(name, frame)
            print(f"[已保存] {name}")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
