#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线自测: 不需要摄像头, 用内置的 tag36h11 标签图案 (tag_data.py) 验证程序检测输出的数学正确性。

场景 1 (正对): 把 8x8 黑框标签最近邻放大到
  160x160, 放在 320x320 白色画布中央 —— 等价于"相机正对一个 5cm 标签"拍摄的画面。
  真值: 中心=(160,160) px, 深度 d = fx * tag_size / 160 px = 300 * 0.05 / 160 = 0.09375 m,
        R ≈ 单位阵, t ≈ [0, 0, d]

场景 2 (旋转): 用已知位姿 (绕 Y 轴旋转 30°, 平移 t=[0.02, -0.01, 0.15]) 的单应矩阵把
  标签纹理投影到 640x640 画布上, 检验检测器恢复出的位姿是否与真值一致。

场景 3 (多标签): 两个不同 ID 的标签 (ID 1 正对 + ID 2 倾斜 25°) 同时出现在同一画面,
  检验多标签同时检测与位姿输出。

检查项（全部通过才算 PASS）:
  - 每张图恰好检出 1 个 Tag, 且 ID 与文件名一致
  - 中心像素坐标与真值误差 < 2 px
  - 场景 1: RPY 欧拉角绝对值 < 1°, t 的 x/y 分量 < 5 mm, z 分量在预期深度 ±25% 内
  - 场景 2: 恢复的旋转与真值夹角 < 2°, 平移误差 < 1 cm
  - 场景 3: 检出 2 个标签且 ID 正确, 各自位姿与真值误差同上

运行: python3 self_test.py
"""

import math
import os
import sys

import pupil_apriltags as apriltag
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from apriltag_pose import draw_detection, rotation_to_euler_deg
from tag_data import TAGS

# --- 场景 1 参数（由构造保证的真值）---
TAG_SIZE = 0.05        # 假设标签物理边长 5 cm
FX = FY = 300.0        # 合成相机内参
CX = CY = 160.0
CANVAS = 320           # 画布尺寸
TAG_PX = 160           # 放大后标签像素尺寸
EXPECTED_D = FX * TAG_SIZE / TAG_PX   # 预期深度 0.09375 m

K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], dtype=np.float64)


def load_tag_texture(tag_id):
    """返回 8x8 黑框标签图案 (0=黑, 255=白), 数据内嵌在 tag_data.py。"""
    return TAGS[tag_id]


def make_frontal_frame(tag_id):
    """场景 1: 标签放大到 160x160, 居中放在 320x320 白色画布上。"""
    tag = cv2.resize(load_tag_texture(tag_id), (TAG_PX, TAG_PX),
                     interpolation=cv2.INTER_NEAREST)
    canvas = np.full((CANVAS, CANVAS), 255, np.uint8)
    off = (CANVAS - TAG_PX) // 2
    canvas[off:off + TAG_PX, off:off + TAG_PX] = tag
    return canvas


def make_rotated_frame(tag_id, R_true, t_true):
    """场景 2: 用单应矩阵 H = K [r1 r2 t] 把标签纹理投影到 640x640 画布上。

    标签世界坐标 (x, y, 0), x,y ∈ [-0.025, 0.025], 对应纹理 32x32 像素。
    """
    size = 640
    K2 = np.array([[300, 0, 320], [0, 300, 320], [0, 0, 1]], dtype=np.float64)
    s = TAG_SIZE / 32.0                      # 纹理像素 -> 米
    H = K2 @ np.column_stack([R_true[:, 0], R_true[:, 1], t_true])
    # 纹理坐标 (0,0) 在左上角, 先平移使标签中心对应世界原点:
    # 世界坐标 = s * 纹理坐标 - tag_size/2
    T_tex = np.array([[s, 0, -TAG_SIZE / 2],
                      [0, s, -TAG_SIZE / 2],
                      [0, 0, 1.0]])
    H_tex = H @ T_tex                        # 纹理像素 -> 画布像素
    tex = cv2.resize(load_tag_texture(tag_id), (32, 32),
                     interpolation=cv2.INTER_NEAREST)
    warped = cv2.warpPerspective(tex, H_tex, (size, size), borderValue=255)
    return warped, K2


def draw_tag_warped(canvas, tag_id, R, t, K):
    """用单应矩阵把标签纹理画到 canvas 上 (黑色标签覆盖白色背景), 用于多标签合成。"""
    s = TAG_SIZE / 32.0                      # 纹理像素 -> 米
    H = K @ np.column_stack([R[:, 0], R[:, 1], t])
    T_tex = np.array([[s, 0, -TAG_SIZE / 2],
                      [0, s, -TAG_SIZE / 2],
                      [0, 0, 1.0]])
    H_tex = H @ T_tex                        # 纹理像素 -> 画布像素
    tex = cv2.resize(load_tag_texture(tag_id), (32, 32),
                     interpolation=cv2.INTER_NEAREST)
    warped = cv2.warpPerspective(tex, H_tex, (canvas.shape[1], canvas.shape[0]),
                                 borderValue=255)
    np.minimum(canvas, warped, out=canvas)


def run_checks(name, checks):
    ok = all(v for _, v in checks)
    print(f"[{name}] {'PASS' if ok else 'FAIL'}")
    for desc, passed in checks:
        print(f"    {'✓' if passed else '✗'} {desc}")
    return ok


def main():
    detector = apriltag.Detector(families="tag36h11")
    all_pass = True

    # ---------------- 场景 1: 标签正对相机 (验证 ID / 中心坐标 / 深度) ----------------
    print(f"场景 1 真值: 中心=(160,160) px, 深度 d={EXPECTED_D:.4f} m, RPY≈(0,0,0)\n")
    for tag_id in range(4):
        frame = make_frontal_frame(tag_id)
        dets = detector.detect(frame, estimate_tag_pose=True,
                               camera_params=(FX, FY, CX, CY), tag_size=TAG_SIZE)

        checks = [("检测数量 == 1", len(dets) == 1)]
        if not checks[-1][1]:
            print(f"    实际检出 {len(dets)} 个标签")
            all_pass &= run_checks(f"场景1 ID{tag_id}", checks)
            continue
        det = dets[0]

        checks.append(("ID 正确", det.tag_id == tag_id))
        cx, cy = det.center
        checks.append((f"中心 x≈160 (±1 px, 实际 {cx:.2f})", abs(cx - 160) < 1))
        checks.append((f"中心 y≈160 (±1 px, 实际 {cy:.2f})", abs(cy - 160) < 1))
        rx, ry, rz = rotation_to_euler_deg(det.pose_R)
        checks.append((f"|RPY| < 1° (实际 {rx:.2f}, {ry:.2f}, {rz:.2f})",
                       max(abs(rx), abs(ry), abs(rz)) < 1.0))
        t = det.pose_t.ravel()
        checks.append((f"|t_x|,|t_y| < 5 mm (实际 {t[0]:.4f}, {t[1]:.4f})",
                       abs(t[0]) < 0.005 and abs(t[1]) < 0.005))
        checks.append((f"t_z ≈ {EXPECTED_D:.4f} ±25% (实际 {t[2]:.4f})",
                       0.75 * EXPECTED_D < t[2] < 1.25 * EXPECTED_D))
        all_pass &= run_checks(f"场景1 ID{tag_id}", checks)

        # 保存一张带标注的结果图, 直观检查边框/ID/坐标轴绘制
        vis = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        draw_detection(vis, det, TAG_SIZE, K)
        cv2.imwrite(f"results/offline_frontal_id{tag_id}.png", vis)

    # ---------------- 场景 2: 标签绕 Y 轴旋转 30° (验证旋转输出) ----------------
    print(f"\n场景 2 真值: RPY≈(0, 30, 0)°, t=[0.02, -0.01, 0.15] m\n")
    R_true, _ = cv2.Rodrigues(np.array([0, math.radians(30), 0], np.float64))
    t_true = np.array([0.02, -0.01, 0.15])

    frame, K2 = make_rotated_frame(0, R_true, t_true)
    dets = detector.detect(frame, estimate_tag_pose=True,
                           camera_params=(300, 300, 320, 320), tag_size=TAG_SIZE)

    checks = [("检测数量 == 1", len(dets) == 1)]
    if checks[-1][1]:
        det = dets[0]
        checks.append(("ID 正确 (应为 0)", det.tag_id == 0))

        # 中心像素坐标真值: K @ t / t_z
        expected_center = K2 @ t_true / t_true[2]
        cx, cy = det.center
        checks.append((f"中心≈({expected_center[0]:.1f}, {expected_center[1]:.1f})"
                       f" (±2 px, 实际 {cx:.2f}, {cy:.2f})",
                       abs(cx - expected_center[0]) < 2 and abs(cy - expected_center[1]) < 2))

        # 旋转真值比较: 恢复的 R 与真值 R 的夹角
        R_rec = det.pose_R
        dR = R_rec @ R_true.T
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
        rx, ry, rz = rotation_to_euler_deg(R_rec)
        checks.append((f"旋转误差 < 2° (实际 {angle:.2f}°, "
                       f"恢复 RPY=({rx:.1f}, {ry:.1f}, {rz:.1f}))", angle < 2.0))

        # 平移真值比较
        t = det.pose_t.ravel()
        checks.append((f"平移误差 < 1 cm (实际 t=({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}))",
                       np.linalg.norm(t - t_true) < 0.01))

        vis = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        draw_detection(vis, det, TAG_SIZE, K2)
        cv2.imwrite("results/offline_rotated30.png", vis)
    else:
        print("    实际检出 0 个标签")

    all_pass &= run_checks("场景2 ID0", checks)

    # ---------------- 场景 3: 多个标签同时出现 ----------------
    print("\n场景 3: 两个标签 (ID 1 正对 + ID 2 绕 Y 轴倾斜 25°) 同时出现在同一画面\n")
    K3 = np.array([[300, 0, 320], [0, 300, 320], [0, 0, 1]], dtype=np.float64)
    R1 = np.eye(3)
    t1 = np.array([-0.12, -0.02, 0.20])
    R2, _ = cv2.Rodrigues(np.array([0, math.radians(25), 0], np.float64))
    t2 = np.array([0.10, 0.03, 0.22])

    canvas = np.full((640, 640), 255, np.uint8)
    draw_tag_warped(canvas, 1, R1, t1, K3)
    draw_tag_warped(canvas, 2, R2, t2, K3)

    dets = detector.detect(canvas, estimate_tag_pose=True,
                           camera_params=(300, 300, 320, 320), tag_size=TAG_SIZE)

    checks = [("检出数量 == 2", len(dets) == 2)]
    if len(dets) == 2:
        found_ids = sorted(d.tag_id for d in dets)
        checks.append((f"ID 集合 == {{1, 2}} (实际 {found_ids})", found_ids == [1, 2]))
        for d in dets:
            R_true = R1 if d.tag_id == 1 else R2
            t_true = t1 if d.tag_id == 1 else t2
            dR = d.pose_R @ R_true.T
            angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
            t = d.pose_t.ravel()
            checks.append((f"ID {d.tag_id} 旋转误差 < 2° (实际 {angle:.2f}°)", angle < 2.0))
            checks.append((f"ID {d.tag_id} 平移误差 < 1 cm "
                           f"(实际 {np.linalg.norm(t - t_true) * 100:.1f} cm)",
                           np.linalg.norm(t - t_true) < 0.01))
    else:
        print(f"    实际检出 {len(dets)} 个标签")
    all_pass &= run_checks("场景3 多标签", checks)

    vis = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)
    for d in dets:
        draw_detection(vis, d, TAG_SIZE, K3)
    cv2.imwrite("results/offline_multi_tag.png", vis)

    print()
    print("=" * 60)
    print("自测结果:", "全部通过 PASS" if all_pass else "存在失败 FAIL")
    print("已保存可视化结果到 results/: offline_frontal_id0~3.png, "
          "offline_rotated30.png, offline_multi_tag.png")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
