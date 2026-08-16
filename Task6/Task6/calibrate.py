#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
可选工具: 相机内参标定 (生成 calib.json, 让位姿估计更精确)。

准备工作:
  1. 打印一张棋盘格 (9x6 内角点, 可用 OpenCV 官方 chessboard 图), 量好每格边长 (米)
  2. 把棋盘格贴平, 运行:  python3 calibrate.py --square 0.025

操作:
  - 缓慢转动/倾斜棋盘格, 让相机从不同角度看到它
  - 画面变绿 (角点检测成功) 时按 s 采集一张, 至少 15 张, 越多越好
  - 按 c 计算内参并保存到 calib.json (屏幕会显示重投影误差)
  - 按 q 退出

标定后运行主程序:  python3 apriltag_pose.py --calib calib.json
"""

import argparse
import json
import time

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description="棋盘格相机标定")
    parser.add_argument("--camera", type=int, default=0, help="摄像头编号 (默认 0)")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--grid", type=str, default="9,6",
                        help="棋盘格内角点数 列,行 (默认 9,6)")
    parser.add_argument("--square", type=float, default=0.025,
                        help="棋盘格每格边长, 单位米 (默认 0.025)")
    parser.add_argument("--out", type=str, default="calib.json")
    args = parser.parse_args()

    nx, ny = map(int, args.grid.split(","))

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"[错误] 无法打开摄像头 {args.camera}")
        return
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    # 棋盘格角点的三维坐标 (z=0 平面), 每格 args.square 米
    objp = np.zeros((nx * ny, 3), np.float32)
    objp[:, :2] = np.mgrid[0:nx, 0:ny].T.reshape(-1, 2) * args.square

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    obj_points, img_points = [], []     # 采集到的 3D 点集 / 2D 角点集

    print(f"棋盘格: {nx}x{ny} 内角点, 每格 {args.square} m")
    print("操作: 角点变绿后按 s 采集 | c 计算标定 | q 退出")
    last_found = False
    msg = ""

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        found, corners = cv2.findChessboardCorners(gray, (nx, ny), None)
        if found:
            cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(frame, (nx, ny), corners, found)
        if found != last_found:
            print(f"[{'发现' if found else '丢失'}] 棋盘格角点, 已采集 {len(obj_points)} 张")
            last_found = found

        status = "角点已检测, 按 s 采集" if found else "未检测到棋盘格"
        cv2.putText(frame, f"{status} | 已采集 {len(obj_points)} 张", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if found else (0, 0, 255), 2)
        if msg:
            cv2.putText(frame, msg, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("Calibration (s: collect, c: calibrate, q: quit)", frame)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("s") and found:
            obj_points.append(objp)
            img_points.append(corners)
            print(f"  已采集第 {len(obj_points)} 张")
        elif key == ord("c"):
            if len(obj_points) < 10:
                print(f"[提示] 样本不足 ({len(obj_points)} < 10), 请继续按 s 采集")
            else:
                ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
                    obj_points, img_points, gray.shape[::-1], None, None)
                # 平均重投影误差 (像素)
                err = 0.0
                for i in range(len(obj_points)):
                    proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
                    err += np.linalg.norm(img_points[i] - proj) ** 2
                err = np.sqrt(err / len(obj_points))
                data = {"fx": float(mtx[0, 0]), "fy": float(mtx[1, 1]),
                        "cx": float(mtx[0, 2]), "cy": float(mtx[1, 2]),
                        "dist": dist.ravel().tolist()}
                with open(args.out, "w", encoding="utf-8") as f:
                    json.dump(data, f, indent=2)
                print(f"标定完成: fx={data['fx']:.1f} fy={data['fy']:.1f} "
                      f"cx={data['cx']:.1f} cy={data['cy']:.1f}")
                print(f"平均重投影误差: {err:.3f} px  (越小越好, < 1 px 为佳)")
                print(f"已保存 {args.out}, 之后用 --calib {args.out} 运行主程序")
                msg = f"标定完成, 误差 {err:.3f} px"
        elif key in (ord("q"), 27):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
