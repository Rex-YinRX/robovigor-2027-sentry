#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
模块职责：棋盘格相机内参矩阵 K 与畸变系数 D 解算脚本
用法：
  python3 tools/camera_calibration/calibrate_intrinsics.py --img-dir data/logs/calib_imgs --square-mm 25.0
注意：
  解算完成后关注重投影误差 rms_reprojection_error_px（一般应 < 0.4 px），
  再将输出的 camera_matrix 与 dist_coeffs 手动填入 src/rv_camera/config/sentry_camera.yaml。
"""
import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrate camera intrinsics K and distortion D")
    parser.add_argument("--img-dir", type=Path, default=Path("data/logs/calib_imgs"))
    parser.add_argument("--cols", type=int, default=9, help="水平方向内角点数")
    parser.add_argument("--rows", type=int, default=6, help="竖直方向内角点数")
    parser.add_argument("--square-mm", type=float, default=25.0, help="卡尺实测单方格边长(mm)")
    args = parser.parse_args()

    images = sorted(list(args.img_dir.glob("*.png")) + list(args.img_dir.glob("*.jpg")))
    if len(images) < 8:
        print(f"[ERROR] 至少建议采集 8~20 张不同姿态的标定图，当前仅有 {len(images)} 张。", file=sys.stderr)
        return 1

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)

    obj_points, img_points = [], []
    image_size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for img_path in images:
        bgr = cv2.imread(str(img_path))
        if bgr is None:
            continue
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        image_size = (gray.shape[1], gray.shape[0])
        ok, corners = cv2.findChessboardCorners(gray, pattern, None)
        if ok:
            obj_points.append(objp)
            img_points.append(cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria))

    if len(obj_points) < 6 or image_size is None:
        print("[ERROR] 有效检出角点的标定图不足 6 张。", file=sys.stderr)
        return 1

    rms, k_mat, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, image_size, None, None)
    result = {
        "rms_reprojection_error_px": round(float(rms), 4),
        "width": image_size[0],
        "height": image_size[1],
        "camera_matrix": [round(float(v), 4) for v in k_mat.flatten()],
        "dist_coeffs": [round(float(v), 6) for v in dist.flatten()[:5]],
    }
    print(yaml.safe_dump(result, sort_keys=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
