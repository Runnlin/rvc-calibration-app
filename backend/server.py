#!/usr/bin/env python3
"""
RVC Calibration Studio - OpenCV Python Backend Server
Provides real OpenCV chessboard corner detection and fisheye intrinsic calibration.
Zero third-party web framework dependencies (uses Python stdlib http.server + cv2 + numpy).
"""

import argparse
import base64
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np


DEFAULT_HOST = os.environ.get("RVC_BACKEND_HOST", "127.0.0.1")
DEFAULT_PORT = int(os.environ.get("RVC_BACKEND_PORT", "8765"))
BACKEND_VERSION = "2026-11-25-v4"
APP_ROOT = Path(__file__).resolve().parent.parent
HTML_ENTRY = APP_ROOT / "standalone_rvc_calibration_studio.html"


def decode_image_from_data_url(data_url: str) -> Optional[np.ndarray]:
    if not data_url:
        return None
    payload = data_url
    if "," in data_url and data_url.startswith("data:"):
        payload = data_url.split(",", 1)[1]
    try:
        raw = base64.b64decode(payload)
        arr = np.frombuffer(raw, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        return img
    except Exception:
        return None


def _refine_subpix(
    gray: np.ndarray,
    corners: np.ndarray,
    win_size: int = 11,
    max_iter: int = 30,
    eps: float = 0.001,
) -> np.ndarray:
    win = max(3, int(win_size))
    # Clamp window size so it doesn't exceed image dimensions
    max_win = max(3, min(gray.shape[0], gray.shape[1]) // 10)
    win = min(win, max_win)
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        max(10, int(max_iter)),
        max(1e-5, float(eps)),
    )
    pts = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
    cv2.cornerSubPix(gray, pts, (win, win), (-1, -1), criteria)
    return pts


def _try_detect_on_gray(
    gray: np.ndarray,
    pattern_size: Tuple[int, int],
    win_size: int,
    max_iter: int,
    eps: float,
) -> Tuple[bool, Optional[np.ndarray], str]:
    # 1. OpenCV 4 Sector-Based detector (much more robust on fisheye distortion & uneven lighting)
    if hasattr(cv2, "findChessboardCornersSB"):
        sb_flags = (
            cv2.CALIB_CB_EXHAUSTIVE
            | cv2.CALIB_CB_ACCURACY
            | cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        try:
            found, corners = cv2.findChessboardCornersSB(gray, pattern_size, sb_flags)
            if found and corners is not None and len(corners) == pattern_size[0] * pattern_size[1]:
                return True, corners.reshape(-1, 2), "findChessboardCornersSB"
        except Exception:
            pass

    # 2. Classic findChessboardCorners WITHOUT CALIB_CB_FAST_CHECK (FAST_CHECK often rejects valid fisheye boards)
    classic_flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    try:
        found, corners = cv2.findChessboardCorners(gray, pattern_size, classic_flags)
        if found and corners is not None and len(corners) == pattern_size[0] * pattern_size[1]:
            refined = _refine_subpix(gray, corners, win_size, max_iter, eps)
            return True, refined.reshape(-1, 2), "findChessboardCorners"
    except Exception:
        pass

    return False, None, ""


def detect_chessboard_corners(
    img: np.ndarray,
    board_cols: int = 8,
    board_rows: int = 6,
    mirror: bool = False,
    subpix_window: int = 11,
    max_iterations: int = 30,
    epsilon: float = 0.001,
) -> Dict[str, Any]:
    if img is None or img.size == 0:
        return {
            "found": False,
            "corners": [],
            "errorCode": "DECODE_FAILED",
            "errorMessage": "图像解码失败或为空",
        }

    if mirror:
        img = cv2.flip(img, 1)

    height, width = img.shape[:2]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    pattern_size = (int(board_cols), int(board_rows))
    expected_count = pattern_size[0] * pattern_size[1]

    # Attempt 1: Original grayscale
    found, pts, method = _try_detect_on_gray(
        gray, pattern_size, subpix_window, max_iterations, epsilon
    )

    # Attempt 2: CLAHE contrast enhancement (helps with overexposed / low-contrast boards)
    if not found:
        clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        gray_clahe = clahe.apply(gray)
        found, pts, method = _try_detect_on_gray(
            gray_clahe, pattern_size, subpix_window, max_iterations, epsilon
        )
        if found:
            method = f"{method}+CLAHE"
            # Refine subpixel on original un-equalized gray if classic was used
            pts = _refine_subpix(gray, pts, subpix_window, max_iterations, epsilon).reshape(-1, 2)

    # Attempt 3: Multi-scale downscale retry (helps when board squares are very large in high-res images)
    if not found and max(width, height) >= 800:
        for scale in (0.75, 0.5):
            sw, sh = int(round(width * scale)), int(round(height * scale))
            if sw < 200 or sh < 150:
                continue
            resized = cv2.resize(gray, (sw, sh), interpolation=cv2.INTER_AREA)
            ok, scaled_pts, m = _try_detect_on_gray(
                resized, pattern_size, max(5, int(subpix_window * scale)), max_iterations, epsilon
            )
            if ok and scaled_pts is not None:
                mapped = scaled_pts / scale
                pts = _refine_subpix(gray, mapped, subpix_window, max_iterations, epsilon).reshape(-1, 2)
                found = True
                method = f"{m}@scale={scale}"
                break

    if not found or pts is None or len(pts) != expected_count:
        # Diagnostic check: did user swap cols/rows?
        swapped_found, _, _ = _try_detect_on_gray(
            gray, (pattern_size[1], pattern_size[0]), subpix_window, max_iterations, epsilon
        )
        hint = (
            f"（提示：检测到 {pattern_size[1]}×{pattern_size[0]} 棋盘格，请检查行列参数是否填反）"
            if swapped_found
            else ""
        )
        return {
            "found": False,
            "corners": [],
            "width": width,
            "height": height,
            "errorCode": "CHESSBOARD_NOT_FOUND",
            "errorMessage": f"未检测到完整 {board_cols}×{board_rows} ({expected_count}) 个棋盘格内角点{hint}",
        }

    corners_list = [[round(float(x), 4), round(float(y), 4)] for x, y in pts]
    return {
        "found": True,
        "corners": corners_list,
        "width": width,
        "height": height,
        "method": method,
    }


def calibrate_fisheye_intrinsic(
    image_width: int,
    image_height: int,
    board_cols: int,
    board_rows: int,
    square_size_mm: float,
    observations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    if len(observations) < 3:
        raise ValueError("CALIBRATION_FAILED: 至少需要 3 张有效棋盘格图片（建议 6 张以上）")

    expected_count = board_cols * board_rows
    objp = np.zeros((1, expected_count, 3), np.float64)
    grid = np.mgrid[0:board_cols, 0:board_rows].T.reshape(-1, 2)
    objp[0, :, :2] = grid * float(square_size_mm)

    objpoints: List[np.ndarray] = []
    imgpoints: List[np.ndarray] = []
    used_ids: List[str] = []

    for obs in observations:
        corners = obs.get("corners") or []
        if len(corners) != expected_count:
            continue
        objpoints.append(objp)
        imgpoints.append(np.asarray(corners, dtype=np.float64).reshape(-1, 1, 2))
        used_ids.append(str(obs.get("imageId", f"img_{len(used_ids)}")))

    if len(objpoints) < 3:
        raise ValueError(f"CALIBRATION_FAILED: 有效 {board_cols}×{board_rows} 角点图片不足 3 张")

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    w, h = float(image_width), float(image_height)

    attempts: List[Tuple[str, np.ndarray, np.ndarray, int]] = [
        (
            "auto",
            np.zeros((3, 3), dtype=np.float64),
            np.zeros((4, 1), dtype=np.float64),
            cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW,
        ),
        (
            "guess_wide",
            np.array([[0.45 * w, 0.0, w * 0.5], [0.0, 0.45 * w, h * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64),
            np.zeros((4, 1), dtype=np.float64),
            cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW,
        ),
        (
            "guess_mid",
            np.array([[0.75 * w, 0.0, w * 0.5], [0.0, 0.75 * w, h * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64),
            np.zeros((4, 1), dtype=np.float64),
            cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW,
        ),
        (
            "guess_wide_k1k2",
            np.array([[0.45 * w, 0.0, w * 0.5], [0.0, 0.45 * w, h * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64),
            np.zeros((4, 1), dtype=np.float64),
            cv2.fisheye.CALIB_USE_INTRINSIC_GUESS
            | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
            | cv2.fisheye.CALIB_FIX_SKEW
            | cv2.fisheye.CALIB_FIX_K3
            | cv2.fisheye.CALIB_FIX_K4,
        ),
        (
            "relaxed_no_cond",
            np.zeros((3, 3), dtype=np.float64),
            np.zeros((4, 1), dtype=np.float64),
            cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW,
        ),
    ]

    best_bundle = None
    last_err: Optional[Exception] = None
    for name, k_init, d_init, fl in attempts:
        try:
            k_cand = k_init.copy()
            d_cand = d_init.copy()
            rvecs_c: List[np.ndarray] = []
            tvecs_c: List[np.ndarray] = []
            rms_c, k_cand, d_cand, rvecs_c, tvecs_c = cv2.fisheye.calibrate(
                objpoints,
                imgpoints,
                (int(image_width), int(image_height)),
                k_cand,
                d_cand,
                rvecs_c,
                tvecs_c,
                fl,
                criteria,
            )
            if not (np.all(np.isfinite(k_cand)) and np.all(np.isfinite(d_cand))):
                continue
            if k_cand[0, 0] <= 10.0 or k_cand[1, 1] <= 10.0:
                continue
            if best_bundle is None or rms_c < best_bundle[0]:
                best_bundle = (rms_c, k_cand, d_cand, rvecs_c, tvecs_c, name)
        except cv2.error as exc:
            last_err = exc
            continue

    if best_bundle is None:
        raise ValueError(f"CALIBRATION_FAILED: OpenCV 鱼眼标定未能收敛 ({last_err})")

    rms, K, D, rvecs, tvecs, chosen_mode = best_bundle
    sys.stderr.write(
        f"[RVC-Backend] fisheye.calibrate ({chosen_mode}): rms={rms:.4f}, "
        f"fx={K[0,0]:.2f}, fy={K[1,1]:.2f}, cx={K[0,2]:.2f}, cy={K[1,2]:.2f}, "
        f"D=[{D[0,0]:.5f},{D[1,0]:.5f},{D[2,0]:.5f},{D[3,0]:.5f}]\n"
    )

    per_image_rms: Dict[str, float] = {}
    total_sq_err = 0.0
    total_pts = 0
    for idx, image_id in enumerate(used_ids):
        projected, _ = cv2.fisheye.projectPoints(objpoints[idx], rvecs[idx], tvecs[idx], K, D)
        diff = projected.reshape(-1, 2) - imgpoints[idx].reshape(-1, 2)
        sq_err = float(np.sum(diff ** 2))
        img_rms = math.sqrt(sq_err / expected_count)
        per_image_rms[image_id] = round(img_rms, 4)
        total_sq_err += sq_err
        total_pts += expected_count

    computed_rms = math.sqrt(total_sq_err / max(1, total_pts))

    return {
        "model": "fisheye",
        "imageWidth": int(image_width),
        "imageHeight": int(image_height),
        "fx": round(float(K[0, 0]), 4),
        "fy": round(float(K[1, 1]), 4),
        "cx": round(float(K[0, 2]), 4),
        "cy": round(float(K[1, 2]), 4),
        "k1": round(float(D[0, 0]), 7),
        "k2": round(float(D[1, 0]), 7),
        "k3": round(float(D[2, 0]), 7),
        "k4": round(float(D[3, 0]), 7),
        "rms": round(float(computed_rms if math.isfinite(computed_rms) else rms), 4),
        "perImageRms": per_image_rms,
        "usedImageIds": used_ids,
        "algorithm": "opencv-fisheye-calibrate",
    }


def undistort_fisheye_image(
    img: np.ndarray,
    intrinsic: Dict[str, Any],
    balance: float = 0.6,
) -> Dict[str, Any]:
    if img is None or img.size == 0:
        raise ValueError("DECODE_FAILED: 图像解码失败或为空")

    h, w = img.shape[:2]
    K = np.array(
        [
            [float(intrinsic["fx"]), 0.0, float(intrinsic["cx"])],
            [0.0, float(intrinsic["fy"]), float(intrinsic["cy"])],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    D = np.array(
        [
            [float(intrinsic["k1"])],
            [float(intrinsic["k2"])],
            [float(intrinsic["k3"])],
            [float(intrinsic["k4"])],
        ],
        dtype=np.float64,
    )

    # Scale K if image resolution differs from calibrated intrinsic resolution
    calib_w = float(intrinsic.get("imageWidth") or w)
    calib_h = float(intrinsic.get("imageHeight") or h)
    if calib_w > 0 and calib_h > 0 and (abs(calib_w - w) > 1 or abs(calib_h - h) > 1):
        sx = w / calib_w
        sy = h / calib_h
        K[0, 0] *= sx
        K[0, 2] *= sx
        K[1, 1] *= sy
        K[1, 2] *= sy

    new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        K, D, (w, h), np.eye(3, dtype=np.float64), balance=float(balance)
    )
    # Guard against degenerate new_K focal length on extreme distortion polynomials
    if (
        not np.all(np.isfinite(new_K))
        or new_K[0, 0] < K[0, 0] * 0.25
        or new_K[0, 0] > K[0, 0] * 2.5
        or new_K[1, 1] < K[1, 1] * 0.25
        or new_K[1, 1] > K[1, 1] * 2.5
    ):
        new_K = K.copy()
        new_K[0, 0] *= 0.8
        new_K[1, 1] *= 0.8
        new_K[0, 2] = w * 0.5
        new_K[1, 2] = h * 0.5

    map1, map2 = cv2.fisheye.initUndistortRectifyMap(
        K, D, np.eye(3, dtype=np.float64), new_K, (w, h), cv2.CV_16SC2
    )
    undistorted = cv2.remap(
        img, map1, map2, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(7, 11, 20)
    )
    sys.stderr.write(
        f"[RVC-Backend] undistort {w}x{h}: fx={K[0,0]:.1f}->{new_K[0,0]:.1f}, "
        f"D=[{D[0,0]:.4f},{D[1,0]:.4f},{D[2,0]:.4f},{D[3,0]:.4f}]\n"
    )
    ok, buf = cv2.imencode(".png", undistorted)
    if not ok:
        raise ValueError("ENCODE_FAILED: 矫正图编码失败")
    data_url = "data:image/png;base64," + base64.b64encode(buf.tobytes()).decode("ascii")
    return {"ok": True, "imageDataUrl": data_url, "width": w, "height": h}


def calibrate_fisheye_extrinsic(
    world_points: List[List[float]],
    image_points: List[List[float]],
    intrinsic: Dict[str, Any],
) -> Dict[str, Any]:
    if len(world_points) < 4 or len(world_points) != len(image_points):
        raise ValueError("EXTRINSIC_FAILED: 世界坐标与图像坐标数量必须一致且不少于 4 个点")

    obj = np.asarray(world_points, dtype=np.float64).reshape(-1, 1, 3)
    img = np.asarray(image_points, dtype=np.float64).reshape(-1, 1, 2)
    n_pts = obj.shape[0]

    K = np.array(
        [
            [float(intrinsic["fx"]), 0.0, float(intrinsic["cx"])],
            [0.0, float(intrinsic["fy"]), float(intrinsic["cy"])],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    D = np.array(
        [
            [float(intrinsic["k1"])],
            [float(intrinsic["k2"])],
            [float(intrinsic["k3"])],
            [float(intrinsic["k4"])],
        ],
        dtype=np.float64,
    )

    # 1. Undistort image points to normalized pinhole coordinates
    norm_pts = cv2.fisheye.undistortPoints(img, K, D).reshape(-1, 1, 2)
    eye_K = np.eye(3, dtype=np.float64)

    candidates: List[Tuple[np.ndarray, np.ndarray]] = []
    # Try IPPE (designed for planar points) and ITERATIVE / EPNP on normalized rays
    for flag_name in ("SOLVEPNP_IPPE", "SOLVEPNP_ITERATIVE", "SOLVEPNP_EPNP"):
        flag = getattr(cv2, flag_name, None)
        if flag is None:
            continue
        try:
            if hasattr(cv2, "solvePnPGeneric"):
                ok, rlist, tlist, _ = cv2.solvePnPGeneric(
                    obj, norm_pts, eye_K, None, flags=flag
                )
                if ok:
                    for rv, tv in zip(rlist, tlist):
                        candidates.append((rv.reshape(3, 1), tv.reshape(3, 1)))
            else:
                ok, rv, tv = cv2.solvePnP(obj, norm_pts, eye_K, None, flags=flag)
                if ok:
                    candidates.append((rv.reshape(3, 1), tv.reshape(3, 1)))
        except Exception:
            pass

    if not candidates:
        raise ValueError("EXTRINSIC_FAILED: OpenCV solvePnP 无法求解外参")

    def fisheye_residuals(params: np.ndarray) -> np.ndarray:
        rv = params[:3].reshape(3, 1)
        tv = params[3:6].reshape(3, 1)
        proj, _ = cv2.fisheye.projectPoints(obj, rv, tv, K, D)
        return (proj.reshape(-1, 2) - img.reshape(-1, 2)).reshape(-1)

    # Pick candidate with all points in front of camera (Z > 0) and lowest fisheye pixel error
    best_params: Optional[np.ndarray] = None
    best_cost = float("inf")
    for rv, tv in candidates:
        R_cand, _ = cv2.Rodrigues(rv)
        cam_pts = (R_cand @ obj.reshape(-1, 3).T) + tv
        if np.any(cam_pts[2, :] <= 10.0):
            continue
        p = np.concatenate([rv.flatten(), tv.flatten()])
        res = fisheye_residuals(p)
        cost = float(np.sum(res ** 2))
        if cost < best_cost:
            best_cost = cost
            best_params = p

    if best_params is None:
        rv, tv = candidates[0]
        best_params = np.concatenate([rv.flatten(), tv.flatten()])
        best_cost = float(np.sum(fisheye_residuals(best_params) ** 2))

    # 2. Levenberg-Marquardt refinement directly in distorted fisheye pixel space
    lam = 1e-3
    params = best_params.copy()
    eps_step = np.array([1e-5, 1e-5, 1e-5, 1e-2, 1e-2, 1e-2], dtype=np.float64)
    for _ in range(25):
        r0 = fisheye_residuals(params)
        cost0 = float(np.sum(r0 ** 2))
        J = np.zeros((2 * n_pts, 6), dtype=np.float64)
        for j in range(6):
            p_plus = params.copy()
            p_plus[j] += eps_step[j]
            J[:, j] = (fisheye_residuals(p_plus) - r0) / eps_step[j]
        H = J.T @ J
        g = J.T @ r0
        diag = np.diag(np.maximum(np.diag(H), 1e-6))
        try:
            delta = -np.linalg.solve(H + lam * diag, g)
        except np.linalg.LinAlgError:
            break
        if np.linalg.norm(delta) < 1e-7:
            break
        p_new = params + delta
        r_new = fisheye_residuals(p_new)
        cost_new = float(np.sum(r_new ** 2))
        if cost_new < cost0:
            params = p_new
            lam = max(lam * 0.3, 1e-7)
            if abs(cost0 - cost_new) < 1e-8:
                break
        else:
            lam = min(lam * 5.0, 1e6)

    rvec = params[:3].reshape(3, 1)
    tvec = params[3:6].reshape(3, 1)
    proj_final, _ = cv2.fisheye.projectPoints(obj, rvec, tvec, K, D)
    proj_2d = proj_final.reshape(-1, 2)
    img_2d = img.reshape(-1, 2)
    obj_3d = obj.reshape(-1, 3)

    # Intersect undistorted camera rays with ground plane Z_world = 0
    R_mat, _ = cv2.Rodrigues(rvec)
    norm_2d = norm_pts.reshape(-1, 2)
    reprojection_errors: List[Dict[str, Any]] = []
    sum_px_sq = 0.0
    sum_mm_sq = 0.0

    for idx in range(n_pts):
        e_px = float(np.hypot(proj_2d[idx, 0] - img_2d[idx, 0], proj_2d[idx, 1] - img_2d[idx, 1]))
        ray = np.array([norm_2d[idx, 0], norm_2d[idx, 1], 1.0], dtype=np.float64)
        # World Z = (R^T * (s * ray - t))[2] = 0 => s * (R^T * ray)[2] = (R^T * t)[2]
        r_world = R_mat.T @ ray
        t_world = R_mat.T @ tvec.flatten()
        if abs(r_world[2]) > 1e-6:
            s = t_world[2] / r_world[2]
            w_est = s * r_world - t_world
            gx, gy = float(w_est[0]), float(w_est[1])
        else:
            gx, gy = float(obj_3d[idx, 0]), float(obj_3d[idx, 1])
        e_mm = float(np.hypot(gx - obj_3d[idx, 0], gy - obj_3d[idx, 1]))
        sum_px_sq += e_px ** 2
        sum_mm_sq += e_mm ** 2
        reprojection_errors.append(
            {
                "pointIndex": idx,
                "world": [float(obj_3d[idx, 0]), float(obj_3d[idx, 1]), float(obj_3d[idx, 2])],
                "groundWorld": [round(gx, 1), round(gy, 1)],
                "image": [round(float(img_2d[idx, 0]), 2), round(float(img_2d[idx, 1]), 2)],
                "projected": [round(float(proj_2d[idx, 0]), 2), round(float(proj_2d[idx, 1]), 2)],
                "errorPixel": round(e_px, 3),
                "errorMm": round(e_mm, 2),
            }
        )

    return {
        "rvec": [round(float(v), 7) for v in rvec.flatten()],
        "tvec": [round(float(v), 4) for v in tvec.flatten()],
        "rmsPixel": round(math.sqrt(sum_px_sq / n_pts), 3),
        "rmsMm": round(math.sqrt(sum_mm_sq / n_pts), 2),
        "reprojectionErrors": reprojection_errors,
        "algorithm": "opencv-fisheye-solvepnp-lm",
    }


class RvcRequestHandler(BaseHTTPRequestHandler):
    server_version = "RVC-OpenCV-Backend/1.0"

    def _send_cors_headers(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self._send_cors_headers()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self._send_cors_headers()
        self.end_headers()

    def do_GET(self) -> None:
        req_path = self.path.split("?", 1)[0]
        if req_path in ("/", "/index.html", "/standalone_rvc_calibration_studio.html"):
            if not HTML_ENTRY.exists():
                self._send_json(404, {"ok": False, "error": f"HTML entry not found: {HTML_ENTRY}"})
                return
            html_bytes = HTML_ENTRY.read_bytes()
            self.send_response(200)
            self._send_cors_headers()
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html_bytes)))
            self.end_headers()
            self.wfile.write(html_bytes)
            return

        if req_path == "/api/health":
            self._send_json(
                200,
                {
                    "ok": True,
                    "version": BACKEND_VERSION,
                    "opencvVersion": cv2.__version__,
                    "hasSB": hasattr(cv2, "findChessboardCornersSB"),
                },
            )
            return
        if self.path == "/api/shutdown":
            if self.client_address[0] not in ("127.0.0.1", "::1"):
                self._send_json(403, {"ok": False, "error": "Forbidden"})
                return
            self._send_json(200, {"ok": True, "message": "Shutting down"})
            threading.Thread(target=self.server.shutdown, daemon=True).start()
            return

        self._send_json(404, {"ok": False, "error": "Not found"})

    def do_POST(self) -> None:
        try:
            data = self._read_json()
        except Exception as exc:
            self._send_json(400, {"ok": False, "error": f"Invalid JSON: {exc}"})
            return

        if self.path == "/api/intrinsic/detect-corners":
            img = decode_image_from_data_url(data.get("imageDataUrl", ""))
            result = detect_chessboard_corners(
                img=img,
                board_cols=int(data.get("boardCols", 8)),
                board_rows=int(data.get("boardRows", 6)),
                mirror=bool(data.get("mirror", False)),
                subpix_window=int(data.get("subPixWindow", 11)),
                max_iterations=int(data.get("maxIterations", 30)),
                epsilon=float(data.get("epsilon", 0.001)),
            )
            self._send_json(200, result)
            return

        if self.path == "/api/intrinsic/calibrate":
            try:
                result = calibrate_fisheye_intrinsic(
                    image_width=int(data.get("imageWidth", 1280)),
                    image_height=int(data.get("imageHeight", 720)),
                    board_cols=int(data.get("boardCols", 8)),
                    board_rows=int(data.get("boardRows", 6)),
                    square_size_mm=float(data.get("squareSizeMm", 50.0)),
                    observations=list(data.get("observations") or []),
                )
                self._send_json(200, {"ok": True, "result": result})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
            return

        if self.path == "/api/intrinsic/undistort":
            try:
                img = decode_image_from_data_url(data.get("imageDataUrl", ""))
                res = undistort_fisheye_image(
                    img=img,
                    intrinsic=dict(data.get("intrinsic") or {}),
                    balance=float(data.get("balance", 0.6)),
                )
                self._send_json(200, res)
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
            return

        if self.path == "/api/extrinsic/calibrate":
            try:
                result = calibrate_fisheye_extrinsic(
                    world_points=list(data.get("worldPoints") or []),
                    image_points=list(data.get("imagePoints") or []),
                    intrinsic=dict(data.get("intrinsic") or {}),
                )
                self._send_json(200, {"ok": True, "result": result})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
            return

        if self.path == "/api/shutdown":
            if self.client_address[0] not in ("127.0.0.1", "::1"):
                self._send_json(403, {"ok": False, "error": "Forbidden"})
                return
            self._send_json(200, {"ok": True, "message": "Shutting down"})
            threading.Thread(target=self.server.shutdown, daemon=True).start()
            return

        self._send_json(404, {"ok": False, "error": "Not found"})

    def log_message(self, format: str, *args: Any) -> None:
        # Concise request logging
        sys.stderr.write(f"[RVC-Backend] {self.address_string()} - {format % args}\n")


def _get_running_backend_version(host: str, port: int) -> Optional[str]:
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/api/health", timeout=1.0) as resp:
            if resp.status != 200:
                return None
            data = json.loads(resp.read().decode("utf-8"))
            return str(data.get("version") or "legacy")
    except Exception:
        return None


def _kill_process_on_port(port: int) -> None:
    """Terminate any existing process listening on the given local port."""
    my_pid = os.getpid()
    if os.name == "nt":
        try:
            out = subprocess.check_output(
                ["netstat", "-ano", "-p", "TCP"],
                text=True,
                stderr=subprocess.DEVNULL,
            )
            pids = set()
            for line in out.splitlines():
                if f":{port} " in line and "LISTENING" in line:
                    parts = line.split()
                    if parts and parts[-1].isdigit():
                        pid = int(parts[-1])
                        if pid != my_pid and pid > 0:
                            pids.add(pid)
            for pid in pids:
                subprocess.run(
                    ["taskkill", "/F", "/PID", str(pid)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
        except Exception:
            pass
    else:
        pids = set()
        for cmd in (["lsof", "-ti", f":{port}"], ["fuser", f"{port}/tcp"]):
            try:
                out = subprocess.check_output(cmd, text=True, stderr=subprocess.DEVNULL)
                for tok in re.findall(r"\d+", out):
                    pid = int(tok)
                    if pid != my_pid and pid > 0:
                        pids.add(pid)
            except Exception:
                pass
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except Exception:
                pass


def _stop_old_backend(host: str, port: int) -> None:
    try:
        req = urllib.request.Request(f"http://{host}:{port}/api/shutdown", data=b"{}", method="POST")
        with urllib.request.urlopen(req, timeout=1.0):
            pass
    except Exception:
        _kill_process_on_port(port)

    for _ in range(15):
        if _get_running_backend_version(host, port) is None:
            return
        time.sleep(0.2)
    _kill_process_on_port(port)
    time.sleep(0.3)


def main() -> None:
    parser = argparse.ArgumentParser(description="RVC Calibration Studio OpenCV Backend")
    parser.add_argument("--host", default=DEFAULT_HOST, help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="Bind port (default: 8765)")
    parser.add_argument(
        "--no-open",
        action="store_true",
        default=os.environ.get("RVC_NO_OPEN", "") == "1",
        help="Do not automatically open the browser",
    )
    args = parser.parse_args()

    target_port = args.port
    running_ver = _get_running_backend_version(args.host, target_port)
    if running_ver == BACKEND_VERSION:
        url = f"http://{args.host}:{target_port}/"
        print(f"RVC OpenCV Backend ({BACKEND_VERSION}) is already running at {url}", flush=True)
        if not args.no_open:
            webbrowser.open(url)
        return
    elif running_ver is not None:
        print(
            f"Found old backend ({running_ver}) on port {target_port}, stopping it and restarting...",
            flush=True,
        )
        _stop_old_backend(args.host, target_port)

    url = f"http://{args.host}:{target_port}/"
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer((args.host, target_port), RvcRequestHandler)
    print(
        f"RVC OpenCV Backend ({BACKEND_VERSION}) listening on {url} (OpenCV {cv2.__version__})",
        flush=True,
    )
    if not args.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down RVC OpenCV Backend...")
        server.server_close()


if __name__ == "__main__":
    main()
