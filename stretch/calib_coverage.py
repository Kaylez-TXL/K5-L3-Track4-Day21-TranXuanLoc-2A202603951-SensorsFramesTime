"""ST3: So sánh độ chính xác tiêu cự khi thay đổi độ phủ bàn cờ."""
from __future__ import annotations

import cv2
import numpy as np

from lib.io import LAB, write_json

SIZE = (1280, 720)
FOCAL_PX = 800.0
DISTORTION = np.array([-0.22, 0.06, 0.0, 0.0, 0.0])
NOISE_PX = 0.35
TRIALS = 12
SEED = 21


def pinhole(focal):
    width, height = SIZE
    return np.array([[focal, 0.0, width / 2], [0.0, focal, height / 2], [0.0, 0.0, 1.0]])


def simulate_views(board, tilts, depths, centers):
    """Các góc bàn cờ trong ảnh, với méo xuyên tâm và trước khi thêm nhiễu."""
    images = []
    for tilt, depth, center in zip(tilts, depths, centers):
        translation = np.r_[center * depth, depth]
        corners, _ = cv2.projectPoints(board, tilt, translation, pinhole(FOCAL_PX), DISTORTION)
        if np.any((corners < 0) | (corners >= np.asarray(SIZE))):
            raise ValueError("Góc bàn cờ nằm ngoài ảnh mô phỏng")
        images.append(corners)
    return np.asarray(images)


def calibrate(board, observations):
    # Mô phỏng biết tỉ lệ fx/fy và chỉ khớp hai hệ số méo xuyên tâm.
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO
             | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3)
    rms, fitted, _, _, _ = cv2.calibrateCamera(
        [board] * len(observations), list(observations.astype(np.float32)), SIZE,
        pinhole(0.9 * FOCAL_PX), None, flags=flags,
    )
    focal = float(fitted[0, 0])
    return {"rms_px": float(rms), "focal_px": focal, "abs_focal_error_px": abs(focal - FOCAL_PX)}


def summarize(views, trials):
    corners = views.reshape(-1, 2).astype(np.float32)
    coverage = cv2.contourArea(cv2.convexHull(corners)) / (SIZE[0] * SIZE[1])
    return {"coverage_fraction": coverage,
            "median_rms_px": float(np.median([t["rms_px"] for t in trials])),
            "median_abs_focal_error_px": float(np.median([t["abs_focal_error_px"] for t in trials])),
            "trials": trials}


def main():
    rng = np.random.default_rng(SEED)
    board = np.zeros((9 * 6, 3), dtype=np.float32)
    board[:, :2] = np.mgrid[:9, :6].reshape(2, -1).T * 0.025
    board -= board.mean(axis=0)

    # Cùng kích thước, độ sâu, góc nghiêng và nhiễu. Chỉ thay đổi vị trí trong ảnh.
    horizontal, vertical = np.meshgrid(np.linspace(-0.75, 0.75, 5), np.linspace(-0.40, 0.40, 4))
    wide_centers = np.column_stack((horizontal.ravel(), vertical.ravel()))
    n_views = len(wide_centers)
    tilts = rng.uniform([-0.48, -0.48, -0.25], [0.48, 0.48, 0.25], (n_views, 3))
    depths = rng.uniform(1.1, 1.6, n_views)
    views = {"center": simulate_views(board, tilts, depths, 0.12 * wide_centers),
             "wide": simulate_views(board, tilts, depths, wide_centers)}
    trials = {name: [] for name in views}
    for _ in range(TRIALS):
        noise = rng.normal(0.0, NOISE_PX, views["wide"].shape)
        for name, images in views.items():
            trials[name].append(calibrate(board, images + noise))

    result = {"seed": SEED, "image_size_px": SIZE, "n_views": n_views, "noise_std_px": NOISE_PX,
              "true_focal_px": FOCAL_PX, "true_distortion": DISTORTION,
              **{name: summarize(images, trials[name]) for name, images in views.items()}}
    write_json(LAB / "results" / "stretch_ST3.json", result)
    for name in views:
        stats = result[name]
        print(f"ST3 {name}: độ phủ = {stats['coverage_fraction']:.1%}, "
              f"RMS = {stats['median_rms_px']:.3f} px, "
              f"sai số f = {stats['median_abs_focal_error_px']:.2f} px")


if __name__ == "__main__":
    main()
