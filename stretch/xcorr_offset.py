"""ST2: Ước lượng trễ LiDAR bằng tương quan chéo tốc độ yaw của tường và odometry."""
from __future__ import annotations

import json

import numpy as np

from lib.io import LAB, load_log, write_json


def wall_yaw_rates(lidar):
    """Hướng tường theo LiDAR quay ngược chiều với yaw của robot."""
    times, angles = [], []
    for scan, stamp in enumerate(lidar["scan_stamp"]):
        mask = (lidar["scan_id"] == scan) & (lidar["label"] == 0)
        points = lidar["points"][mask]
        if len(points) < 20:
            continue
        centered = points[:, :2] - points[:, :2].mean(axis=0)
        _, _, axes = np.linalg.svd(centered, full_matrices=False)
        direction = axes[0]
        weights = (centered @ direction) ** 2
        times.append(stamp + np.average(points[:, 3], weights=weights))
        angles.append(np.arctan2(direction[1], direction[0]))

    # Hướng PCA của đường thẳng chỉ xác định theo modulo pi.
    times = np.asarray(times)
    yaw = -np.unwrap(2.0 * np.asarray(angles)) / 2.0
    dt = np.diff(times)
    keep = (dt > 0) & (dt < 0.2)
    return times[:-1][keep], times[1:][keep], np.diff(yaw)[keep] / dt[keep]


def estimate_from_wall(log):
    before, after, lidar_rate = wall_yaw_rates(log.lidar)
    start, end = log.segment("S3")
    odom = log.odom
    grid_ms = np.arange(-50.0, 251.0, 1.0)
    # Giữ cả hai đoạn tăng/giảm tốc độ quay và cùng số mẫu ở mọi độ dịch.
    keep = ((before >= max(start - 1.0, odom["t"][0] + grid_ms[-1] / 1000.0))
            & (after <= min(end + 1.0, odom["t"][-1] + grid_ms[0] / 1000.0)))
    before, after, lidar_rate = before[keep], after[keep], lidar_rate[keep]
    if len(lidar_rate) < 3 or np.std(lidar_rate) < 0.1:
        raise ValueError("Cần các vòng quét thấy tường trong đoạn thay đổi tốc độ quay")

    odom_yaw = np.unwrap(odom["yaw"])
    centered_lidar = lidar_rate - lidar_rate.mean()
    norm_lidar = np.linalg.norm(centered_lidar)
    correlations = []
    for tau in grid_ms / 1000.0:
        yaw_before = np.interp(before - tau, odom["t"], odom_yaw)
        yaw_after = np.interp(after - tau, odom["t"], odom_yaw)
        odom_rate = (yaw_after - yaw_before) / (after - before)
        centered_odom = odom_rate - odom_rate.mean()
        norm = norm_lidar * np.linalg.norm(centered_odom)
        correlations.append(float(centered_lidar @ centered_odom / norm) if norm else 0.0)

    best = int(np.argmax(correlations))
    return {"tau_ms": float(grid_ms[best]), "peak_correlation": correlations[best],
            "n_yaw_rate_pairs": len(lidar_rate), "grid_ms": grid_ms, "correlation": correlations}


def main():
    log = load_log()
    result = estimate_from_wall(log)
    cp5_path = LAB / "results" / "cp5_time.json"
    cp5 = json.loads(cp5_path.read_text(encoding="utf-8"))
    result["tau_cp5_ms"] = cp5["tau_ms"]
    result["delta_vs_cp5_ms"] = result["tau_ms"] - cp5["tau_ms"]
    write_json(LAB / "results" / "stretch_ST2.json", result)
    print(f"ST2: τ = {result['tau_ms']:.1f} ms, CP5: {result['tau_cp5_ms']:.1f} ms")


if __name__ == "__main__":
    main()
