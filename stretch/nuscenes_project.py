"""ST1: Chiếu LiDAR lên CAM_FRONT trước và sau bù ego-motion của nuScenes-mini."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
import numpy as np

from lib.io import LAB, write_json
from starter import camera, frames

matplotlib.use("Agg")
from matplotlib import pyplot as plt

VERSION = "v1.0-mini"


def load_tables(root):
    tables = {}
    for name in ("calibrated_sensor", "ego_pose", "sample", "sample_data", "scene", "sensor"):
        path = root / VERSION / f"{name}.json"
        records = json.loads(path.read_text(encoding="utf-8"))
        tables[name] = {record["token"]: record for record in records}
    return tables


def key_frames(tables):
    """Chỉ lấy bản ghi của hai cảm biến cần dùng ở các sample đã chú thích."""
    channels = {token: tables["sensor"][cal["sensor_token"]]["channel"]
                for token, cal in tables["calibrated_sensor"].items()}
    frames_by_sample = {}
    for frame in tables["sample_data"].values():
        channel = channels[frame["calibrated_sensor_token"]]
        if frame["is_key_frame"] and channel in ("LIDAR_TOP", "CAM_FRONT"):
            frames_by_sample.setdefault(frame["sample_token"], {})[channel] = frame
    return frames_by_sample


def select_samples(tables):
    """Chọn một sample ở giữa mỗi cảnh, theo thứ tự tên cảnh."""
    scenes = sorted(tables["scene"].values(), key=lambda scene: scene["name"])
    if len(scenes) != 10:
        raise ValueError("Cần dữ liệu v1.0-mini có đúng 10 cảnh")
    samples = list(tables["sample"].values())
    for scene in scenes:
        in_scene = sorted((s for s in samples if s["scene_token"] == scene["token"]),
                          key=lambda sample: sample["timestamp"])
        yield scene["name"], in_scene[len(in_scene) // 2]


def pose_matrix(record):
    """Ma trận từ quaternion w, x, y, z và độ tịnh tiến trong nuScenes."""
    quaternion = np.asarray(record["rotation"], dtype=float)
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])
    return frames.make_T(rotation, record["translation"])


def camera_speed(sample, frames_by_sample, ego_poses):
    first = frames_by_sample[sample["prev"] or sample["token"]]["CAM_FRONT"]
    last = frames_by_sample[sample["next"] or sample["token"]]["CAM_FRONT"]
    first_xy = np.asarray(ego_poses[first["ego_pose_token"]]["translation"][:2])
    last_xy = np.asarray(ego_poses[last["ego_pose_token"]]["translation"][:2])
    duration = (last["timestamp"] - first["timestamp"]) / 1_000_000.0
    return float(np.linalg.norm(last_xy - first_xy) / duration)


def compare_projections(root, lidar, image, calibrations, ego_poses):
    lidar_cal = calibrations[lidar["calibrated_sensor_token"]]
    cam_cal = calibrations[image["calibrated_sensor_token"]]
    T_B_L = pose_matrix(lidar_cal)
    T_C_B = frames.inv_T(pose_matrix(cam_cal))
    T_W_B_lidar = pose_matrix(ego_poses[lidar["ego_pose_token"]])
    T_W_B_camera = pose_matrix(ego_poses[image["ego_pose_token"]])

    # Phép chiếu cơ sở giả định ego-pose camera bằng ego-pose LiDAR.
    baseline = frames.chain(T_C_B, T_B_L)
    corrected = frames.chain(T_C_B, frames.inv_T(T_W_B_camera), T_W_B_lidar, T_B_L)
    points = np.fromfile(root / lidar["filename"], dtype="<f4").reshape(-1, 5)[:, :3]
    K = cam_cal["camera_intrinsic"]
    size = np.array([image["width"], image["height"]])
    pixel_pairs = []
    visible = np.ones(len(points), dtype=bool)
    for transform in (baseline, corrected):
        pixels, in_front = camera.project(K, frames.transform(transform, points))
        visible &= in_front & np.all((pixels >= 0) & (pixels < size), axis=1)
        pixel_pairs.append(pixels)
    original, compensated = (pixels[visible] for pixels in pixel_pairs)
    if not len(original):
        raise ValueError(f"Không có điểm chung trong ảnh {image['filename']}")
    displacement = np.linalg.norm(compensated - original, axis=1)
    return len(displacement), float(np.median(displacement))


def plot_vs_speed(rows, path):
    fig, ax = plt.subplots(figsize=(7.0, 4.2), layout="constrained")
    ax.scatter([row["ego_speed_m_s"] for row in rows],
               [row["median_pixel_shift"] for row in rows], color="#146e90", s=42)
    ax.set(xlabel="Tốc độ xe (m/s)", ylabel="Trung vị độ dời điểm (px)",
           title="nuScenes-mini · Ảnh hưởng của bù ego-motion lên phép chiếu")
    ax.grid(alpha=0.25)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataroot", type=Path, help="Thư mục chứa v1.0-mini/ và samples/")
    args = parser.parse_args()
    tables = load_tables(args.dataroot)
    frames_by_sample = key_frames(tables)
    rows = []
    for scene, sample in select_samples(tables):
        sample_frames = frames_by_sample[sample["token"]]
        lidar, image = sample_frames["LIDAR_TOP"], sample_frames["CAM_FRONT"]
        n_points, shift = compare_projections(args.dataroot, lidar, image,
                                              tables["calibrated_sensor"], tables["ego_pose"])
        rows.append({"scene": scene, "sample_token": sample["token"],
                     "camera_minus_lidar_ms": (image["timestamp"] - lidar["timestamp"]) / 1000.0,
                     "ego_speed_m_s": camera_speed(sample, frames_by_sample, tables["ego_pose"]),
                     "n_common_points": n_points, "median_pixel_shift": shift})

    result = {"dataset": VERSION, "n_samples": len(rows), "samples": rows,
              "median_of_sample_shifts_px": float(np.median([row["median_pixel_shift"] for row in rows]))}
    write_json(LAB / "results" / "stretch_ST1.json", result)
    plot_vs_speed(rows, LAB / "results" / "fig_stretch_ST1.png")
    print(f"ST1: {len(rows)} sample, trung vị các độ dời = {result['median_of_sample_shifts_px']:.3f} px")


if __name__ == "__main__":
    main()
