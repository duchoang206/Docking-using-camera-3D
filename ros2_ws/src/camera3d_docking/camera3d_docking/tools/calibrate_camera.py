"""Tìm vị trí và góc của camera hoặc lidar trên robot (base_link -> cảm biến).

1. Robot đứng yên trên sàn phẳng. Đặt một pallet trống cách robot 1.2-2 m, thẳng trước camera.
2. Kéo thước từ base_link (giữa trục hai bánh) tới HAI GÓC TRƯỚC của pallet, ngang mặt sàn:
   x = tới trước, y = sang trái (bên phải ghi số âm).
3. Chạy một trong hai lệnh, không cần ROS hoặc từ cloud do ROS lưu:

  python -m camera3d_docking.tools.calibrate_camera --camera realsense \\
        --corners 1.500 0.400 1.500 -0.400 -o mount.json

  ros2 run camera3d_docking cloud_saver --ros-args -r points:=<topic> -p count:=20 \\
        -p base_frame:=<frame_id của cloud>
  ros2 run camera3d_docking calibrate_camera --pcd cloud_*.pcd \\
        --corners 1.500 0.400 1.500 -0.400 -o mount.json

  Lidar: ghi vài giây lúc xe đứng yên, bằng nút "Tải dữ liệu vài giây cuối" của ứng dụng hoặc cloud_saver, rồi
  python -m camera3d_docking.tools.calibrate_camera --lidar 3d-16 --file ghi-lidar.npz \\
        --corners 1.500 0.400 1.500 -0.400 -o mount.json
  Lidar 2D không thấy sàn: thêm --height 0.06, độ cao từ sàn tới tia quét.

Chưa có pallet: --floor-only chỉ tìm roll, pitch và độ cao từ mặt sàn.
"""
from __future__ import annotations

import argparse
import sys


def main(argv=None) -> int:
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()
    import glob
    import math
    from itertools import islice

    import numpy as np

    from camera3d_docking.cameras import CameraError
    from camera3d_docking.core.calibration import calibrate, find_floor, pose_from_corners
    from camera3d_docking.core.estimator import DockPoseEstimator, EstimatorParams
    from camera3d_docking.core.fileio import read_pcd
    from camera3d_docking.core.geometry import R_LINK_FROM_OPTICAL
    from camera3d_docking.core.lidar import MODELS, calibrate_lidar
    from camera3d_docking.core.template import Template, resolve_template
    from camera3d_docking.tools.live import add_camera_args, add_lidar_args, load_file, open_from_args

    ap = argparse.ArgumentParser(prog="calibrate_camera", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap, default="realsense")
    add_lidar_args(ap)
    ap.add_argument("--height", type=float, metavar="M", help="lidar 2D: độ cao từ sàn tới tia quét (m)")
    ap.add_argument("--pcd", nargs="+", help="cloud .pcd trong frame quang học (thay cho --camera)")
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument("--corners", type=float, nargs=4, metavar=("XT", "YT", "XP", "YP"),
                      help="góc trước TRÁI rồi góc trước PHẢI của vật (m), nhìn từ robot")
    what.add_argument("--object-pose", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                      help="tâm mặt trước vật và hướng của nó")
    what.add_argument("--floor-only", action="store_true")
    ap.add_argument("--frames", type=int, help="số khung hoặc vòng quét dùng để tính (camera: 20, lidar: 100)")
    ap.add_argument("-o", "--output", help="file JSON, dùng với live --mount")
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])
    flat = a.lidar and MODELS[a.lidar].planar
    if flat and (a.floor_only or not a.height):
        ap.error("lidar 2D không thấy sàn: đo độ cao từ sàn tới tia quét rồi thêm --height, ví dụ --height 0.06")
    template = load_file("--template", lambda f: Template.load(resolve_template(f)), a.template)

    try:
        if a.pcd:
            files = [f for p in a.pcd for f in sorted(glob.glob(p)) or [p]]   # Windows không tự nở *
            clouds = [np.c_[d["x"], d["y"], d["z"]] for d in map(read_pcd, files)]
        else:
            clouds = []
            with open_from_args(a) as cam:
                print(f"{'Lidar' if a.lidar else 'Camera'}: {cam.name}. Giữ yên robot và vật...")
                frames = islice(cam, a.frames or (100 if a.lidar else 20))
                stride = a.stride or EstimatorParams.for_object(template).stride
                clouds = list(frames) if a.lidar else [f.cloud(stride) for f in frames]
    except (CameraError, OSError) as ex:
        print(f"[x] {ex}")
        return 1

    if a.floor_only:
        if a.lidar:                               # một vòng quét quá ít điểm sàn
            floors = [find_floor(np.vstack([f.points for f in clouds]))]
        else:
            floors = [find_floor(np.asarray(c).reshape(-1, 3) @ R_LINK_FROM_OPTICAL.T) for c in clouds]
        floors = np.array([f for f in floors if f is not None])
        if not len(floors):
            print("[x] Không thấy mặt sàn: cảm biến phải nhìn thấy sàn trống phía trước.")
            return 1
        roll, pitch, h = floors.mean(axis=0)
        print(f"Từ mặt sàn ({len(clouds)} {'vòng quét' if a.lidar else 'khung'}): cao {h:.4f} m, roll "
              f"{math.degrees(roll):+.2f}°, pitch {math.degrees(pitch):+.2f}° (dương = chúc xuống). "
              "Còn thiếu x, y, yaw: đo pallet rồi chạy lại với --corners.")
        return 0

    pose = (pose_from_corners(a.corners[:2], a.corners[2:]) if a.corners
            else (a.object_pose[0], a.object_pose[1], math.radians(a.object_pose[2])))
    if a.corners:
        width = float(np.ptp(template.points[:, 1]))
        measured = math.dist(a.corners[:2], a.corners[2:])
        if abs(width - measured) > 0.02:
            print(f"[x] Hai góc cách nhau {measured:.3f} m nhưng mặt trước template rộng {width:.3f} m: "
                  "đo lại, hoặc chọn đúng --template.")
            return 1
    print(f"Vật ở x={pose[0]:.3f} y={pose[1]:+.3f} yaw={math.degrees(pose[2]):+.2f}° trong base_link.")
    if a.lidar:
        try:
            mount, std, skipped = calibrate_lidar(clouds, template, MODELS[a.lidar], pose, a.height, a.scans)
        except ValueError as ex:                  # lidar 2D: độ cao đã nhập không trúng vật
            print(f"[x] {ex}")
            return 1
        total = max(1, len(clouds) // a.scans)
    else:
        mount, std, skipped = calibrate(clouds, DockPoseEstimator(template), pose)
        total = len(clouds)
    for reason in sorted(set(skipped)):
        print(f"[!] Bỏ {skipped.count(reason)}/{total} lần đo — {reason}")
    if mount is None:
        print("[x] Không lần đo nào dùng được.")
        return 1
    names = ("x (m)", "y (m)", "z (m)", "roll (°)", "pitch (°)", "yaw (°)")
    values = (mount.x, mount.y, mount.z, mount.roll_deg, mount.pitch_deg, mount.yaw_deg)
    print(f"Kết quả từ {total - len(skipped)} lần đo:")
    for name, v, s in zip(names, values, std):
        print(f"  {name:<10} {v:+9.4f}   (dao động giữa các lần ±{s:.4f})")
    if len(skipped) > total / 2 or std[5] > 0.3 or max(std[:3]) > 0.01:
        print("[!] Các lần đo lệch nhau nhiều hoặc bị bỏ quá nửa: đặt vật gần hơn, dọn vật xung quanh, "
              "rồi chạy lại.")
    if a.output:
        mount.save(a.output)
        print(f"Đã lưu -> {a.output}")
    if a.lidar:
        print("Lệnh TF cho ROS 2 (thay <frame của lidar> bằng frame_id trong dữ liệu của nó):")
        print("  " + mount.ros_command('"<frame của lidar>"'))
    else:
        print("Lệnh TF cho ROS 2 (camera_link phải trùng frame depth, đúng với RealSense):")
        print("  " + mount.ros_command())
    print("Kiểm tra: dời vật sang chỗ khác, đo lại, và so với kết quả của `live --mount ...`.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
