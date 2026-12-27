"""Benchmark độ chính xác + thời gian xử lý trên dữ liệu tổng hợp có ground-truth.

Chạy trên CHÍNH máy tính của robot để biết có đủ nhanh không:
    ros2 run camera3d_docking benchmark            # đầy đủ
    ros2 run camera3d_docking benchmark --quick    # nhanh
    ros2 run camera3d_docking benchmark --scene row_load   # pallet chở hàng, kẹp giữa hai chồng hàng
    ros2 run camera3d_docking benchmark --scene solid      # KHÔNG có vật, chỉ có thùng đặc cùng cỡ
    ros2 run camera3d_docking benchmark --lidar 3d-16      # lidar thay cho camera (3d-16, 3d-32, livox, 2d)
    ros2 run camera3d_docking benchmark --d435 typical     # nhiễu sát camera RealSense D435 (good, typical, poor)
    ros2 run camera3d_docking benchmark --do-kiem do-goc-lech.zip   # HÌNH THẬT đã ghi ở trang Đo kiểm, so với thước
"""
from __future__ import annotations

import argparse
import sys


def lidar_trial(pipe, lidar, scans: int = 10):
    """Lidar đứng yên quét ``scans`` vòng: (kết quả ở vòng cuối, ms của vòng đầu, ms mỗi vòng về sau)."""
    import time

    import numpy as np

    pipe.reset()
    ms = []
    for _ in range(scans):
        frame = lidar.read()
        t0 = time.perf_counter()
        det = pipe.update(frame)
        ms.append(1000 * (time.perf_counter() - t0))
    return det, ms[0], float(np.median(ms[1:]))


def rescore(where) -> int:
    """Đo lại các lần đo kiểm đã ghi hình bằng chương trình hiện tại, đặt cạnh kết quả lúc đo."""
    from camera3d_docking.app import check

    def show(r):
        if r is None:
            return "không còn hình"
        error, std = check.vn(r["angle"]["error"], 2, True), check.vn(r["angle"]["std"], 2)
        return f"{error or '?':>6}° ±{std or '?':<5} {100 * r['share']:3.0f}% {'đạt' if r['passed'] else '-':<3}"

    print("Góc sai so với thước, độ dao động, tỷ lệ nhận ra vật\n"
          f"{'lúc':<16} {'góc thật':>8} | {'lúc đo':<23} | {'bây giờ':<23} | vật, ghi chú")
    pairs = []
    for old, new in check.again(where):
        true = check.vn(old["angle"]["true"], 2)
        true = "vật khác" if old.get("other") else true + "°" if true else "?"
        print(f"{old['time'][:16]:<16} {true:>8} | {show(old):<23} | {show(new):<23} | "
              f"{old['object']}{', ' + old['note'] if old['note'] else ''}")
        if new is not None:
            pairs.append((old, new))
    if not pairs:
        print("Chưa có lần đo kiểm nào kèm hình.")
        return 1
    judged = [(a, b) for a, b in pairs if a["passed"] is not None]
    print("-" * 64 + f"\nĐạt: lúc đo {sum(a['passed'] for a, _ in judged)}/{len(judged)}, "
          f"bây giờ {sum(bool(b['passed']) for _, b in judged)}/{len(judged)}")
    errors = [(abs(a["angle"]["error"]), abs(b["angle"]["error"])) for a, b in pairs
              if a["angle"]["error"] is not None and b["angle"]["error"] is not None]
    if errors:
        was, now = zip(*errors)
        print(f"Góc sai trung bình: lúc đo {check.vn(sum(was) / len(was), 2)}°, bây giờ {check.vn(sum(now) / len(now), 2)}°; "
              f"nhiều nhất: {check.vn(max(was), 2)}°, bây giờ {check.vn(max(now), 2)}°")
    return 0


def main(argv=None) -> int:
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()
    import time

    import numpy as np

    from camera3d_docking.cameras.lidar import MOUNTS, ROOM, SyntheticLidar
    from camera3d_docking.cameras.virtual import SyntheticCamera
    from camera3d_docking.core import estimator as est_mod
    from camera3d_docking.core import geometry as g
    from camera3d_docking.core import shapes as s
    from camera3d_docking.core import synthetic as syn
    from camera3d_docking.core import template as tp
    from camera3d_docking.core.cloud import finite_points
    from camera3d_docking.core.lidar import MODELS, LidarPipeline
    from camera3d_docking.core.stereo import LEVELS

    ap = argparse.ArgumentParser(description="Benchmark ước lượng pose docking")
    ap.add_argument("--quick", action="store_true", help="ít kịch bản hơn")
    ap.add_argument("--object", choices=["pallet", "rack", "vdock"], default="pallet")
    ap.add_argument("--scene", default="clean",
                    choices=["clean", "wall", "load", "row", "row_load", "solid"],
                    help="vật xung quanh; solid = thay vật bằng thùng đặc cùng cỡ (phải bị từ chối)")
    ap.add_argument("--lidar", choices=list(MODELS), help="dùng lidar loại này thay cho camera, gộp 10 vòng quét")
    ap.add_argument("--noise-quad", type=float, default=0.002, help="camera: σ(z)=0.001+q·z² (m)")
    ap.add_argument("--d435", choices=list(LEVELS), help="nhiễu thành mảng, mép béo, lỗ như camera stereo thật, "
                    "thay cho nhiễu trắng: điều kiện tốt, thường, xấu")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--do-kiem", metavar="THƯ_MỤC|ZIP", help="chấm lại hình thật đã ghi ở trang Đo kiểm: thư mục dữ liệu của "
                    "ứng dụng, hoặc file .zip tải từ trang đó")
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])
    if args.do_kiem:
        return rescore(args.do_kiem)

    boxes = {"pallet": s.euro_pallet_boxes, "rack": s.rack_boxes, "vdock": s.v_dock_boxes}[args.object]()
    t0 = time.perf_counter()
    tpl = tp.template_from_boxes(boxes, args.object)
    est = (LidarPipeline(tpl, MODELS[args.lidar], MOUNTS[args.lidar]) if args.lidar
           else est_mod.DockPoseEstimator(tpl))
    print(f"Khởi tạo template ({len(tpl.points)} điểm) + estimator: {time.perf_counter() - t0:.2f} s")

    dims = {"depth": float(tpl.points[:, 0].max()), "width": float(np.ptp(tpl.points[:, 1])),
            "height": float(tpl.points[:, 2].max())}
    solid = args.scene == "solid"
    block = [s.Box((dims["depth"] / 2, 0.0, dims["height"] / 2),
                   (dims["depth"], dims["width"], dims["height"]))]

    dists = [1.2, 2.0] if args.quick else [1.0, 1.5, 2.0, 2.5]
    yaws = [-20, 0, 20] if args.quick else [-30, -15, 0, 15, 30]
    lats = [0.0] if args.quick else [0.0, 0.25]
    rng = np.random.default_rng(args.seed)
    noise = s.DepthNoise(0.001, args.noise_quad)
    rows = []
    print(f"{'x':>5} {'y':>5} {'yaw':>5} | {'trạng thái':<11} {'Δpos(cm)':>8} {'Δyaw(°)':>7} "
          f"| {'tìm(ms)':>7} {'bám(ms)':>7}")
    for d in dists:
        for yaw in yaws:
            for lat in lats:
                extra = ([] if solid
                         else syn.warehouse_clutter(args.scene, d, lat, np.radians(yaw), **dims))
                seen = block if solid else boxes
                if args.lidar:
                    lidar = SyntheticLidar(args.lidar, d, lat, yaw, boxes=seen, seed=int(rng.integers(1 << 30)))
                    lidar.extra = extra + ROOM
                    det, search, track = lidar_trial(est, lidar)
                else:
                    if args.d435:
                        cam = SyntheticCamera(d, lat, yaw, boxes=seen, noise=LEVELS[args.d435],
                                              seed=int(rng.integers(1 << 30)))
                        cam.extra, T = extra, cam.T_base_optical
                        P = g.transform_points(T, finite_points(cam.read().cloud().reshape(-1, 3)))
                    else:
                        sc = syn.render_scene([(seen, d, lat, np.radians(yaw))], extra_boxes=extra, noise=noise, rng=rng)
                        P, T = sc["points_base"], sc["T_base_optical"]
                    est.reset()
                    det = est.process(P, T[:3, 3], R_base_optical=T[:3, :3])
                    prior = g.T_from_xyz_yaw(d + 0.02, lat - 0.02, 0.0, np.radians(yaw + 1.0))
                    det_t = est.process(P, T[:3, 3], prior_T_base_obj=prior, R_base_optical=T[:3, :3])
                    search, track = det.timings["total"], det_t.timings["total"]
                if det.T_base_obj is not None:
                    x, y, t = g.pose2d(det.T_base_obj)
                    dp = 100 * np.hypot(x - d, y - lat)
                    dy = abs(np.degrees(g.wrap_angle(t - np.radians(yaw))))
                else:
                    dp, dy = float("nan"), float("nan")
                rows.append((det.status.value, dp, dy, search, track))
                print(f"{d:5.2f} {lat:5.2f} {yaw:5d} | {det.status.value:<11} {dp:8.2f} {dy:7.2f} "
                      f"| {search:7.1f} {track:7.1f}")
    ok = [r for r in rows if r[0] == "OK"]
    print("-" * 64)
    wrong = [r for r in ok if solid or r[1] > 2.0 or r[2] > 2.0]
    print(f"Nhận (OK): {len(ok)}/{len(rows)}, trong đó nhận SAI (lệch > 2 cm hoặc > 2°): {len(wrong)}")
    if ok and not solid:
        dp = np.array([r[1] for r in ok])
        dy = np.array([r[2] for r in ok])
        print(f"Sai số vị trí : trung vị {np.median(dp):.2f} cm, P95 {np.percentile(dp, 95):.2f} cm")
        print(f"Sai số hướng  : trung vị {np.median(dy):.2f}°,  P95 {np.percentile(dy, 95):.2f}°")
    print(f"Thời gian     : tìm kiếm TB {np.mean([r[3] for r in rows]):.1f} ms, "
          f"bám TB {np.mean([r[4] for r in rows]):.1f} ms / {'vòng quét' if args.lidar else 'khung'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
