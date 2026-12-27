"""Mô phỏng VÒNG KÍN không cần robot, camera hay ROS: ảnh depth -> pose -> PID -> robot chạy -> ảnh mới.

  python -m camera3d_docking.tools.sim_docking                                # một lần, in kết quả
  python -m camera3d_docking.tools.sim_docking --runs 10 --scene row_load     # xuất phát ngẫu nhiên
  python -m camera3d_docking.tools.sim_docking --runs 10 --law smooth         # so với Park–Kuipers
  python -m camera3d_docking.tools.sim_docking --runs 10 --cam-yaw-error 1    # camera hiệu chuẩn sai 1°
  python -m camera3d_docking.tools.sim_docking --runs 10 --goal-x 0.3 --odom-drift 2
  python -m camera3d_docking.tools.sim_docking --runs 10 --lidar 3d-16        # lidar thay cho camera
  python -m camera3d_docking.tools.sim_docking --runs 10 --d435 typical       # nhiễu sát camera RealSense D435, chậm hơn
  python -m camera3d_docking.tools.sim_docking --runs 10 --way under          # như ứng dụng: fork, wheels, under, front

Có mô phỏng: nhiễu depth, camera 10 Hz trễ 0.1 s, động cơ trễ 0.15 s, bánh xe đo sai và odometry trôi
góc. KHÔNG mô phỏng: rung, trượt bánh khi phanh, sàn gồ ghề, lóa sáng — phải thử trên robot thật.
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field


# Vào vật như ứng dụng làm: (loại vật, chữ có trong tên mẫu vật, mẫu xe, chỗ gắn camera).
WAYS = {"fork": ("pallet", "", "Xe nâng có càng", (0.30, 0.40, 15.0)),
        "wheels": ("pallet", "", "Xe nâng, bánh dưới càng", (-0.90, 0.40, 15.0)),
        "under": ("legs", "chui gầm", "Xe thấp chui gầm", (0.42, 0.15, 0.0)),
        "front": ("box", "", "Xe thường, dừng trước vật", (0.30, 0.30, 10.0))}


@dataclass
class SimResult:
    state: str                      # DOCKED / FAILED
    message: str
    lateral_mm: float               # sai số THẬT lúc dừng, so với vật (không phải số robot tự đo)
    along_mm: float
    yaw_deg: float
    at_entry: tuple | None          # (lệch ngang mm, lệch góc °) khi còn cách đích ``entry`` mét
    seconds: float
    retries: int
    log: list = field(default_factory=list)   # (t, x, y, yaw thật, còn lại, lệch ngang, lệch góc, v, ω)


def simulate(template, law: str = "pid", scene: str = "clean", obj=(1.8, 0.0, 0.0),
             start=(0.0, 0.0, 0.0), goal=(-0.35, 0.0, 0.0), entry: float = 0.5, cam_fps: float = 10.0,
             latency: float = 0.1, motor_lag: float = 0.15, wheel_error: float = 0.01,
             odom_drift_deg_m: float = 0.5, cam_yaw_error_deg: float = 0.0,
             cam_mount=(0.25, 0.30, 10.0), seed: int = 0, fsm_params=None, pid_params=None,
             timeout: float = 90.0, lidar: str | None = None, boxes=None, noise=None, hold: float = 1.0) -> SimResult:
    """Chạy một lần docking. ``obj``/``start``: (x, y, yaw rad) của vật và robot trong world;
    ``cam_mount``: camera ở (x m, cao m, chúc xuống °). ``boxes``: hình khối của vật, bỏ trống là pallet EUR.
    ``noise``: nhiễu của camera, ví dụ ``core.stereo.LEVELS["typical"]``; bỏ trống là nhiễu trắng nhẹ.
    ``hold``: mất dấu thì giữ vị trí theo odometry bao nhiêu giây.
    ``lidar``: dùng loại lidar này thay cho camera, ở chỗ gắn của ``cameras.lidar.MOUNTS``; vòng quét bị méo theo
    đường robot thật sự chạy."""
    from dataclasses import replace

    import numpy as np

    from camera3d_docking.cameras.lidar import SyntheticLidar
    from camera3d_docking.cameras.virtual import SyntheticCamera
    from camera3d_docking.core.calibration import Mount
    from camera3d_docking.core.control import DockingFSM, DockState, FsmParams, path_error
    from camera3d_docking.core.geometry import T_from_xyz_yaw, inv_T, pose2d
    from camera3d_docking.core.lidar import LidarPipeline
    from camera3d_docking.core.pid import PidController
    from camera3d_docking.core.pipeline import DockingPipeline, OdomBuffer

    rng = np.random.default_rng(seed)
    if lidar:
        cam = SyntheticLidar(lidar, obj[0], obj[1], math.degrees(obj[2]), scene=scene, seed=seed, boxes=boxes)
        pipe = LidarPipeline(template, cam.model, replace(cam.mount, yaw_deg=cam_yaw_error_deg), goal=goal, hold=hold)
        cam_fps, truth = 10.0, OdomBuffer()
    else:
        cam = SyntheticCamera(obj[0], obj[1], math.degrees(obj[2]), scene=scene, seed=seed, mount=cam_mount, boxes=boxes,
                              **({} if noise is None else {"noise": noise}))
        pipe = DockingPipeline(template, Mount(cam.cam_x, 0.0, cam.cam_h, 0.0, math.degrees(cam.cam_pitch),
                                               cam_yaw_error_deg), goal, hold=hold)
    fsm = DockingFSM(params=fsm_params or FsmParams(),
                     controller=PidController(pid_params) if law == "pid" else None)
    scale = 1.0 + rng.normal(0.0, wheel_error)                   # bánh mòn: đo quãng đường sai vài %
    drift = math.radians(odom_drift_deg_m) * rng.choice((-1, 1))  # odometry trôi góc theo quãng đường
    T_goal = T_from_xyz_yaw(*obj[:2], 0.0, obj[2]) @ T_from_xyz_yaw(goal[0], goal[1], 0.0, goal[2])

    def true_error():
        x, y, yaw = pose2d(inv_T(T_from_xyz_yaw(*robot[:2], 0.0, robot[2])) @ T_goal)
        return path_error(x, y, yaw)

    dt, t, v, w = 0.05, 0.0, 0.0, 0.0
    robot, odom, buf = tuple(start), (0.0, 0.0, 0.0), OdomBuffer()
    pending, next_shot, at_entry, log = [], 0.0, None, []
    fsm.start(0.0)
    while t < timeout:
        buf.add(t, *odom)
        if lidar:
            truth.add(t, *robot)
        if t >= next_shot:                                       # chụp bây giờ, tới nơi sau ``latency``
            if lidar:
                cam.path = truth
                frame = cam.read(stamp=t)
            else:
                cam.robot_pose = robot
                frame = cam.read()
                frame.stamp = t
            pending.append((t + latency, frame))
            next_shot += 1.0 / cam_fps
        while pending and pending[0][0] <= t + 1e-9:
            frame = pending.pop(0)[1]
            pipe.update(frame, buf if lidar else buf.at(frame.stamp))
        fix = pipe.coordinates(odom, t)
        vc, wc = fsm.step(t, fix.goal if fix else None, fix.detection_age if fix else None)
        e = true_error()
        log.append((t, *robot, *e, vc, wc))
        if at_entry is None and e.remaining <= entry:
            at_entry = (1000.0 * e.lateral, math.degrees(e.heading))
        if fsm.state in (DockState.DOCKED, DockState.FAILED):
            break
        v += (vc - v) * dt / motor_lag
        w += (wc - w) * dt / motor_lag

        def move(p, dist, turn):
            a = p[2] + 0.5 * turn
            return p[0] + dist * math.cos(a), p[1] + dist * math.sin(a), p[2] + turn

        robot = move(robot, v * dt, w * dt)
        odom = move(odom, v * dt * scale, w * dt + drift * abs(v) * dt)
        t += dt
    e = true_error()
    return SimResult(fsm.state.value, fsm.message, 1000 * e.lateral, 1000 * e.remaining,
                     math.degrees(e.heading), at_entry, t, fsm.retries, log)


def dock_case(way: str, rng) -> dict:
    """Tham số của ``simulate`` để vào vật mẫu bằng xe mẫu: mọi con số lấy từ ``app.dock.plan``, như khi robot gọi mã vật.
    Bắt đầu ở chỗ ``plan`` bảo, lệch ngẫu nhiên trong mức ứng dụng còn cho vào."""
    from camera3d_docking.app import dock, objects

    kind, name, robot, mount = WAYS[way]
    sample = next(params for title, params in objects.KINDS[kind].presets if name in title)
    spec = objects.check({"name": kind, "kind": kind, "params": sample, "code": "X1"})
    car = {**{f.key: f.default for f in dock.ROBOT}, **dict(dock.ROBOTS)[robot]}
    model, face = objects.build(spec), 4.0
    plan = dock.plan(spec, model, car, mount[0])
    fsm = dock.Run(spec, plan, car).fsm
    turn = math.radians(dock.MAX_ANGLE)
    return {"template": model.template, "boxes": model.boxes, "obj": (face, 0.0, 0.0), "goal": (plan.goal, 0.0, 0.0),
            "start": (face + plan.start, rng.uniform(-dock.MAX_SIDE, dock.MAX_SIDE), rng.uniform(-turn, turn)),
            "cam_mount": mount, "fsm_params": fsm.p, "pid_params": fsm.controller.p, "hold": dock.HOLD, "timeout": 200.0}


def _job(job):
    from camera3d_docking.core.template import Template, resolve_template

    path, kwargs = job
    return simulate(**kwargs) if path is None else simulate(Template.load(resolve_template(path)), **kwargs)


def main(argv=None) -> int:
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()
    import os
    from multiprocessing import Pool

    import numpy as np

    from camera3d_docking.core.stereo import LEVELS

    ap = argparse.ArgumentParser(prog="sim_docking", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--law", choices=["pid", "smooth"], default="pid")
    ap.add_argument("--scene", default="clean", choices=["clean", "wall", "load", "row", "row_load"])
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--template", default="euro_pallet.npz")
    ap.add_argument("--way", choices=list(WAYS), help="vào vật mẫu bằng xe mẫu như ứng dụng làm: xỏ càng (wheels: xe có "
                    "bánh dưới càng), chui gầm, dừng trước mặt; tự chọn mẫu, chỗ bắt đầu, chỗ dừng và luật pid")
    ap.add_argument("--distance", type=float, default=1.8, help="robot tới mặt vật lúc đầu (m)")
    ap.add_argument("--goal-x", type=float, default=-0.35,
                    help="điểm dừng của base_link so với mặt vật (m); > 0: đi vào trong")
    ap.add_argument("--odom-drift", type=float, default=0.5, help="odometry trôi góc (°/m)")
    ap.add_argument("--cam-yaw-error", type=float, default=0.0, help="camera hiệu chuẩn sai yaw (°)")
    ap.add_argument("--latency", type=float, default=0.1, help="camera trễ (s)")
    ap.add_argument("--lidar", choices=["3d-16", "3d-32", "livox", "2d"], help="dùng lidar loại này thay cho camera")
    ap.add_argument("--d435", choices=list(LEVELS), help="nhiễu thành mảng, mép béo, lỗ như camera stereo thật")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    rng, jobs = np.random.default_rng(a.seed), []
    for k in range(a.runs):
        same = dict(scene=a.scene, odom_drift_deg_m=a.odom_drift, cam_yaw_error_deg=a.cam_yaw_error, latency=a.latency,
                    seed=a.seed + k, lidar=a.lidar, noise=LEVELS.get(a.d435))
        if a.way:
            jobs.append((None, {**dock_case(a.way, rng), **same}))
        else:
            start = (0.0, rng.uniform(-0.3, 0.3), math.radians(rng.uniform(-20, 20)))
            jobs.append((a.template, dict(law=a.law, obj=(a.distance, 0.0, 0.0), start=start,
                                          goal=(a.goal_x, 0.0, 0.0), **same)))
    if a.runs > 1 and a.jobs > 1:
        with Pool(min(a.jobs, a.runs)) as pool:
            results = pool.map(_job, jobs, chunksize=1)
    else:
        results = [_job(j) for j in jobs]
    sensor = f", lidar {a.lidar}" if a.lidar else f", nhiễu D435 {a.d435}" if a.d435 else ""
    if a.way:
        from camera3d_docking.app.objects import WAYS as TITLES

        print(f"{dict(TITLES).get(a.way, 'Xỏ càng')}, mẫu “{WAYS[a.way][2]}”. Chỗ bắt đầu, chỗ dừng do ứng dụng tính.")
    print(f"Luật {'pid' if a.way else a.law}, cảnh {a.scene}{sensor}. "
          "Sai số là vị trí THẬT của robot so với đích.")
    print(f"{'xuất phát y, yaw':>18} | {'kết quả':<7} {'thử lại':>7} {'giây':>5} | "
          f"{'còn 0.5 m: ngang, góc':>22} | {'lúc dừng: ngang, dọc, góc':>28}")
    for (_, k), r in zip(jobs, results):
        entry = f"{r.at_entry[0]:+6.1f} mm {r.at_entry[1]:+6.2f}°" if r.at_entry else "-"
        print(f"{100 * k['start'][1]:+8.0f} cm {math.degrees(k['start'][2]):+5.0f}° | {r.state:<7} "
              f"{r.retries:>7} {r.seconds:5.1f} | {entry:>22} | "
              f"{r.lateral_mm:+6.1f} mm {r.along_mm:+6.1f} mm {r.yaw_deg:+6.2f}°")
    ok = [r for r in results if r.state == "DOCKED"]
    print(f"Dock xong {len(ok)}/{len(results)}")
    if len(ok) > 1:
        print(f"Lệch lớn nhất lúc dừng: ngang {max(abs(r.lateral_mm) for r in ok):.1f} mm, "
              f"góc {max(abs(r.yaw_deg) for r in ok):.2f}°")
    return 0 if len(ok) == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
