"""Tạo lại các hình của knowledge/XU_LY_LIDAR.md bằng chính code của gói (không cần ROS).

Cần thêm matplotlib. Chạy từ thư mục gốc của repo:

    python knowledge/lidar/figs.py            # tất cả, khoảng 10 phút: hình 4 và 7 đo hàng nghìn vòng quét
    python knowledge/lidar/figs.py 3 5        # chỉ hình 3 và 5
"""
import math
import os
import sys
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ros2_ws/src/camera3d_docking"))

from camera3d_docking._env import ensure_clean_python  # noqa: E402

ensure_clean_python()                               # trước khi import numpy
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Arc, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle  # noqa: E402
from matplotlib.ticker import ScalarFormatter  # noqa: E402

from camera3d_docking.cameras.lidar import MOUNTS, SyntheticLidar  # noqa: E402
from camera3d_docking.core import geometry as g  # noqa: E402
from camera3d_docking.core import lidar  # noqa: E402
from camera3d_docking.core import shapes as s  # noqa: E402
from camera3d_docking.core.estimator import Status  # noqa: E402
from camera3d_docking.core.pipeline import OdomBuffer  # noqa: E402
from camera3d_docking.core.template import Template, resolve_template  # noqa: E402
from camera3d_docking.tools.benchmark import lidar_trial  # noqa: E402

INK, SOFT, GRID, WASH = "#191919", "#666666", "#e4e4e4", "#f4f4f4"
BLUE, ORANGE, AQUA, PLUM = "#257de0", "#f47230", "#00b894", "#b03b8d"      # người mù màu vẫn phân biệt được từng cặp
plt.rcParams.update({
    "font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
    "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "xtick.major.size": 0, "ytick.major.size": 0,
    "lines.linewidth": 2, "lines.solid_capstyle": "round", "legend.frameon": False, "savefig.dpi": 160,
    "axes.titlesize": 11, "axes.titlelocation": "left", "axes.titleweight": "bold"})
TPL = Template.load(resolve_template("euro_pallet.npz"))
NAMES = {"3d-16": "Lidar 3D 16 tia", "3d-32": "Lidar 3D 32 tia", "livox": "Livox", "2d": "Lidar 2D"}
LOOKS = {k: dict(color=c, marker=m, ms=7, mec="white", mew=1.0, label=NAMES[k])
         for k, c, m in (("3d-16", BLUE, "o"), ("3d-32", AQUA, "s"), ("livox", PLUM, "^"), ("2d", ORANGE, "D"))}


class Comma(ScalarFormatter):
    """Số trên trục viết kiểu Việt: 0,5 thay vì 0.5."""

    def __call__(self, x, pos=None):
        return super().__call__(x, pos).replace(".", ",")


def save(fig, name):
    for axis in (a for ax in fig.axes for a in (ax.xaxis, ax.yaxis, getattr(ax, "zaxis", None)) if a is not None):
        if type(axis.get_major_formatter()) is ScalarFormatter:
            axis.set_major_formatter(Comma())
    fig.savefig(HERE / name, facecolor="white", bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("đã vẽ", name)


def arrow(ax, a, b):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=13, color=SOFT, lw=1.4, shrinkA=0, shrinkB=0))


def legend_box(ax, **kw):
    ax.legend(fontsize=9.5, facecolor="white", frameon=True, edgecolor="none", framealpha=0.9, **kw)


def outline(ax, x, y, yaw, depth, width, **kw):
    P = g.transform_points(g.T_from_xyz_yaw(x, y, 0, yaw), np.array(
        [[0, -width / 2, 0], [depth, -width / 2, 0], [depth, width / 2, 0], [0, width / 2, 0]], float))
    ax.add_patch(Polygon(P[:, :2], closed=True, **kw))


def pallet_plan(ax, x, y, yaw, color="#d9d9d9"):
    """Pallet nhìn từ trên: viền ngoài + 9 khối gỗ."""
    outline(ax, x, y, yaw, 1.2, 0.8, facecolor=WASH, edgecolor="#bdbdbd", lw=1)
    T = g.T_from_xyz_yaw(x, y, 0, yaw)
    for bx in (0.0, 0.5275, 1.055):
        for by, w in ((-0.35, 0.10), (0.0, 0.145), (0.35, 0.10)):
            c = g.transform_points(T, np.array([[bx, by, 0]]))[0]
            outline(ax, c[0], c[1], yaw, 0.145, w, facecolor=color, edgecolor="none")


def room_plan(ax, boxes):
    for b in boxes:
        ax.add_patch(Rectangle((b.center[0] - b.size[0] / 2, b.center[1] - b.size[1] / 2), b.size[0], b.size[1],
                               facecolor="#e2e2e2"))


def lidar_dot(ax, x, label_at):
    ax.plot(x, 0, "o", ms=9, color=INK, mec="white", mew=1.5, zorder=5)
    ax.text(*label_at, "lidar", ha="center", va="center", size=9.5)


def sweep(kind, pose, stamp=0.0, odom=None, seed=0, boxes=None, extra=(), mount=None):
    """Một vòng quét 120° phía trước xe, nhìn vật ở ``pose``: (vòng quét, các điểm trong hệ của xe)."""
    model, mount = lidar.MODELS[kind], mount or MOUNTS[kind]
    if not model.planar:
        model = replace(model, azimuth_range=120.0, rays=model.rays // 3)
    scene = s.place_boxes(s.euro_pallet_boxes() if boxes is None else boxes, *pose) + list(extra)
    f = lidar.simulate(model, mount, scene, stamp, odom, np.random.default_rng(seed))
    return f, g.transform_points(mount.T_base_link(), np.asarray(f.points, float))


def _trials(job):
    """Pallet đứng ngẫu nhiên cách lidar ``distance`` m, lệch tới 25 cm và 20°: sai số (dọc mm, ngang mm, góc °) của
    những lần nhận được."""
    kind, distance, scans, n, seed = job
    pipe = lidar.LidarPipeline(TPL, lidar.MODELS[kind], MOUNTS[kind], scans)
    rng, out = np.random.default_rng(seed), []
    for _ in range(n):
        x = MOUNTS[kind].x + distance + rng.uniform(-0.05, 0.05)
        y, a = rng.uniform(-0.25, 0.25), rng.uniform(-20, 20)
        source = SyntheticLidar(kind, x, y, a, seed=int(rng.integers(1 << 30)))
        det = lidar_trial(pipe, source, max(2, scans))[0]
        if det.status == Status.OK:
            X = g.pose2d(det.T_base_obj)
            out.append((1000 * (X[0] - x), 1000 * (X[1] - y), math.degrees(X[2]) - a))
    return np.array(out).reshape(-1, 3)


def measure(cases, n):
    """{(loại, cự ly, số vòng): |sai số| của từng lần nhận được}, mỗi ô ``n`` lần."""
    parts = [(*c, n // 4, 100 * k + j) for k, c in enumerate(cases) for j in range(4)]
    with Pool(max(1, (os.cpu_count() or 2) // 2)) as pool:
        out = pool.map(_trials, parts, chunksize=1)
    return {c: np.abs(np.vstack(out[4 * k:4 * k + 4])) for k, c in enumerate(cases)}


def fig1():
    steps = [("1", "Đọc vòng quét", "topic ROS, file, SDK\n→ điểm và giờ đo", "ros/conversions.py, cameras/lidar.py"),
             ("2", "Khử méo", "xe chạy trong lúc quét:\nđưa mọi điểm về một lúc", "core/lidar.py: deskew"),
             ("3", "Gộp vòng quét", "10 vòng, bù đường xe đi,\nlấy trung bình cùng hướng",
              "core/lidar.py: ScanBuffer"),
             ("4", "Tìm vật", "như với camera; lidar 2D\nthì so với một lát cắt", "core/search.py, registration.py"),
             ("5", "Hỏi từng tia", "tia có lọt vào hốc?\ncó xuyên qua gỗ?", "core/rays.py: RayView"),
             ("6", "Giữ vị trí", "vật sát quá, lidar không\nđo được: dùng odometry", "core/pipeline.py")]
    fig, ax = plt.subplots(figsize=(12.6, 4.7))
    ax.set(xlim=(0, 12.6), ylim=(0.2, 4.9))
    ax.axis("off")
    W, H, X, Y = 3.55, 1.55, [0.05, 4.5, 8.95], [3.2, 0.75]
    at = []
    for k, (n, title, what, code) in enumerate(steps):
        x, y = X[k % 3], Y[k // 3]
        ax.add_patch(FancyBboxPatch((x, y), W, H, boxstyle="round,pad=0,rounding_size=0.08", facecolor=WASH,
                                    edgecolor="none"))
        ax.add_patch(plt.Circle((x + 0.24, y + H - 0.27), 0.155, color=BLUE))
        ax.text(x + 0.24, y + H - 0.28, n, color="white", ha="center", va="center", weight="bold", size=10)
        ax.text(x + 0.48, y + H - 0.27, title, va="center", weight="bold", size=10)
        ax.text(x + 0.12, y + 0.72, what, va="center", size=9.8, linespacing=1.35)
        ax.text(x + 0.12, y + 0.17, code, va="center", size=7.8, color=SOFT, family="monospace")
        at.append((x, y))
    for k in (0, 1, 3, 4):
        arrow(ax, (at[k][0] + W + 0.08, at[k][1] + H / 2), (at[k + 1][0] - 0.08, at[k + 1][1] + H / 2))
    ax.plot([X[2] + W / 2, X[2] + W / 2, X[0] + W / 2], [Y[0] - 0.05, 2.75, 2.75], color=SOFT, lw=1.4)
    arrow(ax, (X[0] + W / 2, 2.75), (X[0] + W / 2, Y[1] + H + 0.05))
    ax.plot([X[2] + W / 2] * 2, [Y[1] - 0.05, 0.5], color=SOFT, lw=1.4)
    ax.text(X[2] + W / 2, 0.33, "góc lệch, tọa độ → ứng dụng, PID, Nav2", ha="center", va="center", size=9.8)
    save(fig, "01-ban-do.png")


def fig2():
    """Cùng một pallet cách 1,5 m, nhìn thẳng từ phía trước: mỗi loại lidar chấm được bao nhiêu điểm lên mặt trước."""
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 3.7), gridspec_kw=dict(hspace=0.75, wspace=0.1))
    pose = (1.75, 0.0, 0.0)                                       # lidar nằm trước tâm xe 0,25 m
    for ax, kind in zip(axes.flat, NAMES):
        for b in s.euro_pallet_boxes():
            if b.center[0] - b.size[0] / 2 < 0.02:
                ax.add_patch(Rectangle((-b.center[1] - b.size[1] / 2, b.center[2] - b.size[2] / 2), b.size[1],
                                       b.size[2], facecolor="#dcdcdc", edgecolor="none"))
        P = [sweep(kind, pose, seed=k)[1] for k in range(10)]
        hit = [Q[(np.abs(Q[:, 0] - pose[0]) < 0.06) & (np.abs(Q[:, 1]) < 0.45) & (np.abs(Q[:, 2] - 0.086) < 0.074)]
               for Q in P]
        merged, one = np.vstack(hit[1:]), hit[0]
        ax.scatter(-merged[:, 1], merged[:, 2], s=3, c="#9cc4f2", linewidths=0, label="10 vòng gộp lại")
        ax.scatter(-one[:, 1], one[:, 2], s=9, c=BLUE, linewidths=0, label="một vòng quét")
        ax.axhline(0, color="#9a9a9a", lw=1)
        ax.set(xlim=(-0.52, 0.52), ylim=(-0.012, 0.19), yticks=[0, 0.1], xticks=[-0.4, 0, 0.4])
        ax.set_aspect("equal")
        ax.set_title(f"{NAMES[kind]}: {np.mean([len(h) for h in hit]):.0f} điểm mỗi vòng", size=10.5)
    axes[1, 0].set(xlabel="ngang (m)", ylabel="cao (m)")
    axes[1, 1].legend(loc="upper center", bbox_to_anchor=(0.5, -0.38), ncol=2, markerscale=2.5, fontsize=9.5,
                      handletextpad=0.2)
    save(fig, "02-bon-loai-lidar.png")


def fig3():
    """Xe vừa chạy vừa xoay trong 0,1 giây của một vòng quét."""
    speed, turn, truth = 0.5, math.radians(45.0), OdomBuffer(seconds=10.0)
    for t in np.arange(-0.3, 0.3, 0.01):
        a = turn * t
        truth.add(t, speed / turn * math.sin(a), speed / turn * (1 - math.cos(a)), a)
    mount, pose = MOUNTS["2d"], (1.9, 0.1, math.radians(6.0))
    walls = [s.Box((3.6, 0.0, 1.0), (0.1, 4.0, 2.0)), s.Box((1.6, 1.6, 1.0), (4.0, 0.1, 2.0)),
             s.Box((1.6, -1.5, 1.0), (4.0, 0.1, 2.0))]
    f, raw = sweep("2d", pose, 0.0, truth, seed=2, extra=walls)
    good = g.transform_points(mount.T_base_link(), np.asarray(lidar.deskew(f, truth, mount).points, float))
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.6, 4.4), gridspec_kw=dict(wspace=0.16, width_ratios=[1.12, 1]))
    for q in (ax, bx):
        room_plan(q, walls)
        pallet_plan(q, *pose)
        q.set_aspect("equal")
    ax.scatter(raw[:, 0], raw[:, 1], s=5, c=ORANGE, linewidths=0, zorder=3)
    lidar_dot(ax, mount.x, (mount.x + 0.24, -0.02))
    ax.set(xlim=(0.0, 3.8), ylim=(-1.62, 1.72), xlabel="x (m), nhìn từ trên xuống", ylabel="y (m)")
    ax.set_title("Để nguyên: tường nghiêng đi, pallet lệch chỗ")
    for P, color, name in ((raw, ORANGE, "để nguyên"), (good, BLUE, "đã khử méo")):
        bx.scatter(P[:, 0], P[:, 1], s=16, c=color, linewidths=0, zorder=3, label=name)
    bx.set(xlim=(1.74, 2.32), ylim=(-0.36, 0.62), xlabel="x (m)")
    bx.set_title("Phóng to hàng khối gỗ đầu tiên")
    legend_box(bx, loc="upper right", markerscale=1.6)
    near = [P[(np.abs(P[:, 0] - 1.9) < 0.12) & (np.abs(P[:, 1]) < 0.6)] for P in (raw, good)]
    print(f"  cả cụm lệch {1000 * (near[0][:, 1].mean() - near[1][:, 1].mean()):.0f} mm sang bên")
    save(fig, "03-khu-meo.png")


def fig4():
    """Gộp vòng quét: mặt trước vật hết nhòe, góc chính xác hơn."""
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.6, 3.9), gridspec_kw=dict(width_ratios=[1.15, 1], wspace=0.2))
    kind, pose = "3d-16", (1.75, 0.0, 0.0)
    buffer = lidar.ScanBuffer(MOUNTS[kind], 10, lidar.MODELS[kind].noise)
    for k in range(10):
        f, one = sweep(kind, pose, 0.1 * k, seed=k)
        merged = buffer.add(f)
    many = g.transform_points(MOUNTS[kind].T_base_link(), merged.points)
    for P, color, name in ((one, ORANGE, "một vòng quét"), (many, BLUE, "10 vòng gộp lại, lấy trung bình")):
        P = P[(np.abs(P[:, 0] - pose[0]) < 0.06) & (np.abs(P[:, 1]) < 0.4) & (P[:, 2] > 0.02) & (P[:, 2] < 0.15)]
        ax.scatter(P[:, 1], 1000 * (P[:, 0] - pose[0]), s=9, c=color, linewidths=0, label=name)
        print(f"  {name}: lệch chuẩn {1000 * P[:, 0].std():.1f} mm")
    ax.axhline(0, color="#9a9a9a", lw=1)
    ax.set(xlim=(-0.42, 0.42), ylim=(-62, 62), xlabel="chỗ đo dọc theo mặt trước pallet (m)", ylabel="mm")
    ax.set_title("Điểm đo cách mặt trước thật bao xa, lidar 16 tia")
    ax.legend(loc="upper center", ncol=2, fontsize=9.5, markerscale=1.8, handletextpad=0.2)
    counts = (1, 2, 5, 10, 20)
    E = measure([(k, 1.5, c) for k in NAMES for c in counts], 40)
    for k in NAMES:
        y = [np.percentile(E[k, 1.5, c][:, 2], 95) for c in counts]
        bx.plot(range(len(counts)), y, **LOOKS[k])
        print(f"  {k}: góc sai {np.round(y, 2)}, nhận {[len(E[k, 1.5, c]) for c in counts]}/40")
    bx.set(xticks=range(len(counts)), xticklabels=counts, ylim=(0, None), xlabel="số vòng quét gộp lại", ylabel="độ")
    bx.set_title("Góc sai không quá (95% số lần đo), vật cách 1,5 m")
    bx.legend(loc="upper right", fontsize=9.5)
    save(fig, "04-gop-vong-quet.png")


def fig5():
    """Khối đặc cùng cỡ và pallet thật: mặt trước chấm giống nhau, khác ở chỗ tia có lọt vào hốc hay không."""
    pose, mount = (1.75, 0.0, 0.0), MOUNTS["2d"]
    block = [s.Box((0.6, 0.0, 0.072), (1.2, 0.8, 0.144))]
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 3.7), sharey=True, gridspec_kw=dict(wspace=0.06))
    for ax, boxes, title in ((axes[0], None, "Pallet thật: tia lọt qua hai hốc"),
                             (axes[1], block, "Khối đặc cùng cỡ: tia nào cũng dừng ở mặt")):
        if boxes is None:
            pallet_plan(ax, *pose)
        else:
            outline(ax, *pose, 1.2, 0.8, facecolor="#d9d9d9", edgecolor="#bdbdbd", lw=1)
        f, P = sweep("2d", pose, seed=4, boxes=boxes, extra=[s.Box((3.6, 0.0, 1.0), (0.1, 6.0, 2.0))])
        near = np.abs(P[:, 1] / (P[:, 0] - mount.x)) < 0.40 / 1.5
        for q in P[near][::5]:
            through = q[0] > pose[0] + 0.05
            ax.plot([mount.x, q[0]], [0, q[1]], color=AQUA if through else ORANGE, lw=1.0, alpha=0.9, zorder=2)
            ax.plot(*q[:2], "o", ms=3.5, color=AQUA if through else ORANGE, zorder=4)
        lidar_dot(ax, mount.x, (mount.x, -0.12))
        ax.set_aspect("equal")
        ax.set(xlim=(0.1, 3.3), ylim=(-0.62, 0.62), xlabel="x (m), nhìn từ trên xuống")
        ax.set_title(title)
    axes[0].set_ylabel("y (m)")
    for color, text in ((AQUA, "tia đi qua mặt trước"), (ORANGE, "tia dừng ở mặt trước")):
        axes[1].plot([], [], color=color, label=text)
    axes[1].legend(loc="upper left", bbox_to_anchor=(-0.42, -0.2), ncol=2, fontsize=9.5)
    save(fig, "05-hoi-tung-tia.png")


def fig6():
    """Lidar 2D chỉ thấy một lát cắt ngang: cùng pallet, ba độ cao gắn khác nhau."""
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 3.9), gridspec_kw=dict(wspace=0.22))
    wall = [s.Box((3.2, 0.0, 1.0), (0.1, 6.0, 2.0))]
    for ax, z, what in zip(axes, (0.06, 0.13, 0.25), ("Cao 60 mm: thấy ba khối gỗ", "Cao 130 mm: chỉ thấy mép ván",
                                                      "Cao 250 mm: quét qua phía trên")):
        pallet_plan(ax, 0.0, 0.0, 0.0)
        mount = replace(MOUNTS["2d"], x=0.0, z=z)
        P = [sweep("2d", (1.5, 0.0, 0.0), seed=k, mount=mount, extra=wall)[1] for k in range(5)]
        P = np.vstack(P) - (1.5, 0.0, 0.0)
        P = P[(P[:, 0] < 1.35) & (np.abs(P[:, 1]) < 0.6)]
        ax.scatter(P[:, 0], P[:, 1], s=6, c=BLUE, linewidths=0, zorder=4)
        if not len(P):
            ax.text(0.6, 0.18, "không có điểm nào", ha="center", va="center", size=10, color=SOFT)
        ax.set_aspect("equal")
        ax.set(xlim=(-0.12, 1.35), ylim=(-0.56, 0.56), xlabel="x (m)")
        ax.set_title(what, size=10.5)
    axes[0].set_ylabel("y (m), nhìn từ trên")
    save(fig, "06-lat-cat-2d.png")


def fig7():
    """Độ chính xác theo cự ly, từng loại lidar."""
    distances, n = (0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0), 60
    E = measure([(k, d, 10) for k in NAMES for d in distances], n)
    fig, axes = plt.subplots(1, 3, figsize=(12.4, 3.7), gridspec_kw=dict(wspace=0.24))
    for k in NAMES:
        got = [len(E[k, d, 10]) for d in distances]
        axes[0].plot(distances, 100 * np.array(got) / n, **LOOKS[k])
        for ax, column in ((axes[1], 2), (axes[2], 1)):          # dưới 10 lần nhận được thì chưa đủ để nói
            y = [np.percentile(E[k, d, 10][:, column], 95) if m >= 10 else np.nan for d, m in zip(distances, got)]
            ax.plot(distances, y, **LOOKS[k])
        for d, m in zip(distances, got):
            e = E[k, d, 10]
            print(f"  {k:6s} {d:4.2f} m: nhận {m}/{n}" + (
                "; 95% / lớn nhất: góc {:.2f} / {:.2f}°, ngang {:.1f} / {:.1f} mm, dọc {:.1f} / {:.1f} mm".format(
                    *(f(e[:, c]) for c in (2, 1, 0) for f in (lambda v: np.percentile(v, 95), np.max))) if m else ""))
    for ax, title, unit in zip(axes, ("Số lần nhận ra vật", "Góc sai không quá", "Lệch ngang sai không quá"),
                               ("%", "độ", "mm")):
        ax.set(xlabel="lidar cách mặt trước pallet (m)", ylabel=unit, ylim=(0, None), xticks=(0.5, 1, 1.5, 2, 2.5, 3))
        ax.set_title(title)
    axes[0].legend(loc="lower center", fontsize=9.5)
    save(fig, "07-do-chinh-xac.png")


def fig8():
    """Gắn từng loại lidar ở đâu trên xe, nhìn ngang."""
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 6.6), gridspec_kw=dict(hspace=0.3, height_ratios=[0.67, 0.67, 0.27]))
    front, far, top = 1.5, 2.05, 0.62                             # mặt trước pallet; vẽ tới đây; trần của hình
    kinds = (("3d-16", 0.30, 0.0, lidar.MODELS["3d-16"].elevations,
              "Lidar 3D quay cả vòng: gắn ngang, cao 200 đến 400 mm"),
             ("livox", 0.30, 20.0, np.arange(-7.0, 53.0, 6.0),
              "Livox: chúc xuống 20°, vì gắn ngang thì nó chỉ nhìn xuống được 7°"),
             ("2d", 0.06, 0.0, (0.0,), "Lidar 2D: gắn thật ngang, cao 40 đến 100 mm để quét trúng khối gỗ"))
    for ax, (kind, z, tilt, rays, title) in zip(axes, kinds):
        body = max(0.16, z - 0.10)
        ax.axhline(0, color="#9a9a9a", lw=1.2)
        ax.add_patch(FancyBboxPatch((-0.75, 0.05), 0.72, body, boxstyle="round,pad=0,rounding_size=0.03",
                                    facecolor="#cce3fd", edgecolor="none"))
        ax.text(-0.39, 0.05 + body / 2, "xe", ha="center", va="center", size=10)
        for x in (-0.6, -0.2):
            ax.add_patch(plt.Circle((x, 0.05), 0.05, color=INK))
        slopes = [math.tan(math.radians(e - tilt)) for e in rays]
        reach = [min(far, -z / k if k < -1e-3 else (top - z) / k if k > 1e-3 else far) for k in slopes]
        if len(slopes) > 1:                                      # vùng nhìn thấy: từ tia thấp nhất tới tia cao nhất
            low, high = (reach[0], z + slopes[0] * reach[0]), (reach[-1], z + slopes[-1] * reach[-1])
            ax.add_patch(Polygon([(0, z), low, (far, low[1]), (far, top), high], closed=True, facecolor="#fde4d5",
                                 edgecolor="none"))
        for k, r in zip(slopes, reach):
            r = front if r > front and z + k * front < 0.144 else r          # trúng mặt trước pallet
            ax.plot([0, r], [z, z + k * r], color=ORANGE, lw=0.9 if len(slopes) > 1 else 2, alpha=0.85)
        ax.add_patch(plt.Circle((0, z), 0.035, color=ORANGE, zorder=5))
        for x in (front, front + 0.53):                                      # hai khối gỗ, rồi mặt trên và ván đáy
            ax.add_patch(Rectangle((x, 0.022), 0.145, 0.078, facecolor="#b98f5e", zorder=3))
        for y, h in ((0.10, 0.044), (0.0, 0.022)):
            ax.add_patch(Rectangle((front, y), 0.68, h, facecolor="#d1ab7c", zorder=3))
        ax.text(front + 0.74, 0.07, "pallet", va="center", size=10)
        ax.set_aspect("equal")
        ax.set(xlim=(-0.8, 2.5), ylim=(-0.03, 0.24 if kind == "2d" else 0.64))
        ax.axis("off")
        ax.set_title(title)
    save(fig, "08-gan-lidar.png")


def fig9():
    """Xe đẩy ở sát lidar: chân trước ngoài tầm đo, hai chân sau trông y như hai chân trước của một xe đẩy ở xa hơn."""
    depth, width, leg, near, x0 = 0.9, 0.6, 0.05, lidar.MODELS["3d-16"].min_range, 0.17
    feet = [(x, y) for x in (0.0, depth - leg) for y in (-width / 2 + leg / 2, width / 2 - leg / 2)]
    cart = ([s.Box((x + leg / 2, y, 0.435), (leg, leg, 0.87)) for x, y in feet]
            + [s.Box((depth / 2, 0.0, 0.885), (depth, width, 0.03))])
    mount = replace(MOUNTS["3d-16"], x=0.0)
    wall = [s.Box((2.4, 0.0, 1.0), (0.1, 6.0, 2.0))]
    P = np.vstack([sweep("3d-16", (x0, 0.0, 0.0), seed=k, boxes=cart, extra=wall, mount=mount)[1] for k in range(3)])
    P = P[(P[:, 2] > 0.05) & (P[:, 2] < 0.85) & (P[:, 0] < 2.2)]
    P = P[[np.sum(np.hypot(*(P[:, :2] - q[:2]).T) < 0.04) > 8 for q in P]]         # bỏ điểm lơ lửng ở mép, như lúc gộp
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 3.9), sharey=True, gridspec_kw=dict(wspace=0.06))
    for ax, x, title in ((axes[0], x0, "Thật: xe đẩy cách 0,17 m, chỉ đo được hai chân sau"),
                         (axes[1], x0 + depth - leg, "Khớp nhầm: hai chân sau thành hai chân trước")):
        ax.add_patch(plt.Circle((0, 0), near, facecolor="#fde4d5", edgecolor="none"))
        outline(ax, x, 0.0, 0.0, depth, width, facecolor="none", edgecolor="#bdbdbd", lw=1)
        for fx, fy in feet:
            ax.add_patch(Rectangle((x + fx, fy - leg / 2), leg, leg, facecolor="#d9d9d9", edgecolor="none", zorder=3))
            ax.add_patch(Rectangle((x + fx, fy - leg / 2), leg, leg, facecolor="none", edgecolor=INK, lw=1.2, zorder=5))
        ax.scatter(P[:, 0], P[:, 1], s=9, c=BLUE, linewidths=0, zorder=4)
        lidar_dot(ax, 0.0, (0.0, -0.09))
        ax.text(-0.12, 0.16, "không đo được\ngần hơn 40 cm", ha="center", va="center", size=8.5, color=SOFT)
        ax.set_aspect("equal")
        ax.set(xlim=(-0.45, 2.05), ylim=(-0.52, 0.52), xlabel="x (m), nhìn từ trên xuống")
        ax.set_title(title)
    axes[0].set_ylabel("y (m)")
    axes[1].annotate("", (x0 + depth - leg, -0.42), (x0, -0.42), arrowprops=dict(arrowstyle="-|>", color=SOFT, lw=1.4))
    axes[1].text(x0 + (depth - leg) / 2, -0.47, "xa hơn thật 85 cm", ha="center", va="center", size=9.5)
    axes[0].scatter([], [], s=30, c=BLUE, label="điểm lidar đo được")
    axes[0].plot([], [], "s", ms=8, color="#d9d9d9", mec=INK, mew=1.2, label="chân xe đẩy")
    axes[0].legend(loc="upper left", bbox_to_anchor=(0.62, -0.2), ncol=2, fontsize=9.5)
    save(fig, "09-mot-hang-chan.png")


if __name__ == "__main__":
    for k in sys.argv[1:] or "123456789":
        globals()[f"fig{k}"]()
