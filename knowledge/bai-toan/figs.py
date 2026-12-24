"""Tạo lại các hình của knowledge/BAI_TOAN_POINT_CLOUD.md bằng chính code của gói (không cần ROS).

Cần thêm matplotlib. Chạy từ thư mục gốc của repo:

    python knowledge/bai-toan/figs.py            # tất cả, khoảng 1 phút
    python knowledge/bai-toan/figs.py 3 5        # chỉ hình 3 và 5
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ros2_ws/src/camera3d_docking"))

from camera3d_docking._env import ensure_clean_python  # noqa: E402

ensure_clean_python()                               # trước khi import numpy
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Arc, FancyArrowPatch, FancyBboxPatch, Polygon  # noqa: E402
from matplotlib.ticker import ScalarFormatter  # noqa: E402

from camera3d_docking.cameras import open_camera  # noqa: E402
from camera3d_docking.core import geometry as g  # noqa: E402
from camera3d_docking.core import shapes as s  # noqa: E402
from camera3d_docking.core.calibration import Mount  # noqa: E402
from camera3d_docking.core.cloud import finite_points  # noqa: E402
from camera3d_docking.core.pipeline import DockingPipeline  # noqa: E402
from camera3d_docking.core.template import Template, resolve_template  # noqa: E402
from camera3d_docking.tools.sim_docking import simulate  # noqa: E402

INK, SOFT, GRID, WASH = "#191919", "#666666", "#e4e4e4", "#f4f4f4"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
plt.rcParams.update({
    "font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
    "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "xtick.major.size": 0, "ytick.major.size": 0,
    "lines.linewidth": 2, "lines.solid_capstyle": "round", "legend.frameon": False, "savefig.dpi": 160,
    "axes.titlesize": 11, "axes.titlelocation": "left", "axes.titleweight": "bold"})
TPL = Template.load(resolve_template("euro_pallet.npz"))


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


def outline(ax, x, y, yaw, depth, width, **kw):
    P = g.transform_points(g.T_from_xyz_yaw(x, y, 0, yaw), np.array(
        [[0, -width / 2, 0], [depth, -width / 2, 0], [depth, width / 2, 0], [0, width / 2, 0]], float))
    ax.add_patch(Polygon(P[:, :2], closed=True, **kw))


def pallet_plan(ax, x, y, yaw, color="#d9d9d9"):
    """Pallet nhìn từ trên: viền ngoài + 9 khối gỗ."""
    outline(ax, x, y, yaw, 1.2, 0.8, facecolor=WASH, edgecolor="#bdbdbd", lw=1)
    T = g.T_from_xyz_yaw(x, y, 0, yaw)
    for bx in (0.0725, 0.6, 1.1275):
        for by, w in ((-0.35, 0.10), (0.0, 0.145), (0.35, 0.10)):
            c = g.transform_points(T, np.array([[bx - 0.0725, by, 0]]))[0]
            outline(ax, c[0], c[1], yaw, 0.145, w, facecolor=color, edgecolor="none")


def fig1():
    steps = [("1", "Depth → point cloud", "mỗi pixel có độ sâu Z\n→ điểm (X, Y, Z) mét", "cameras/, core/depth.py"),
             ("2", "Đưa về hệ của robot", "camera gắn ở đâu, nghiêng\nbao nhiêu → base_link", "calibrate_camera"),
             ("3", "Bỏ sàn, giảm điểm", "100 000 điểm\n→ khoảng 2 000 điểm", "core/cloud.py"),
             ("4", "Tìm vật, tính pose", "vật ở x, y nào,\nquay bao nhiêu độ", "core/search.py, registration"),
             ("5", "Chặn nhận nhầm", "thùng đặc, tường, kệ\nkhông được coi là pallet", "core/estimator.py"),
             ("6", "Giữ pose theo thời gian", "camera trễ, nhiễu, và\nkhông thấy vật ở đoạn cuối",
              "core/pipeline.py, kalman.py"),
             ("7", "Đổi ra tọa độ cần dùng", "sai số cho PID,\nđiểm đến cho navigation", "core/pipeline.py"),
             ("8", "Điều khiển", "sai số → tốc độ v, ω", "core/pid.py, control.py")]
    fig, ax = plt.subplots(figsize=(12.6, 5.0))
    ax.set(xlim=(0, 12.6), ylim=(-0.1, 5.0))
    ax.axis("off")
    W, H, X, Y = 2.8, 1.55, [0.05, 3.28, 6.51, 9.74], [3.2, 0.75]
    centers = []                                         # góc dưới trái từng ô
    for k, (n, title, what, code) in enumerate(steps):
        row = k // 4
        x, y = X[k % 4], Y[row]
        ax.add_patch(FancyBboxPatch((x, y), W, H, boxstyle="round,pad=0,rounding_size=0.08",
                                    facecolor=WASH, edgecolor="none"))
        ax.add_patch(plt.Circle((x + 0.24, y + H - 0.27), 0.155, color=BLUE))
        ax.text(x + 0.24, y + H - 0.28, n, color="white", ha="center", va="center", weight="bold", size=10)
        ax.text(x + 0.48, y + H - 0.27, title, va="center", weight="bold", size=9.3)
        ax.text(x + 0.12, y + 0.72, what, va="center", size=9.3, linespacing=1.35)
        ax.text(x + 0.12, y + 0.17, code, va="center", size=7.6, color=SOFT, family="monospace")
        centers.append((x, y))

    def arrow(a, b):
        ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=13, color=SOFT, lw=1.4,
                                     shrinkA=0, shrinkB=0))

    for k in (0, 1, 2, 4, 5, 6):
        x, y = centers[k]
        arrow((x + W + 0.05, y + H / 2), (centers[k + 1][0] - 0.05, y + H / 2))
    ax.plot([X[3] + W / 2, X[3] + W / 2, X[0] + W / 2], [Y[0] - 0.05, 2.75, 2.75], color=SOFT, lw=1.4)
    arrow((X[0] + W / 2, 2.75), (X[0] + W / 2, Y[1] + H + 0.05))
    ax.plot([X[2] + W / 2] * 2, [Y[1] - 0.05, 0.38], color=SOFT, lw=1.4)
    ax.text(X[2] + W / 2, 0.2, "điểm staging → Nav2 / bộ dẫn đường của bạn", ha="center", va="center", size=9.3)
    ax.plot([X[3] + W / 2] * 2, [Y[1] - 0.05, 0.38], color=SOFT, lw=1.4)
    ax.text(X[3] + W / 2, 0.2, "v, ω → bánh xe", ha="center", va="center", size=9.3)
    save(fig, "01-ban-do-bai-toan.png")


def fig2():
    truth = (1.6, 0.10, 10.0)
    with open_camera("synthetic", distance=truth[0], lateral=truth[1], yaw_deg=truth[2], scene="load",
                     frames=1, camera=s.PinholeCamera.from_hfov(424, 240, 87.0)) as cam:
        frame, T = cam.read(), cam.T_base_optical
    pipe = DockingPipeline(TPL, Mount(0.25, 0.0, 0.30, 0.0, 10.0))
    det = pipe.update(frame)
    P = g.transform_points(T, finite_points(frame.cloud().reshape(-1, 3)))
    fig = plt.figure(figsize=(12, 3.9))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.25, 1.2, 0.95], wspace=0.2)
    ax = fig.add_subplot(gs[0])
    Z = np.where((frame.depth > 0) & (frame.depth < 4), frame.depth, np.nan)
    im = ax.imshow(Z, cmap=matplotlib.colors.LinearSegmentedColormap.from_list("b", ["#cce3fd", "#338ced", "#0e3d7e"]))
    titles = [(ax, "Ảnh depth của camera")]
    ax.set(xticks=[], yticks=[])
    ax.grid(False)
    for sp in ax.spines.values():
        sp.set_visible(False)
    cb = fig.colorbar(im, ax=ax, orientation="horizontal", pad=0.05, shrink=0.75, aspect=32)
    cb.set_label("độ sâu Z (m); trắng: không đo được hoặc xa hơn 4 m")
    cb.outline.set_visible(False)
    ax = fig.add_subplot(gs[1], projection="3d")
    Q = P[(P[:, 0] < 2.3) & (np.abs(P[:, 1]) < 0.9)][::3]
    floor = Q[:, 2] < 0.015
    ax.scatter(*Q[floor].T, s=0.5, c="#c4c4c4", linewidths=0)
    ax.scatter(*Q[~floor].T, s=0.9, c=BLUE, linewidths=0)
    ax.set_box_aspect(np.ptp(np.r_[Q, [[0, 0, 0]]], axis=0), zoom=1.12)
    ax.view_init(24, -148)
    ax.set_axis_off()
    O = np.zeros(3)
    for v, name in (((0.5, 0, 0), "x"), ((0, 0.5, 0), "y"), ((0, 0, 0.5), "z")):
        ax.plot(*np.c_[O, v], color=INK, lw=1.6)
        ax.text(*(1.2 * np.array(v)), name, size=9, ha="center")
    titles.append((ax, "Point cloud, hệ robot"))
    ax = fig.add_subplot(gs[2])
    S = P[(P[:, 2] > 0.03) & (P[:, 0] < 3.2)][::2]
    M = g.transform_points(det.T_base_obj, TPL.points)
    ax.scatter(S[:, 0], S[:, 1], s=2, c=BLUE, linewidths=0, label="điểm đo được")
    M = M[M[:, 2] < 0.10][::2]
    ax.scatter(M[:, 0], M[:, 1], s=1.2, c=ORANGE, linewidths=0, alpha=0.55, label="mẫu pallet đã khớp")
    ax.set_aspect("equal")
    ax.set(xlim=(1.35, 3.05), ylim=(-0.75, 1.0), xlabel="x (m)", ylabel="y (m)")
    ax.legend(loc="upper left", markerscale=5, handletextpad=0.2, fontsize=9)
    x, y, yaw = g.pose2d(det.T_base_obj)
    titles.append((ax, "Vật nhận được, nhìn từ trên"))
    for a, text in titles:
        fig.text(a.get_position().x0 + (0.045 if a.name == "3d" else 0.0), 0.93, text, size=11, weight="bold")
    print(f"  thật {truth}, đo được x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}")
    save(fig, "02-depth-toi-vat.png")


def fig3():
    fig, ax = plt.subplots(figsize=(11, 5.2))
    obj, yaw = (3.1, 0.0), 0.0
    robot = (0.62, 0.86, math.radians(-20))
    goal, staging = (obj[0] - 0.55, 0.0), (obj[0] - 1.75, 0.0)
    pallet_plan(ax, *obj, yaw)
    ax.plot([0.05, obj[0]], [0, 0], color="#bdbdbd", lw=1.5)
    ax.text(0.05, -0.05, "đường vào", color=SOFT, va="top", size=9.5)
    outline(ax, robot[0] - 0.3 * math.cos(robot[2]), robot[1] - 0.3 * math.sin(robot[2]), robot[2], 0.6, 0.42,
            facecolor="#cce3fd", edgecolor="none")

    def axes_at(x, y, a, label, dy, L=0.32, dx=0.0):
        for ang, name in ((a, "x"), (a + math.pi / 2, "y")):
            e = (x + L * math.cos(ang), y + L * math.sin(ang))
            ax.annotate("", e, (x, y), arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.4, shrinkA=0, shrinkB=0))
        ax.plot(x, y, "o", ms=8, color=BLUE, mec="white", mew=1.5, zorder=5)
        ax.text(x + dx, y + dy, label, ha="center", va="center", size=9.8)

    axes_at(*robot, "base_link (giữa trục hai bánh)", 0.50)
    axes_at(*goal, 0.0, "goal: nơi\nbase_link dừng", 0.50)
    axes_at(*staging, 0.0, "staging: điểm đến\ncho navigation", 0.50, dx=0.12)
    axes_at(*obj, 0.0, "object: gốc ở tâm mặt trước vật", -0.55, dx=0.45)
    ax.plot([robot[0], robot[0] + 0.95], [robot[1]] * 2, color=SOFT, lw=1, ls=(0, (5, 4)))
    ax.add_patch(Arc(robot[:2], 1.5, 1.5, theta1=math.degrees(robot[2]), theta2=0, color=ORANGE, lw=2))
    ax.text(robot[0] + 0.80, robot[1] - 0.11, "heading (âm: quay phải)", size=9.8, va="center")

    def dim(a, b, text, tx, ty, ha="center"):
        ax.annotate("", a, b, arrowprops=dict(arrowstyle="<|-|>", color=ORANGE, lw=2, shrinkA=0, shrinkB=0,
                                              mutation_scale=11))
        ax.text(tx, ty, text, ha=ha, va="center", size=9.8)

    dim((robot[0], 0.0), (robot[0], robot[1] - 0.05), "lateral\n(dương: lệch trái)", robot[0] - 0.07, 0.36, ha="right")
    dim((robot[0], -0.28), (goal[0], -0.28), "remaining: quãng còn lại", (robot[0] + goal[0]) / 2 - 0.2, -0.38)
    for x, y0 in ((robot[0], -0.02), (goal[0], -0.08)):
        ax.plot([x, x], [y0, -0.33], color="#bdbdbd", lw=1)
    ax.set(xlim=(-0.35, 4.45), ylim=(-0.70, 1.45))
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "03-toa-do.png")


def fig4():
    starts = [(0.25, -5.0), (-0.28, -15.0), (0.10, 18.0)]
    laws = (("pid", "PID tầng (mới)", BLUE), ("smooth", "Park–Kuipers (có sẵn)", ORANGE))
    runs = {law: [np.array(simulate(TPL, law=law, scene="row_load", start=(0, y, math.radians(a)), cam_fps=5.0,
                                    seed=k).log) for k, (y, a) in enumerate(starts)] for law, _, _ in laws}
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.5, 3.9), gridspec_kw=dict(width_ratios=[1.25, 1], wspace=0.22))
    pallet_plan(ax, 1.8, 0, 0)
    for law, name, color in laws:
        for k, L in enumerate(runs[law]):
            ax.plot(L[:, 1], L[:, 2], color=color, label=name if k == 0 else None)
            bx.plot(L[:, 4], np.degrees(L[:, 6]), color=color, label=name if k == 0 else None)
    for L in runs["pid"]:
        ax.plot(L[0, 1], L[0, 2], "o", ms=8, color=INK, mec="white", mew=1.5, zorder=5)
    ax.axvline(1.45 - 0.5, color=SOFT, lw=1.5, ls=(0, (6, 4)), zorder=1)
    ax.text(1.45 - 0.52, -0.62, "còn 0,5 m", ha="right", va="center", size=9.3, color=SOFT)
    ax.text(2.13, 0.19, "pallet", ha="center", va="center", size=9.8)
    ax.set(xlim=(-0.1, 2.35), ylim=(-0.72, 0.72), xlabel="x (m)", ylabel="y (m)")
    ax.set_title("Đường robot đi, nhìn từ trên (chấm đen: xuất phát)")
    ax.legend(loc="upper right", fontsize=9, facecolor="white", frameon=True, edgecolor="none", framealpha=0.9)
    bx.axvline(0.5, color=SOFT, lw=1.5, ls=(0, (6, 4)), zorder=1)
    bx.text(0.48, 30.5, "còn 0,5 m: càng\nbắt đầu vào\nhốc pallet", va="top", size=9.3, color=SOFT)
    bx.set(xlim=(1.45, 0.0), ylim=(-32, 32), xlabel="quãng còn lại tới đích (m)", ylabel="độ")
    bx.set_title("Lệch góc so với đường vào")
    for law, name, _ in laws:
        at = [L[np.argmax(L[:, 4] <= 0.5)] for L in runs[law]]
        print(f"  {name}: còn 0.5 m lệch tối đa {max(abs(a[5]) for a in at) * 1000:.1f} mm, "
              f"{max(abs(math.degrees(a[6])) for a in at):.1f}°")
    save(fig, "04-pid-so-voi-luat-cu.png")


def fig5():
    mount, front = Mount(0.25, 0.0, 0.12, 0.0, 0.0), 1.8

    def drive(guard):
        """Robot đi thẳng vào pallet 0.2 m/s, camera thấp 0.12 m; trả sai lệch của pose đang giữ."""
        pipe = DockingPipeline(TPL, mount, goal=(0.5, 0.0, 0.0))
        if not guard:
            pipe.estimator.front_in_view = lambda *a: True
        out, cloud = [], None
        with open_camera("synthetic", distance=front, lateral=0.0, yaw_deg=0.0, mount=(0.25, 0.12, 0.0),
                         camera=s.PinholeCamera.from_hfov(212, 120, 87.0)) as cam:
            for x in np.arange(0.6, 2.0, 0.02):
                cam.robot_pose = odom = (float(x), 0.0, 0.0)
                frame = cam.read()
                pipe.update(frame, odom)
                out.append((front - x - 0.25, 1000 * (pipe.kf.x[0] - front)))
                if cloud is None and x > 1.62:
                    cloud = (x, g.transform_points(cam.T_base_optical, finite_points(frame.cloud().reshape(-1, 3))))
        return np.array(out), cloud

    (bad, cloud), (good, _) = drive(False), drive(True)
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.5, 3.7), gridspec_kw=dict(width_ratios=[1.2, 1], wspace=0.28))
    x, P = cloud
    P = P[(P[:, 2] > 0.03) & (P[:, 2] < 0.16)]
    pallet_plan(ax, front, 0, 0)
    ax.scatter(P[:, 0] + x, P[:, 1], s=7, c=BLUE, linewidths=0, zorder=3)
    ax.plot(x + 0.25, 0, "o", ms=9, color=INK, mec="white", mew=1.5, zorder=5)
    ax.text(x + 0.285, 0.0, "camera", ha="left", va="center", size=9.5)
    for fx, text, color in ((front, "mặt trước thật", AQUA),
                            (front + 0.5275, "chỗ bị nhận nhầm\n(xa hơn 0,53 m)", ORANGE)):
        ax.plot([fx, fx], [-0.46, 0.46], color=color, lw=2.5, zorder=4)
        ax.text(fx, 0.50, text, ha="center", va="bottom", size=9.5)
    ax.set_aspect("equal")
    ax.set(xlim=(1.45, 3.1), ylim=(-0.5, 0.78), xlabel="x (m), nhìn từ trên xuống", ylabel="y (m)")
    ax.set_title("Camera đã qua mặt trước, chỉ thấy hàng khối sau")
    bx.plot(bad[:, 0], bad[:, 1], color=ORANGE, label="không kiểm tra tầm nhìn")
    bx.plot(good[:, 0], good[:, 1], color=BLUE, label="có kiểm tra (hiện tại)")
    bx.set(xlim=(0.95, -0.15), ylim=(-60, 640), xlabel="camera còn cách mặt trước vật (m)", ylabel="mm")
    bx.set_title("Sai số vị trí vật mà robot đang tin")
    bx.legend(loc="upper left", fontsize=9)
    print(f"  sai lớn nhất: không kiểm tra {np.abs(bad[:, 1]).max():.0f} mm, có {np.abs(good[:, 1]).max():.0f} mm")
    save(fig, "05-nhan-nham-hang-khoi-sau.png")


if __name__ == "__main__":
    for k in sys.argv[1:] or "12345":
        globals()[f"fig{k}"]()
