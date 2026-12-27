"""Vẽ lại ba sơ đồ trong README.md (cần numpy, matplotlib): python knowledge/ung-dung/figs.py"""
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Arc, FancyArrowPatch, FancyBboxPatch, Polygon  # noqa: E402

HERE = Path(__file__).resolve().parent
INK, SOFT, LINE, WASH = "#14222f", "#51626f", "#b9c5cd", "#eef1f3"
BLUE, TINT, ORANGE, PALE = "#184a77", "#dbe8f3", "#e8630a", "#fde9da"
plt.rcParams.update({"font.size": 11, "text.color": INK, "savefig.dpi": 150})


def canvas(w, h, xlim, ylim):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set(xlim=xlim, ylim=ylim)
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def save(fig, name):
    fig.savefig(HERE / name, facecolor="white", bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print("đã vẽ", name)


def arrow(ax, a, b, color=INK, style="-|>", lw=1.6):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=14, color=color, lw=lw, shrinkA=0, shrinkB=0))


def wiring():
    """Các phần nối với nhau thế nào: camera trên Windows, camera trên Ubuntu, và lidar."""
    fig, ax = canvas(12, 6.1, (0, 12), (-1.9, 4.2))

    def box(x, y, w, h, title, text, fill=WASH, ink=INK):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.08", facecolor=fill, edgecolor="none"))
        ax.text(x + w / 2, y + h - 0.27, title, ha="center", va="center", weight="bold", size=11, color=ink)
        ax.text(x + w / 2, y + (h - 0.42) / 2, text, ha="center", va="center", size=9.8, linespacing=1.4, color=ink)

    for y, name, device, kinds in ((2.6, "Windows", "Camera 3D", "RealSense,\nOrbbec, OAK-D"),
                                   (0.45, "Ubuntu", "Camera 3D", "RealSense,\nOrbbec, OAK-D"),
                                   (-1.7, "Lidar", "Lidar", "quay 16, 32 tia,\nLivox, 2D")):
        ax.text(0.0, y + 0.65, name, weight="bold", size=12.5, va="center")
        box(1.35, y, 1.55, 1.3, device, kinds)
        if device != "Lidar":
            ax.text(3.2, y + 0.82, "USB", ha="center", size=9.5, color=SOFT)
    box(3.5, 2.6, 2.1, 1.3, "Cửa sổ start.bat", "đọc camera,\ngửi hình vào Docker", TINT)
    arrow(ax, (2.95, 3.25), (3.45, 3.25))
    arrow(ax, (5.65, 3.25), (6.15, 3.25))
    box(6.2, 2.6, 2.7, 1.3, "Docker", "nhận dạng vật,\ngiao diện web cổng 8765", BLUE, "white")
    arrow(ax, (2.95, 1.1), (3.45, 1.1))
    box(3.5, 0.45, 5.4, 1.3, "Docker", "đọc thẳng camera, nhận dạng vật,\ngiao diện web cổng 8765", BLUE, "white")
    arrow(ax, (2.95, -1.05), (3.45, -1.05))
    box(3.5, -1.7, 2.1, 1.3, "lidar_bridge", "nhận từ driver ROS 2,\nfile, hoặc Python", TINT)
    arrow(ax, (5.65, -1.05), (6.15, -1.05))
    box(6.2, -1.7, 2.7, 1.3, "Docker", "nhận dạng vật,\ngiao diện web cổng 8765", BLUE, "white")
    for y in (2.6, 0.45, -1.7):
        for dy, title in ((0.98, "Trình duyệt: góc lệch"), (0.32, "Robot: UDP, HTTP")):
            arrow(ax, (8.95, y + dy), (9.4, y + dy))
            ax.text(9.5, y + dy, title, va="center", size=10.8)
    save(fig, "cach-noi.png")


def mounting():
    """Đặt camera: nhìn ngang."""
    fig, ax = canvas(11, 3.6, (-0.75, 3.55), (-0.28, 1.12))
    ax.plot([-0.75, 3.55], [0, 0], color=LINE, lw=2)
    ax.text(3.52, -0.04, "sàn", ha="right", va="top", color=SOFT, size=10)
    ax.add_patch(FancyBboxPatch((-0.62, 0.07), 0.58, 0.30, boxstyle="round,pad=0,rounding_size=0.03", facecolor=TINT, edgecolor="none"))
    for x in (-0.50, -0.16):
        ax.add_patch(plt.Circle((x, 0.07), 0.07, color=BLUE))
    ax.text(-0.33, 0.23, "xe", ha="center", va="center", size=10.5)
    cam, tilt, half = np.array([0.0, 0.30]), math.radians(10), math.radians(28)
    lo, hi = -tilt - half, -tilt + half
    x0 = 2.05                                                       # mặt trước vật
    ax.add_patch(Polygon([cam, (cam[1] / math.tan(-lo), 0.0), (x0, 0.0), (x0, cam[1] + x0 * math.tan(hi))], closed=True,
                         facecolor=TINT, edgecolor="none", alpha=0.45))
    ax.plot([0.0, x0], [cam[1], cam[1]], color=SOFT, lw=1, ls=(0, (5, 4)))
    arrow(ax, cam, (cam[0] + 1.15 * math.cos(tilt), cam[1] - 1.15 * math.sin(tilt)), BLUE)
    ax.add_patch(Arc(cam, 1.7, 1.7, theta1=-math.degrees(tilt), theta2=0, color=ORANGE, lw=2.2))
    ax.text(0.90, 0.235, "chúc xuống 5 đến 15°", size=10.5, va="center")
    ax.plot(*cam, "o", ms=10, color=BLUE, mec="white", mew=1.5, zorder=5)
    ax.text(0.0, 0.40, "camera", ha="center", size=10.5)
    # pallet và hàng nhìn ngang, mặt trước màu cam
    ax.add_patch(plt.Rectangle((x0, 0.122), 1.2, 0.022, color=LINE))
    for bx in (0.0, 0.5275, 1.055):
        ax.add_patch(plt.Rectangle((x0 + bx, 0.0), 0.145, 0.122, color=LINE))
    ax.add_patch(plt.Rectangle((x0 + 0.02, 0.146), 1.16, 0.62, facecolor=WASH, edgecolor=LINE, lw=1.2))
    ax.text(x0 + 0.6, 0.45, "hàng", ha="center", va="center", color=SOFT, size=10.5)
    ax.plot([x0, x0], [0, 0.146], color=ORANGE, lw=5, solid_capstyle="butt")
    ax.annotate("mặt trước, quay về camera", (x0 - 0.01, 0.10), (x0 - 0.55, 0.60), ha="center", size=10.5,
                arrowprops=dict(arrowstyle="-", color=ORANGE, lw=1.4, shrinkB=2))
    arrow(ax, (-0.70, 0.0), (-0.70, 0.30), ORANGE, "<|-|>", 1.8)
    ax.plot([-0.73, -0.02], [0.30, 0.30], color=ORANGE, lw=0.9, ls=(0, (2, 3)), zorder=0)
    ax.text(-0.73, 0.52, "cao 150 đến 500 mm\n(pallet có hàng: tới 300)", size=10.5, ha="left", va="bottom", linespacing=1.35)
    arrow(ax, (0.0, -0.13), (x0, -0.13), ORANGE, "<|-|>", 1.8)
    for x in (0.0, x0):
        ax.plot([x, x], [-0.17, -0.02], color=LINE, lw=1.2)
    ax.text(x0 / 2, -0.16, "cách vật 0,5 đến 2,5 m, đo chuẩn nhất ở 1 đến 1,3 m", ha="center", va="top", size=10.5)
    ax.text(1.42, 0.035, "phải thấy sàn trước vật", ha="center", size=10, color=SOFT)
    save(fig, "dat-camera.png")


def signs():
    """Ba con số và chiều dương của chúng, nhìn từ trên xuống."""
    fig, ax = canvas(9.5, 5.6, (-1.55, 1.95), (-0.42, 1.95))
    a, dist, lat = math.radians(15), 1.30, 0.42
    d, r = np.array([-math.sin(a), math.cos(a)]), np.array([math.cos(a), math.sin(a)])
    foot = lat * r
    face = foot + dist * d
    corners = [face - 0.4 * r, face + 0.4 * r, face + 0.4 * r + 0.42 * d, face - 0.4 * r + 0.42 * d]
    ax.add_patch(Polygon(corners, closed=True, facecolor=PALE, edgecolor="none"))
    ax.plot(*np.array(corners[:2]).T, color=ORANGE, lw=5, solid_capstyle="butt")
    ax.text(*(face + 0.22 * d), "vật", ha="center", va="center", size=12)
    ax.plot(*np.array([foot - 0.35 * d, face]).T, color=ORANGE, lw=1.5, ls=(0, (7, 3, 1.5, 3)))
    ax.add_patch(Polygon([(-0.2, -0.06), (-0.14, 0.0), (0.14, 0.0), (0.2, -0.06), (0.2, -0.36), (-0.2, -0.36)], closed=True,
                         facecolor=TINT, edgecolor=BLUE, lw=1.4))
    ax.text(0, -0.2, "xe", ha="center", va="center", size=12)
    ax.plot([0, 0], [0, 1.12], color=BLUE, lw=1.5, ls=(0, (5, 4)))
    ax.text(-0.04, 1.08, "hướng xe", color=BLUE, size=11, ha="right")
    arrow(ax, (0, 0), tuple(0.95 * d), ORANGE, lw=2.6)
    ax.add_patch(Arc((0, 0), 1.44, 1.44, theta1=90, theta2=90 + math.degrees(a), color=ORANGE, lw=2.2))
    ax.annotate("Góc lệch dương:\nxoay xe sang trái", tuple(0.72 * np.array([-math.sin(a / 2), math.cos(a / 2)])), (-0.72, 0.72),
                ha="right", va="center", size=12, linespacing=1.4, arrowprops=dict(arrowstyle="-", color=LINE, lw=1.2, shrinkB=3))
    arrow(ax, (0, 0), tuple(foot), ORANGE, "<|-|>", 2)
    ax.annotate("Lệch ngang dương:\ndịch xe sang phải", tuple(0.72 * foot), (0.62, -0.16), ha="left", va="center", size=12,
                linespacing=1.4, arrowprops=dict(arrowstyle="-", color=LINE, lw=1.2, shrinkB=3))
    off = 0.10 * r
    arrow(ax, tuple(foot + off), tuple(face + off - 0.015 * d), ORANGE, "<|-|>", 2)
    mid = foot + off + 0.5 * dist * d
    ax.text(mid[0] + 0.10, mid[1], "Khoảng cách: từ camera\ntới mặt trước vật,\nđo vuông góc với mặt đó", size=12, va="center", linespacing=1.4)
    ax.plot(0, 0, "o", ms=9, color=BLUE, mec="white", mew=1.5, zorder=6)
    save(fig, "quy-uoc-dau.png")


if __name__ == "__main__":
    wiring()
    mounting()
    signs()
