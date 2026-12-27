"""Hỏi tia: chỗ nào chắc chắn trống, chỗ nào chưa ai nhìn tới."""
import numpy as np
import pytest

from camera3d_docking.core.geometry import transform_points
from camera3d_docking.core.rays import HIDDEN, RayView, SideLimits, image_axes
from camera3d_docking.core.shapes import camera_mount

EYE = np.array([0.2, 0.0, 0.3])


@pytest.fixture(scope="module")
def wall():
    """Camera nhìn bức tường ở x = 2 m, mỗi 5 mm một điểm, không có gì ở giữa."""
    y, z = np.meshgrid(np.arange(-0.5, 0.5, 0.005), np.arange(0.0, 1.0, 0.005))
    return RayView.of(np.c_[np.full(y.size, 2.0), y.ravel(), z.ravel()], EYE)


def test_ray_past_a_free_spot_ends_at_the_wall(wall):
    spot = np.array([[1.1, 0.05, 0.4]])                      # chỗ trống giữa camera và tường
    end = wall.ends(spot)[0]
    along = (spot[0] - EYE) / np.linalg.norm(spot[0] - EYE)
    assert end[0] == pytest.approx(2.0) and np.linalg.norm(np.cross(end - EYE, along)) < 0.01
    assert not wall.misses(spot)[0]


def test_spot_outside_every_ray_is_unknown_not_free(wall):
    outside = np.array([[1.1, 0.9, 0.4], [-1.0, 0.0, 0.3]])  # ngoài khung hình; sau lưng camera
    assert np.isnan(wall.ends(outside)).all() and wall.misses(outside).all()


def test_too_many_points_are_thinned_and_bad_ones_dropped():
    P = np.c_[np.full(50_000, 2.0), np.linspace(-1, 1, 50_000), np.full(50_000, 0.3)]
    P[::7] = np.nan
    view = RayView.of(P, EYE, most=10_000)
    assert 5_000 < len(view.sweeps[0][1].ends) <= 10_000 and np.isfinite(view.sweeps[0][1].ends).all()
    assert not view.misses(np.array([[1.0, 0.1, 0.3]]))[0]


def test_nothing_measured_means_everything_is_unknown():
    assert RayView.of(np.zeros((0, 3)), EYE).misses(np.array([[1.0, 0.0, 0.3]]))[0]


# ---------------------------------------------------------------- mép vật hay chỗ hình bị cắt
MOUNTS = {"ngang": camera_mount(0.2, 0.3, 0.0), "cúi 25 độ": camera_mount(0.2, 0.3, np.radians(25.0)),
          "lắp ngược": camera_mount(0.2, 0.3, 0.0) @ np.diag([-1.0, -1.0, 1.0, 1.0])}


def picture(away, left, right, baseline=0.05, stray=0.0, width=424, height=240, hfov=87.0, post=None):
    """Ảnh của tấm phẳng cao tới mép trên ảnh, từ x = ``left`` tới ``right`` (m, trục ảnh), trước bức tường cách 3 m.

    Camera stereo: chỗ nào ống kính phải không thấy thì không có điểm. ``post``: (cách camera, trái, phải) của cái cột
    đứng phía trước. Trả điểm trong trục ảnh và hai mép thấy được, từng hàng một."""
    half = np.tan(np.radians(hfov / 2))
    u, v = np.meshgrid(np.linspace(-half, half, width), np.linspace(-0.53, 0.53, height))
    on = (u * away > left) & (u * away < right)
    z = np.where(on, away, 3.0)
    x = u * z
    through = baseline + (x - baseline) * away / z                    # tia từ ống kính phải cắt tấm phẳng ở đâu
    seen = (x - baseline > -half * z) & (on | (through < left) | (through > right))
    if post is not None:
        before, lo, hi = post
        hides = (u * before > lo) & (u * before < hi)
        lens = baseline + (x - baseline) * before / z                 # ống kính phải bị cột che ở đâu
        seen = hides | (seen & ((lens < lo) | (lens > hi)))
        on, z = on & ~hides, np.where(hides, before, z)
        x = u * z
    lost = ~seen & (np.random.default_rng(0).random(u.shape) < stray)
    ok = seen | lost
    P = np.c_[x[ok], (v * z)[ok], z[ok]]
    face = on & seen
    rows = np.flatnonzero(face.any(axis=1))[::12]
    a, b = face.argmax(axis=1)[rows], width - 1 - face[:, ::-1].argmax(axis=1)[rows]
    ends = [np.c_[u[rows, k] * away, v[rows, k] * away, np.full(len(rows), away)] for k in (a, b)]
    return P, ends


@pytest.mark.parametrize("mount", MOUNTS)
@pytest.mark.parametrize("baseline, away", [(0.05, 0.35), (0.095, 0.40), (0.12, 1.2)])
def test_edge_in_the_blind_strip_is_only_a_cut(mount, baseline, away):
    """Tấm phẳng còn thò quá dải mù 3 cm, nên mép trái thấy được không phải mép thật; mép phải thì thật."""
    T = MOUNTS[mount]
    left = -np.tan(np.radians(43.5)) * away + baseline - 0.03
    P, (a, b) = picture(away, left, left + 0.5, baseline, stray=0.03)
    assert (a[:, 0] > left + 0.02).all()                                      # ảnh đúng là bị cắt
    sides = SideLimits(transform_points(T, P), T[:3, 3], T[:3, :3])
    cut_a, cut_b = sides.cuts(transform_points(T, a), transform_points(T, b))
    assert cut_a[2:].all() and not cut_b[2:].any()


@pytest.mark.parametrize("mount", MOUNTS)
def test_real_edge_beside_the_blind_strip_is_kept(mount):
    T = MOUNTS[mount]
    left = -np.tan(np.radians(43.5)) * 0.4 + 0.05 + 0.03
    P, (a, b) = picture(0.4, left, left + 0.5)
    sides = SideLimits(transform_points(T, P), T[:3, 3], T[:3, :3])
    cut_a, cut_b = sides.cuts(transform_points(T, a), transform_points(T, b))
    assert not cut_a[2:].any() and not cut_b[2:].any()


@pytest.mark.parametrize("mount", MOUNTS)
@pytest.mark.parametrize("right", [False, True])
def test_edge_behind_something_nearer_is_hidden(mount, right):
    """Cột, chân người đứng trước mặt thùng và che mất 4 cm mép: chỗ cuối cùng thấy được là mép cái cột."""
    T, way = MOUNTS[mount], 1 if right else -1
    inner = 0.26 * 1.0 / 1.3                                                  # tia đi sát cột tới tấm phẳng ở 26 cm
    P, ends = picture(1.3, -0.3, 0.3, stray=0.03, post=(1.0, *sorted((way * inner, way * (inner + 0.2)))))
    assert (np.abs(ends[right][:, 0]) < 0.27).all() and (np.abs(ends[not right][:, 0]) > 0.29).all()
    how = SideLimits(transform_points(T, P), T[:3, 3], T[:3, :3]).cuts(*(transform_points(T, k) for k in ends))
    assert (how[right][1:-1] == HIDDEN).all() and not how[not right][1:-1].any()


@pytest.mark.parametrize("mount", MOUNTS)
@pytest.mark.parametrize("right", [False, True])
def test_edge_with_a_gap_before_something_nearer_is_kept(mount, right):
    """Vật khác đứng gần camera hơn nhưng cách mép 10 cm: giữa hai vật còn thấy tường, nên mép vẫn là mép thật."""
    T, way = MOUNTS[mount], 1 if right else -1
    inner = 0.40 * 1.0 / 1.3
    P, ends = picture(1.3, -0.3, 0.3, stray=0.03, post=(1.0, *sorted((way * inner, way * (inner + 0.2)))))
    how = SideLimits(transform_points(T, P), T[:3, 3], T[:3, :3]).cuts(*(transform_points(T, k) for k in ends))
    assert not how[0][1:-1].any() and not how[1][1:-1].any()


def test_rows_cut_by_the_top_of_the_picture_are_not_edges():
    T = MOUNTS["ngang"]
    P, (a, b) = picture(1.0, -0.3, 0.3)
    sides = SideLimits(transform_points(T, P), T[:3, 3], T[:3, :3])
    cut_a, cut_b = sides.cuts(transform_points(T, a), transform_points(T, b))
    assert cut_a[0] and cut_b[0] and not cut_a[1:].any() and not cut_b[1:].any()


def test_without_the_camera_direction_only_the_outer_limits_count():
    T = MOUNTS["ngang"]
    half = np.tan(np.radians(43.5))
    P, (a, _) = picture(1.0, -0.6, 0.3)
    border = np.c_[np.full(len(a), -half * 1.0), a[:, 1:]]
    sides = SideLimits(transform_points(T, P), T[:3, 3])
    cut_border, cut_a = sides.cuts(transform_points(T, border), transform_points(T, a))
    assert cut_border.all() and not cut_a.any()


def test_nothing_measured_means_no_edge_can_be_trusted():
    cut = SideLimits(np.zeros((0, 3)), EYE, np.eye(3)).cuts(np.ones((3, 3)), np.zeros((3, 3)))
    assert cut[0].all() and cut[1].all()


def test_axes_of_the_cloud_are_read_from_where_the_points_are():
    """Driver camera có loại ghi z ra trước, có loại ghi x ra trước; tên hệ trục không nói lên điều đó."""
    rng = np.random.default_rng(0)
    optical = np.c_[rng.uniform(-1, 1, 500), rng.uniform(-0.6, 0.6, 500), rng.uniform(1, 3, 500)]
    body = np.c_[optical[:, 2], -optical[:, 0], -optical[:, 1]]
    assert np.allclose(image_axes(optical), np.eye(3))
    assert np.allclose(body @ image_axes(body), optical)
    assert image_axes(rng.uniform(-1, 1, (500, 3))) is None and image_axes(np.zeros((0, 3))) is None
