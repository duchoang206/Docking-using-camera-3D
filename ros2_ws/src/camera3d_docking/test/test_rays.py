"""Hỏi tia: chỗ nào chắc chắn trống, chỗ nào chưa ai nhìn tới."""
import numpy as np
import pytest

from camera3d_docking.core.rays import RayView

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
