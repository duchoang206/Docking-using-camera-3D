"""Task 0 — môi trường Python: phải dùng numpy/scipy của apt (không lấy ~/.local)."""
import os
import subprocess
import sys

import pytest

APT_NUMPY = os.path.isdir("/usr/lib/python3/dist-packages/numpy")    # không có trên Windows và trong Docker


@pytest.mark.skipif(not APT_NUMPY, reason="máy này không có numpy của apt")
def test_env_flag_set_under_pytest():
    import numpy

    assert os.environ.get("PYTHONNOUSERSITE") == "1"
    assert numpy.__version__.startswith("1."), numpy.__version__


def test_scipy_spatial_importable():
    from scipy.spatial import cKDTree
    import numpy as np

    tree = cKDTree(np.zeros((3, 3)))
    assert tree.n == 3


def test_ensure_clean_python_reexecs_without_flag():
    """Ubuntu: tự khởi động lại với cờ. Windows: chạy tiếp luôn. Cả hai đều KHÔNG được mất output,
    kể cả chữ tiếng Việt đi qua ống dẫn khi không đặt biến môi trường nào."""
    drop = ("PYTHONNOUSERSITE", "PYTHONUTF8", "PYTHONIOENCODING")
    env = {k: v for k, v in os.environ.items() if k not in drop}
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env["PYTHONPATH"] = pkg_root + os.pathsep + env.get("PYTHONPATH", "")
    code = (
        "from camera3d_docking._env import ensure_clean_python; "
        "ensure_clean_python(); import os, numpy; "
        "print(os.environ.get('PYTHONNOUSERSITE'), numpy.__version__[0], 'lệch')"
    )
    out = subprocess.run(
        [sys.executable, "-c", code], env=env, capture_output=True, encoding="utf-8", timeout=60
    )
    assert out.returncode == 0, out.stderr
    flag, numpy_major, text = out.stdout.split()
    assert text == "lệch"
    assert flag == ("None" if os.name == "nt" else "1")
    if APT_NUMPY:
        assert numpy_major == "1"
