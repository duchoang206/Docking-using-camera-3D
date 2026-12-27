"""app/check.py: đo kiểm, tức là so số ứng dụng đo được với số đo bằng thước qua nhiều khung hình."""
import json
import math

import pytest

from camera3d_docking.app import check
from camera3d_docking.app.objects import DeclarationError


def poses(angle, side=0.0, ahead=1200.0, n=100, wobble=0.0, lost=0):
    """n khung hình, góc dao động đều hai phía quanh ``angle``; ``lost`` khung cuối không nhận ra vật."""
    out = [(ahead / 1000, side / 1000, math.radians(angle + (wobble if k % 2 else -wobble))) for k in range(n - lost)]
    return out + [None] * lost


# ---------------------------------------------------------------- số đúng, tính từ thước
def test_ruler_distances_give_the_angle_with_the_sign_the_robot_uses():
    """Góc trước bên trái gần xe hơn: xe phải xoay sang trái, góc dương."""
    t = check.truth({"left": 1165, "right": 1235, "side": -20}, 800)
    assert t["angle"] == pytest.approx(5.02, abs=0.01)                 # asin(70 / 800)
    assert t["ahead"] == pytest.approx(1200) and t["side"] == -20
    assert check.truth({"left": 1235, "right": 1165}, 800)["angle"] == pytest.approx(-5.02, abs=0.01)


def test_numbers_may_have_a_decimal_comma_or_be_left_blank():
    assert check.truth({"angle": "-3,5", "side": "", "ahead": None}, 800) == {"angle": -3.5, "side": None, "ahead": None}
    assert check.truth({}, 800) == {"angle": None, "side": None, "ahead": None}


@pytest.mark.parametrize("body, says", [
    ({"left": 1200}, "cả hai góc"), ({"left": 1200, "right": 2100}, "rộng 800 mm"), ({"angle": "abc"}, "Góc thật"),
    ({"angle": 75}, "Góc thật"), ({"left": 0, "right": 10}, "góc trước bên trái"), ({"angle": "nan"}, "Góc thật")])
def test_wrong_ruler_numbers_are_explained(body, says):
    with pytest.raises(DeclarationError, match=says):
        check.truth(body, 800)


# ---------------------------------------------------------------- một lần đo
def test_a_good_run_passes_and_shows_how_steady_it_is():
    r = check.summarize(poses(5.1, side=21, ahead=1204, wobble=0.2), {"angle": 5.0, "side": 20.0, "ahead": 1200.0})
    assert r["passed"] is True and r["why"] == [] and r["frames"] == 100 and r["share"] == 1.0
    assert r["angle"] == {"true": 5.0, "mean": 5.1, "error": 0.1, "std": 0.2, "min": 4.9, "max": 5.3}
    assert r["side"]["error"] == 1.0 and r["ahead"]["error"] == 4.0
    json.dumps(r)


@pytest.mark.parametrize("got, says", [
    (dict(angle=5.7), "góc sai +0,70°"), (dict(angle=5.0, side=6.0), "lệch ngang sai +6 mm"),
    (dict(angle=5.0, lost=5), "nhận ra vật 95/100 khung")])
def test_a_bad_run_says_what_is_wrong(got, says):
    r = check.summarize(poses(**got), {"angle": 5.0, "side": 0.0, "ahead": None})
    assert r["passed"] is False and any(says in w for w in r["why"])


def test_left_and_right_mixed_up_is_pointed_out():
    r = check.summarize(poses(-5.0), {"angle": 5.0, "side": None, "ahead": None})
    assert r["passed"] is False and any("ngược" in w for w in r["why"])


def test_without_a_ruler_only_the_steadiness_is_kept():
    r = check.summarize(poses(5.0, wobble=0.1), {"angle": None, "side": None, "ahead": None})
    assert r["passed"] is None and r["angle"]["error"] is None and r["angle"]["std"] == 0.1


def test_no_frame_at_all_is_a_failed_run_without_numbers():
    r = check.summarize([None] * 100, {"angle": 5.0, "side": None, "ahead": None})
    assert r["passed"] is False and r["share"] == 0 and r["angle"]["mean"] is None


def test_another_object_must_never_be_taken_for_the_declared_one():
    """Đặt vật khác vào chỗ đó: đạt là không khung nào nhận ra, nhận ra dù chỉ một khung cũng là lỗi nặng."""
    other = check.truth({"other": True, "left": 1100, "right": 1200, "side": 30}, 800)
    assert other == {"angle": None, "side": None, "ahead": None, "other": True}
    good, bad = check.summarize([None] * 100, other), check.summarize(poses(5, lost=99), other)
    assert good["other"] is True and good["passed"] is True and good["why"] == []
    assert bad["passed"] is False and bad["why"] == ["nhận nhầm vật khác ở 1/100 khung hình"]
    assert check.summarize(poses(5), check.truth({}, 800))["other"] is False


# ---------------------------------------------------------------- cả bảng
def rows(errors):
    return [{**check.summarize(poses(a + e), {"angle": a, "side": None, "ahead": None}), "id": str(k)}
            for k, (a, e) in enumerate(errors)]


def test_overview_counts_and_finds_the_worst():
    o = check.overview(rows([(0, 0.1), (5, -0.3), (10, 0.7), (-5, -0.1)]))
    assert (o["runs"], o["passed"], o["worst"]) == (4, 3, 0.7) and o["advice"] == ""


def test_overview_recognises_a_camera_mounted_askew():
    """Lần nào cũng lệch về một phía gần bằng nhau: không phải nhiễu, chỉ cần đặt lại mốc 0."""
    o = check.overview(rows([(0, 0.8), (5, 0.9), (10, 0.7), (-5, 0.8)]))
    assert o["bias"] == pytest.approx(0.8) and o["worst_after_zero"] == pytest.approx(0.1)
    assert "mốc 0" in o["advice"] and "0,8" in o["advice"]


def test_overview_of_nothing():
    assert check.overview([])["runs"] == 0


# ---------------------------------------------------------------- lưu và xuất
def test_log_survives_a_restart_and_a_damaged_file(tmp_path):
    log = check.CheckLog(tmp_path)
    a, b = log.add({"note": "một"}), log.add({"note": "hai"})
    assert a["id"] != b["id"] and [r["note"] for r in check.CheckLog(tmp_path).all()] == ["một", "hai"]
    log.remove(a["id"])
    assert [r["note"] for r in log.all()] == ["hai"]
    log.path.write_text("{hỏng", encoding="utf-8")
    assert check.CheckLog(tmp_path).all() == []
    log.clear()
    assert log.all() == []


def test_table_opens_in_excel_with_vietnamese_numbers():
    row = {**check.summarize(poses(5.13), {"angle": 5.0, "side": None, "ahead": None}), "id": "1", "time": "2026-12-28 09:00:00",
           "object": "Pallet; loại \"A\"", "camera": "D435", "note": "=1+1"}
    data = check.table([row])
    assert data.startswith(b"\xef\xbb\xbf")                              # Excel cần dấu này mới đọc đúng tiếng Việt
    head, line = data.decode("utf-8-sig").splitlines()
    assert head.split(";")[:3] == ["Lúc", "Vật", "Góc thật (°)"]
    assert '"Pallet; loại ""A"""' in line and ";5,00;5,13;0,13;" in line and line.startswith("2026-12-28 09:00:00;")
    assert "'=1+1" in line                                               # ghi chú không được thành công thức
    assert ";vật khác;" not in line and ";vật khác;" in check.table([{**row, "other": True}]).decode("utf-8-sig")
