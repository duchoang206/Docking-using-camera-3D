"""Khai báo vật: kích thước (mm) người dùng nhập -> mẫu để nhận dạng, và kho lưu các vật đã khai báo."""
import json

import numpy as np
import pytest

from camera3d_docking.app import objects as ob
from camera3d_docking.core import shapes as s


def size_of(model):
    lo, hi = model.template.bounds
    return tuple(1000 * (hi - lo)), tuple(1000 * lo)


@pytest.mark.parametrize("kind", [k for k in ob.KINDS if ob.KINDS[k].fields and ob.KINDS[k].boxes])
def test_every_kind_builds_with_its_defaults(kind):
    model = ob.build({"kind": kind, "params": {}})
    assert len(model.template.points) > 100 and model.boxes
    assert ob.describe()[kind]["title"] and all(f["label"] for f in ob.describe()[kind]["fields"])
    json.dumps(ob.describe())                                   # giao diện nhận bảng này dạng JSON


def test_euro_pallet_is_the_validated_model():
    model = ob.build({"kind": "pallet", "params": {}})
    assert model.boxes == s.euro_pallet_boxes()
    assert model.template.meta.get("open_top", True)            # trên pallet thường có hàng


def test_declared_size_becomes_the_model_size():
    model = ob.build({"kind": "box", "params": {"width": 600, "depth": 400, "height": 350}})
    (depth, width, height), (x0, y0, z0) = size_of(model)
    assert (depth, width, height) == pytest.approx((400, 600, 350), abs=12)
    assert x0 == pytest.approx(0, abs=6) and y0 == pytest.approx(-300, abs=6)
    assert model.template.meta["open_top"] is False
    pallet = ob.build({"kind": "pallet", "params": {"width": 1200, "depth": 1000, "height": 150}})
    (depth, width, height), _ = size_of(pallet)
    assert (depth, width, height) == pytest.approx((1000, 1200, 150), abs=12)


def test_object_above_the_floor():
    model = ob.build({"kind": "box", "params": {"width": 400, "depth": 300, "height": 200, "lift": 500}})
    lo, hi = model.template.bounds
    assert lo[2] == pytest.approx(0.5, abs=0.01) and hi[2] == pytest.approx(0.7, abs=0.01)


def test_custom_blocks_are_recentred_on_the_front_face():
    """Người dùng đo từ góc nào cũng được: gốc tự dời về tâm mặt trước."""
    blocks = [{"from_front": 100, "from_left": 50, "from_floor": 0, "depth": 300, "width": 200, "height": 500},
              {"from_front": 150, "from_left": 250, "depth": 300, "width": 400, "height": 200}]
    model = ob.build({"kind": "blocks", "params": {"blocks": blocks}})
    lo, hi = model.template.bounds
    assert lo[0] == pytest.approx(0.0, abs=0.006)
    assert (lo[1] + hi[1]) / 2 == pytest.approx(0.0, abs=0.006) and hi[1] - lo[1] == pytest.approx(0.6, abs=0.012)
    assert hi[2] == pytest.approx(0.5, abs=0.006)
    tall = max(model.boxes, key=lambda b: b.size[2])
    assert tall.center[1] == pytest.approx(0.2)                  # khối sát mép trái nằm phía +y


def test_cad_file_is_kept_with_the_object_only_when_it_can_be_read(tmp_path):
    store = ob.ObjectStore(tmp_path)
    V = [(x, y, z) for x in (0, 200.0) for y in (0, 500.0) for z in (0, 300.0)]
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
         (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    write_stl(tmp_path / "a.stl", V, F)
    good = (tmp_path / "a.stl").read_bytes()
    spec = store.save({"name": "Hộp CAD", "kind": "mesh", "params": {}}, (".stl", good))
    assert store.file(spec["id"]).read_bytes() == good
    for bad in ((".stl", b"rac"), (".exe", good)):
        with pytest.raises(ob.DeclarationError):
            store.save(spec, bad)
    assert store.file(spec["id"]).read_bytes() == good and len(list(store.folder.glob("moi-*"))) == 0
    store.save({**spec, "name": "Đổi tên"})                      # sửa mà không gửi lại file
    assert store.get(spec["id"])["name"] == "Đổi tên"
    store.delete(spec["id"])
    assert not list(store.folder.glob(spec["id"] + "*"))


@pytest.mark.parametrize("spec, words", [
    ({"kind": "box", "params": {"width": 5}}, "Rộng"),
    ({"kind": "box", "params": {"width": "abc"}}, "Rộng"),
    ({"kind": "box", "params": {"height": float("nan")}}, "Cao"),
    ({"kind": "pallet", "params": {"width": 500, "foot_mid": 250}}, "chân"),
    ({"kind": "pallet", "params": {"height": 60}}, "Cao"),
    ({"kind": "blocks", "params": {"blocks": []}}, "khối"),
    ({"kind": "ufo", "params": {}}, "loại vật"),
])
def test_wrong_declaration_says_what_to_fix(spec, words):
    with pytest.raises(ob.DeclarationError, match=words):
        ob.build(spec)


def write_stl(path, V, F):
    tri = np.zeros(len(F), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    tri["v"] = np.asarray(V, float)[np.asarray(F)]
    path.write_bytes(b" " * 80 + np.uint32(len(F)).tobytes() + tri.tobytes())


def box_mesh(w, h, d):
    """Hộp vẽ kiểu CAD: x rộng, y cao, z sâu (mm), một góc ở gốc tọa độ."""
    V = [(x, y, z) for x in (0, w) for y in (0, h) for z in (0, d)]
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
         (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return V, F


def test_cad_file_with_other_units_and_axes(tmp_path):
    """CAD vẽ bằng mm, trục Y hướng lên, mặt trước quay về +Z: vẫn ra đúng kích thước."""
    write_stl(tmp_path / "hop.stl", *box_mesh(500.0, 300.0, 200.0))
    model = ob.build({"kind": "mesh", "params": {"unit": "mm", "up": "+y", "front": "+z"}}, tmp_path / "hop.stl")
    (depth, width, height), (x0, y0, z0) = size_of(model)
    assert (depth, width, height) == pytest.approx((200, 500, 300), abs=12)
    assert x0 == pytest.approx(0, abs=6) and y0 == pytest.approx(-250, abs=6)
    with pytest.raises(ob.DeclarationError, match="đơn vị"):     # 500 m: chọn nhầm đơn vị
        ob.build({"kind": "mesh", "params": {"unit": "m", "up": "+y", "front": "+z"}}, tmp_path / "hop.stl")


def test_store_keeps_objects_between_runs(tmp_path):
    store = ob.ObjectStore(tmp_path)
    first = store.all()
    assert first and first[0]["kind"] == "pallet"                # mở lần đầu đã có sẵn vật để dùng
    spec = store.save({"name": "Thùng <b>xanh</b>", "kind": "box", "params": {"width": 600}})
    assert spec["id"] and spec["params"]["width"] == 600 and spec["params"]["depth"] == 400
    again = ob.ObjectStore(tmp_path)
    assert again.get(spec["id"])["name"] == "Thùng <b>xanh</b>"
    spec["params"]["width"] = 700
    again.save(spec)
    assert again.get(spec["id"])["params"]["width"] == 700 and len(again.all()) == len(first) + 1
    again.delete(spec["id"])
    assert again.get(spec["id"]) is None and len(ob.ObjectStore(tmp_path).all()) == len(first)


def test_store_refuses_ids_that_leave_its_folder(tmp_path):
    store = ob.ObjectStore(tmp_path / "du-lieu")
    outside = tmp_path / "x.json"
    outside.write_text("{}")
    for bad in ("../x", "..\\x", "a/b", "C:x", "." * 3):
        assert store.get(bad) is None
        with pytest.raises(ob.DeclarationError):
            store.save({"id": bad, "name": "a", "kind": "box", "params": {}})
        store.delete(bad)
    assert store.get("") is None and outside.exists()


def test_broken_file_in_the_store_is_skipped(tmp_path):
    store = ob.ObjectStore(tmp_path)
    n = len(store.all())
    (store.folder / "hong.json").write_text("{khong phai json", encoding="utf-8")
    assert len(ob.ObjectStore(tmp_path).all()) == n


def test_outline_is_the_front_view_of_the_object():
    """Nét vẽ lên ảnh camera: chỉ các đường thấy được khi nhìn thẳng vào mặt trước."""
    box = ob.build({"kind": "box", "params": {"width": 600, "depth": 400, "height": 300}})
    assert box.outline.shape == (4, 2, 3)                        # một hộp: bốn cạnh mặt trước
    assert np.ptp(box.outline[..., 0]) == 0.0
    assert box.outline[..., 1].max() == pytest.approx(0.3) and box.outline[..., 2].max() == pytest.approx(0.3)
    pallet = ob.build({"kind": "pallet", "params": {}})
    x, y, z = np.moveaxis(pallet.outline, -1, 0)
    pocket = [(y[k].min(), y[k].max()) for k in range(len(x)) if np.ptp(z[k]) == 0.0 and z[k, 0] == pytest.approx(0.1)]
    assert sorted(np.round(pocket, 4).ravel()) == pytest.approx([-0.3, -0.0725, 0.0725, 0.3])   # trần hai hốc càng
    assert len(pallet.outline) < 40                              # không vẽ các khối bị che phía sau
    step = ob.build({"kind": "blocks", "params": {"blocks": [
        {"width": 300, "depth": 200, "height": 200}, {"from_front": 200, "width": 300, "depth": 200, "height": 500}]}})
    assert set(np.round(np.unique(step.outline[..., 0]), 3)) == {0.0, 0.2}     # bậc sau cao hơn nên thấy được


def test_outline_without_boxes_is_the_front_rectangle(tmp_path):
    t = ob.build({"kind": "box", "params": {}}).template
    t.save(tmp_path / "quet.npz")
    model = ob.build({"kind": "scan", "params": {}}, tmp_path / "quet.npz")
    assert model.outline.shape == (4, 2, 3) and len(model.dots) > 100 and not model.boxes
    assert model.outline[..., 1].max() == pytest.approx(0.3, abs=0.01)


# ------------------------------------------------------------------ mã vật và cách xe vào
def test_every_object_gets_its_own_code(tmp_path):
    store = ob.ObjectStore(tmp_path)
    assert [o["code"] for o in store.all()] == ["P1"]
    assert store.save({"name": "Pallet nhựa", "kind": "pallet"})["code"] == "P2"
    assert store.save({"name": "Xe đẩy", "kind": "legs"})["code"] == "T1"
    assert store.save({"name": "Thùng", "kind": "box"})["code"] == "V1"
    assert store.find("t1")["name"] == "Xe đẩy" and store.find(" P2 ")["name"] == "Pallet nhựa"
    assert store.find("P9") is None and store.find("") is None


def test_code_can_be_chosen_but_not_shared(tmp_path):
    store = ob.ObjectStore(tmp_path)
    cart = store.save({"name": "Xe đẩy", "kind": "legs", "code": " xe-a "})
    assert cart["code"] == "XE-A"
    with pytest.raises(ob.DeclarationError, match="XE-A.*Xe đẩy"):
        store.save({"name": "Khác", "kind": "box", "code": "xe-a"})
    assert store.save({**cart, "name": "Xe đẩy to"})["code"] == "XE-A"        # chính nó thì được
    for bad in ("P 1", "P,1", "P*", "PALLETDAI", "Đ1"):                        # mã đi trong dòng chữ qua cổng nối tiếp
        with pytest.raises(ob.DeclarationError, match="Mã vật"):
            store.save({"name": "x", "kind": "box", "code": bad})


def test_objects_saved_by_the_previous_version_get_a_code_once(tmp_path):
    folder = tmp_path / "objects"
    folder.mkdir()
    for k, kind in (("a1", "pallet"), ("b2", "legs"), ("c3", "pallet")):
        (folder / f"{k}.json").write_text(json.dumps({"id": k, "name": k, "kind": kind, "params": {}}))
    first = {o["id"]: o["code"] for o in ob.ObjectStore(tmp_path).all()}
    assert sorted(first.values()) == ["P1", "P2", "T1"] and first["b2"] == "T1"
    assert {o["id"]: o["code"] for o in ob.ObjectStore(tmp_path).all()} == first


def test_way_in_follows_the_kind_until_it_is_chosen(tmp_path):
    ways = {k: ob.check({"kind": k, "params": {"blocks": [{}]}})["dock"]["way"] for k in ob.KINDS}
    assert (ways["pallet"], ways["legs"], ways["box"], ways["vdock"]) == ("fork", "under", "front", "front")
    assert ob.describe()["legs"]["dock"][0]["default"] == "under"             # giao diện chọn sẵn đúng cách vào
    store = ob.ObjectStore(tmp_path)
    cart = store.save({"name": "Xe", "kind": "legs", "dock": {"way": "front", "gap": 120}})
    assert cart["dock"]["way"] == "front" and cart["dock"]["gap"] == 120
    again = store.save({k: v for k, v in cart.items() if k not in ("dock", "code")})
    assert again["dock"] == cart["dock"] and again["code"] == cart["code"]    # không nói tới thì giữ như đã khai
    with pytest.raises(ob.DeclarationError, match="còn cách"):
        store.save({**cart, "dock": {"gap": -5}})


def test_pallet_with_two_rows_of_feet_and_table_with_long_feet():
    pallet = ob.build({"kind": "pallet", "params": {"foot_mid": 0}})
    assert not [b for b in pallet.boxes if abs(b.center[1]) < 0.05 and b.center[2] < 0.09]    # giữa hai chân để trống
    assert all(min(b.size) > 0 for b in pallet.boxes) and pallet.size == ob.build({"kind": "pallet"}).size
    with pytest.raises(ob.DeclarationError, match="chân giữa"):
        ob.build({"kind": "pallet", "params": {"foot_mid": 5}})
    for top in ("across", "solid"):
        boxes = ob.build({"kind": "pallet", "params": {"foot_mid": 0, "top": top}}).boxes
        assert all(min(b.size) > 0 for b in boxes)
    table = ob.build({"kind": "legs", "params": {"leg": 40, "leg_depth": 120}})
    feet = [b for b in table.boxes if b.size[1] == pytest.approx(0.04)]
    assert len(feet) == 4 and all(b.size[0] == pytest.approx(0.12) for b in feet)
    assert min(b.center[0] - b.size[0] / 2 for b in feet) == pytest.approx(0.0)
