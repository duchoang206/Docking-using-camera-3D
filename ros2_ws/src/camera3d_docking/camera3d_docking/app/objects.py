"""Khai báo vật cần đo: người dùng nhập kích thước (mm), ở đây đổi ra mẫu cho bộ nhận dạng.

Một khai báo là ``{"id", "name", "kind", "params", "code", "dock"}``. ``KINDS`` mô tả từng loại vật cùng các ô cần
nhập; giao diện dựng mẫu nhập từ chính bảng này, nên thêm một loại vật chỉ cần sửa ở đây. ``code`` là mã robot dùng
để gọi vật, ``dock`` là cách xe vào vật (``DOCK``).
"""
from __future__ import annotations

import itertools
import json
import math
import re
import tempfile
import uuid
from collections.abc import Callable
from dataclasses import asdict, dataclass, replace
from functools import cached_property
from pathlib import Path

import numpy as np

from ..core import fileio
from ..core import template as tp
from ..core.shapes import Box, euro_pallet_boxes, rack_boxes, v_dock_boxes
from ..core.template import Template


class DeclarationError(ValueError):
    """Khai báo sai. Thông báo hiện thẳng cho người dùng nên phải nói rõ cần sửa gì."""


@dataclass(frozen=True)
class Field:
    key: str
    label: str
    default: object
    lo: float = 0.0
    hi: float = 0.0
    unit: str = "mm"
    type: str = "number"                 # number | bool | choice | text | address (máy:cổng)
                                         # | heights (nhiều độ cao, cách nhau dấu phẩy)
    choices: tuple = ()                  # ((giá trị, nhãn), ...)
    advanced: bool = False
    hint: str = ""
    when: tuple = ()                     # (khóa của ô khác, (các giá trị)): chỉ hiện ô này khi ô kia có giá trị đó

    def read(self, value):
        """Giá trị hợp lệ từ dữ liệu người dùng gửi lên."""
        if self.type == "bool":
            return bool(value)
        if self.type == "choice":
            if value not in [v for v, _ in self.choices]:
                raise DeclarationError(f"{self.label}: chọn một trong {', '.join(n for _, n in self.choices)}")
            return value
        if self.type in ("text", "address"):
            text = str(value or "").strip()
            if self.type == "address" and text and not re.fullmatch(r"[\w.\-]+:\d{1,5}", text):
                raise DeclarationError(f"{self.label}: viết theo dạng địa chỉ:cổng, ví dụ 192.168.1.50:5005")
            return text[:200]
        if self.type == "heights":
            parts = value if isinstance(value, list) else str(value).replace(";", ",").split(",")
            return sorted(self._number(v) for v in parts if str(v).strip())
        return self._number(value)

    def _number(self, value) -> float:
        try:
            number = float(value)
        except (TypeError, ValueError):
            number = math.nan
        if not self.lo <= number <= self.hi:             # NaN cũng rơi vào đây
            raise DeclarationError(f"{self.label} phải là số từ {self.lo:g} đến {self.hi:g} {self.unit}")
        return number


@dataclass(frozen=True)
class Kind:
    title: str
    hint: str
    fields: tuple = ()
    boxes: Callable | None = None        # tham số (mét) -> list[Box]
    presets: tuple = ()                  # ((tên, {tham số}), ...)
    open_top: bool = True                # được phép có vật khác ở phía trên
    way: str = "front"                   # cách xe vào khi người dùng chưa chọn
    letter: str = "V"                    # chữ đầu của mã tự đặt: V1, V2, ...


class Model:
    """Vật đã khai báo, đủ để nhận dạng và để vẽ. Mọi tọa độ trong frame vật, mét.

    Mẫu nhận dạng dựng mất 0,1 đến vài giây nên chỉ dựng khi cần đo; vẽ xem trước thì không cần.
    """

    def __init__(self, make_template: Callable[[], Template], boxes: list | None = None):
        self._make, self.boxes = make_template, boxes or []      # boxes rỗng với vật quét hoặc CAD

    @cached_property
    def template(self) -> Template:
        return self._make()

    @cached_property
    def outline(self) -> np.ndarray:
        """(K, 2, 3): các nét thấy được khi nhìn thẳng vào mặt trước."""
        return _outline(self.boxes) if self.boxes else _front_rectangle(self.template)

    @cached_property
    def dots(self) -> np.ndarray:
        """Điểm bề mặt, để vẽ vật không khai báo bằng khối hộp."""
        P = np.zeros((0, 3)) if self.boxes else self.template.points
        return P[:: max(1, len(P) // 1500)]

    @cached_property
    def size(self) -> tuple:
        """(rộng, sâu, cao); vật quét chỉ biết độ sâu của phần camera thấy được."""
        if not self.boxes:
            lo, hi = self.template.bounds
            return float(hi[1] - lo[1]), float(hi[0] - lo[0]), float(hi[2])
        c, s = (np.abs([f(b.yaw) for b in self.boxes]) for f in (np.cos, np.sin))
        size, mid = np.array([b.size for b in self.boxes]), np.array([b.center for b in self.boxes])
        half = np.c_[c * size[:, 0] + s * size[:, 1], s * size[:, 0] + c * size[:, 1], size[:, 2]] / 2
        depth, width, height = (mid + half).max(axis=0) - (mid - half).min(axis=0)
        return float(width), float(depth), float(height)


# ---------------------------------------------------------------------------------------- hình dạng
def _pallet(p) -> list:
    feet, t = (p["foot_right"], p["foot_mid"], p["foot_left"]), p["board"]
    D, W, H, fd = p["depth"], p["width"], p["height"], p["foot_depth"]
    if 0.0 < p["foot_mid"] < 0.02:
        raise DeclarationError("Rộng chân giữa: từ 20 mm trở lên, hoặc 0 khi pallet không có chân giữa")
    if sum(feet) > W - 0.1:
        raise DeclarationError("Tổng bề rộng ba chân phải nhỏ hơn bề rộng pallet ít nhất 100 mm (chỗ cho hai càng)")
    if 3 * fd > D:
        raise DeclarationError("Chiều sâu chân quá lớn so với chiều sâu pallet")
    leg = round(H - 3 * t, 6)
    if leg < 0.03:
        raise DeclarationError("Cao: thấp quá so với độ dày ván, chân pallet còn dưới 30 mm")
    if p["top"] == "along":                              # ván mặt chạy dọc theo càng: pallet EUR vào cạnh 800
        boxes = euro_pallet_boxes(D, W, leg, t, feet[::-1], fd, tuple(w * (W / 0.8) for w in
                                                                    (0.145, 0.10, 0.145, 0.10, 0.145)))
        return [b for b in (boxes if p["bottom"] else boxes[3:]) if b.size[1] > 0]
    feet = [w for w in feet if w]
    ys = (-(W - feet[0]) / 2, *([0.0] if len(feet) == 3 else []), (W - feet[-1]) / 2)
    xs = (fd / 2, D / 2, D - fd / 2)
    boxes = [Box((x, y, t + leg / 2), (fd, w, leg)) for y, w in zip(ys, feet) for x in xs]
    if p["top"] == "solid":                              # pallet nhựa: mặt liền
        boxes.append(Box((D / 2, 0.0, H - t), (D, W, 2 * t)))
        if p["bottom"]:
            boxes += [Box((D / 2, y, t / 2), (D, w, t)) for y, w in zip(ys, feet)]
        return boxes
    boxes += [Box((D / 2, y, t + leg + t / 2), (D, w, t)) for y, w in zip(ys, feet)]
    wide = [w * D / 0.8 for w in (0.145, 0.10, 0.145, 0.10, 0.145)]
    edge, gap = 0.0, (D - sum(wide)) / 4
    for w in wide:
        boxes.append(Box((edge + w / 2, 0.0, H - t / 2), (w, W, t)))
        edge += w + gap
    if p["bottom"]:
        boxes += [Box((x, 0.0, t / 2), (fd, W, t)) for x in xs]
    return boxes


def _box(p) -> list:
    return [Box((p["depth"] / 2, 0.0, p["height"] / 2), (p["depth"], p["width"], p["height"]))]


def _legs(p) -> list:
    D, W, H, leg, top = p["depth"], p["width"], p["height"], p["leg"], p["top"]
    deep = p["leg_depth"] or leg
    if 2 * leg >= W or 2 * deep >= D:
        raise DeclarationError("Cạnh chân quá lớn so với bề rộng hoặc chiều sâu")
    if top >= H:
        raise DeclarationError("Dày mặt trên phải nhỏ hơn chiều cao")
    boxes = [Box((x, y, (H - top) / 2), (deep, leg, H - top))
             for x in (deep / 2, D - deep / 2) for y in ((W - leg) / 2, (leg - W) / 2)]
    for z in (*p["shelves"], H):
        if z > H or z < top:
            raise DeclarationError(f"Độ cao các tầng phải từ {1000 * top:g} đến {1000 * H:g} mm")
        boxes.append(Box((D / 2, 0.0, z - top / 2), (D, W, top)))
    return boxes


def _rack(p) -> list:
    if any(z + p["beam_h"] > p["height"] for z in p["beams"]):
        raise DeclarationError("Độ cao các dầm phải thấp hơn chiều cao kệ")
    return rack_boxes(p["width"], p["depth"], p["height"], (p["upright"], p["upright"]), tuple(p["beams"]),
                      p["beam_h"])


def _vdock(p) -> list:
    return v_dock_boxes(p["opening"], p["depth"], p["height"], p["thickness"])


def _blocks(p) -> list:
    """Khối tự ghép: đo từ mép trước / mép trái / sàn; gốc tự dời về tâm mặt trước."""
    rows = p["blocks"]
    if not rows:
        raise DeclarationError("Thêm ít nhất một khối")
    boxes = [Box((r["from_front"] + r["depth"] / 2, -r["from_left"] - r["width"] / 2,
                  r["from_floor"] + r["height"] / 2), (r["depth"], r["width"], r["height"])) for r in rows]
    x0 = min(b.center[0] - b.size[0] / 2 for b in boxes)
    ys = [b.center[1] + k * b.size[1] / 2 for b in boxes for k in (-1, 1)]
    return [Box((b.center[0] - x0, b.center[1] - (min(ys) + max(ys)) / 2, b.center[2]), b.size) for b in boxes]


def _size(width, depth, height, lo=(50, 50, 40), hi=(3000, 3000, 2500)) -> tuple:
    return (Field("width", "Rộng mặt trước", width, lo[0], hi[0], hint="mặt quay về phía camera"),
            Field("depth", "Sâu", depth, lo[1], hi[1]), Field("height", "Cao", height, lo[2], hi[2]))


LIFT = Field("lift", "Đáy vật cách sàn", 0.0, 0.0, 2000.0, advanced=True, hint="0 khi vật đứng ngay trên sàn")
BLOCK = (Field("from_front", "Cách mặt trước", 0.0, 0.0, 3000.0), Field("from_left", "Cách mép trái", 0.0, 0.0, 3000.0),
         Field("from_floor", "Cách sàn", 0.0, 0.0, 2500.0), Field("depth", "Sâu", 200.0, 10.0, 3000.0),
         Field("width", "Rộng", 200.0, 10.0, 3000.0), Field("height", "Cao", 200.0, 10.0, 2500.0))
AXES = (("+x", "+X"), ("-x", "−X"), ("+y", "+Y"), ("-y", "−Y"), ("+z", "+Z"), ("-z", "−Z"))
UNITS = {"mm": 0.001, "cm": 0.01, "m": 1.0, "inch": 0.0254}

KINDS = {
    "pallet": Kind("Pallet", "Pallet gỗ hoặc nhựa, ba hàng chân, hai hốc càng", (
        *_size(800.0, 1200.0, 144.0, (400, 400, 80), (2000, 2000, 300)),
        Field("foot_left", "Rộng chân trái", 100.0, 20.0, 400.0, advanced=True),
        Field("foot_mid", "Rộng chân giữa", 145.0, 0.0, 400.0, advanced=True, hint="0: không có chân giữa"),
        Field("foot_right", "Rộng chân phải", 100.0, 20.0, 400.0, advanced=True),
        Field("foot_depth", "Sâu của chân", 145.0, 20.0, 600.0, advanced=True),
        Field("board", "Dày một lớp ván", 22.0, 8.0, 60.0, advanced=True),
        Field("top", "Mặt trên", "along", type="choice", advanced=True, choices=(
            ("along", "Ván dọc theo càng"), ("across", "Ván ngang"), ("solid", "Mặt liền (nhựa)"))),
        Field("bottom", "Có ván đáy", True, type="bool", advanced=True), LIFT), _pallet, (
        ("EUR 1200×800, vào cạnh 800", {}),
        ("EUR 1200×800, vào cạnh 1200", {"width": 1200, "depth": 800, "foot_left": 145, "foot_mid": 145,
                                         "foot_right": 145, "foot_depth": 100, "top": "across"}),
        ("1200×1000, vào cạnh 1000", {"width": 1000, "depth": 1200}),
        ("1200×1000, vào cạnh 1200", {"width": 1200, "depth": 1000, "foot_left": 145, "foot_mid": 145,
                                      "foot_right": 145, "foot_depth": 100, "top": "across"}),
        ("1100×1100 nhựa", {"width": 1100, "depth": 1100, "height": 150, "top": "solid", "bottom": False})),
        way="fork", letter="P"),
    "box": Kind("Thùng, tủ, khối hộp", "Vật có mặt trước phẳng", (
        *_size(600.0, 400.0, 400.0),
        Field("stacked", "Có thể có đồ đặt lên trên", False, type="bool", advanced=True), LIFT), _box, (
        ("Thùng carton 600×400×400", {}), ("Thùng nhỏ 300×200×200", {"width": 300, "depth": 200, "height": 200}),
        ("Tủ 800×600×1800", {"width": 800, "depth": 600, "height": 1800})), open_top=False),
    "legs": Kind("Bàn, kệ, xe đẩy bốn chân", "Vật có chân và mặt phẳng ở trên", (
        *_size(600.0, 900.0, 900.0, (200, 200, 150)), Field("leg", "Cạnh chân", 50.0, 15.0, 300.0),
        Field("leg_depth", "Sâu của chân", 0.0, 0.0, 600.0, advanced=True, hint="0: chân vuông"),
        Field("top", "Dày mặt trên", 30.0, 5.0, 300.0, advanced=True),
        Field("shelves", "Độ cao các tầng dưới", "", 5.0, 2500.0, type="heights", advanced=True,
              hint="ví dụ: 200, 550; để trống nếu không có"), LIFT), _legs, (
        ("Xe đẩy 600×900×900", {"shelves": "200"}),
        ("Xe đẩy để robot chui gầm 800×900×400", {"width": 800, "height": 400, "leg": 40}),
        ("Bàn 1200×600×750", {"width": 1200, "depth": 600, "height": 750})), way="under", letter="T"),
    "rack": Kind("Kệ kho", "Một khoang kệ: bốn cột và các dầm ngang", (
        Field("width", "Lọt lòng giữa hai cột", 1000.0, 300.0, 3000.0), Field("depth", "Sâu", 900.0, 200.0, 2000.0),
        Field("height", "Cao", 2000.0, 300.0, 4000.0), Field("upright", "Cạnh cột", 80.0, 20.0, 300.0),
        Field("beams", "Độ cao đáy các dầm", "150, 1200", 0.0, 4000.0, type="heights"),
        Field("beam_h", "Cao của dầm", 100.0, 20.0, 400.0, advanced=True), LIFT), _rack),
    "vdock": Kind("Trạm sạc rãnh chữ V", "Rãnh chữ V mở về phía robot, định vị chính xác nhất", (
        Field("opening", "Rộng miệng V", 500.0, 150.0, 2000.0), Field("depth", "Sâu của V", 200.0, 50.0, 1000.0),
        Field("height", "Cao", 250.0, 60.0, 2000.0), Field("thickness", "Dày tấm", 30.0, 3.0, 200.0, advanced=True),
        LIFT), _vdock),
    "blocks": Kind("Tự ghép từ các khối hộp", "Vật hình dạng lạ: xấp xỉ bằng vài khối hộp", boxes=_blocks),
    "mesh": Kind("File CAD (STL, OBJ)", "Tải bản vẽ 3D của vật lên", (
        Field("unit", "Đơn vị trong file", "mm", type="choice", choices=tuple((k, k) for k in UNITS)),
        Field("up", "Trục hướng lên", "+z", type="choice", choices=AXES),
        Field("front", "Mặt trước quay về", "-x", type="choice", choices=AXES), LIFT)),
    "scan": Kind("Quét bằng camera", "Đặt vật trước camera rồi bấm quét, không cần đo kích thước"),
}

WAYS = (("fork", "Xỏ càng"), ("under", "Chui gầm"), ("front", "Dừng trước mặt"))
# Xe vào vật ra sao. Các độ cao tính từ sàn tới mặt nâng: mặt trên của càng, hoặc bàn nâng.
DOCK = (
    Field("way", "Cách xe vào", "front", type="choice", choices=WAYS),
    Field("gap", "Dừng còn cách mặt vật", 50.0, 0.0, 2000.0, when=("way", ("fork", "front")),
          hint="tính từ mũi xe; xỏ càng thì tính từ lưng càng"),
    Field("offset", "Vào sâu thêm so với giữa vật", 0.0, -1500.0, 1500.0, when=("way", ("under",)),
          hint="0: tâm xe đứng đúng giữa vật"),
    Field("start", "Bắt đầu vào khi còn cách", 0.0, 0.0, 4000.0, advanced=True,
          hint="từ mũi xe hoặc mũi càng tới mặt vật; 0: tự tính"),
    Field("lift_in", "Độ cao càng lúc vào", 0.0, 0.0, 3000.0, advanced=True, when=("way", ("fork",)),
          hint="0: tự tính, giữa hốc"),
    Field("lift_up", "Vào xong thì nâng tới", 0.0, 0.0, 3000.0, advanced=True, when=("way", ("fork", "under")),
          hint="0: tự tính"),
)
CODE = re.compile(r"[A-Z0-9][A-Z0-9_-]{0,7}")


def dock_fields(kind: str) -> tuple:
    return replace(DOCK[0], default=KINDS[kind].way), *DOCK[1:]


def read_code(value) -> str:
    """Mã robot dùng để gọi vật; mã đi trong dòng chữ qua cổng nối tiếp nên chỉ nhận chữ không dấu và số."""
    code = str(value or "").strip().upper()
    if code and not CODE.fullmatch(code):
        raise DeclarationError("Mã vật: 1 đến 8 chữ không dấu hoặc số, không có dấu cách, ví dụ P1")
    return code


def describe() -> dict:
    """Bảng loại vật cho giao diện, chỉ gồm kiểu JSON."""
    out = {}
    for key, k in KINDS.items():
        out[key] = {"title": k.title, "hint": k.hint, "fields": [asdict(f) for f in k.fields],
                    "presets": [{"name": n, "params": p} for n, p in k.presets],
                    "dock": [asdict(f) for f in dock_fields(key)]}
    out["blocks"]["block"] = [asdict(f) for f in BLOCK]
    return out


# ---------------------------------------------------------------------------------------- dựng mẫu
def check(spec: dict) -> dict:
    """Khai báo đã điền đủ giá trị mặc định, mọi số nằm trong giới hạn. Sai -> DeclarationError."""
    kind = KINDS.get(spec.get("kind"))
    if kind is None:
        raise DeclarationError(f"Không có loại vật {spec.get('kind')!r}")
    given = spec.get("params") or {}
    params = {f.key: f.read(given.get(f.key, f.default)) for f in kind.fields}
    if spec["kind"] == "blocks":
        rows = given.get("blocks") or []
        if len(rows) > 40:
            raise DeclarationError("Tối đa 40 khối")
        params["blocks"] = [{f.key: f.read(r.get(f.key, f.default)) for f in BLOCK} for r in rows]
    name = " ".join(str(spec.get("name") or kind.title).split())[:80]
    way = spec["dock"] if isinstance(spec.get("dock"), dict) else {}
    return {"id": spec.get("id") or "", "name": name, "kind": spec["kind"], "params": params,
            "code": read_code(spec.get("code")),
            "dock": {f.key: f.read(way.get(f.key, f.default)) for f in dock_fields(spec["kind"])}}


def _meters(params: dict, fields) -> dict:
    lengths = {f.key for f in fields if f.unit == "mm" and f.type in ("number", "heights")}
    return {k: ([x / 1000.0 for x in v] if isinstance(v, list) else v / 1000.0) if k in lengths else v
            for k, v in params.items()}


def _outline(boxes) -> np.ndarray:
    """Hình chiếu đứng của vật: nét ở chỗ độ sâu thay đổi, mỗi nét nằm đúng độ sâu của nó.

    Tấm xoay nghiêng (trạm sạc chữ V) thì lấy bốn cạnh của mặt lớn.
    """
    out = []
    for b in boxes:
        if b.yaw:
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            half = [(k * b.size[0] / 2, m * b.size[2] / 2) for k, m in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            V = [(b.center[0] + c * u, b.center[1] + s * u, b.center[2] + v) for u, v in half]
            out += [(V[k], V[k - 1]) for k in range(4)]
    flat = [b for b in boxes if not b.yaw]
    if not flat:
        return np.array(out).reshape(-1, 2, 3)
    lo = np.array([np.subtract(b.center, np.divide(b.size, 2)) for b in flat]).round(5)
    hi = np.array([np.add(b.center, np.divide(b.size, 2)) for b in flat]).round(5)
    Y, Z = (np.unique(np.r_[lo[:, k], hi[:, k]]) for k in (1, 2))
    D = np.full((len(Z) + 1, len(Y) + 1), np.inf)        # độ sâu mặt gần nhất của từng ô, viền ngoài trống
    for a, b in zip(lo, hi):
        i0, i1 = np.searchsorted(Y, (a[1], b[1])) + 1
        k0, k1 = np.searchsorted(Z, (a[2], b[2])) + 1
        D[k0:k1, i0:i1] = np.minimum(D[k0:k1, i0:i1], a[0])

    def walk(near, far, point, n):
        """Gộp các đoạn liền nhau có cùng độ sâu trên một đường thẳng."""
        depth = np.where(np.abs(np.where(np.isinf(near), 1e3, near) - np.where(np.isinf(far), 1e3, far)) > 0.03,
                         np.minimum(near, far), np.inf)
        start = 0
        for k in range(1, n + 1):
            if k == n or depth[k] != depth[start]:
                if np.isfinite(depth[start]):
                    out.append((point(depth[start], start), point(depth[start], k)))
                start = k

    for i, y in enumerate(Y):                            # nét đứng giữa hai cột ô kề nhau
        walk(D[1:-1, i], D[1:-1, i + 1], lambda x, k, y=y: (x, y, Z[k]), len(Z) - 1)
    for k, z in enumerate(Z):                            # nét ngang giữa hai hàng ô kề nhau
        walk(D[k, 1:-1], D[k + 1, 1:-1], lambda x, i, z=z: (x, Y[i], z), len(Y) - 1)
    return np.array(out, dtype=float).reshape(-1, 2, 3)


def _front_rectangle(t: Template) -> np.ndarray:
    F = t.front_points()
    (x, y0, z0), (_, y1, z1) = F.min(axis=0), F.max(axis=0)
    V = [(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)]
    return np.array([(V[k], V[k - 1]) for k in range(4)])


def spacing_for(width: float, height: float = 0.0) -> float:
    """Khoảng cách điểm của mẫu: 1 cm, mau hơn với vật hẹp, thưa hơn với vật cao trên 1,3 m cho đỡ nặng."""
    return 0.014 if height > 1.3 else min(0.010, max(0.004, 0.025 * width))


def build(spec: dict, file: Path | None = None) -> Model:
    """Khai báo -> ``Model``. ``file``: bản vẽ CAD, hoặc mẫu đã quét (.npz)."""
    spec = check(spec)
    kind, params = KINDS[spec["kind"]], spec["params"]
    if spec["kind"] == "scan":
        if file is None:
            raise DeclarationError("Vật quét chưa có dữ liệu, hãy quét lại")
        t = Template.load(file)
        return Model(lambda: t)
    if spec["kind"] == "mesh":
        return _build_mesh(spec, params, file)
    if spec["kind"] == "blocks":
        boxes = _blocks({"blocks": [_meters(r, BLOCK) for r in params["blocks"]]})
    else:
        boxes = kind.boxes(_meters(params, kind.fields))
    lift = params.get("lift", 0.0) / 1000.0
    if lift:
        boxes = [Box((b.center[0], b.center[1], b.center[2] + lift), b.size, b.yaw) for b in boxes]
    open_top = bool(params.get("stacked", kind.open_top))
    model = Model(lambda: _template(model, spec["name"], open_top), boxes)
    return model


def _template(model: Model, name: str, open_top: bool) -> Template:
    width, _, height = model.size
    top = max(b.center[2] + b.size[2] / 2 for b in model.boxes)
    # Pallet, trạm sạc: đúng các điểm nhìn đã dùng khi đo độ chính xác. Vật cao: thêm điểm nhìn từ trên xuống.
    heights = (0.25, 0.6) if top < 0.3 else (0.25, 0.6, round(top + 0.4, 3))
    return tp.template_from_boxes(model.boxes, name, spacing_for(width, height), cam_heights=heights,
                                  meta={"open_top": open_top})


def _build_mesh(spec, params, file) -> Model:
    if file is None:
        raise DeclarationError("Chưa có file CAD")
    try:
        V, F = fileio.read_mesh(file)
    except (ValueError, IndexError, OSError) as ex:
        raise DeclarationError(f"Không đọc được file CAD: {ex}") from ex
    if not len(V) or not len(F):
        raise DeclarationError("File CAD không có tam giác nào (cần STL hoặc OBJ)")
    axis = {f"{s}{a}": k * np.eye(3)["xyz".index(a)] for a in "xyz" for s, k in (("+", 1.0), ("-", -1.0))}
    x, z = -axis[params["front"]], axis[params["up"]]
    if abs(float(x @ z)) > 0.5:
        raise DeclarationError("Mặt trước và trục hướng lên phải là hai trục khác nhau")
    V = V @ np.array([x, np.cross(z, x), z]).T * UNITS[params["unit"]]
    lo, hi = V.min(axis=0), V.max(axis=0)
    size = hi - lo
    if size.max() > 5.0 or size.max() < 0.03:
        raise DeclarationError(f"Vật trong file dài {1000 * size.max():.0f} mm: kiểm tra lại đơn vị")
    V = V - (lo[0], (lo[1] + hi[1]) / 2, lo[2]) + (0.0, 0.0, params["lift"] / 1000.0)
    try:
        t = tp.template_from_mesh(V, F, spacing_for(size[1], size[2]), name=spec["name"], meta={"open_top": False})
    except ValueError as ex:
        raise DeclarationError(f"{ex}. Thử đổi mặt trước hoặc trục hướng lên") from ex
    return Model(lambda: t)


# ---------------------------------------------------------------------------------------- kho lưu
def check_suffix(suffix: str) -> None:
    if suffix not in ObjectStore.FILES["mesh"]:
        raise DeclarationError("Chỉ nhận file .stl hoặc .obj")


def build_mesh(params: dict, suffix: str, data: bytes) -> Model:
    """Dựng thử bản vẽ CAD chưa lưu."""
    check_suffix(suffix)
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder) / f"ve{suffix}"
        file.write_bytes(data)
        model = build({"kind": "mesh", "params": params}, file)
        model.template                                     # phải đọc xong trước khi file bị xóa
    return model


class ObjectStore:
    """Mỗi vật một file JSON trong ``<thư mục dữ liệu>/objects``, kèm file CAD hoặc mẫu quét cùng tên."""

    ID = re.compile(r"[a-z0-9][a-z0-9-]{0,39}")
    FILES = {"scan": (".npz",), "mesh": (".stl", ".obj")}

    def __init__(self, data_dir):
        self.folder = Path(data_dir) / "objects"
        self.folder.mkdir(parents=True, exist_ok=True)
        if not any(self.folder.glob("*.json")):
            self.save({"id": "pallet-eur", "name": "Pallet EUR, vào cạnh 800", "kind": "pallet", "params": {}})
        for spec in self.all():                          # do phiên bản trước ghi, khi vật chưa có mã
            if not spec["code"]:
                self._write(self._path(spec["id"]), self._with_code(spec))

    def _path(self, key: str) -> Path | None:
        return self.folder / f"{key}.json" if self.ID.fullmatch(str(key)) else None

    def all(self) -> list:
        """Mọi vật đọc được, cũ trước mới sau."""
        specs = [self.get(p.stem) for p in sorted(self.folder.glob("*.json"), key=lambda p: p.stat().st_ctime)]
        return [s for s in specs if s]

    def get(self, key: str) -> dict | None:
        path = self._path(key)
        try:
            return {**check(json.loads(path.read_text(encoding="utf-8"))), "id": key} if path else None
        except (OSError, ValueError, AttributeError):    # thiếu, hỏng, hoặc do phiên bản khác ghi
            return None

    def find(self, code: str) -> dict | None:
        """Vật mang mã này."""
        code = str(code or "").strip().upper()
        return next((s for s in self.all() if code and s["code"] == code), None)

    def _with_code(self, spec: dict) -> dict:
        """Khai báo kèm mã riêng của nó: mã đã chọn, không thì mã chưa ai dùng, ví dụ P2."""
        taken = {s["code"]: s["name"] for s in self.all() if s["code"] and s["id"] != spec["id"]}
        if spec["code"] in taken:
            raise DeclarationError(f"Mã {spec['code']} đang dùng cho {taken[spec['code']]}: chọn mã khác")
        names = (f"{KINDS[spec['kind']].letter}{k}" for k in itertools.count(1))
        return {**spec, "code": spec["code"] or next(n for n in names if n not in taken)}

    def save(self, spec: dict, file: tuple | None = None) -> dict:
        """Ghi khai báo sau khi đã dựng thử được mẫu. ``file``: (đuôi, dữ liệu) của bản vẽ CAD mới."""
        old = self.get(spec.get("id") or "") or {"code": "", "dock": {}}
        spec = check({"dock": old["dock"], **spec, "code": spec.get("code") or old["code"]})
        spec["id"] = spec["id"] or uuid.uuid4().hex[:8]
        path = self._path(spec["id"])
        if path is None:
            raise DeclarationError("Tên file của vật không hợp lệ")
        spec = self._with_code(spec)
        if file is None:
            build(spec, self._file(path, spec["kind"]))
        else:
            suffix, data = file
            new = path.with_name(f"moi-{spec['id']}{suffix}")
            check_suffix(suffix)
            try:
                new.write_bytes(data)
                build(spec, new)
                for s in self.FILES["mesh"]:
                    path.with_suffix(s).unlink(missing_ok=True)
                new.replace(path.with_suffix(suffix))
            finally:
                new.unlink(missing_ok=True)
        self._write(path, spec)
        return spec

    def save_scan(self, name: str, template: Template) -> dict:
        spec = self._with_code(check({"id": uuid.uuid4().hex[:8], "name": name, "kind": "scan"}))
        path = self._path(spec["id"])
        template.save(path.with_suffix(".npz"))
        self._write(path, spec)
        return spec

    @staticmethod
    def _write(path: Path, spec: dict) -> None:
        path.write_text(json.dumps(spec, ensure_ascii=False, indent=2), encoding="utf-8")

    def _file(self, path: Path, kind: str) -> Path | None:
        found = [path.with_suffix(s) for s in self.FILES.get(kind, ()) if path.with_suffix(s).is_file()]
        return found[0] if found else None

    def file(self, key: str) -> Path | None:
        """File CAD hoặc mẫu quét đi kèm vật, nếu có."""
        spec = self.get(key)
        return self._file(self._path(key), spec["kind"]) if spec else None

    def delete(self, key: str) -> None:
        path = self._path(key)
        if path:
            for p in (path, *(path.with_suffix(s) for files in self.FILES.values() for s in files)):
                p.unlink(missing_ok=True)
