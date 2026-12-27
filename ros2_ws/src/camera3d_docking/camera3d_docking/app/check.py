"""Đo kiểm: so số ứng dụng đo được với số đo bằng thước, qua nhiều khung hình liền nhau.

Đo bằng thước chỉ cần ba số, tính từ mặt trước camera, dọc và ngang theo hướng xe nhìn:
``left``, ``right`` là khoảng cách tới góc trước bên trái và bên phải của vật, ``side`` là tâm mặt trước vật lệch sang
trái (dương) hay sang phải (âm) so với đường giữa xe. Góc lệch thật = asin((right - left) / bề rộng vật).

Kết quả cũng tính theo đúng ba số đó (vị trí tâm mặt trước vật) chứ không dùng ``lateral_mm``: số kia là chỗ đứng của xe so
với đường tâm của vật, vật xoay 10° ở cách 1,2 m thì đã khác nhau 21 cm và không đo thẳng bằng thước được.
"""
from __future__ import annotations

import csv
import io
import json
import math
import tempfile
import uuid
import zipfile
from pathlib import Path

import numpy as np

from ..cameras import CameraError
from ..cameras.virtual import ReplayCamera, save_recording
from ..core.calibration import Mount
from ..core.estimator import EstimatorParams, Status
from ..core.pipeline import DockingPipeline
from .objects import DeclarationError, Field, ObjectStore, build

FRAMES = 100
KEEP = 10                                # mỗi lần đo giữ lại chừng này khung hình thật để chấm lại về sau
SHARE, ANGLE, SIDE = 0.99, 0.5, 5.0      # mức Hikrobot đặt cho nhận dạng pallet: nhận từ 99%, góc 0,5°, ngang 5 mm
NEARLY = 0.2                             # lệch đều một phía từ mức này (°) thì khuyên đặt lại mốc 0
PLACES = {"angle": 2, "side": 1, "ahead": 1}


def truth(body: dict, width_mm: float) -> dict:
    """Số đúng ``{"angle", "side", "ahead"}`` (độ, mm) từ các ô người dùng nhập; ô nào bỏ trống thì None.

    ``{"other": true}``: thử đặt một vật khác vào chỗ đó, đúng ra không khung hình nào được nhận.
    """
    if body.get("other"):
        return {**dict.fromkeys(PLACES), "other": True}
    left = _read(body, "left", "Khoảng cách tới góc trước bên trái", 50, 9000)
    right = _read(body, "right", "Khoảng cách tới góc trước bên phải", 50, 9000)
    side = _read(body, "side", "Tâm vật lệch ngang", -3000, 3000)
    if left is None and right is None:
        return {"angle": _read(body, "angle", "Góc thật", -60, 60, "°"), "side": side,
                "ahead": _read(body, "ahead", "Khoảng cách tới tâm mặt trước vật", 50, 9000)}
    if left is None or right is None:
        raise DeclarationError("Nhập khoảng cách tới cả hai góc trước của vật")
    if abs(right - left) >= width_mm * math.sin(math.radians(60)):
        raise DeclarationError(f"Hai khoảng cách chênh nhau {abs(right - left):.0f} mm là quá nhiều với vật rộng "
                               f"{width_mm:.0f} mm: xem lại số đo, hoặc bề rộng đã khai")
    return {"angle": round(math.degrees(math.asin((right - left) / width_mm)), 3), "side": side,
            "ahead": (left + right) / 2}


def _read(body: dict, key: str, label: str, lo: float, hi: float, unit: str = "mm"):
    value = body.get(key)
    text = "" if value is None else str(value).strip().replace(",", ".")
    return Field(key, label, None, lo, hi, unit).read(text) if text else None


def summarize(poses: list, true: dict) -> dict:
    """Một lần đo. ``poses``: mỗi khung hình một bộ (x, y, góc) của vật trong hệ của xe, m và rad; None là khung đó
    không nhận ra vật."""
    seen = np.array([p for p in poses if p is not None], dtype=float).reshape(-1, 3)
    share = len(seen) / max(len(poses), 1)
    got = {"angle": np.degrees(seen[:, 2]), "side": 1000 * seen[:, 1], "ahead": 1000 * seen[:, 0]}
    out = {"frames": len(poses), "share": round(share, 3), "other": bool(true.get("other")),
           **{k: _compare(got[k], true[k], PLACES[k]) for k in got}}
    if out["other"]:
        why = [f"nhận nhầm vật khác ở {len(seen)}/{len(poses)} khung hình"] if len(seen) else []
        return {**out, "why": why, "passed": not why}
    angle, side, why = out["angle"], out["side"], []
    if share < SHARE:
        why.append(f"chỉ nhận ra vật {len(seen)}/{len(poses)} khung hình")
    if angle["error"] is not None and abs(angle["error"]) > ANGLE:
        mirrored = abs(angle["true"]) > 1 and abs(angle["mean"] + angle["true"]) < 0.3 * abs(angle["true"])
        why.append("góc đo được bằng đúng số thật nhưng ngược chiều: xem lại bên trái, bên phải" if mirrored
                   else f"góc sai {vn(angle['error'], 2, True)}° (cho phép {vn(ANGLE, 1)}°)")
    if side["error"] is not None and abs(side["error"]) > SIDE:
        why.append(f"lệch ngang sai {vn(side['error'], 0, True)} mm (cho phép {vn(SIDE, 0)} mm)")
    known = true["angle"] is not None or true["side"] is not None
    return {**out, "why": why, "passed": False if why else True if known else None}


def _compare(values, true, places: int) -> dict:
    if not len(values):
        return {"true": true, "mean": None, "error": None, "std": None, "min": None, "max": None}
    mean = float(np.mean(values))
    out = {"true": true, "mean": mean, "error": None if true is None else mean - true, "std": float(np.std(values)),
           "min": float(np.min(values)), "max": float(np.max(values))}
    return {k: v if v is None else round(v, places) + 0.0 for k, v in out.items()}


def overview(rows: list) -> dict:
    """Cả bảng: đạt bao nhiêu lần, sai nhiều nhất bao nhiêu, và có phải mọi lần cùng lệch về một phía không."""
    errors = np.array([r["angle"]["error"] for r in rows if r["angle"]["error"] is not None], dtype=float)
    out = {"runs": len(rows), "passed": sum(r["passed"] is True for r in rows), "judged": sum(r["passed"] is not None for r in rows),
           "worst": None, "bias": None, "worst_after_zero": None, "advice": ""}
    if len(errors):
        bias = float(np.mean(errors))
        rest = float(np.abs(errors - bias).max())
        out.update(worst=round(float(np.abs(errors).max()), 2), bias=round(bias, 2), worst_after_zero=round(rest, 2))
        if len(errors) >= 3 and abs(bias) >= NEARLY and rest < abs(bias):
            out["advice"] = (f"Lần nào góc cũng lệch về một phía, khoảng {vn(bias, 1, True)}°: đó là do camera lắp hơi xoay, "
                             f"không phải do đo. Đặt lại mốc 0 thì sai nhiều nhất chỉ còn khoảng {vn(rest, 2)}°.")
    return out


def from_camera(pose, mount_x: float) -> tuple:
    """Vị trí vật đo từ camera theo hướng của xe: đúng những khoảng cách đo được bằng thước."""
    return pose[0] - mount_x, pose[1], pose[2]


def again(where):
    """Đo lại hình đã ghi của mọi lần đo kiểm bằng bộ nhận dạng hiện tại: từng cặp (lần đo đã lưu, kết quả mới).

    ``where``: thư mục dữ liệu của ứng dụng, hoặc file .zip tải từ trang Đo kiểm. Kết quả mới là None khi không còn
    hình (đo bằng lidar, file đã xóa) hoặc không còn bản vẽ, mẫu quét của vật.
    """
    where = Path(where)
    if where.is_file():
        with tempfile.TemporaryDirectory() as folder, zipfile.ZipFile(where) as z:
            z.extractall(folder)
            yield from again(folder)
        return
    log, store = CheckLog(where), ObjectStore(where)
    for row in log.all():
        try:
            camera, mount = ReplayCamera(log.pictures(row)), Mount(**row["mount"])
            template = build(row["spec"], store.file(row["spec"]["id"])).template
        except (CameraError, DeclarationError, KeyError, TypeError):
            yield row, None
            continue
        pipe, poses = DockingPipeline(template, mount, params=EstimatorParams.for_object(template)), []
        for k, frame in enumerate(camera):
            frame.stamp = 0.1 * k                         # hình ghi cách nhau cả giây, còn lúc đo thì liền nhau
            seen = pipe.update(frame).status == Status.OK
            poses.append(from_camera(pipe.coordinates().object, mount.x) if seen else None)
        yield row, summarize(poses, {**{k: row[k]["true"] for k in PLACES}, "other": row.get("other")})


class CheckLog:
    """Các lần đo kiểm, lưu ở ``<thư mục dữ liệu>/do-kiem.json``; hình của mỗi lần ở ``do-kiem/<mã>.npz``."""

    def __init__(self, data_dir):
        self.path = Path(data_dir) / "do-kiem.json"
        self.folder = Path(data_dir) / "do-kiem"
        try:
            rows = json.loads(self.path.read_text(encoding="utf-8"))
            self._rows = [r for r in rows if isinstance(r, dict)] if isinstance(rows, list) else []
        except (OSError, ValueError):
            self._rows = []

    def all(self) -> list:
        return list(self._rows)

    def pictures(self, row: dict) -> Path:
        return self.folder / f"{row['id']}.npz"

    def keep(self, frames: list) -> dict:
        """Ghi hình của một lần đo; trả về mã lần đo, để ghép vào kết quả rồi ``add``."""
        row = {"id": uuid.uuid4().hex[:8]}
        if frames:
            self.folder.mkdir(parents=True, exist_ok=True)
            save_recording(self.pictures(row), frames)
        return row

    def add(self, row: dict) -> dict:
        self._rows.append({"id": uuid.uuid4().hex[:8], **row})
        self._save()
        return self._rows[-1]

    def remove(self, key: str) -> None:
        self._drop([r for r in self._rows if r.get("id") == key])

    def clear(self) -> None:
        self._drop(self._rows)

    def _drop(self, rows: list) -> None:
        self._rows = [r for r in self._rows if r not in rows]
        self._save()
        for r in rows:
            self.pictures(r).unlink(missing_ok=True)

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        new = self.path.with_suffix(".moi")                # ghi xong mới thay, mất điện giữa chừng không mất bảng cũ
        new.write_text(json.dumps(self._rows, ensure_ascii=False, indent=1), encoding="utf-8")
        new.replace(self.path)


COLUMNS = (("angle", "Góc", "°", 2), ("side", "Tâm vật lệch ngang", "mm", 1), ("ahead", "Khoảng cách", "mm", 1))


def table(rows: list) -> bytes:
    """Bảng .csv mở thẳng được bằng Excel tiếng Việt: cột cách nhau dấu chấm phẩy, số viết dấu phẩy."""
    out = io.StringIO()
    w = csv.writer(out, delimiter=";", lineterminator="\r\n")
    w.writerow(["Lúc", "Vật", *(f"{name} {what} ({unit})" for _, name, unit, _ in COLUMNS
                                for what in ("thật", "đo được", "sai", "độ lệch chuẩn")),
                "Số khung", "Nhận ra (%)", "Đặt trước camera", "Đạt", "Lý do", "Ghi chú", "Camera"])
    for r in rows:
        w.writerow([r["time"], _plain(r["object"]), *(vn(r[key][k], places) for key, _, _, places in COLUMNS
                                                      for k in ("true", "mean", "error", "std")),
                    r["frames"], vn(100 * r["share"], 1), "vật khác" if r.get("other") else "đúng vật",
                    {True: "đạt", False: "không đạt", None: ""}[r["passed"]],
                    "; ".join(r["why"]), _plain(r["note"]), _plain(r["camera"])])
    return out.getvalue().encode("utf-8-sig")


def _plain(text: str) -> str:
    """Excel coi ô bắt đầu bằng = + - @ là công thức."""
    return "'" + text if text[:1] in ("=", "+", "-", "@") else text


def vn(value, places: int, sign: bool = False) -> str:
    """Viết số kiểu Việt Nam (dấu phẩy thập phân); None thành ô trống."""
    if value is None:
        return ""
    text = f"{value:+.{places}f}" if sign else f"{value:.{places}f}"
    return text.replace(".", ",")
