"""Trao đổi tọa độ với bộ điều khiển ngoài: JSON (UDP, máy tính) và dòng chữ (serial, vi điều khiển).

Dòng chữ kiểu NMEA, toàn số nguyên để vi điều khiển đọc bằng một lệnh sscanf; CS là XOR các ký tự nằm
giữa ``$`` và ``*``, hai chữ số hex:

    $DOCK,seq,ok,remaining_mm,lateral_mm,heading_mrad,v_mm_s,w_mrad_s*CS      máy tính -> robot
    $ODOM,x_mm,y_mm,yaw_mrad*CS                                               robot -> máy tính

``ok`` = 0: không có tọa độ tin được, robot phải dừng.

Ứng dụng web còn cho robot gọi vật theo mã rồi tự lái xe vào:

    $CALL,P1*CS   hoặc $STOP*CS                                               robot -> máy tính
    $TASK,mã,trạng_thái,độ_cao_nâng_mm*CS                                     máy tính -> robot
"""
from __future__ import annotations

import json


def _frame(body: str) -> str:
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return f"${body}*{cs:02X}\n"


def encode_line(seq: int, fix, v: float = 0.0, w: float = 0.0) -> str:
    """Dòng $DOCK từ ``DockFix`` (None -> ok = 0)."""
    values = (0, 0, 0, 0, 0) if fix is None else [round(1000 * k) for k in (*fix.error, v, w)]
    return _frame(f"DOCK,{seq},{int(fix is not None)}," + ",".join(map(str, values)))


def encode_json(seq: int, fix, status: str, v: float = 0.0, w: float = 0.0) -> str:
    """Mọi tọa độ dưới dạng JSON; mét, radian. Pose là [x, y, yaw]."""
    d = {"seq": seq, "ok": fix is not None, "status": status, "v": round(v, 4), "w": round(w, 4)}
    if fix is not None:
        d["age"], d["blind"] = round(fix.age, 3), fix.blind
        d.update({k: round(x, 4) for k, x in fix.error._asdict().items()})
        for name in ("object", "goal", "staging", "object_fixed", "goal_fixed", "staging_fixed"):
            pose = getattr(fix, name)
            if pose is not None:
                d[name] = [round(float(x), 4) for x in pose]
    return json.dumps(d)


def decode_odom(text: str):
    """(x, y, yaw) mét, radian từ một dòng $ODOM hoặc JSON {"x","y","yaw"}; None nếu hỏng."""
    text = text.strip()
    try:
        if text.startswith("{"):
            d = json.loads(text)
            return float(d["x"]), float(d["y"]), float(d["yaw"])
        body = text[1:text.index("*")]
        if text + "\n" != _frame(body) or not body.startswith("ODOM,"):
            return None
        x, y, yaw = body.split(",")[1:]
        return int(x) / 1000.0, int(y) / 1000.0, int(yaw) / 1000.0
    except (ValueError, KeyError, TypeError, UnicodeEncodeError):
        return None


def decode_call(text: str) -> str | None:
    """Robot gọi mã vật: $CALL,P1*CS hoặc {"dock": "P1"}. Chuỗi rỗng là bảo dừng ($STOP*CS, {"dock": ""}); None: dòng khác."""
    text = text.strip()
    try:
        if text.startswith("{"):
            code = json.loads(text)["dock"]
            return None if code is None else str(code).strip().upper()
        body = text[1:text.index("*")]
        if text + "\n" != _frame(body):
            return None
        return "" if body == "STOP" else body[5:].strip().upper() if body.startswith("CALL,") else None
    except (ValueError, KeyError, TypeError, UnicodeEncodeError):
        return None


def encode_task(code: str, state: str, lift_mm: int | None) -> str:
    """Dòng $TASK: xe đang vào vật nào, tới đâu rồi, mặt nâng phải ở độ cao nào."""
    return _frame(f"TASK,{code},{state},{lift_mm or 0}")
