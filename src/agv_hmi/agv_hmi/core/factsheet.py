"""factsheet.py (4.26) — "lý lịch" model xe gửi lên ACS (acs/v1/<robot>/factsheet, retained).
ACS dùng để chỉ giao việc cho xe làm được, kiểm danh mục trạm, hiện trong chi tiết xe. Không phụ thuộc Qt."""
from __future__ import annotations

import math

from agv_hmi.core import robot_model as RM
from agv_hmi.core import robot_profile as RP

FORMAT = "agv_factsheet_v1"


def build(profile: dict, speed_cfg: dict | None = None, hmi_version: str = "") -> dict:
    p = RP.normalize(profile or {})
    ceil = RP.guard_ceiling(p)
    t = RM.transfer_of(p)
    return {
        "format": FORMAT,
        "model": p.get("name", ""),
        "robot_type": p.get("robot_type", "agv"),
        "size_m": {"length": p["length_m"], "width": p["width_m"]},
        "transfer": {
            "devices": [{"id": d["id"], "name": d["name"], "kind": d["kind"], "sides": list(d["sides"]),
                         "flow": d.get("flow", "y"), "sensors": d.get("sensors", 3), "pins": list(d.get("pins") or [])}   # 5.4: ACS vẽ đúng băng, cảm biến
                        for d in t["devices"]],
            "sides": [s for s in RM.SIDES if any(s in d["sides"] for d in t["devices"])],
        },
        "speed": {
            "max_linear_mps": (speed_cfg or {}).get("max_linear_mps"),
            "safety_ceiling_mps": None if not math.isfinite(ceil) else round(ceil, 3),
        },
        "hmi_version": hmi_version,
    }
