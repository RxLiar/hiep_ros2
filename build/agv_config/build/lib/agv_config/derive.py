"""derive.py - values that follow from the configuration (never typed in): footprint, wheel limits, safety zones."""
from __future__ import annotations

import math

ZONE_LIMIT_M = 3.0         # largest zone the HMI editor and the safety node accept without clamping
SIDES = ("front", "rear", "left", "right")


def stopping_distance_m(v_mps: float, decel_mps2: float, reaction_s: float, margin_m: float = 0.0) -> float:
    """Distance travelled from the moment a person is seen until the robot has stopped (plus a margin)."""
    return v_mps * v_mps / (2.0 * decel_mps2) + v_mps * reaction_s + margin_m


def _r3(x: float) -> float:
    return round(float(x), 3)


def footprint(length_m: float, width_m: float, center_x_m: float, margin_m: float) -> list[list[float]]:
    """Rectangle (front-left, front-right, rear-right, rear-left) = body + margin, in the base frame."""
    hx, hy = length_m / 2.0 + margin_m, width_m / 2.0 + margin_m
    return [[_r3(center_x_m + hx), _r3(hy)], [_r3(center_x_m + hx), _r3(-hy)],
            [_r3(center_x_m - hx), _r3(-hy)], [_r3(center_x_m - hx), _r3(hy)]]


def safety_zones(cfg: dict) -> tuple[dict, dict, list[str]]:
    """(stop, slow, notes): distance beyond the body edge for each side, in metres.

    stop = distance to stop from the slow speed       v_s^2 / (2 a) + v_s t + margin
    slow = stop + distance to brake from v_max to v_s + distance travelled during the reaction time
    A person first seen at the edge of the slow zone is therefore met at the stop zone at the slow speed.
    """
    s, m = cfg["safety"], cfg["motion"]
    notes: list[str] = []
    if not s["zones_from_motion"]:
        mz = s["manual_zones"]
        stop = {k: mz[f"stop_{k}_m"] for k in SIDES}
        slow = {k: mz[f"slow_{k}_m"] for k in SIDES}
        return stop, slow, notes
    a, t, margin, vs = m["max_deceleration_mps2"], s["reaction_time_s"], s["margin_m"], s["slow_speed_mps"]
    stop, slow = {}, {}
    for side, vmax in (("front", m["max_linear_velocity_mps"]), ("rear", m["max_reverse_velocity_mps"])):
        stop[side] = stopping_distance_m(vs, a, t, margin)                         # from the slow speed
        if s.get("speed_guard", False):
            # 4.25: safety_monitor giảm tốc liên tục theo khoảng trống -> vùng CHẬM tĩnh chỉ là đệm quanh vùng STOP
            slow[side] = stop[side] + s.get("guard_slow_extra_m", 0.6)
        else:
            slow[side] = stop[side] + max(0.0, (vmax * vmax - vs * vs) / (2.0 * a)) + vmax * t
    stop["left"], stop["right"] = s["side_stop_m"], s["side_stop_m"]
    slow["left"], slow["right"] = s["side_slow_m"], s["side_slow_m"]
    for side in SIDES:
        for kind, table in (("stop", stop), ("slow", slow)):
            if table[side] > ZONE_LIMIT_M:
                notes.append(f"vùng {kind} {side} tính ra {table[side]:.2f} m, vượt giới hạn {ZONE_LIMIT_M:.1f} m của "
                             f"HMI/safety_monitor nên bị cắt ở {ZONE_LIMIT_M:.1f} m. Giảm max_linear_velocity_mps "
                             f"hoặc tăng max_deceleration_mps2 (hoặc dùng safety.zones_from_motion=false)")
                table[side] = ZONE_LIMIT_M
    return ({k: _r3(v) for k, v in stop.items()}, {k: _r3(max(slow[k], stop[k])) for k in SIDES}, notes)


def _guard_speed(cfg: dict) -> float:
    """Trần tốc độ an toàn với speed_guard (vô hạn nếu tắt -> trả max_linear)."""
    m, s = cfg["motion"], cfg["safety"]
    if not s.get("speed_guard", False):
        return m["max_linear_velocity_mps"]
    a, t = m["max_deceleration_mps2"], s["reaction_time_s"]
    free = max(0.0, s.get("guard_range_m", 3.0) - s["margin_m"])
    return min(m["max_linear_velocity_mps"], -a * t + math.sqrt((a * t) ** 2 + 2.0 * a * free))


def derive(cfg: dict) -> dict:
    r, m, sen = cfg["robot"], cfg["motion"], cfg["sensors"]
    stop, slow, notes = safety_zones(cfg)
    cruise = m["cruise_velocity_mps"] if m["cruise_velocity_mps"] is not None else m["max_linear_velocity_mps"]
    max_wheel_mps = m["max_linear_velocity_mps"] + m["max_angular_velocity_rps"] * r["wheel_separation_m"] / 2.0
    radius = r["wheel_diameter_m"] / 2.0
    lidar_topics = {n: sen[n]["topic"] for n in ("front_lidar", "rear_lidar") if sen[n]["enabled"]}
    return {
        "footprint": footprint(r["length_m"], r["width_m"], r["center_x_m"], r["footprint_margin_m"]),
        "wheel_radius_m": _r3(radius),
        "cruise_velocity_mps": _r3(cruise),
        "max_wheel_speed_mps": _r3(max_wheel_mps),
        "max_wheel_speed_rad_s": _r3(max_wheel_mps / radius),
        "stopping_distance_from_max_m": _r3(stopping_distance_m(
            m["max_linear_velocity_mps"], m["max_deceleration_mps2"], cfg["safety"]["reaction_time_s"],
            cfg["safety"]["margin_m"])),
        "zones": {"stop": stop, "slow": slow},
        "speed_guard": {"enabled": bool(cfg["safety"].get("speed_guard", False)),
                        "decel_mps2": m["max_deceleration_mps2"], "reaction_s": cfg["safety"]["reaction_time_s"],
                        "margin_m": cfg["safety"]["margin_m"], "range_m": cfg["safety"].get("guard_range_m", 3.0)},
        "speed_ceiling_mps": _r3(_guard_speed(cfg)),
        "lidar_topics": lidar_topics,
        "notes": notes,
    }
