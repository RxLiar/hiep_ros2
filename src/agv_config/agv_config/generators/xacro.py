"""URDF parameters as a xacro include and as command-line arguments."""
from __future__ import annotations

from agv_config.generators.common import banner


def build(resolved) -> tuple[str, str]:
    """Return (agv_params.xacro text, xacro arguments as one line)."""
    c, d = resolved.data, resolved.derived
    r = c["robot"]
    props = [("agv_length", r["length_m"]), ("agv_width", r["width_m"]), ("agv_center_x", r["center_x_m"]),
             ("agv_wheel_radius", d["wheel_radius_m"]), ("agv_wheel_diameter", r["wheel_diameter_m"]),
             ("agv_wheel_separation", r["wheel_separation_m"]), ("agv_footprint_margin", r["footprint_margin_m"])]
    lines = ["<?xml version=\"1.0\"?>\n", "<!--\n" + banner(resolved, "  ") + "-->\n",
             "<robot xmlns:xacro=\"http://www.ros.org/wiki/xacro\">\n"]
    lines += [f"  <xacro:property name=\"{n}\" value=\"{v}\"/>\n" for n, v in props]
    lines.append("</robot>\n")
    args = " ".join(f"{n.replace('agv_', '')}:={v}" for n, v in props)
    return "".join(lines), args + "\n"
