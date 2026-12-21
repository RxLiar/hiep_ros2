"""generate_all(): write every derived file of one robot into one folder + a manifest that identifies them."""
from __future__ import annotations

import datetime
import json
import os

from agv_config import __version__
from agv_config.generators import diagnostics, drivers, gateway, nav2, safety, xacro
from agv_config.generators.common import dump_yaml, find_package_file, write_atomic

DEFAULT_OUT_ROOT = os.path.join(os.path.expanduser("~"), ".agv", "generated")
MANIFEST = "manifest.json"


def default_out_dir(robot_id: str) -> str:
    return os.path.join(DEFAULT_OUT_ROOT, robot_id)


def generate_all(resolved, out_dir: str | None = None, nav2_base: str | None = None,
                 safety_base: str | None = None) -> dict:
    """Return the manifest dict (also written to <out_dir>/manifest.json)."""
    out_dir = os.path.abspath(out_dir or default_out_dir(resolved.robot_id))
    nav2_base = (nav2_base or find_package_file("mec_mobile_navigation", "config/navigation_diff.yaml")   # 4.23
                 or find_package_file("mec_mobile_navigation", "config/navigation_ekf.yaml"))
    safety_base = safety_base or find_package_file("hiep_robot2", "config/safety_monitor.yaml")
    files: dict[str, str] = {}
    report: dict = {"nav2": None}

    files["resolved_config.yaml"] = write_atomic(os.path.join(out_dir, "resolved_config.yaml"),
                                                 "# the configuration after merge + defaults (read only)\n"
                                                 + dump_yaml(resolved.data))
    prof_path = safety.default_profile_path(out_dir)
    files["robot_profile.json"] = write_atomic(prof_path, safety.profile_json(resolved))
    base_text = open(safety_base, encoding="utf-8").read() if safety_base else None
    files["safety_monitor.yaml"] = write_atomic(os.path.join(out_dir, "safety_monitor.yaml"),
                                                safety.build_node_params(resolved, prof_path, base_text))
    xtext, xargs = xacro.build(resolved)
    files["agv_params.xacro"] = write_atomic(os.path.join(out_dir, "agv_params.xacro"), xtext)
    files["xacro_args.txt"] = write_atomic(os.path.join(out_dir, "xacro_args.txt"), xargs)
    for builder in (diagnostics.build, gateway.build):
        built = builder(resolved, out_dir) if builder is diagnostics.build else builder(resolved)
        for name, text in built.items():
            files[name] = write_atomic(os.path.join(out_dir, name), text)
    hw = drivers.build(resolved)
    if hw:
        files["hardware.yaml"] = write_atomic(os.path.join(out_dir, "hardware.yaml"), hw)
    if nav2_base:
        text, report["nav2"] = nav2.build(resolved, open(nav2_base, encoding="utf-8").read())
        files["nav2_params.yaml"] = write_atomic(os.path.join(out_dir, "nav2_params.yaml"), text)
    else:
        resolved.warnings.append("không tìm thấy file Nav2 gốc (mec_mobile_navigation/config/navigation_ekf.yaml): "
                                 "bỏ qua nav2_params.yaml. Dùng --nav2-base để chỉ đường dẫn")

    manifest = {
        "robot": resolved.robot_id, "model": resolved.data["model"], "schema_version": resolved.data["schema_version"],
        "config_version": resolved.data["config_version"], "config_hash": resolved.config_hash,
        "generator_version": __version__,
        "generated_at": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
        "sources": resolved.sources, "nav2_base": nav2_base, "safety_base": safety_base,
        "files": files, "warnings": list(resolved.warnings), "report": report,
    }
    write_atomic(os.path.join(out_dir, MANIFEST), json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
    manifest["out_dir"] = out_dir
    return manifest
