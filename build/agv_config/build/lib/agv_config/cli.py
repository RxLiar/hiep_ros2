"""Command line: validate / show / generate / diff / list.

    agv_config list
    agv_config validate BUSAN_AMR_01
    agv_config show BUSAN_AMR_01 --derived
    agv_config generate BUSAN_AMR_01            # -> ~/.agv/generated/BUSAN_AMR_01/
    agv_config diff BUSAN_AMR_01 BUSAN_AMR_SIM
"""
from __future__ import annotations

import argparse
import sys

import yaml

from agv_config import __version__
from agv_config import loader
from agv_config.generators import default_out_dir, generate_all


def _load(args):
    try:
        return loader.resolve(args.robot, args.config_root, getattr(args, "overrides", None))
    except loader.ConfigError as exc:
        print(f"❌ Cấu hình của {args.robot} KHÔNG hợp lệ ({len(exc.errors)} lỗi):", file=sys.stderr)
        for e in exc.errors:
            print(f"   - {e}", file=sys.stderr)
        return None


def cmd_list(args) -> int:
    robots = loader.list_robots(args.config_root)
    print("\n".join(robots) if robots else f"(không có robot nào trong {loader.default_config_root(args.config_root)})")
    return 0


def cmd_validate(args) -> int:
    r = _load(args)
    if r is None:
        return 1
    print(f"✅ {r.robot_id}: hợp lệ. config_version={r.data['config_version']} hash={r.short_hash}")
    for w in r.warnings:
        print(f"⚠  {w}")
    return 0


def cmd_show(args) -> int:
    r = _load(args)
    if r is None:
        return 1
    out = {"config": r.data}
    if args.derived:
        out["derived"] = r.derived
    print(yaml.safe_dump(out, sort_keys=False, allow_unicode=True))
    return 0


def cmd_generate(args) -> int:
    r = _load(args)
    if r is None:
        return 1
    m = generate_all(r, args.out or default_out_dir(r.robot_id), args.nav2_base, args.safety_base)
    print(f"✅ Đã sinh {len(m['files'])} file vào {m['out_dir']}  (hash {r.short_hash})")
    for name in sorted(m["files"]):
        print(f"   {name}")
    nav = m["report"].get("nav2")
    if nav:
        print(f"   Nav2: đã áp {len(nav['applied'])} khóa" +
              (f", BỎ QUA {len(nav['skipped'])} khóa không có trong file gốc: {', '.join(nav['skipped'])}" if nav["skipped"] else ""))
    for w in m["warnings"]:
        print(f"⚠  {w}")
    return 0


def cmd_diff(args) -> int:
    a = loader.resolve(args.robot, args.config_root)
    b = loader.resolve(args.other, args.config_root)
    fa, fb = loader.flatten(a.data), loader.flatten(b.data)
    keys = [k for k in sorted(set(fa) | set(fb)) if fa.get(k) != fb.get(k)]
    if not keys:
        print("Hai cấu hình giống hệt nhau.")
    for k in keys:
        print(f"{k}: {fa.get(k)!r}  ->  {fb.get(k)!r}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="agv_config", description="Cấu hình trung tâm của AGV")
    ap.add_argument("--version", action="version", version=f"agv_config {__version__}")
    ap.add_argument("--config-root", help="thư mục chứa models/ và robots/ (mặc định: $AGV_CONFIG_DIR hoặc bản cài đặt)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="liệt kê các robot").set_defaults(fn=cmd_list)
    for name, fn, helptext in (("validate", cmd_validate, "kiểm tra cấu hình"), ("show", cmd_show, "in cấu hình đầy đủ"),
                               ("generate", cmd_generate, "sinh file cho URDF/Nav2/safety/driver")):
        p = sub.add_parser(name, help=helptext)
        p.add_argument("robot")
        p.add_argument("--overrides", help="file ghi đè vận hành (YAML)")
        if name == "show":
            p.add_argument("--derived", action="store_true", help="kèm các giá trị tính ra (footprint, vùng safety...)")
        if name == "generate":
            p.add_argument("--out", help="thư mục đầu ra (mặc định ~/.agv/generated/<robot>)")
            p.add_argument("--nav2-base", help="file Nav2 gốc (mặc định: mec_mobile_navigation/config/navigation_diff.yaml)")
            p.add_argument("--safety-base", help="file safety_monitor.yaml gốc")
        p.set_defaults(fn=fn)
    p = sub.add_parser("diff", help="so sánh hai robot")
    p.add_argument("robot")
    p.add_argument("other")
    p.set_defaults(fn=cmd_diff)
    args = ap.parse_args(argv)
    try:
        return args.fn(args)
    except loader.ConfigError as exc:
        print("❌ " + "; ".join(exc.errors), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
