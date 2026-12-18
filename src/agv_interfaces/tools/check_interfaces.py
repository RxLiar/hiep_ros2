#!/usr/bin/env python3
"""Offline check of the .msg / .srv files (no ROS needed): naming rules of rosidl, known types, CMake list.

    python3 tools/check_interfaces.py            # from the package root
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRIMITIVES = {"bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16", "int32", "uint32",
              "int64", "uint64", "string", "wstring"}
KNOWN_PKG_TYPES = {"builtin_interfaces/Time", "std_msgs/Header"}
FIELD_RE = re.compile(r"^[a-z](?:[a-z0-9]|_(?=[a-z0-9]))*$")
CONST_RE = re.compile(r"^[A-Z](?:[A-Z0-9]|_(?=[A-Z0-9]))*$")
TYPE_RE = re.compile(r"^(?:[a-z][a-z0-9_]*/)?[A-Z][A-Za-z0-9]*$")


def own_types():
    out = set()
    for d in ("msg", "srv"):
        for f in os.listdir(os.path.join(ROOT, d)):
            out.add(f.rsplit(".", 1)[0])
    return out


def check_file(path, errors, mine):
    for n, raw in enumerate(open(path, encoding="utf-8"), 1):
        line = raw.split("#", 1)[0].strip()
        if not line or line == "---":
            continue
        parts = line.split(None, 2)
        if len(parts) < 2:
            errors.append(f"{path}:{n}: expected '<type> <name>'")
            continue
        typ, name = parts[0], parts[1]
        if "=" in line:
            name = line.split("=", 1)[0].split()[-1]
            if not CONST_RE.match(name):
                errors.append(f"{path}:{n}: constant '{name}' must be UPPER_SNAKE_CASE")
        elif not FIELD_RE.match(name):
            errors.append(f"{path}:{n}: field '{name}' must be lower_snake_case (no '__', no trailing '_')")
        base = typ.split("[", 1)[0]
        if base in PRIMITIVES:
            continue
        pkg, _, short = base.rpartition("/")
        if not TYPE_RE.match(base):
            errors.append(f"{path}:{n}: bad type '{typ}'")
        elif pkg == "agv_interfaces":
            if short not in mine:
                errors.append(f"{path}:{n}: unknown own type '{base}'")
        elif base not in KNOWN_PKG_TYPES:
            errors.append(f"{path}:{n}: type '{base}' is not declared in package.xml / CMake DEPENDENCIES")


def main():
    errors = []
    mine = own_types()
    listed = set(re.findall(r'"((?:msg|srv)/[A-Za-z0-9_]+\.(?:msg|srv))"', open(os.path.join(ROOT, "CMakeLists.txt")).read()))
    present = {f"{d}/{f}" for d in ("msg", "srv") for f in os.listdir(os.path.join(ROOT, d))}
    for f in sorted(present - listed):
        errors.append(f"{f} exists but is not listed in CMakeLists.txt")
    for f in sorted(listed - present):
        errors.append(f"CMakeLists.txt lists {f} which does not exist")
    for f in sorted(present):
        check_file(os.path.join(ROOT, f), errors, mine)
    for e in errors:
        print("ERROR", e)
    print(f"{len(present)} interface files checked, {len(errors)} problem(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
