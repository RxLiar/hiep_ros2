"""agv_gateway_users - manage who may log in (no ROS needed).

    ros2 run agv_gateway agv_gateway_users add hiep --role engineer
    ros2 run agv_gateway agv_gateway_users passwd hiep
    ros2 run agv_gateway agv_gateway_users disable an      /  enable an
    ros2 run agv_gateway agv_gateway_users list
The gateway reads the file at every login, so no restart is needed.
"""
from __future__ import annotations

import argparse
import getpass
import sys

from agv_gateway.auth import ROLES, AuthError, UserStore

DEFAULT_FILE = "~/.agv/gateway/users.json"


def _password(args, confirm: bool) -> str:
    if args.password:
        return args.password
    pw = getpass.getpass("Mật khẩu (tối thiểu 8 ký tự): ")
    if confirm and getpass.getpass("Nhập lại: ") != pw:
        raise AuthError("invalid", "hai lần nhập không giống nhau")
    return pw


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="agv_gateway_users")
    ap.add_argument("--file", default=DEFAULT_FILE)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("add"); a.add_argument("name"); a.add_argument("--role", choices=ROLES, required=True); a.add_argument("--password")
    pw = sub.add_parser("passwd"); pw.add_argument("name"); pw.add_argument("--password")
    sub.add_parser("list")
    for name in ("disable", "enable"):
        sub.add_parser(name).add_argument("name")
    args = ap.parse_args(argv)
    try:
        store = UserStore(args.file)
        if args.cmd == "add":
            store.add(args.name, _password(args, True), args.role); print(f"Đã tạo {args.name} ({args.role})")
        elif args.cmd == "passwd":
            store.set_password(args.name, _password(args, True)); print("Đã đổi mật khẩu")
        elif args.cmd in ("disable", "enable"):
            store.set_disabled(args.name, args.cmd == "disable"); print(f"{args.name}: {args.cmd}d")
        else:
            for u in store.list():
                print(f"{u['name']:20s} {u['role']:9s} {'(đã khóa)' if u['disabled'] else ''}")
    except AuthError as exc:
        print(f"Lỗi: {exc.message}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
