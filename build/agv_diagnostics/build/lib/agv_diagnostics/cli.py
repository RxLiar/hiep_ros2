"""error_log - read the persistent error history from a terminal (no ROS needed).

    error_log                 last 30 events
    error_log --code E001     only one code
    error_log --since 24      last 24 hours
    error_log --catalog E001  cause and fix of one code (vi, en or ko)
"""
from __future__ import annotations

import argparse
import sys
import time

from agv_diagnostics import catalog as C
from agv_diagnostics.error_log import DEFAULT_PATH, ErrorLog

STATE = {0: "RAISED", 1: "CLEARED", 2: "ACKED", 3: "WAIT_ACK"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="error_log")
    ap.add_argument("--db", default=DEFAULT_PATH)
    ap.add_argument("--code")
    ap.add_argument("--limit", type=int, default=30)
    ap.add_argument("--since", type=float, help="hours back")
    ap.add_argument("--catalog", metavar="CODE", help="show name, cause and fix of a code")
    ap.add_argument("--lang", default="vi", choices=list(C.LANGS))
    a = ap.parse_args(argv)
    if a.catalog:
        cat = C.load_catalog()
        e = cat.get(a.catalog.upper())
        if e is None:
            print(f"không có mã {a.catalog}", file=sys.stderr)
            return 1
        print(f"{e.code} [{C.CLASS_NAME[e.cls]}] {e.text('name', a.lang)}\nNghi ngờ:")
        print("\n".join(f"  - {t}" for t in e.text("cause", a.lang)) + "\nXử lý:")
        print("\n".join(f"  - {t}" for t in e.text("fix", a.lang)))
        return 0
    log = ErrorLog(a.db)
    since = None if a.since is None else time.time() - a.since * 3600
    rows = log.query(a.limit, a.code, since)
    for r in reversed(rows):
        print(f"{r['ts_iso']}  {r['code']}  {C.CLASS_NAME.get(r['class'], r['class']):8s} {STATE.get(r['state'], r['state']):9s} "
              f"{r['source'] or '-':14s} {r['detail']}")
    print(f"({len(rows)} dòng, tổng {log.count()} trong log)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
