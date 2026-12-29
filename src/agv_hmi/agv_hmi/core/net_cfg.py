"""net_cfg.py (5.5.3) — đặt địa chỉ mạng của xe theo IP nhà máy cấp, qua NetworkManager (nmcli).

Đổi xong mà không ai bấm Giữ lại trong 30 giây thì trả về địa chỉ cũ (giao diện lo phần đếm), để gõ nhầm không làm xe mất mạng luôn.
"""
from __future__ import annotations

import ipaddress
import subprocess

from agv_hmi.ui.i18n import T

KINDS = {"ethernet": "cable", "wifi": "wifi"}
PROPS = ("ipv4.method", "ipv4.addresses", "ipv4.gateway", "ipv4.dns")


class NetError(ValueError):
    pass


def _nm(*args, timeout: float = 40.0) -> str:
    try:
        r = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=timeout, env=_env())
    except FileNotFoundError:
        raise NetError(T("Máy này không dùng NetworkManager. Đặt IP trong cài đặt mạng của máy.")) from None
    except subprocess.TimeoutExpired:
        raise NetError(T("Mạng không trả lời, chưa đổi được địa chỉ")) from None
    if r.returncode:
        raise NetError((r.stderr or r.stdout).strip().splitlines()[-1] if (r.stderr or r.stdout).strip() else f"nmcli {r.returncode}")
    return r.stdout


def _env() -> dict:
    import os
    return {**os.environ, "LC_ALL": "C.UTF-8"}


def split(line: str) -> list[str]:
    """Tách một dòng `nmcli -t`: dấu : trong tên được viết là \\:"""
    out, cur, esc = [], "", False
    for ch in line:
        if esc:
            cur += ch; esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            out.append(cur); cur = ""
        else:
            cur += ch
    return out + [cur]


def cards(run=_nm) -> list[dict]:
    """[{dev, kind, up, ip: "10.0.0.5/24"}] — chỉ mạng dây và Wi-Fi."""
    out = []
    for line in run("-t", "-f", "DEVICE,TYPE,STATE", "device").splitlines():
        p = split(line)
        if len(p) >= 3 and p[1] in KINDS:
            up = p[2].startswith("connected")
            ip = (run("-g", "IP4.ADDRESS", "device", "show", p[0]).replace("|", "\n").split() or [""])[0] if up else ""
            out.append({"dev": p[0], "kind": p[1], "up": up, "plugged": p[2] not in ("unavailable", "unmanaged"), "ip": ip})
    return sorted(out, key=lambda c: (not c["up"], c["kind"] != "ethernet", c["dev"]))


def _uuid(dev: str, run) -> str:
    u = run("-g", "GENERAL.CON-UUID", "device", "show", dev).strip()
    return "" if u == "--" else u


def read(dev: str, run=_nm) -> dict:
    """{auto, ip, prefix, gateway, dns} đang đặt cho card; card chưa có kết nối nào thì coi là tự nhận."""
    u = _uuid(dev, run)
    if not u:
        return {"auto": True, "ip": "", "prefix": 24, "gateway": "", "dns": ""}
    v = {k: run("-g", k, "connection", "show", u).strip() for k in PROPS}
    first = v["ipv4.addresses"].split(",")[0].strip()
    ip, _, pre = first.partition("/")
    return {"auto": v["ipv4.method"] != "manual", "ip": ip, "prefix": int(pre or 24), "gateway": v["ipv4.gateway"].replace("--", ""),
            "dns": " ".join(v["ipv4.dns"].replace(",", " ").split())}


def check(c: dict) -> dict:
    """Làm sạch và kiểm; sai thì NetError kèm câu nói rõ ô nào sai."""
    if c.get("auto"):
        return {"auto": True, "ip": "", "prefix": 24, "gateway": "", "dns": ""}
    try:
        i = ipaddress.IPv4Interface(f"{str(c['ip']).strip()}/{int(c['prefix'])}")
    except ValueError:
        raise NetError(T("Địa chỉ IP chưa đúng")) from None
    n = i.network
    if n.prefixlen < 31 and i.ip in (n.network_address, n.broadcast_address):
        raise NetError(T("{} là địa chỉ dành riêng của lớp mạng, không đặt cho xe được", i.ip))
    if i.ip.is_loopback or i.ip.is_multicast or i.ip.is_unspecified:
        raise NetError(T("Địa chỉ IP chưa đúng"))
    gw = str(c.get("gateway") or "").strip()
    if gw:
        try:
            g = ipaddress.IPv4Address(gw)
        except ValueError:
            raise NetError(T("Gateway chưa đúng")) from None
        if g not in n or g == i.ip:
            raise NetError(T("Gateway phải cùng lớp mạng {} và khác địa chỉ xe", n))
    dns = str(c.get("dns") or "").replace(",", " ").split()
    try:
        [ipaddress.IPv4Address(d) for d in dns]
    except ValueError:
        raise NetError(T("DNS chưa đúng")) from None
    return {"auto": False, "ip": str(i.ip), "prefix": n.prefixlen, "gateway": gw, "dns": " ".join(dns)}


def same_net(c: dict, host: str) -> bool | None:
    """Máy ACS có cùng lớp mạng với địa chỉ vừa đặt không. None = không biết (tự nhận IP, hoặc host là tên máy)."""
    try:
        return None if c.get("auto") else ipaddress.IPv4Address(host) in ipaddress.IPv4Interface(f"{c['ip']}/{c['prefix']}").network
    except ValueError:
        return None


def mod_args(c: dict) -> list[str]:
    if c["auto"]:
        return ["ipv4.method", "auto", "ipv4.addresses", "", "ipv4.gateway", "", "ipv4.dns", ""]
    return ["ipv4.method", "manual", "ipv4.addresses", f"{c['ip']}/{c['prefix']}", "ipv4.gateway", c["gateway"], "ipv4.dns", c["dns"]]


def apply(dev: str, c: dict, run=_nm) -> dict:
    """Ghi rồi nối lại. Trả cấu hình cũ để quay lại. Nối lại hỏng thì tự trả về cũ rồi báo lỗi."""
    c, old, u = check(c), read(dev, run), _uuid(dev, run)
    if not u:
        kind = next((x["kind"] for x in cards(run) if x["dev"] == dev), "ethernet")
        if kind != "ethernet":
            raise NetError(T("Wi-Fi chưa nối. Chọn mạng Wi-Fi trong cài đặt của máy trước."))
        run("connection", "add", "type", "ethernet", "ifname", dev, "con-name", f"AMR {dev}", *mod_args(c))
        u = f"AMR {dev}"
        try:
            run("-w", "25", "connection", "up", u)
        except NetError:
            run("connection", "delete", u)
            raise
        return old
    run("connection", "modify", u, *mod_args(c))
    try:
        run("-w", "25", "connection", "up", u)
    except NetError:
        run("connection", "modify", u, *mod_args(old))
        try:
            run("-w", "25", "connection", "up", u)
        except NetError:
            pass
        raise
    return old
