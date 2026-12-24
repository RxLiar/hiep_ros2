"""Cài AGV HMI như một ứng dụng Linux: icon trong menu ứng dụng và trên màn hình nền.

    ros2 run agv_hmi install_app              cài (chạy lại sau khi đổi ROS_DOMAIN_ID hoặc dời workspace)
    ros2 run agv_hmi install_app --tu-mo      thêm: tự mở HMI khi đăng nhập máy (dùng cho màn hình trên xe)
    ros2 run agv_hmi install_app --go         gỡ icon (không đụng tới dữ liệu ~/.agv_hmi)

Chạy trong đúng cửa sổ terminal mà bạn vẫn dùng để mở HMI: mở bằng icon thì không đọc .bashrc / config.fish, nên bộ cài
ghi lại các biến ROS đang có (ROS_DOMAIN_ID, RMW_IMPLEMENTATION...). Thiếu chúng HMI vẫn mở nhưng không thấy robot.
"""
from __future__ import annotations

import argparse
import os
import re
import shlex
import shutil
import subprocess
import sys

APP = "agv-hmi"
KEEP = re.compile(r"^(ROS_(DOMAIN_ID|LOCALHOST_ONLY|AUTOMATIC_DISCOVERY_RANGE|STATIC_PEERS|DISCOVERY_SERVER|SUPER_CLIENT|SECURITY_\w+|"
                  r"NAMESPACE)|RMW_\w+|CYCLONEDDS_URI|FAST(RTPS|DDS)_\w+|AGV_\w+|GZ_(PARTITION|IP)|QT_QPA_PLATFORM|QT_SCALE_FACTOR)$")
ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")

LAUNCHER = r'''#!/bin/bash
# Sinh bởi: ros2 run agv_hmi install_app. Đừng sửa tay, chạy lại lệnh đó.
SETUP=@SETUP@
ENVF="$HOME/.config/agv-hmi/env.sh"
LOGD="$HOME/.agv_hmi/logs"; mkdir -p "$LOGD"
LOG="$LOGD/hmi_$(date +%Y%m%d_%H%M%S).log"
ls -1t "$LOGD"/hmi_*.log 2>/dev/null | tail -n +20 | xargs -r -d '\n' rm -f

bao() {   # $1 = info|error, $2 = nội dung
    if command -v zenity >/dev/null; then zenity --"$1" --title="AGV HMI" --width=560 --no-markup --text="$2"
    elif command -v kdialog >/dev/null; then kdialog --title "AGV HMI" --msgbox "$2"
    elif command -v xmessage >/dev/null; then xmessage -center "$2"
    else notify-send "AGV HMI" "$2"; fi 2>/dev/null
}

exec 9>"${XDG_RUNTIME_DIR:-/tmp}/agv-hmi.lock"
if ! flock -n 9; then bao info "AGV HMI đang mở rồi."; exit 0; fi
if [ ! -f "$SETUP" ]; then
    bao error "Không thấy $SETUP
Workspace đã dời hoặc chưa build. Build lại rồi chạy: ros2 run agv_hmi install_app"; exit 1
fi
[ -f "$ENVF" ] && source "$ENVF"
source "$SETUP" >>"$LOG" 2>&1
echo "== $(date) ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-mặc định}" >>"$LOG"
t0=$SECONDS
@CMD@ "$@" >>"$LOG" 2>&1 9>&-      # 9>&-: Nav2 do HMI mở không được giữ khoá
rc=$?
exec 9>&-
echo "== thoát, mã $rc" >>"$LOG"
# Mã lỗi khi đang tắt là chuyện đã biết; chỉ báo khi HMI hỏng ngay lúc mở
if [ $rc -ne 0 ] && [ $((SECONDS - t0)) -lt 15 ]; then
    bao error "AGV HMI không mở được (mã $rc).

$(grep -v '^\s*$' "$LOG" | tail -n 8 | cut -c1-200)

Nhật ký đầy đủ: $LOG"
fi
exit $rc
'''

DESKTOP = """[Desktop Entry]
Type=Application
Version=1.0
Name=AGV HMI
Comment=Điều khiển và giám sát xe AMR Thái Bình Dương
Exec={exe}
Icon={icon}
Terminal=false
Categories=Utility;
Keywords=AGV;AMR;HMI;robot;
StartupNotify=true
StartupWMClass=agv-hmi
"""


def paths(home: str) -> dict:
    data = os.path.join(home, ".local", "share")
    return {"exe": os.path.join(home, ".local", "bin", APP), "menu": os.path.join(data, "applications", APP + ".desktop"),
            "icons": os.path.join(data, "icons", "hicolor"), "env": os.path.join(home, ".config", "agv-hmi", "env.sh"),
            "auto": os.path.join(home, ".config", "autostart", APP + ".desktop")}


def desktop_dir(home: str) -> str | None:
    try:
        d = subprocess.run(["xdg-user-dir", "DESKTOP"], capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        d = ""
    d = d or os.path.join(home, "Desktop")
    return d if os.path.isdir(d) and os.path.realpath(d) != os.path.realpath(home) else None


def find_setup() -> str:
    """setup.bash của workspace đang chứa agv_hmi (tự gọi luôn /opt/ros/...)."""
    from ament_index_python.packages import get_package_prefix
    prefix = get_package_prefix("agv_hmi")
    for d in (os.path.dirname(prefix), prefix):
        if os.path.isfile(os.path.join(d, "setup.bash")):
            return os.path.join(d, "setup.bash")
    raise SystemExit(f"Không thấy setup.bash cạnh {prefix}. Hãy build bằng colcon rồi source install/setup.bash trước.")


def write(path: str, text: str, mode: int) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, mode), "w", encoding="utf-8") as f:
        f.write(text)
    os.chmod(tmp, mode)
    os.replace(tmp, path)


def refresh(home: str) -> None:
    for cmd in (["update-desktop-database", os.path.join(home, ".local", "share", "applications")],
                ["gtk-update-icon-cache", "-q", "-t", "-f", paths(home)["icons"]]):
        if shutil.which(cmd[0]):
            subprocess.run(cmd, capture_output=True)


def install(home: str, setup: str, env: dict, autostart: bool = False, cmd: str = "ros2 run agv_hmi hmi") -> list[str]:
    p, made = paths(home), []
    kept = {k: v for k, v in sorted(env.items()) if KEEP.match(k)}
    text = "# Biến môi trường lúc chạy install_app\n" + "".join(f"export {k}={shlex.quote(v)}\n" for k, v in kept.items())
    if env.get("VIRTUAL_ENV"):
        text += f"source {shlex.quote(os.path.join(env['VIRTUAL_ENV'], 'bin', 'activate'))}\n"
    write(p["env"], text, 0o600)
    write(p["exe"], LAUNCHER.replace("@SETUP@", shlex.quote(setup)).replace("@CMD@", cmd), 0o755)
    for s in (48, 64, 128, 256, 512):
        d = os.path.join(p["icons"], f"{s}x{s}", "apps")
        os.makedirs(d, exist_ok=True)
        shutil.copyfile(os.path.join(ASSETS, f"{APP}-{s}.png"), os.path.join(d, APP + ".png"))
    entry = DESKTOP.format(exe=p["exe"], icon=os.path.join(p["icons"], "256x256", "apps", APP + ".png"))
    write(p["menu"], entry, 0o644); made.append(p["menu"])
    d = desktop_dir(home)
    if d:
        f = os.path.join(d, APP + ".desktop")
        write(f, entry, 0o755); made.append(f)
        if shutil.which("gio"):                    # GNOME: đánh dấu tin cậy để bấm là chạy
            subprocess.run(["gio", "set", f, "metadata::trusted", "true"], capture_output=True)
    if autostart:
        write(p["auto"], entry, 0o644); made.append(p["auto"])
    refresh(home)
    return made


def uninstall(home: str) -> None:
    p, d = paths(home), desktop_dir(home)
    files = [p["exe"], p["menu"], p["env"], p["auto"]] + ([os.path.join(d, APP + ".desktop")] if d else [])
    files += [os.path.join(p["icons"], f"{s}x{s}", "apps", APP + ".png") for s in (48, 64, 128, 256, 512)]
    for f in files:
        if os.path.exists(f):
            os.remove(f)
    refresh(home)


def main() -> None:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--go", action="store_true", help="gỡ icon"); a.add_argument("--tu-mo", action="store_true", help="tự mở khi đăng nhập")
    o = a.parse_args()
    home = os.path.expanduser("~")
    if os.geteuid() == 0 and os.environ.get("SUDO_USER"):
        sys.exit("Đừng dùng sudo: icon sẽ vào tài khoản root.")
    if o.go:
        uninstall(home); print("Đã gỡ icon AGV HMI."); return
    setup = find_setup()
    for f in install(home, setup, dict(os.environ), o.tu_mo):
        print("  đã tạo", f)
    print(f"\nXong. Tìm \"AGV HMI\" trong menu ứng dụng hoặc bấm icon trên màn hình nền.\n  Workspace      {setup}\n"
          f"  ROS_DOMAIN_ID  {os.environ.get('ROS_DOMAIN_ID', '0 (mặc định)')}\n  Nhật ký        ~/.agv_hmi/logs/")
    if "ROS_DOMAIN_ID" not in os.environ:
        print("  ! Terminal này không đặt ROS_DOMAIN_ID. Nếu xe dùng số khác 0, đặt biến đó rồi chạy lại lệnh này.")


if __name__ == "__main__":
    main()
