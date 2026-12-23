"""4.34 — cài HMI như ứng dụng: icon trong menu / màn hình nền, giữ biến ROS, một phiên bản duy nhất, báo lỗi khi hỏng, gỡ sạch."""
import os, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from agv_hmi import install_app as I
from agv_hmi.core import brand


def _env(home, tmp):
    return {"HOME": str(home), "PATH": f"{tmp}/bin:/usr/bin:/bin", "XDG_RUNTIME_DIR": str(tmp), "LANG": "C.UTF-8"}


def _setup(tmp_path, body):
    home = tmp_path / "nhà anh"; (home / "Desktop").mkdir(parents=True)
    ws = tmp_path / "ws có dấu cách"; ws.mkdir(); (ws / "setup.bash").write_text("export DA_SOURCE=1\n")
    (tmp_path / "bin").mkdir()
    z = tmp_path / "bin" / "zenity"; z.write_text('#!/bin/bash\nprintf "%s\\n" "$@" >> "$HOME/hop_thoai.txt"\n'); z.chmod(0o755)
    run = tmp_path / "bin" / "hmi_gia"; run.write_text("#!/bin/bash\n" + body); run.chmod(0o755)
    env = {"ROS_DOMAIN_ID": "7", "RMW_IMPLEMENTATION": "rmw_x", "SECRET_TOKEN": "khong", "PATH": "/usr/bin:/bin"}
    I.install(str(home), str(ws / "setup.bash"), env, autostart=True, cmd="hmi_gia")
    return home


def test_install_run_and_remove(tmp_path):
    home = _setup(tmp_path, 'echo "$ROS_DOMAIN_ID $RMW_IMPLEMENTATION $DA_SOURCE" > "$HOME/ra.txt"\n')
    p = I.paths(str(home)); entry = open(p["menu"], encoding="utf-8").read()
    icon = [l for l in entry.splitlines() if l.startswith("Icon=")][0][5:]
    assert os.path.isfile(icon) and os.path.exists(p["auto"]) and "Terminal=false" in entry
    env_txt = open(p["env"]).read(); assert "SECRET" not in env_txt and oct(os.stat(p["env"]).st_mode)[-3:] == "600"
    subprocess.run([p["exe"]], env=_env(home, tmp_path), timeout=20, check=True)          # như bấm icon: không có biến ROS nào
    assert (home / "ra.txt").read_text().split() == ["7", "rmw_x", "1"] and not (home / "hop_thoai.txt").exists()
    I.uninstall(str(home)); assert not any(os.path.exists(p[k]) for k in ("exe", "menu", "env", "auto"))


def test_failure_is_shown_not_silent(tmp_path):
    home = _setup(tmp_path, 'echo "ModuleNotFoundError: PyQt6"; exit 3\n')
    assert subprocess.run([I.paths(str(home))["exe"]], env=_env(home, tmp_path), timeout=20).returncode == 3
    assert "PyQt6" in (home / "hop_thoai.txt").read_text()


def test_second_click_does_not_open_a_second_hmi(tmp_path):
    home = _setup(tmp_path, 'echo x >> "$HOME/dem.txt"; sleep 3\n'); exe = I.paths(str(home))["exe"]
    a = subprocess.Popen([exe], env=_env(home, tmp_path)); time.sleep(1.0)
    subprocess.run([exe], env=_env(home, tmp_path), timeout=10); a.wait(10)
    assert (home / "dem.txt").read_text().count("x") == 1 and "đang mở" in (home / "hop_thoai.txt").read_text()


def test_logo_ships_with_the_package():
    assert os.path.isfile(brand.LOGO) and os.path.isfile(brand.ICON)
    ui = os.path.join(os.path.dirname(I.__file__), "ui")
    assert not [f for f in os.listdir(ui) if f.endswith(".py") and "/home/hiep0247/Downloads" in open(os.path.join(ui, f), encoding="utf-8").read()]
