"""4.32 — HMI khởi động Nav2 / SLAM đúng giờ (Gazebo hay xe thật) và đúng đường lệnh khi có mode_manager."""
import os

from agv_hmi.core import nav_runtime as NR
from test_nav_after_mapping_4261 import win  # noqa: F401  (fixture)


def gen(root, name, topic):
    d = os.path.join(root, name); os.makedirs(d)
    p = os.path.join(d, "nav2_params.yaml"); open(p, "w").write(f"collision_monitor: {{cmd_vel_out_topic: {topic}}}\n")
    return p


def test_real_robot_uses_wall_clock_and_gazebo_uses_sim_time(tmp_path):
    assert NR.nav_args(0, 0, str(tmp_path)) == ["use_sim_time:=false"]
    assert NR.nav_args(1, 0, str(tmp_path)) == ["use_sim_time:=true"]


def test_generated_params_only_when_arbiter_runs_and_file_is_new(tmp_path):
    root = str(tmp_path)
    gen(root, "OLD", "/cmd_vel_nav")
    assert NR.mux_params_file(1, root) == "", "file sinh trước 4.32 tạo vòng lặp lệnh: không được dùng"
    p = gen(root, "TBD_AMR_01_RSA", "/cmd_vel_auto")
    assert NR.nav_args(0, 1, root) == ["use_sim_time:=false", f"nav_params_file:={p}"]
    assert NR.mux_params_file(0, root) == ""


def test_window_passes_runtime_args_and_does_not_restart_on_same_map(win):  # noqa: F811
    w, yaml = win
    w.nav_runtime_fn = lambda: ["use_sim_time:=false"]
    w._mapping.time_args_fn = lambda: ["use_sim_time:=false"]
    try:
        assert w._ensure_nav_running(yaml)[0]
        assert w._nav_launcher.log == [("start", [f"map:={yaml}", "use_sim_time:=false"])]
        w.nav_runtime_fn = lambda: ["use_sim_time:=true"]
        assert w._ensure_nav_running(yaml)[0] and len(w._nav_launcher.log) == 1, "cùng map: không khởi động lại giữa chừng"
        w._nav_launcher.running = False
        w._mapping.start_mapping()
        assert w._mapping._launcher.log[-1] == ("start", ["use_sim_time:=false"])
    finally:
        w.nav_runtime_fn = w._mapping.time_args_fn = None
