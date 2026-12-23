"""4.32 — chạy với rclpy thật (bỏ qua nếu chưa source ROS): node định vị không được chết khi đổi mức cảnh báo;
KEYA phát thêm /odom cho EKF / safety / docking."""
import os, re, subprocess, sys
import pytest
SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hiep_robot2")


CODE = """
import rclpy
from hiep_robot2.localization_monitor_node import LocalizationMonitor
rclpy.init(); n = LocalizationMonitor()
seq = iter(["ok", "lost", "degraded", "ok", "lost", "ok"]); n.hyst.update = lambda now, inst: next(seq)
for _ in range(6): n._tick()                    # bản cũ: ValueError "Logger severity cannot be changed between calls"
assert n.last["state"] == "ok"
n.cov, n.cov_t, n.index = 0.05, -1e9, object()  # xe đứng yên lâu, AMCL không phát thêm: vẫn chấm được
assert "amcl_pose" not in n._evaluate(100.0)[3]
print("DAT")
"""


def test_localization_monitor_survives_state_changes():
    if subprocess.run([sys.executable, "-c", "import rclpy, tf2_ros"], capture_output=True).returncode:
        pytest.skip("chưa source ROS 2")
    env = dict(os.environ, PYTHONPATH=os.path.dirname(SRC) + os.pathsep + os.environ.get("PYTHONPATH", ""))
    r = subprocess.run([sys.executable, "-c", CODE], capture_output=True, text=True, env=env, timeout=60)
    assert "DAT" in r.stdout, r.stderr[-800:]


def test_keya_publishes_odom_alias_from_the_same_message():
    s = open(os.path.join(SRC, "keya_driver_bridge_node.py"), encoding="utf-8").read()
    assert re.search(r'declare_parameter\("odom_alias_topic", "/odom"\)', s)
    assert "self.odom_alias_pub.publish(odom)" in s
