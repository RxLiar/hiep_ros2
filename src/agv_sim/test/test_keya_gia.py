"""4.33 — node KEYA thật nói chuyện với driver giả qua cổng ảo (cần đã source ROS 2)."""
import os, subprocess, sys
import pytest
SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
CODE = r'''
import json, os, sys, threading, time
from agv_sim.keya_gia import KeyaGia
kind, echo = sys.argv[1], sys.argv[2] == "1"
g = KeyaGia(kind, link=f"/tmp/keya_test_{os.getpid()}", echo=echo)
def loop():
    while True: time.sleep(.01); g.step(.01)
threading.Thread(target=loop, daemon=True).start()
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
from hiep_robot2.keya_driver_bridge_node import KeyaDriverBridgeNode as N
def node(gear):
    rclpy.init(args=["x", "--ros-args", "-p", f"serial_port:={g.link}", "-p", f"transport:={kind}", "-p", f"gear_ratio:={gear}"])
    n = N(); ex = SingleThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start(); time.sleep(1.2); return n
def en(n, v=True): return n._enable_callback(SetBool.Request(data=v), SetBool.Response())
def run(n, v, w, s):
    m = Twist(); m.linear.x, m.angular.z = v, w; e = time.time() + s
    while time.time() < e: n._cmd_vel_callback(m); time.sleep(.05)
n = node(0.0); assert not en(n).success, "chưa có gear_ratio mà bật được"; rclpy.shutdown(); time.sleep(.3); n._running = False; n._serial.close(); time.sleep(.2)
n = node(10.0); assert n._online() and not n._last_fault_1, (n._online(), n._last_fault_1)
assert en(n).success; run(n, .8, 0., 2.5)
assert abs(g.rpm[0] - 764) < 8 and abs(g.rpm[1] - 764) < 8, g.rpm
real = g.pos[0] / 1e4 / 10 * .628319; assert abs(n._x - real) < .05, (n._x, real)
run(n, 1.0, 1.0, 2.0); assert g.rpm[0] < g.rpm[1] and abs(g.rpm[1] / g.rpm[0] - 1.15 / .65) < .1 or max(g.rpm) <= 1500, g.rpm
g.fault[0] = 1 << 6; run(n, .5, 0., .4); assert not n._armed and "overcurrent" in n._trip and g.en == [False, False]
run(n, .5, 0., 1.); assert en(n).success; run(n, .5, 0., 1.5); assert g.rpm[0] > 400
g.cut = True; run(n, .5, 0., 1.5); assert not n._armed and "link" in n._trip
g.cut = False; run(n, .5, 0., 1.5); assert n._online() and abs(g.rpm[0]) < 5, "có dây lại thì không được tự chạy"
n._estop_active = True; assert not en(n).success
assert g.collisions == 0 and g.bad <= 1, (g.collisions, g.bad)
print("DAT", flush=True); os._exit(0)
'''


@pytest.mark.parametrize("kind,echo", [("rs485", 0), ("rs485", 1), ("rs232", 0)])
def test_node_against_emulated_driver(kind, echo):
    if subprocess.run([sys.executable, "-c", "import rclpy, serial"], capture_output=True).returncode:
        pytest.skip("chưa source ROS 2 hoặc thiếu pyserial")
    env = dict(os.environ, ROS_DOMAIN_ID="91", PYTHONPATH=os.pathsep.join(
        [os.path.join(SRC, "agv_sim"), os.path.join(SRC, "hiep_robot2"), os.environ.get("PYTHONPATH", "")]))
    r = subprocess.run([sys.executable, "-c", CODE, kind, str(echo)], capture_output=True, text=True, env=env, timeout=60)
    assert "DAT" in r.stdout, r.stderr[-1500:]
