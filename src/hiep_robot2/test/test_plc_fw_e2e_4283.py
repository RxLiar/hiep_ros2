"""4.28.3 — chạy FIRMWARE THẬT (mega2560_plc.ino biên dịch trên PC) nối với node cầu PLC thật qua cổng serial ảo.

Cần g++ và pyserial; thiếu thì bỏ qua. Chạy trong tiến trình riêng vì test_plc_v060 thay module ``serial`` bằng bản giả.
Không thay cho việc thử trên bo thật (thời gian đường truyền và chân IO là giả).
"""
import json, os, shutil, subprocess, sys, tempfile, time, types
HERE = os.path.dirname(os.path.abspath(__file__))
INO = os.path.join(HERE, "..", "firmware", "mega2560_plc", "mega2560_plc.ino")
PIN_EMG = 59                                                 # A5
SENSOR_A1 = 69                                               # A15


def _build():
    import pytest
    if shutil.which("g++") is None or subprocess.run([sys.executable, "-c", "import serial.tools.list_ports"],
                                                     capture_output=True).returncode:
        pytest.skip("cần g++ và pyserial")
    exe = os.path.join(tempfile.mkdtemp(), "fw")
    subprocess.run(["g++", "-std=gnu++17", "-w", "-I", os.path.join(HERE, "fw_host"),
                    f'-DFW_INO="{os.path.abspath(INO)}"', os.path.join(HERE, "fw_host", "main.cpp"), "-o", exe], check=True)
    return exe


def test_bridge_with_real_firmware():
    r = subprocess.run([sys.executable, os.path.abspath(__file__), _build()], capture_output=True, text=True, timeout=120)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr


def boot(exe):
    """Nạp node cầu với ROS giả + firmware thật; dùng chung cho các test firmware."""
    sys.path[:0] = [os.path.join(HERE, ".."), HERE]
    import mock_ros as M, strict_msg
    M.install()

    class Msg:                                               # agv_interfaces giả: nhận mọi trường, hằng số = 0
        def __init__(self): self.header = types.SimpleNamespace(stamp=None)
    for n in ("STATE_RAISED", "STATE_CLEARED", "STATE_CONNECTED", "STATE_DISCONNECTED", "STATE_OK", "STATE_DEGRADED"):
        setattr(Msg, n, 0)
    M.mod("agv_interfaces"); M.mod("agv_interfaces.msg", **{n: strict_msg.load(n) or Msg for n in
          ("CommLink", "ErrorEvent", "Heartbeat", "PioState", "PlcIoState", "PlcState", "PlcCmdResult")})
    log = []
    M.Node.get_logger = lambda s: types.SimpleNamespace(**{n: (lambda m, n=n: log.append(m)) for n in ("info", "warning", "error")})
    M.Node.get_clock = lambda s: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))
    fw = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    port = fw.stdout.readline().strip()
    pin = lambda p, v: (fw.stdin.write(f"{p} {v}\n"), fw.stdin.flush())
    decl = M.Node.declare_parameter
    over = {"serial_port": port, "reconnect_period": 0.5}
    M.Node.declare_parameter = lambda s, n, v: decl(s, n, over.get(n, v))
    from hiep_robot2.mega2560_plc_bridge_node import Mega2560PlcBridgeNode as B

    def wait(f, t=3.0):
        end = time.monotonic() + t
        while time.monotonic() < end:
            if f(): return True
            time.sleep(0.005)
        return False
    cv = lambda n, i, mode, dur=10: n._conveyor_cmd_callback(M.String(json.dumps(
        {"conveyor_id": i, "mode": mode, "speed": 50, "duration": dur})))
    st = lambda n: n._last_status
    return types.SimpleNamespace(M=M, B=B, fw=fw, pin=pin, wait=wait, cv=cv, st=st, log=log)


def _child(exe):
    x = boot(exe)
    M, B, fw, pin, wait, cv, st, log = x.M, x.B, x.fw, x.pin, x.wait, x.cv, x.st, x.log
    try:
        a = B()
        assert wait(lambda: st(a) is not None), log
        assert tuple(map(int, a._firmware_version.split("."))) >= (0, 6, 2), log
        assert not st(a).emergency_stop
        # E-stop: thời gian từ lúc đổi chân tới lúc phát lên ROS
        lat = []
        for _ in range(10):
            a.emg_pub.sent.clear(); t = time.monotonic(); pin(PIN_EMG, 1)
            assert wait(lambda: a.emg_pub.sent and a.emg_pub.sent[-1].data); lat.append(time.monotonic() - t)
            pin(PIN_EMG, 0); assert wait(lambda: not a.emg_pub.sent[-1].data)
        print(f"E-stop -> ROS: max {max(lat) * 1e3:.0f} ms, tb {sum(lat) / 10 * 1e3:.0f} ms")
        assert max(lat) < 0.12
        # băng tải chạy rồi dừng
        cv(a, 1, "receive"); assert wait(lambda: st(a).running(1)), log
        cv(a, 1, "stop"); assert wait(lambda: not st(a).running(1)), log
        # chạy + dừng dồn cùng lúc: kết quả cuối phải là dừng
        for _ in range(20):
            cv(a, 1, "receive"); cv(a, 1, "stop")
        time.sleep(0.4); assert not st(a).running(1)
        nack0 = a._host_nack_count
        # khởi động lại node khi PLC còn đang online (< 2 s): không được STALE
        a._running = False; a._io_thread.join(); a._serial.close()
        b = B(); assert wait(lambda: st(b) is not None)
        time.sleep(0.5); assert b._host_nack_count == 0 and not any("STALE" in x for x in log), log
        # mất cổng: lệnh băng tải bị bỏ, không tự chạy khi có cổng lại; đèn mới nhất được gửi lại
        cv(b, 2, "receive"); assert wait(lambda: st(b).running(2))
        b._disconnect("thử rút cáp"); b._last_connect_attempt = time.monotonic() + 1.0
        b._last_status = None
        cv(b, 3, "receive"); b._light_cmd_callback(M.String('{"mask": 5}'))
        assert wait(lambda: st(b) is not None, 5); time.sleep(0.5)
        assert not st(b).running(3) and st(b).led_mask == 5, (st(b), log)
        assert any("mất kết nối" in x for x in log)
        # STOPALL trong lúc mất cổng phải tới được PLC
        cv(b, 2, "receive"); assert wait(lambda: st(b).running(2))
        b._disconnect("rút cáp lần 2"); b._last_connect_attempt = time.monotonic()
        b._stop_all_callback(M.Bool(True)); b._last_status = None
        assert wait(lambda: st(b) is not None and not st(b).running(2)), log
        b._running = False; b._io_thread.join()
        print("NACK:", nack0, "| OK")
    finally:
        fw.kill()


if __name__ == "__main__":
    _child(sys.argv[1])
