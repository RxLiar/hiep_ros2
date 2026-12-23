"""4.29.0 — firmware 0.7.0 thật (biên dịch trên PC) + node cầu thật: XSTAT, tiếp xúc sạc, còi, đèn nháy, đảo chiều,
nhận hàng dở dang, tự xoá cờ có hàng, dừng nhanh khi mất kết nối, kết quả lệnh. Không thay cho thử trên bo."""
import json, os, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_plc_fw_e2e_4283 as E

X0, X1, X20, EMG = 69, 68, 9, 59
Y = lambda m, n: bool(m.y_mask >> n & 1)


def test_firmware_070():
    r = subprocess.run([sys.executable, os.path.abspath(__file__), E._build()], capture_output=True, text=True, timeout=120)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr


def _child(exe):
    x = E.boot(exe); wait, pin = x.wait, x.pin
    try:
        n = x.B()
        P = lambda: n.plc_state_pub.sent[-1]
        res = lambda c: [m for m in n.cmd_result_pub.sent if m.command == c]
        assert wait(lambda: n.plc_state_pub.sent and P().online and P().raw_valid), x.log
        assert P().firmware == "0.7.0" and P().rtt_ms > 0
        # bo giả: NC đã đấu (X8 X9 X10 X12 có tín hiệu), không đầu ra nào bật
        assert P().x_mask == (1 << 8 | 1 << 9 | 1 << 10 | 1 << 12), hex(P().x_mask)
        assert wait(lambda: P().y_mask == 0), hex(P().y_mask)
        # tiếp xúc trạm sạc X20 -> PlcState + bit 8 của sensor_mask (executive đang đọc bit này)
        pin(X20, 0)
        assert wait(lambda: P().charge_contact and P().x_mask >> 20 & 1)
        n._health_timer_callback(); assert n.plc_io_pub.sent[-1].sensor_mask & 0x100
        pin(X20, 1); assert wait(lambda: not P().charge_contact)
        # còi: đúng chân Y11, tự tắt, không đụng PIO (Y8)
        n._conveyor_cmd_callback(x.M.String('{"type": "buzzer"}'))
        assert wait(lambda: Y(P(), 11)); assert not Y(P(), 8)
        assert wait(lambda: not Y(P(), 11), 1.0) and res("HORN")[-1].ok
        # PIO còn tắt -> bị từ chối và có báo lý do
        n._pio_cmd_callback(x.M.String('{"tr_req": true}'))
        assert wait(lambda: res("AUX")) and res("AUX")[-1].reason == "AUX_DISABLED"
        # băng tải: ra đúng Y0, rồi đảo chiều có nghỉ, không bao giờ bật cả hai chiều
        x.cv(n, 1, "receive"); assert wait(lambda: Y(P(), 0))
        k = len(n.plc_state_pub.sent)
        t = time.monotonic(); x.cv(n, 1, "send"); assert wait(lambda: Y(P(), 1)); gap = time.monotonic() - t
        assert gap >= 0.15 and not any(Y(m, 0) and Y(m, 1) for m in n.plc_state_pub.sent[k:]), gap
        assert any(not Y(m, 0) and not Y(m, 1) and m.running_mask & 1 for m in n.plc_state_pub.sent[k:])
        x.cv(n, 1, "stop"); assert wait(lambda: not P().running_mask and not Y(P(), 1))
        # nhận hàng: hàng vào tới A, hết giờ mà chưa tới B -> báo lỗi, vẫn nhớ là có hàng
        x.cv(n, 1, "receive", 0.6); time.sleep(0.2); pin(X0, 0); time.sleep(0.2); pin(X0, 1)
        assert wait(lambda: P().fault_mask & 1), x.log
        time.sleep(2.3); assert P().cargo_mask & 1, "hàng kẹt giữa hai cảm biến không được quên"
        x.cv(n, 1, "stop"); assert wait(lambda: not P().fault_mask)
        # không có hàng nào vào -> hết giờ bình thường, không báo lỗi
        x.cv(n, 2, "receive", 0.3); assert wait(lambda: P().running_mask & 2); assert wait(lambda: not P().running_mask)
        assert not P().fault_mask
        # hàng nằm trên cảm biến rồi bị lấy đi bằng tay -> cờ tự xoá sau ~2 s
        pin(X1, 0); time.sleep(0.2); pin(X1, 1); time.sleep(1.0); assert P().cargo_mask & 1
        assert wait(lambda: not P().cargo_mask & 1, 2.0)
        # E-stop: đèn Y15 nháy, lệnh chạy bị từ chối kèm lý do, còi vẫn kêu được
        pin(EMG, 1); assert wait(lambda: P().estop); assert wait(lambda: Y(P(), 15)); assert wait(lambda: not Y(P(), 15))
        x.cv(n, 1, "receive"); assert wait(lambda: res("CV")[-1].reason == "SAFETY_ACTIVE")
        pin(EMG, 0); assert wait(lambda: not P().estop)
        # mất kết nối: băng tải dừng trong ~0.8 s (đọc chân qua lần nối lại)
        x.cv(n, 1, "receive"); assert wait(lambda: Y(P(), 0))
        n._disconnect("rút cáp"); n._last_connect_attempt = time.monotonic() + 0.45
        x.cv(n, 1, "receive"); assert res("CV")[-1].reason == "LINK_LOST"
        n.plc_state_pub.sent.clear()
        assert wait(lambda: n.plc_state_pub.sent and P().online and P().raw_valid, 4) and not Y(P(), 0)
        n._running = False; n._io_thread.join()
        print("OK")
    finally:
        x.fw.kill()


if __name__ == "__main__":
    _child(sys.argv[1])
